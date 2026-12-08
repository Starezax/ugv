"""
eval/sim_track.py -- closed-loop comparison of track.py V1/V2/V3 on the gimbal simulator (replay_bridge.py --sim).

The simulator places one recorded frame in a world that moves (sine or steps) and shifts the camera view by the
simulated servo angle, so the ground truth -- the target's direction minus where the camera points -- is known
exactly. For every variant x detector rate: start track.py, wait until the model is loaded, run the simulator for
--duration s, then score the per-frame error the simulator logged (after a --skip s acquisition period).

  cd ~/ugv && venv/bin/python eval/sim_track.py --rates 1,2,5,0 --motion sine:20:6
Output: runs/sim/<tag>/... logs and runs/sim/<tag>/summary.json (+ a table on stdout).
"""
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument("--variants", default="v1,v2,v3")
ap.add_argument("--rates", default="1,2,5,0", help="detector Hz, 0 = unthrottled")
ap.add_argument("--motion", default="sine:20:6")
ap.add_argument("--prompt", default="a person")
ap.add_argument("--target-u", type=float, default=364.8, help="target x pixel in the still frame")
ap.add_argument("--seq", default="rec/S1_seq04")
ap.add_argument("--duration", type=float, default=30.0)
ap.add_argument("--skip", type=float, default=4.0, help="s of acquisition not scored")
ap.add_argument("--servo-dps", type=float, default=200.0)
ap.add_argument("--servo-delay", type=float, default=0.05)
ap.add_argument("--fps", type=float, default=20.0)
ap.add_argument("--tag", default=None)
ap.add_argument("--extra", default="", help="extra track.py args, e.g. '--kp 0.4'")
args = ap.parse_args()

PY = sys.executable
tag = args.tag or f"{args.motion.replace(':', '_')}_{args.prompt.replace(' ', '_')}"
out = os.path.join("runs", "sim", tag)
os.makedirs(out, exist_ok=True)
PX_PER_DEG = 273.0 * math.pi / 180.0


def score(gt_path, trk_path):
    rows = list(csv.DictReader(open(gt_path)))
    t0 = float(rows[0]["t_capture"])
    rows = [r for r in rows if float(r["t_capture"]) - t0 >= args.skip]
    err = [abs(float(r["err_deg"])) for r in rows]
    vis = [int(r["visible"]) for r in rows]
    s = sorted(err)
    res = {"frames": len(rows), "mae_deg": sum(err) / len(err),
           "rms_deg": math.sqrt(sum(e * e for e in err) / len(err)),
           "p90_deg": s[int(0.9 * len(s)) - 1], "max_deg": s[-1],
           "in_frame": sum(vis) / len(vis),
           "within_5deg": sum(e < 5 for e in err) / len(err),
           "center_px_mae": sum(err) / len(err) * PX_PER_DEG}
    tr = list(csv.DictReader(open(trk_path)))
    lat = [float(r["det_age_ms"]) for r in tr if r["det_age_ms"]]
    dms = [float(r["det_ms"]) for r in tr if r["det_ms"]]
    loop = [float(r["loop_ms"]) for r in tr if r["loop_ms"]]
    res["det_age_ms_med"] = sorted(lat)[len(lat) // 2] if lat else None
    res["det_ms_med"] = sorted(dms)[len(dms) // 2] if dms else None
    res["loop_ms_med"] = sorted(loop)[len(loop) // 2] if loop else None
    res["cmds_sent"] = sum(int(r["sent"]) for r in tr)
    res["locked_frac"] = sum(int(r["locked"]) for r in tr) / max(1, len(tr))
    return res


summary = {}
for rate in [float(r) for r in args.rates.split(",")]:
    for var in args.variants.split(","):
        name = f"{var}_det{rate:g}"
        gt, lg = os.path.join(out, name + "_gt.csv"), os.path.join(out, name + "_track.csv")
        trk = subprocess.Popen([PY, "track.py", "--robot", "127.0.0.1", "--prompt", args.prompt, "--variant", var,
                                "--det-fps", str(rate), "--no-tilt", "--sim-camera", "--headless", "--log", lg,
                                "--servo-dps", str(args.servo_dps), "--servo-delay", str(args.servo_delay)]
                               + args.extra.split(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        for line in trk.stdout:                       # wait for the model
            if "ready" in line:
                break
        sim = subprocess.run([PY, "replay_bridge.py", "--seq", args.seq, "--sim", "--world-pan", "0",
                              "--motion", args.motion, "--servo-dps", str(args.servo_dps),
                              "--servo-delay", str(args.servo_delay), "--target-u", str(args.target_u),
                              "--gt-log", gt, "--duration", str(args.duration), "--fps", str(args.fps)],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        trk.send_signal(signal.SIGINT)
        try:
            rest = trk.communicate(timeout=15)[0]
        except subprocess.TimeoutExpired:
            trk.kill()
            rest = ""
        open(os.path.join(out, name + "_stdout.txt"), "w").write(rest)
        summary[name] = score(gt, lg)
        r = summary[name]
        print(f"{name:10s} MAE {r['mae_deg']:5.2f} deg  RMS {r['rms_deg']:5.2f}  p90 {r['p90_deg']:5.2f}  "
              f"max {r['max_deg']:5.1f}  in-frame {r['in_frame']:.2f}  <5deg {r['within_5deg']:.2f}  "
              f"det age {r['det_age_ms_med']} ms", flush=True)
        json.dump(summary, open(os.path.join(out, "summary.json"), "w"), indent=1)
print("saved", os.path.join(out, "summary.json"))
