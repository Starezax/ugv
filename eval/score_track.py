"""
score_track.py -- scores closed-loop track.py runs, one row per run, so versions / parameters can be compared.

Input: test folders from run_test.sh (rec/<name>/ with track.csv + test.json) or plain track.py log files.

Without labels (works for every run):
  first lock     s from the start to the first lock
  locked         share of frames locked after the first lock
  tracked        share of frames after the first lock with a target box (detector or tracker)
  settle         s from the first lock until the target stays within --settle-deg of the image centre for
                 --settle-hold s (empty = never)
  err mean/p90   angle of the target box centre from the optical centre, deg, after settling (or after the first
                 lock if it never settled) -- how well the camera points at what it tracks
  cmd sd         std of the pan / tilt command after settling, deg (wobble; meaningful for static targets)
  lost / reacq   lock losses and re-locks; recovery = mean s from a loss to the next lock
  RUNAWAY        flag when the command hit the pan / tilt limits (the 2026-12-09 failure)
  V4             identity rejections, median template similarity
With labels (rec/<name>/gt.json, or entries "<name>/<frame>.jpg" in --gt, format of eval/gt.json):
  correct        tracked box centre inside the labelled box (expanded by 10%)
  wrong          tracked box elsewhere, or a box while the target is not visible
  missed         target visible, no tracked box

  python eval/score_track.py rec/bp_static_01 rec/bp_static_02
  python eval/score_track.py rec/walk_* --json runs/score_walk.json
  python eval/score_track.py runs/v4_bp_kp02.csv                         (a plain log)
"""
import argparse
import csv
import glob
import json
import math
import os
import statistics as st

import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("runs", nargs="+", help="rec/<name> folders or track.py csv logs (globs ok)")
ap.add_argument("--gt", default="eval/gt.json", help="labels shared by many sequences (keys <name>/<frame>.jpg)")
ap.add_argument("--calib", default="calib.npz")
ap.add_argument("--settle-deg", type=float, default=5.0)
ap.add_argument("--settle-hold", type=float, default=1.0)
ap.add_argument("--json", default=None, help="also write all numbers here")
args = ap.parse_args()

K = dist = None
if os.path.exists(args.calib):
    c = np.load(args.calib)
    K, dist = c["K"], c["dist"]
shared_gt = json.load(open(args.gt)) if os.path.exists(args.gt) else {}


def off_centre(u, v, no_tilt):
    """box centre pixel -> angle from the optical axis, deg (lens distortion removed, like track.py)."""
    if K is not None:
        x, y = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, dist)[0, 0]
    else:
        x, y = (u - 320.0) / 270.0, (v - 240.0) / 270.0
    ex, ey = math.degrees(math.atan(x)), math.degrees(math.atan(y))
    return abs(ex) if no_tilt else math.hypot(ex, ey)


def fnum(x):
    return float(x) if x not in ("", None) else None


def med(xs):
    return round(st.median(xs), 2) if xs else None


def score(path):
    if os.path.isdir(path):
        name, log = os.path.basename(path.rstrip("/")), os.path.join(path, "track.csv")
        meta = json.load(open(os.path.join(path, "test.json"))) if os.path.exists(os.path.join(path, "test.json")) else {}
        gt_path = os.path.join(path, "gt.json")
        gt = json.load(open(gt_path)) if os.path.exists(gt_path) else {}
    else:
        name, log, meta, gt = os.path.splitext(os.path.basename(path))[0], path, {}, {}
    gt = {k.split("/")[-1]: g for k, g in gt.items()}
    gt.update({k.split("/", 1)[1]: g for k, g in shared_gt.items() if k.split("/")[0] == name})
    rows = list(csv.DictReader(open(log)))
    if not rows:
        return {"name": name, "error": "empty log"}
    no_tilt = "--no-tilt" in meta.get("track_args", "")
    t0 = float(rows[0]["t_capture"])
    for r in rows:
        r["t"] = float(r["t_capture"]) - t0
        u, v = fnum(r["u"]), fnum(r["v"])
        r["off"] = off_centre(u, v, no_tilt) if u is not None else None
    res = {"name": name, "variant": rows[0]["variant"], "prompt": meta.get("prompt"),
           "scenario": meta.get("scenario"), "code": meta.get("git_commit") or (meta.get("file_hashes") or "")[:30],
           "track_args": meta.get("track_args"), "duration_s": round(rows[-1]["t"], 1), "frames": len(rows)}

    i_lock = next((i for i, r in enumerate(rows) if r["locked"] == "1"), None)
    res["first_lock_s"] = round(rows[i_lock]["t"], 2) if i_lock is not None else None
    after = rows[i_lock:] if i_lock is not None else []
    res["locked_frac"] = round(sum(r["locked"] == "1" for r in after) / len(after), 3) if after else 0.0
    res["tracked_frac"] = round(sum(r["off"] is not None for r in after) / len(after), 3) if after else 0.0

    # settle: first time the target stays within settle-deg for settle-hold s. Frames without a box are neutral (V1
    # logs a box only on detection frames); a box outside settle-deg, or a lost lock, restarts the window.
    settle_i, start = None, None
    for i, r in enumerate(after):
        if r["locked"] != "1" or (r["off"] is not None and r["off"] > args.settle_deg):
            start = None
        elif r["off"] is not None:
            start = i if start is None else start
            if r["t"] - after[start]["t"] >= args.settle_hold:
                settle_i = start
                break
    res["settle_s"] = round(after[settle_i]["t"] - after[0]["t"], 2) if settle_i is not None else None
    steady = after[settle_i:] if settle_i is not None else after
    offs = sorted(r["off"] for r in steady if r["off"] is not None)
    res["err_mean_deg"] = round(sum(offs) / len(offs), 2) if offs else None
    res["err_p90_deg"] = round(offs[int(0.9 * (len(offs) - 1))], 2) if offs else None
    res["cmd_sd_pan"] = round(st.pstdev([float(r["cmd_pan"]) for r in steady]), 2) if len(steady) > 1 else None
    res["cmd_sd_tilt"] = round(st.pstdev([float(r["cmd_tilt"]) for r in steady]), 2) if len(steady) > 1 else None

    # lock losses / re-locks
    lost_t, recov = None, []
    res["lost"] = res["reacq"] = 0
    for a, b in zip(after, after[1:]):
        if a["locked"] == "1" and b["locked"] == "0":
            res["lost"] += 1
            lost_t = b["t"]
        elif a["locked"] == "0" and b["locked"] == "1":
            res["reacq"] += 1
            recov.append(b["t"] - lost_t)
    res["recovery_s"] = round(sum(recov) / len(recov), 2) if recov else None
    pans = [abs(float(r["cmd_pan"])) for r in rows]
    tilts = [float(r["cmd_tilt"]) for r in rows]
    res["runaway"] = max(pans) >= 175 or max(tilts) >= 89 or min(tilts) <= -29
    res["max_abs_pan"] = round(max(pans), 1)

    res["id_rejected"] = sum(int(r.get("id_rej") or 0) for r in rows)
    res["id_sim_median"] = med([float(r["id_sim"]) for r in rows if r.get("id_sim")])
    for k in ("det_ms", "det_age_ms", "loop_ms", "id_ms"):
        res[k + "_med"] = med([float(r[k]) for r in rows if r.get(k)])

    # labelled frames
    if gt:
        ok = wrong = missed = n = 0
        for r in rows:
            g = gt.get(f"{int(r['frame_id']):06d}.jpg")
            if g is None:
                continue
            n += 1
            u, v = fnum(r["u"]), fnum(r["v"])
            if g["box"] is not None:
                x1, y1, x2, y2 = g["box"]
                px, py = 0.1 * (x2 - x1), 0.1 * (y2 - y1)
                if u is None:
                    missed += 1
                elif x1 - px <= u <= x2 + px and y1 - py <= v <= y2 + py:
                    ok += 1
                else:
                    wrong += 1
            elif not g["visible"] and u is not None:
                wrong += 1
        res.update({"gt_frames": n, "correct": round(ok / n, 3) if n else None,
                    "wrong": round(wrong / n, 3) if n else None, "missed": round(missed / n, 3) if n else None})
    return res


paths = [p for pat in args.runs for p in (sorted(glob.glob(pat)) or [pat])]
results = [score(p) for p in paths]

cols = [("name", "run"), ("variant", "var"), ("first_lock_s", "1st lock s"), ("locked_frac", "locked"),
        ("tracked_frac", "tracked"), ("settle_s", "settle s"), ("err_mean_deg", "err mean"),
        ("err_p90_deg", "err p90"), ("cmd_sd_pan", "sd pan"), ("cmd_sd_tilt", "sd tilt"), ("lost", "lost"),
        ("recovery_s", "recov s"), ("id_rejected", "id rej"), ("id_sim_median", "id sim"),
        ("det_age_ms_med", "det age ms")]
if any("gt_frames" in r for r in results):
    cols += [("correct", "correct"), ("wrong", "wrong"), ("missed", "missed")]
fmt = lambda x: "-" if x is None else (f"{x:g}" if isinstance(x, float) else str(x))  # noqa: E731
print("| " + " | ".join(h for _, h in cols) + " |")
print("|" + "---|" * len(cols))
for r in results:
    if "error" in r:
        print(f"| {r['name']} | {r['error']} |")
        continue
    line = "| " + " | ".join(fmt(r.get(k)) for k, _ in cols) + " |"
    print(line + ("  **RUNAWAY**" if r["runaway"] else ""))
print(f"\nerr = target box centre from the optical centre, after settling (within {args.settle_deg:g} deg for "
      f"{args.settle_hold:g} s); sd = command std after settling, deg")
if args.json:
    json.dump(results, open(args.json, "w"), indent=1)
    print("saved", args.json)
