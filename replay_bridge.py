"""
replay_bridge.py -- stands in for robot_bridge.py on the laptop: streams a recorded sequence in the same message
format (json header + b"\\n" + jpeg on tcp 5555) and accepts commands on tcp 5556. Gimbal commands are echoed
back in the header (pan_cmd / tilt_cmd) like the real bridge, drive commands are only counted.
The image does NOT react to the commands, so this tests that the laptop scripts run end to end, not control.

--sim: a crude gimbal simulation for testing SEARCH / TRACK logic. One frame of the sequence is placed in a world
at --world-pan deg; the camera view is that frame shifted by (pan - world_pan) * fx (grey outside it). The servo
turns toward the command at --servo-dps; the header echoes the command at once, like the real bridge.
--hide A:B blanks the world between A and B s (target gone) to test re-search.
--swap A:B:IDX shows frame IDX of the sequence as the world between A and B s (e.g. the scene with the target
removed and look-alikes still there: tests wrong re-locks, track.py --variant v4).

  python replay_bridge.py --seq rec/S1_seq04 --sim --world-pan 50 --hide 15:25

  python replay_bridge.py --seq rec/S1_seq04 --loop
  python replay_bridge.py --seq rec/walk_03 --orig --fps 20   (recorded frame ids + gimbal angles in the headers;
                                                               pair with track.py --start-paused, see eval/replay_eval.sh)
  python laptop_approach.py --robot 127.0.0.1 --prompt "a yellow chair" --no-drive --headless --duration 20
"""
import argparse
import glob
import json
import os
import threading
import time

import zmq

ap = argparse.ArgumentParser()
ap.add_argument("--seq", required=True)
ap.add_argument("--fps", type=float, default=15.0)
ap.add_argument("--loop", action="store_true")
ap.add_argument("--sim", action="store_true")
ap.add_argument("--still", type=int, default=0, help="--sim: index of the frame used as the world")
ap.add_argument("--world-pan", type=float, default=50.0)
ap.add_argument("--servo-dps", type=float, default=150.0)
ap.add_argument("--hide", default=None, help="--sim: A:B seconds without the target")
ap.add_argument("--swap", default=None, help="--sim: A:B:IDX -- between A and B s the world is frame IDX")
ap.add_argument("--motion", default=None,
                help="--sim: moving target, sine:AMP:PERIOD (deg, s) or step:AMP:PERIOD (jumps between +-AMP)")
ap.add_argument("--servo-delay", type=float, default=0.0, help="--sim: s before the servo reacts to a command")
ap.add_argument("--target-u", type=float, default=None,
                help="--sim: x pixel of the target in the world frame; logs its true angle from the image centre")
ap.add_argument("--gt-log", default=None, help="--sim: per-frame ground truth csv")
ap.add_argument("--duration", type=float, default=0.0, help="--sim: stop after this long, s")
ap.add_argument("--orig", action="store_true",
                help="replay: send the recorded frame_id and pan/tilt_cmd (frames.csv) instead of a counter and the "
                     "commands received, so labels match and track.py's gimbal model sees what the robot did")
args = ap.parse_args()

frames = sorted(glob.glob(os.path.join(args.seq, "frames", "*.jpg")))
ctx = zmq.Context()
pub = ctx.socket(zmq.PUB)
pub.setsockopt(zmq.SNDHWM, 2)
pub.bind("tcp://*:5555")
pull = ctx.socket(zmq.PULL)
pull.bind("tcp://*:5556")
state = {"pan_cmd": 0.0, "tilt_cmd": 0.0, "n_gimbal": 0, "n_drive": 0}


def receiver():
    while True:
        cmd = pull.recv_json()
        if cmd.get("type") == "drive":
            state["n_drive"] += 1
            continue
        state["pan_cmd"] = max(-180.0, min(180.0, float(cmd["pan"])))
        state["tilt_cmd"] = max(-30.0, min(90.0, float(cmd["tilt"])))
        state["n_gimbal"] += 1


threading.Thread(target=receiver, daemon=True).start()

if args.sim:
    import cv2
    import numpy as np
    world = cv2.imread(frames[args.still])
    px_per_deg = 273.0 * np.pi / 180.0          # fx of our camera, pinhole near the centre
    hide = [float(x) for x in args.hide.split(":")] if args.hide else None
    swap = None
    if args.swap:
        a, b, idx = args.swap.split(":")
        swap = (float(a), float(b), cv2.imread(frames[int(idx)]))
    pan_real, t_prev, t0, frame_id = 0.0, time.monotonic(), time.monotonic(), 0
    motion = args.motion.split(":") if args.motion else None
    cmd_hist = []                                   # (t, pan_cmd) to apply the servo delay
    gt = None
    if args.gt_log:
        import csv
        gt_f = open(args.gt_log, "w", newline="")
        gt = csv.writer(gt_f)
        gt.writerow(["frame_id", "t_capture", "world_pan", "pan_real", "pan_cmd", "err_deg", "visible"])
    print(f"sim: world at {args.world_pan} deg, servo {args.servo_dps} deg/s, delay {args.servo_delay} s, "
          f"motion {args.motion}")
    while True:
        t = time.monotonic()
        if args.duration and t - t0 > args.duration:
            break
        world_pan = args.world_pan
        if motion:
            amp, period = float(motion[1]), float(motion[2])
            ph = (t - t0) / period
            world_pan += amp * (np.sin(2 * np.pi * ph) if motion[0] == "sine" else (1 if int(ph) % 2 else -1))
        cmd_hist.append((t, state["pan_cmd"]))
        target_cmd = cmd_hist[0][1]
        while len(cmd_hist) > 1 and cmd_hist[1][0] <= t - args.servo_delay:
            cmd_hist.pop(0)
            target_cmd = cmd_hist[0][1]
        if cmd_hist[0][0] <= t - args.servo_delay:
            target_cmd = cmd_hist[0][1]
        step = args.servo_dps * (t - t_prev)
        pan_real += max(-step, min(step, target_cmd - pan_real))
        t_prev = t
        scene = swap[2] if swap and swap[0] <= t - t0 < swap[1] else world
        view = np.full_like(world, 128)
        shift = int(round((pan_real - world_pan) * px_per_deg))   # camera turns right -> scene moves left
        w = world.shape[1]
        hidden = bool(hide and hide[0] <= t - t0 < hide[1])
        hidden_gt = hidden or bool(swap and swap[0] <= t - t0 < swap[1])    # assumes IDX has no target
        if not hidden and abs(shift) < w:
            if shift >= 0:
                view[:, :w - shift] = scene[:, shift:]
            else:
                view[:, -shift:] = scene[:, :w + shift]
        ok, jpg = cv2.imencode(".jpg", view)
        hdr = {"frame_id": frame_id, "t_capture": t, "pan_cmd": state["pan_cmd"], "tilt_cmd": state["tilt_cmd"],
               "pan_fb": None, "tilt_fb": None}
        pub.send(json.dumps(hdr).encode() + b"\n" + jpg.tobytes())
        if gt is not None and args.target_u is not None:
            # true direction of the target minus where the camera points (pinhole, like the shift above)
            err = world_pan + (args.target_u - w / 2) / px_per_deg - pan_real
            gt.writerow([frame_id, f"{t:.6f}", f"{world_pan:.3f}", f"{pan_real:.3f}", f"{state['pan_cmd']:.3f}",
                         f"{err:.3f}", int(not hidden_gt and abs(err * px_per_deg) < w / 2)])
        frame_id += 1
        if frame_id % 30 == 0:
            print(f"t {t - t0:5.1f}  world {world_pan:6.1f}  cmd {state['pan_cmd']:7.1f}  real {pan_real:7.1f}",
                  flush=True)
        time.sleep(max(0.0, 1.0 / args.fps - (time.monotonic() - t)))
    if gt is not None:
        gt_f.close()
    raise SystemExit(0)
print(f"replaying {len(frames)} frames from {args.seq}")
orig = {}
if args.orig:
    import csv
    orig = {int(r["frame_id"]): (float(r["pan_cmd"]), float(r["tilt_cmd"]))
            for r in csv.DictReader(open(os.path.join(args.seq, "frames.csv")))}
frame_id = 0
while True:
    for f in frames:
        t = time.monotonic()
        hdr = {"frame_id": frame_id, "t_capture": t, "pan_cmd": state["pan_cmd"], "tilt_cmd": state["tilt_cmd"],
               "pan_fb": None, "tilt_fb": None}
        if args.orig:
            fid = int(os.path.splitext(os.path.basename(f))[0])
            hdr["frame_id"] = fid
            hdr["pan_cmd"], hdr["tilt_cmd"] = orig.get(fid, (state["pan_cmd"], state["tilt_cmd"]))
        pub.send(json.dumps(hdr).encode() + b"\n" + open(f, "rb").read())
        frame_id += 1
        if frame_id % 100 == 0:
            print(f"frame {frame_id}  gimbal cmds {state['n_gimbal']}  drive cmds {state['n_drive']}", flush=True)
        time.sleep(max(0.0, 1.0 / args.fps - (time.monotonic() - t)))
    if not args.loop:
        break
