"""
gimbal_probe.py -- measures how the real pan servo moves (delay, speed, overshoot) from the camera image itself:
consecutive frames are phase-correlated, the horizontal image shift / fx = how far the camera actually turned.
Gimbal only, never drives. Needs a textured scene in front of the robot (not a blank wall).

Tests (pan only, tilt held at 0):
  step    one command 0 -> +AMP, then one command back to 0 (what V1 does)
  stream  the same move as small steps sent every frame (+STEP deg per frame, what the V2/V3 PID loop does)

  python gimbal_probe.py --robot 10.0.0.1                        (on the Jetson; robot_bridge.py running on the Pi)
  python gimbal_probe.py --robot 10.0.0.1 --acc 50 --out probe_acc50.csv

Results feed track.py --servo-dps / --servo-delay (HANDOVER 25.9 item 3).
"""
import argparse
import csv
import json
import math
import time

import cv2
import numpy as np
import zmq

ap = argparse.ArgumentParser()
ap.add_argument("--robot", required=True)
ap.add_argument("--amp", type=float, default=40.0, help="move size, deg")
ap.add_argument("--step", type=float, default=10.0, help="stream test: deg added per frame")
ap.add_argument("--spd", type=int, default=0)
ap.add_argument("--acc", type=int, default=0)
ap.add_argument("--fx", type=float, default=270.0, help="focal length, px (calib.npz ~270)")
ap.add_argument("--hold", type=float, default=2.5, help="s recorded after each move")
ap.add_argument("--out", default="gimbal_probe.csv")
args = ap.parse_args()

ctx = zmq.Context()
sub = ctx.socket(zmq.SUB)
sub.setsockopt(zmq.SUBSCRIBE, b"")
sub.setsockopt(zmq.RCVHWM, 4)
sub.connect(f"tcp://{args.robot}:5555")
push = ctx.socket(zmq.PUSH)
push.connect(f"tcp://{args.robot}:5556")

win = None
prev = None
rows = []


def grab():
    """next frame -> (header, grey 320x240 float32)."""
    hdr_b, jpg = sub.recv().split(b"\n", 1)
    hdr = json.loads(hdr_b)
    g = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
    return hdr, cv2.resize(g, (320, 240)).astype(np.float32)


def send(hdr, pan):
    push.send_json({"frame_id": hdr["frame_id"], "t_capture": hdr["t_capture"], "pan": pan, "tilt": 0.0,
                    "spd": args.spd, "acc": args.acc})


def record(test, hdr, g, t_cmd, cum):
    """image shift vs. the previous frame -> camera rotation (deg, pan right +)."""
    global prev, win
    if win is None:
        win = cv2.createHanningWindow(g.shape[::-1], cv2.CV_32F)
    d = 0.0
    if prev is not None:
        (dx, _), resp = cv2.phaseCorrelate(prev, g, win)
        d = -math.degrees(math.atan(2.0 * dx / args.fx))      # x2: 320 px image; scene moves left when panning right
    prev = g
    cum += d
    rows.append([test, hdr["frame_id"], f"{hdr['t_capture'] - t_cmd:.4f}", f"{hdr['pan_cmd']:.2f}", f"{cum:.3f}"])
    return cum


def settle(seconds=2.0):
    global prev
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        grab()
    prev = None


def run(test, target_from, target_to):
    hdr, g = grab()
    t_cmd = hdr["t_capture"]
    cum = record(test, hdr, g, t_cmd, 0.0)
    if test.startswith("step"):
        send(hdr, target_to)
    cur = target_from
    t_end = time.monotonic() + args.hold
    while time.monotonic() < t_end:
        hdr, g = grab()
        if test.startswith("stream") and cur != target_to:
            cur = cur + math.copysign(min(args.step, abs(target_to - cur)), target_to - cur)
            send(hdr, cur)
        cum = record(test, hdr, g, t_cmd, cum)
    return cum


def summary(test, cum_rows, amp):
    t = np.array([float(r[2]) for r in cum_rows])
    a = np.array([float(r[4]) for r in cum_rows]) * np.sign(amp)
    moved = t[np.argmax(a > 1.0)] if (a > 1.0).any() else float("nan")
    t90 = t[np.argmax(a > 0.9 * abs(amp))] if (a > 0.9 * abs(amp)).any() else float("nan")
    v = np.diff(a) / np.maximum(np.diff(t), 1e-3)
    print(f"{test:12s} starts {moved * 1000:5.0f} ms  90% at {t90 * 1000:5.0f} ms  peak {v.max():5.0f} deg/s  "
          f"final {a[-1]:5.1f} deg (cmd {abs(amp):.0f})  max {a.max():5.1f}", flush=True)


print("centring...", flush=True)
hdr, _ = grab()
send(hdr, 0.0)
settle(2.5)
for test, a, b in (("step_out", 0.0, args.amp), ("step_back", args.amp, 0.0),
                   ("stream_out", 0.0, args.amp), ("stream_back", args.amp, 0.0)):
    n0 = len(rows)
    run(test, a, b)
    summary(test, rows[n0:], b - a)
    settle(1.0)
hdr, _ = grab()
send(hdr, 0.0)
with open(args.out, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["test", "frame_id", "t_since_cmd", "pan_cmd_echo", "turned_deg"])
    w.writerows(rows)
print("saved", args.out, flush=True)
