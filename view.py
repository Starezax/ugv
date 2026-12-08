"""Watch and control laptop_approach.py running on another machine (the Jetson on the robot).

On the Jetson:  python laptop_approach.py --robot 10.0.0.1 --prompt "a blue chair" --headless --view-port 5560
On the laptop:  python view.py --host <jetson-ip>            (default port 5560, keys go to port + 1)

Keys (click the window first): SPACE = pause / resume driving, c = stop + centre camera + HOLD, q / ESC = stop and
quit laptop_approach.py on the Jetson. Closing this window does NOT stop the robot: use SPACE or q first.
Needs only opencv-python, numpy and pyzmq.
"""
import argparse
import time

import cv2
import numpy as np
import zmq

ap = argparse.ArgumentParser()
ap.add_argument("--host", required=True, help="IP of the machine running laptop_approach.py --view-port")
ap.add_argument("--port", type=int, default=5560)
args = ap.parse_args()

ctx = zmq.Context()
sub = ctx.socket(zmq.SUB)
sub.setsockopt(zmq.CONFLATE, 1)          # always the newest frame
sub.setsockopt(zmq.SUBSCRIBE, b"")
sub.connect(f"tcp://{args.host}:{args.port}")
keys = ctx.socket(zmq.PUSH)
keys.setsockopt(zmq.LINGER, 500)
keys.connect(f"tcp://{args.host}:{args.port + 1}")
print(f"watching tcp://{args.host}:{args.port}; SPACE pause/resume, c hold, q quit (click the window first)")

WIN = "robot view (view.py)"
blank = np.zeros((480, 640, 3), np.uint8)
cv2.putText(blank, f"waiting for {args.host}:{args.port} ...", (20, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
            (200, 200, 200), 2)
frame, last_rx, n, t_fps, fps = blank, 0.0, 0, time.time(), 0.0
while True:
    if sub.poll(30):
        frame = cv2.imdecode(np.frombuffer(sub.recv(), np.uint8), cv2.IMREAD_COLOR)
        last_rx = time.time()
        n += 1
        if time.time() - t_fps >= 1.0:
            fps, n, t_fps = n / (time.time() - t_fps), 0, time.time()
    show = frame.copy()
    stale = last_rx and time.time() - last_rx > 1.0
    label = f"NO VIDEO for {time.time() - last_rx:.0f} s" if stale else f"view {fps:.1f} fps"
    cv2.putText(show, label, (10, show.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                (0, 0, 255) if stale else (255, 255, 255), 2)
    cv2.imshow(WIN, show)
    k = cv2.waitKey(1) & 0xFF
    if k in (ord(" "), ord("c"), ord("C")):
        keys.send(chr(k).encode())
        print({" ": "SPACE (pause/resume)"}.get(chr(k), "c (hold)"), "sent", flush=True)
    elif k in (ord("q"), ord("Q"), 27):
        keys.send(b"q")
        print("q sent: laptop_approach.py stops the tracks and quits", flush=True)
        break
    if cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
        print("window closed; the robot is NOT stopped by this", flush=True)
        break
cv2.destroyAllWindows()
