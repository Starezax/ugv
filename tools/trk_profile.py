"""Profile tracker.py on the Jetson: time per update() at small / medium / large boxes, and the parts of it."""
import glob
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # repo root (run from there)
from tracker import TemplateTracker

frames = [cv2.imread(p) for p in sorted(glob.glob("rec/S1_seq04/frames/*.jpg"))[::3][:40]]
print("cv2 threads:", cv2.getNumThreads(), " optimized:", cv2.useOptimized())
for name, box in [("small 40x50", [300, 200, 340, 250]), ("medium 100x130", [270, 170, 370, 300]),
                  ("large 180x220", [230, 130, 410, 350])]:
    trk = TemplateTracker()
    ts = []
    for i in range(len(frames) - 1):
        trk.init(frames[i], box)
        t = time.perf_counter()
        trk.update(frames[i + 1], around=box)
        ts.append((time.perf_counter() - t) * 1000)
    print(f"{name:15s} update median {np.median(ts):6.1f} ms  p95 {np.percentile(ts, 95):6.1f} ms")
