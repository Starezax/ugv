"""Compare tracker backends: cpu (cv2.matchTemplate) vs cuda (torch FFT). Same frames, same boxes."""
import glob
import os
import sys
import time

import cv2
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # repo root (run from there)
from tracker import TemplateTracker

paths = sorted(glob.glob(f"{sys.argv[1] if len(sys.argv) > 1 else 'rec/S1_seq04'}/frames/*.jpg"))
frames = [cv2.imread(p) for p in paths[::3][:60]]
boxes = {"small 40x50": [300, 200, 340, 250], "medium 100x130": [270, 170, 370, 300],
         "large 180x220": [230, 130, 410, 350], "edge 120x150": [0, 300, 120, 450]}
cpu, gpu = TemplateTracker(backend="cpu", min_score=-1), TemplateTracker(backend="cuda", min_score=-1)
for f in frames[:3]:                       # warm-up (cuFFT plans, CUDA context)
    gpu.init(f, boxes["medium 100x130"]); gpu.update(frames[5])
print(f"{'box':15s} {'cpu ms':>7s} {'cuda ms':>8s}  same box  max |score diff|  max box shift px")
for name, box in boxes.items():
    tc, tg, same, dscore, dpx = [], [], 0, 0.0, 0
    for i in range(len(frames) - 3):
        for trk in (cpu, gpu):
            trk.init(frames[i], box)
        t = time.perf_counter(); bc, sc = cpu.update(frames[i + 3], around=box); tc.append(time.perf_counter() - t)
        torch.cuda.synchronize()
        t = time.perf_counter(); bg, sg = gpu.update(frames[i + 3], around=box); tg.append(time.perf_counter() - t)
        same += bc == bg
        dscore = max(dscore, abs(sc - sg))
        dpx = max(dpx, max(abs(a - b) for a, b in zip(bc, bg)))
    n = len(tc)
    print(f"{name:15s} {np.median(tc) * 1e3:7.1f} {np.median(tg) * 1e3:8.1f}  {same:3d}/{n:<3d}   {dscore:.5f}         {dpx}")
