"""Time TextDetector (unchanged detector.py) in full / roi / tiles modes and the CLIP colour check.
Run from the repo root: python tools/bench_jetson.py rec/S1_seq04"""
import glob
import os
import sys
import time

import cv2
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # repo root (run from there)
from detector import TextDetector  # noqa: E402

seq = sys.argv[1] if len(sys.argv) > 1 else "rec/S1_seq04"
paths = sorted(glob.glob(f"{seq}/frames/*.jpg"))[::5][:60]
frames = [cv2.imread(p) for p in paths]
print(f"{len(frames)} frames {frames[0].shape}, torch {torch.__version__}, cuda {torch.cuda.is_available()}", flush=True)


def sync():
    if torch.cuda.is_available():
        torch.cuda.synchronize()


def timeit(fn, warm=5):
    for f in frames[:warm]:
        fn(f)
    sync()
    ts = []
    for f in frames:
        t = time.perf_counter()
        fn(f)
        sync()
        ts.append((time.perf_counter() - t) * 1000)
    return np.median(ts), np.percentile(ts, 95)


t0 = time.perf_counter()
det = TextDetector("a red chair", conf=0.05, colour_check=True)
print(f"model load + set_classes: {time.perf_counter() - t0:.1f} s, yolo device {det.yolo.device}", flush=True)
box = [280, 200, 360, 280]

res = {}
res["full"] = timeit(lambda f: det(f, "full"))
res["roi"] = timeit(lambda f: det(f, "roi", last_box=box))
res["tiles"] = timeit(lambda f: det(f, "tiles"))
boxes4 = [[100, 100, 200, 250], [300, 150, 380, 300], [400, 50, 520, 200], [50, 300, 150, 420]]
res["clip colour, 4 boxes, CPU (as in code)"] = timeit(lambda f: det.colour_prob(f, boxes4))

if torch.cuda.is_available():
    det.clip = det.clip.cuda()
    det.colour_feat = det.colour_feat.cuda()
    orig = det._crop_feats

    def crop_feats_gpu(frame, boxes):
        from PIL import Image
        h, w = frame.shape[:2]
        ims = []
        for x1, y1, x2, y2, *_ in boxes:
            px, py = 0.1 * (x2 - x1), 0.1 * (y2 - y1)
            crop = frame[int(max(0, y1 - py)):int(min(h, y2 + py)), int(max(0, x1 - px)):int(min(w, x2 + px))]
            ims.append(det.pre(Image.fromarray(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB))))
        with torch.no_grad():
            f = det.clip.encode_image(torch.stack(ims).cuda())
        return f / f.norm(dim=-1, keepdim=True)

    det._crop_feats = crop_feats_gpu
    res["clip colour, 4 boxes, GPU"] = timeit(lambda f: det.colour_prob(f, boxes4))

print("\nmode                                   median ms   p95 ms")
for k, (m, p) in res.items():
    print(f"{k:38s} {m:9.1f} {p:8.1f}")
if torch.cuda.is_available():
    print(f"\npeak GPU memory: {torch.cuda.max_memory_allocated() / 1e6:.0f} MB")
