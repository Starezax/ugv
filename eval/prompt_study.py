"""
prompt_study.py -- which prompt wording makes YOLO-World find the RIGHT person? Offline, on the labelled walk frames
(eval/gt_walks.json: ~280 frames of walk_01-03, walk_side, leave, cross; target = Ivan in black, other people in view
in walk_02 / leave / cross, a dark coat on a rack in the background).

For every prompt and labelled frame it runs the detector the way track.py does (yolov8s-worldv2, 640, conf 0.10) and
asks what a tracker would do with that frame:
  recall      a box on the target (IoU >= 0.5) at conf >= 0.10
  lock ok     the most confident box is the target and >= --acquire-conf (0.15): V1-V3's first lock is right
  lock wrong  the most confident box >= 0.15 is something else (another person, the coat): V1-V3 lock the wrong thing
  multi       the same "lock ok / wrong" only on frames with >= 2 people (from the "a person" run): where wording matters
  absent      frames without the target that still get a box >= 0.15 (false lock)
  conf        median confidence of the target box / of the best other box (the margin the tracker works with)
  ahead       of the frames where the target AND something else are both detected (conf >= 0.01), % where the
              target scores higher: whether the wording separates them, independent of the overall confidence scale
              (a longer prompt lowers all scores, so fewer wrong boxes pass 0.15 even if it does not read attributes)

CLIP part (V4 re-acquisition adds --id-text-w x CLIP(crop, prompt)): on frames where the target and another person
are both detected by "a person" (conf >= 0.3), % where the prompt's CLIP text score is higher for the target's crop.
If CLIP reads the attributes, the target's look scores high and the other man's look (control prompts) low.

  python eval/prompt_study.py                              # all prompts below, writes eval/prompt_results.json
  python eval/prompt_study.py --prompts "a person" "a man in a black jacket" --rec rec
"""
import argparse
import json
import os
import statistics
import sys
import time

import cv2

PROMPTS = [
    # generic nouns
    "a person", "a man", "a human", "a pedestrian",
    # the target's look (black jacket, black trousers)
    "a person in black", "a person in a black t-shirt", "a person in a black jacket", "a man in a black jacket",
    "a person wearing dark clothes",
    # the other man's look: if the detector really reads attributes, these should pick HIM, not the target
    "a person in a grey t-shirt", "a man in a white shirt",
]

ap = argparse.ArgumentParser()
ap.add_argument("--gt", default="eval/gt_walks.json")
ap.add_argument("--rec", default="rec")
ap.add_argument("--model", default=None, help="default: yolov8s-worldv2.pt here or in ../ugv/")
ap.add_argument("--imgsz", type=int, default=640)
ap.add_argument("--conf", type=float, default=0.10)
ap.add_argument("--acquire-conf", type=float, default=0.15)
ap.add_argument("--rank-conf", type=float, default=0.01, help="'ahead' compares boxes down to this confidence")
ap.add_argument("--prompts", nargs="+", default=PROMPTS)
ap.add_argument("--out", default="eval/prompt_results.json")
args = ap.parse_args()

from ultralytics import YOLOWorld  # noqa: E402  (slow import after argparse, so --help is fast)

model_path = args.model or next((p for p in ("yolov8s-worldv2.pt", "../ugv/yolov8s-worldv2.pt") if os.path.exists(p)),
                                "yolov8s-worldv2.pt")
gt = json.load(open(args.gt))
frames = {}
for key in gt:
    img = cv2.imread(os.path.join(args.rec, key.split("/")[0], "frames", key.split("/")[1]))
    if img is None:
        sys.exit(f"missing frame {key} under {args.rec}")
    frames[key] = img
print(f"{len(frames)} labelled frames, model {model_path}", flush=True)


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter + 1e-9)


def detect(prompt):
    m = YOLOWorld(model_path)
    m.set_classes([prompt])
    out, ms = {}, []
    for key, img in frames.items():
        t0 = time.perf_counter()
        r = m.predict(img, imgsz=args.imgsz, conf=min(args.conf, args.rank_conf), verbose=False)[0]
        ms.append((time.perf_counter() - t0) * 1000)
        out[key] = [[*map(float, b), float(c)] for b, c in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist())]
    return out, statistics.median(ms)


runs = {}
for p in args.prompts:
    runs[p] = detect(p)
    print(f"  ran {p!r}", flush=True)

# frames with >= 2 people, from the generic "a person" run (detected people at acquire-conf, at least 2)
ref = runs.get("a person") or detect("a person")
multi = {k for k, ds in ref[0].items() if sum(d[4] >= args.acquire_conf for d in ds) >= 2}

results = []
for p, (dets, ms) in runs.items():
    vis = [k for k in frames if gt[k]["visible"] and gt[k]["box"]]
    absent = [k for k in frames if not gt[k]["visible"]]
    rec_n = ok = wrong = m_ok = m_wrong = m_n = false_abs = both = ahead = 0
    t_conf, o_conf = [], []
    for k in vis:
        all_ds = sorted(dets[k], key=lambda d: -d[4])
        ds = [d for d in all_ds if d[4] >= args.conf]
        on = [d for d in ds if iou(d, gt[k]["box"]) >= 0.5]
        off = [d for d in ds if iou(d, gt[k]["box"]) < 0.5]
        on_all = [d for d in all_ds if iou(d, gt[k]["box"]) >= 0.5]
        off_all = [d for d in all_ds if iou(d, gt[k]["box"]) < 0.5]
        rec_n += bool(on)
        if on:
            t_conf.append(on[0][4])
        if off:
            o_conf.append(off[0][4])
        if on_all and off_all:
            both += 1
            ahead += on_all[0][4] > off_all[0][4]
        top_ok = bool(ds) and ds[0][4] >= args.acquire_conf and iou(ds[0], gt[k]["box"]) >= 0.5
        top_wrong = bool(ds) and ds[0][4] >= args.acquire_conf and not top_ok
        ok += top_ok
        wrong += top_wrong
        if k in multi:
            m_n += 1
            m_ok += top_ok
            m_wrong += top_wrong
    for k in absent:
        dets[k] = [d for d in dets[k] if d[4] >= args.conf]
        false_abs += any(d[4] >= args.acquire_conf for d in dets[k])
    pct = lambda a, b: round(100.0 * a / b, 1) if b else None  # noqa: E731
    results.append({
        "prompt": p, "frames": len(vis), "recall": pct(rec_n, len(vis)), "lock_ok": pct(ok, len(vis)),
        "lock_wrong": pct(wrong, len(vis)), "multi_frames": m_n, "multi_ok": pct(m_ok, m_n),
        "multi_wrong": pct(m_wrong, m_n), "absent_frames": len(absent), "absent_false": pct(false_abs, len(absent)),
        "target_conf": round(statistics.median(t_conf), 3) if t_conf else None,
        "other_conf": round(statistics.median(o_conf), 3) if o_conf else None, "both_frames": both,
        "ahead": pct(ahead, both), "ms": round(ms, 1)})

print(f"\n{'prompt':32s} {'recall':>6s} {'lock ok':>7s} {'wrong':>6s} | {'multi ok':>8s} {'wrong':>6s} | "
      f"{'absent':>6s} | {'conf tgt':>8s} {'other':>6s} | {'ahead':>5s} {'of':>4s} | {'ms':>4s}")
for r in results:
    print(f"{r['prompt'][:32]:32s} {r['recall']:6.1f} {r['lock_ok']:7.1f} {r['lock_wrong']:6.1f} | "
          f"{r['multi_ok'] or 0:8.1f} {r['multi_wrong'] or 0:6.1f} | {r['absent_false'] or 0:6.1f} | "
          f"{r['target_conf'] or 0:8.3f} {r['other_conf'] or 0:6.3f} | {r['ahead'] or 0:5.1f} {r['both_frames']:4d} | "
          f"{r['ms']:4.0f}")
print(f"({len(multi)} frames with >= 2 people; % of frames with the target visible, 'absent' = % of "
      f"{results[0]['absent_frames']} frames without it)")
# ---- CLIP: does the text score separate the target's crop from another person's? ----
import clip  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from PIL import Image  # noqa: E402

clip_path = next((p for p in ("weights/clip/ViT-B-32.pt", "../ugv/weights/clip/ViT-B-32.pt") if os.path.exists(p)),
                 "ViT-B/32")
cm, pre = clip.load(clip_path, device="cpu")
pairs = []                                  # (target crop, other person's crop)
for k, ds in ref[0].items():
    if not (gt[k]["visible"] and gt[k]["box"]):
        continue
    others = [d for d in ds if d[4] >= 0.3 and iou(d, gt[k]["box"]) < 0.3]
    tgt = [d for d in ds if iou(d, gt[k]["box"]) >= 0.5]
    if others and tgt:
        pairs.append((frames[k], tgt[0], max(others, key=lambda d: d[4])))


def crop(img, b):
    h, w = img.shape[:2]
    px, py = 0.1 * (b[2] - b[0]), 0.1 * (b[3] - b[1])
    c = img[int(max(0, b[1] - py)):int(min(h, b[3] + py)), int(max(0, b[0] - px)):int(min(w, b[2] + px))]
    return pre(Image.fromarray(cv2.cvtColor(c, cv2.COLOR_BGR2RGB)))


with torch.no_grad():
    ft = cm.encode_image(torch.stack([crop(im, t) for im, t, _ in pairs])).float()
    fo = cm.encode_image(torch.stack([crop(im, o) for im, _, o in pairs])).float()
    ft, fo = ft / ft.norm(dim=-1, keepdim=True), fo / fo.norm(dim=-1, keepdim=True)
    tx = cm.encode_text(clip.tokenize(args.prompts)).float()
    tx = tx / tx.norm(dim=-1, keepdim=True)
st, so = (ft @ tx.T).numpy(), (fo @ tx.T).numpy()
print(f"\nCLIP text score, {len(pairs)} frames with the target and another person:")
print(f"{'prompt':32s} {'target higher':>13s} {'mean diff':>9s}")
for j, p in enumerate(args.prompts):
    win = float(np.mean(st[:, j] > so[:, j])) * 100
    diff = float(np.mean(st[:, j] - so[:, j]))
    print(f"{p[:32]:32s} {win:13.1f} {diff:+9.4f}")
    next(r for r in results if r["prompt"] == p).update(clip_target_higher=round(win, 1), clip_diff=round(diff, 4))
json.dump({"args": vars(args), "clip_pairs": len(pairs), "results": results}, open(args.out, "w"), indent=1)
print("saved", args.out)
