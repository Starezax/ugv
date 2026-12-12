"""
make_figures.py -- the result figures for the slides and the poster (docs/figures/*.png, 200 dpi).

Numbers are the measured results from HANDOVER.md (section given per figure); the steering figure reads the play-run
log runs/play_v4_drive_1212.csv and adds a SIMULATED panel (labelled as such in the figure).

  python docs/make_figures.py
"""
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "docs", "figures")
os.makedirs(OUT, exist_ok=True)

# validated categorical palette (dataviz reference instance, light mode), fixed order V1..V4
C = {"V1": "#257de0", "V2": "#f47230", "V3": "#00b894", "V4": "#f2a600"}
GREY, INK, INK2 = "#b3b3b3", "#191919", "#666666"
plt.rcParams.update({
    "font.size": 11, "axes.edgecolor": GREY, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": "#e6e6e6",
    "grid.linewidth": 0.8, "axes.axisbelow": True, "axes.titleweight": "bold", "axes.titlesize": 12,
    "legend.frameon": False, "savefig.dpi": 200, "savefig.bbox": "tight", "figure.facecolor": "white",
})


def save(fig, name):
    fig.savefig(os.path.join(OUT, name))
    plt.close(fig)
    print("wrote", os.path.join("docs", "figures", name))


def bar_labels(ax, bars, fmt="{:.1f}", dy=0.0):
    for b in bars:
        ax.text(b.get_x() + b.get_width() / 2, b.get_height() + dy, fmt.format(b.get_height()),
                ha="center", va="bottom", fontsize=9, color=INK)


# ---- 1. moving target, simulator with the measured servo (HANDOVER 26.6) ----
rates = ["1 Hz", "2 Hz", "5 Hz", "full\n(~20 Hz)"]
slow = {"V1": [13.1, 9.7, 7.1, 3.9], "V2": [6.4] * 4, "V3": [2.2, 2.3, 2.2, 2.2], "V4": [2.2, 2.3, 2.2, 2.2]}
fast = {"V1": [28.8, 44.0, 42.1, 38.2], "V2": [18.1, 18.3, 18.2, 18.0], "V3": [11.5, 11.6, 11.2, 10.8],
        "V4": [11.4, 11.3, 11.1, 10.9]}
fig, axes = plt.subplots(1, 2, figsize=(10, 3.8))
for ax, data, title in ((axes[0], slow, "Slow target (sine 20 deg / 6 s)"),
                        (axes[1], fast, "Fast target (sine 30 deg / 3 s)")):
    x = np.arange(len(rates))
    for v, ys in data.items():
        ls = (0, (4, 2)) if v == "V4" else "-"        # V4 lies on V3: dashed so both stay visible
        ax.plot(x, ys, color=C[v], lw=2, ls=ls, marker="o", ms=6, mec="white", mew=1.5, label=v)
        if v != "V4":                                    # V3 and V4 overlap: one label for both
            ax.text(x[-1] + 0.12, ys[-1], "V3, V4" if v == "V3" else v, color=INK, fontsize=10, va="center")
    ax.set_xticks(x, rates)
    ax.set_xlim(-0.2, len(rates) - 0.5)
    ax.set_ylim(0, None)
    ax.set_title(title, loc="left")
    ax.set_xlabel("detector rate")
axes[0].set_ylabel("mean pointing error, deg")
fig.legend(*axes[0].get_legend_handles_labels(), loc="upper right", ncol=4, bbox_to_anchor=(1.0, 1.06))
fig.suptitle("Moving target: V3/V4 stay accurate at any detector rate, V1 needs a fast detector",
             x=0.01, y=1.06, ha="left", fontsize=12, color=INK)
fig.text(0.01, -0.1, "Closed-loop simulator, servo model measured on the robot (0.22 s delay, ~90 deg/s). "
         "Lower is better.", fontsize=9, color=INK2)
save(fig, "sim_moving_target.png")

# ---- 2. static target on the robot (HANDOVER 26.6), 5 runs per variant ----
vs = ["V1", "V2", "V3", "V4"]
settle = [2.0, 1.0, 2.9, 1.9]
err = [1.31, 0.83, 0.87, 0.94]
wob = [1.01, 0.58, 1.45, 0.98]
fig, axes = plt.subplots(1, 3, figsize=(10, 3.2))
for ax, ys, title, fmt in ((axes[0], settle, "Settle time, s (median)", "{:.1f}"),
                           (axes[1], err, "Pointing error, deg (mean)", "{:.2f}"),
                           (axes[2], wob, "Command wobble, deg (sd)", "{:.2f}")):
    bars = ax.bar(vs, ys, color=[C[v] for v in vs], width=0.62, edgecolor="white", linewidth=2)
    bar_labels(ax, bars, fmt, dy=max(ys) * 0.02)
    ax.set_title(title, loc="left", fontsize=11)
    ax.set_ylim(0, max(ys) * 1.22)
    ax.grid(axis="x", visible=False)
fig.suptitle("Static target on the robot: V2 settles fastest and steadiest", x=0.01, y=1.04, ha="left", fontsize=12)
fig.text(0.01, -0.09, "Bottle 2 m away, gimbal starts 35 deg off, 5 runs per variant. Lower is better.",
         fontsize=9, color=INK2)
save(fig, "robot_static_target.png")

# ---- 3. look-alike crossing, V4 identity (HANDOVER 26.5): replayed walk_03, correct / wrong / missed ----
rows = [("V4: one CLIP similarity", 55, 35), ("+ running similarity\n(EMA vs own level)", 73, 8),
        ("+ torso colour\n(final)", 99, 0)]
fig, ax = plt.subplots(figsize=(8, 2.9))
y = np.arange(len(rows))[::-1]
for yi, (lab, ok, bad) in zip(y, rows):
    miss = 100 - ok - bad
    ax.barh(yi, ok, color=C["V3"], edgecolor="white", linewidth=2, height=0.6)
    ax.barh(yi, bad, left=ok, color="#ec4647", edgecolor="white", linewidth=2, height=0.6)
    ax.barh(yi, miss, left=ok + bad, color="#e0e0e0", edgecolor="white", linewidth=2, height=0.6)
    ax.text(ok / 2, yi, f"{ok}% correct", ha="center", va="center", color="white", fontsize=10, fontweight="bold")
    if bad >= 15:
        ax.text(ok + bad / 2, yi, f"{bad}% wrong", ha="center", va="center", color="white", fontsize=10,
                fontweight="bold")
    elif bad > 0:                                        # narrow segment: label to the right of the bar
        ax.text(101, yi, f"{bad}% wrong", ha="left", va="center", color=INK, fontsize=10)
ax.set_yticks(y, [r[0] for r in rows])
ax.set_xlim(0, 100)
ax.set_xlabel("% of labelled frames (grey = target not tracked)")
ax.grid(axis="y", visible=False)
ax.set_title("A second person crosses in front of the target: who is the camera on?", loc="left")
save(fig, "identity_crossing.png")

# ---- 4. driving (HANDOVER 26.9): share of time driving forward vs turning in place ----
run1 = {"V1": (62, 35), "V2": (61, 38), "V3": (70, 30), "V4": (75, 24)}
run2 = {"V1": (89, 3), "V2": (88, 11), "V3": (79, 3)}
fig, axes = plt.subplots(1, 2, figsize=(10, 3.2), sharey=True)
for ax, data, title in ((axes[0], run1, "Stop-and-turn steering"), (axes[1], run2, "Arc steering (final)")):
    names = list(data)
    f = [data[n][0] for n in names]
    t = [data[n][1] for n in names]
    x = np.arange(len(names))
    b1 = ax.bar(x - 0.19, f, 0.36, color=C["V1"], edgecolor="white", linewidth=2, label="driving forward")
    b2 = ax.bar(x + 0.19, t, 0.36, color=C["V2"], edgecolor="white", linewidth=2, label="turning in place")
    bar_labels(ax, b1, "{:.0f}", 1)
    bar_labels(ax, b2, "{:.0f}", 1)
    ax.set_xticks(x, names)
    ax.set_title(title, loc="left")
    ax.set_ylim(0, 105)
    ax.grid(axis="x", visible=False)
axes[0].set_ylabel("% of the run")
axes[0].legend(loc="upper left", ncol=2, bbox_to_anchor=(0, 1.02))
fig.suptitle("Following a walking person: arcs instead of stop-and-turn", x=0.01, y=1.04, ha="left", fontsize=12)
fig.text(0.01, -0.09, "One live run per variant and steering version. V4's second run is left out: it lost the "
         "person (cause found and fixed), so its shares measure the loss, not the steering.", fontsize=9, color=INK2)
save(fig, "driving_steering.png")

# ---- 5. chassis swing: measured (play run, before the fix) + SIMULATED step response with / without prediction ----
t0 = None
tt, pan = [], []
with open(os.path.join(ROOT, "runs", "play_v4_drive_1212.csv")) as fh:
    for r in csv.DictReader(fh):
        t = float(r["t_capture"])
        t0 = t if t0 is None else t0
        if 125 <= t - t0 <= 160 and r["meas_pan"]:
            tt.append(t - t0)
            pan.append(float(r["meas_pan"]))


def yaw_sim(k, pred, delay=0.75, gain=550.0, dur=8.0, dt=1 / 17):
    """chassis yaw loop with a pure delay: target 40 deg off at t=0; returns t, target bearing (deg)"""
    n = int(dur / dt)
    cmds, yaw, out = [], 0.0, []
    d = int(round(delay / dt))
    m = int(round(pred / dt))
    for _ in range(n):
        b = 40.0 - yaw
        bp = b - (sum(cmds[-m:]) * dt * gain if m else 0.0)
        u = 0.0 if abs(bp) < 5 else float(np.clip(0.004 * bp if k else 0, -0.08, 0.08))
        cmds.append(u)
        yaw += (cmds[-1 - d] if len(cmds) > d else 0.0) * gain * dt
        out.append(b)
    return np.arange(n) * dt, np.array(out)


fig, axes = plt.subplots(1, 2, figsize=(10, 3.4), gridspec_kw={"width_ratios": [1.4, 1]})
axes[0].plot(np.array(tt) - tt[0], pan, color=C["V1"], lw=1.6)
axes[0].axhline(0, color=GREY, lw=1)
axes[0].set_title("Measured: robot swings left-right (play run)", loc="left")
axes[0].set_xlabel("s")
axes[0].set_ylabel("target bearing, deg")
ts, a = yaw_sim(1, 0.0)
_, b = yaw_sim(1, 0.6)
axes[1].plot(ts, a, color=C["V2"], lw=2)
axes[1].plot(ts, b, color=C["V3"], lw=2)
axes[1].text(4.0, 27, "no prediction: keeps swinging", color=INK, fontsize=9, ha="center")
axes[1].text(5.0, -8, "with turn-delay prediction", color=INK, fontsize=9, ha="center")
axes[1].axhline(0, color=GREY, lw=1)
axes[1].set_title("SIMULATED: 40 deg turn, 0.75 s delay", loc="left")
axes[1].set_xlabel("s")
fig.suptitle("Body turn shows in the image 0.75 s later -> without prediction the steering oscillates",
             x=0.01, y=1.04, ha="left", fontsize=12)
fig.text(0.01, -0.09, "Left: log of a 4-min V4 free-play run before the fix. Right: simulated loop with the "
         "measured delay (0.75 s) and turn rate (~550 deg/s per m/s); not a robot measurement.",
         fontsize=9, color=INK2)
save(fig, "steering_delay.png")

# ---- 6. prompt study (eval/prompt_results.json, HANDOVER 26.10) ----
res = {r["prompt"]: r for r in json.load(open(os.path.join(ROOT, "eval", "prompt_results.json")))["results"]}
order = ["a person", "a person in black", "a person in a black t-shirt", "a person in a black jacket",
         "a person in a grey t-shirt"]
labels = ["a person", "a person in black", "... in a black t-shirt", "... in a black jacket",
          "... in a grey t-shirt\n(the OTHER man)"]
fig, axes = plt.subplots(1, 2, figsize=(10, 3.4), sharey=True)
y = np.arange(len(order))[::-1]
for ax, key, title in ((axes[0], "recall", "Detector finds the target, %"),
                       (axes[1], "ahead", "Target ranked above the other people, %")):
    vals = [res[p][key] for p in order]
    cols = [C["V1"]] * 4 + [C["V2"]]
    bars = ax.barh(y, vals, color=cols, height=0.6, edgecolor="white", linewidth=2)
    for b, v in zip(bars, vals):
        ax.text(v + 1, b.get_y() + b.get_height() / 2, f"{v:.0f}", va="center", fontsize=9, color=INK)
    ax.set_xlim(0, 110)
    ax.set_title(title, loc="left", fontsize=11)
    ax.grid(axis="y", visible=False)
axes[0].set_yticks(y, labels)
fig.suptitle("Prompt wording: clothing words do not pick the person, they only lose the target",
             x=0.01, y=1.04, ha="left", fontsize=12)
fig.text(0.01, -0.09, "YOLO-World s, 276 labelled frames, target in black, another man in a grey t-shirt. "
         "The control prompt describing the other man still ranks the target first as often.", fontsize=9,
         color=INK2)
save(fig, "prompt_study.png")
