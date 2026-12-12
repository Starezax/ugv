# Handover: UGV text-guided tracking (AI course project)

Last updated: 2026-12-13 -- **final state: section 27 (summary for the defense: `docs/FINAL_REPORT.md`); driving 26.9; prompt study 26.10.** 2026-12-10: **V1-V4 comparison (robot static test + simulator with the real servo), section 26.6;
V4 identity fix with torso colour, 26.5.** 2026-12-09: **V4 identity check written (`track.py --variant v4`), section 26.** 2026-12-08: **Jetson on the robot, V2/V3 (`track.py`), simulator results, first driving run: see
section 25 first.** Before that: 2026-10-24 by Zakhar (29/30 sequences recorded, `record.py` + `run_seq.sh`); 2026-10-24 midterm fixes
(camera-jump fix, zoom for far objects, quick GT + metrics in `eval/`)

## 1. What the project is

A Waveshare UGV Beast keeps its Pan-Tilt camera locked on one object described by text (e.g. "a red backpack").
The detector (YOLO-World, open-vocabulary) is slow, so the project builds fast components around it and measures
how much each one helps:

- V1: gimbal driven directly by the latest detection (baseline) -- DONE, works on the robot
- V2: + fast tracker (CSRT) between detections + PID -- TODO
- V3: + Kalman filter with delay compensation (late detections applied at capture time) -- TODO
- V4: + CLIP identity check for re-acquisition (distractors of the same class) -- written, see section 26 (Ivan)

Extension (not part of the graded scope unless the mentor agrees): search for the object and drive to it
(`laptop_approach.py`) -- first version works, see section 6.

Full plan, scenarios S1-S6 and metrics: see the proposal PDF.

## 2. Status

| Item | Status |
|---|---|
| Camera stream Pi -> laptop | done |
| Gimbal control from Python | done |
| V1 baseline on the robot | done; oscillation on a stationary target fixed with settle gating (2026-10-10) |
| Search + approach mode | first version works; 2026-10-24: camera-jump bug fixed, zoom tiles/ROI for far objects; only replay-tested -- **needs robot runs** (`--no-drive` first) |
| Camera calibration | done 2026-10-11, `calib.npz` in the repo (fx ~270 px, HFOV ~100 deg, RMS 2.0 px), see section 9 |
| Latency measurement | detector 102 ms/frame median on the laptop CPU (`eval/`); **Jetson: detector 32 ms, capture -> command 42.7 ms median / 52.8 ms p95** (section 25.4) |
| Sequence recording (S1-S6) | 29/30 done 2026-10-18, only `S6_seq05` missing -- see section 6; quick GT on 308 frames in `eval/gt.json` |
| Jetson availability | **done 2026-12-08**: Jetson Orin on the robot, cable to the Pi, Tailscale access (section 25.1) |
| V2 / V3 | **written 2026-12-08** (`track.py`), compared in the closed-loop simulator (section 25.6); robot runs TODO |
| V4 | **written 2026-12-09** (`track.py --variant v4`, CLIP template check), simulator-tested (section 26); thresholds to tune on recordings, robot runs TODO |

## 3. Hardware and how it is wired

- **Raspberry Pi** (on the robot): runs `robot_bridge.py` -- camera capture + timestamps, streams JPEG frames,
  forwards commands to the ESP32 over UART (`/dev/ttyAMA0`), logs latency.
- **ESP32** (on the robot): drives the gimbal (JSON `T:133`) and the tracks (JSON `T:1`).
- **Laptop**: runs YOLO-World and all control logic (`laptop_v1.py`, `laptop_approach.py`).

Communication: ZeroMQ. Pi publishes frames on tcp 5555, laptop sends commands to tcp 5556.

## 4. Networks -- read this, it cost us time

The robot has TWO Wi-Fi networks. Use the Pi one.

| SSID | Password | Device | IP | Use |
|---|---|---|---|---|
| `AccessPopup` | `1234567890` | Raspberry Pi | `192.168.50.5` | SSH, Jupyter (:8888), stock web app (:5000), our bridge |
| `UGV` | `12345678` | ESP32 | `192.168.4.1` | ESP32 web page only. NO SSH, NO Jupyter. Don't use. |

- Pi login: `ws` (password `ws` on the stock image; confirm with the team if it was changed).
- Neither network has internet. Download the model and install packages BEFORE connecting to the robot,
  or use phone USB tethering for internet while Wi-Fi is on `AccessPopup`.
- To use internet + robot at the same time, stop the robot network from taking the default route (once):

```
nmcli connection modify AccessPopup ipv4.never-default yes
nmcli connection modify AccessPopup ipv6.never-default yes
nmcli connection down AccessPopup
nmcli connection up AccessPopup
```

Check:

```
ip route
ping -c 3 8.8.8.8
ping -c 3 192.168.50.5
```

## 5. Setup on a new laptop (Linux)

On internet Wi-Fi:

```
sudo apt install python3-venv
python3 -m venv ~/ugv-laptop-env
source ~/ugv-laptop-env/bin/activate
pip install ultralytics pyzmq opencv-python
mkdir -p ~/Desktop/ugv
cd ~/Desktop/ugv
python -c "from ultralytics import YOLOWorld; m = YOLOWorld('yolov8s-worldv2.pt'); m.set_classes(['a red backpack']); print('ok')"
```

Wait for `ok` -- this downloads the model weights and CLIP. Put the project files into `~/Desktop/ugv`.

Optional, passwordless SSH (needed for Claude Code):

```
ssh-keygen -t ed25519
ssh-copy-id ws@192.168.50.5
```

The Pi side is already set up (pyzmq installed in `~/ugv_rpi/ugv-env`, scripts in `~/`).

## 6. How to run

### Terminal 1 -- robot (SSH)

```
ssh ws@192.168.50.5
pkill -f app.py
~/ugv_rpi/ugv-env/bin/python ~/robot_bridge.py --serial /dev/ttyAMA0
```

`pkill -f app.py` stops the stock Waveshare app (it holds the UART and camera). Expect `camera fps: ...` lines.

### Terminal 2 -- laptop

```
source ~/ugv-laptop-env/bin/activate
cd ~/Desktop/ugv
python laptop_v1.py --robot 192.168.50.5 --prompt "a red backpack" --no-control
python laptop_v1.py --robot 192.168.50.5 --prompt "a red backpack"
```

Search and approach -- first with the robot on a box (tracks off the ground), then on the floor in a clear area:

```
python laptop_approach.py --robot 192.168.50.5 --prompt "a red backpack" --no-drive
python laptop_approach.py --robot 192.168.50.5 --prompt "a red backpack"
```

Keys -- **click the video window first**; on macOS keys typed in the terminal never reach OpenCV:

| Key | `laptop_v1.py` | `laptop_approach.py` |
|---|---|---|
| `q` / ESC | quit | stop tracks and quit |
| `c` | re-center gimbal + pause tracking | stop tracks, re-center gimbal, HOLD (no tracking / search) |
| SPACE | pause / resume tracking | pause / resume driving; leaves HOLD |
| Ctrl+C (terminal) | quit | stop tracks and quit |

`c` pauses on purpose: before, the next detection turned the gimbal straight back to the target, so `c` looked broken.

### Recording evaluation sequences

One command per sequence: starts V1 tracking, waits for the model, records 20 s of every camera frame, stops V1.

```
./run_seq.sh S6_seq05 lab2                              # prompt "a dark box", 20 s
PROMPT="a red backpack" DURATION=30 ./run_seq.sh S1_seq07 lab3
```

Output: `rec/<name>/` (frames + `frames.csv` + `meta.json`) and `logs/<name>_v1.csv`. To redo a take:
`rm -r rec/<name> logs/<name>_v1.csv`. `record.py` alone records without tracking.

Recorded so far (prompt `a dark box`, 20 s each, ~15 fps):

| Scene | Robot position | Split | Sequences |
|---|---|---|---|
| `lab1` | facing the blue board | validation | S1_seq02-03, S2-S6 seq01-02 |
| `lab2` | turned to the opposite side (red chair) | test | S1_seq04-06, S2-S5 seq03-05, S6_seq03-04 |

**Still to record:** `./run_seq.sh S6_seq05 lab2` (robot facing the lab2 side, lights dimmed).
`S1_seq01` is an old test take and is not part of the dataset. The recordings (~400 MB) are not in git;
Zakhar has them.

Other tools:

```
python snapshot.py --robot 192.168.50.5 --out view.jpg --prompt "a red backpack"
python calibrate.py --robot 192.168.50.5 --cols 9 --rows 6 --square 0.025
```

Headless, time-limited test: `laptop_approach.py --headless --duration 20`. Without the robot, stream a recording
with `replay_bridge.py --seq rec/S1_seq04 --loop` and point the laptop script at `--robot 127.0.0.1` (the image
does not react to commands, so this checks that everything runs, not the control). `snapshot.py`,
`gimbal_test.py` are still missing from git -- whoever has them, please push.

## 7. Files

| File | Runs on | Purpose |
|---|---|---|
| `robot_bridge.py` | Pi | camera stream, command forwarding, latency log, drive speed cap + stop watchdog |
| `gimbal_test.py` | Pi | checks UART, gimbal directions, angle feedback |
| `laptop_v1.py` | laptop | V1 baseline (gimbal only) |
| `record.py` | laptop | records every frame + capture time + gimbal angles to `rec/<name>/` |
| `run_seq.sh` | laptop | V1 + `record.py` in one command, for the S1-S6 sequences |
| `laptop_approach.py` | laptop | search + gimbal + chassis approach, `--headless --duration` |
| `detector.py` | laptop | YOLO-World text detector + zoom tiles (search) / ROI (far target), optional CLIP attribute check |
| `replay_bridge.py` | laptop | fake bridge streaming a recording, for tests without the robot |
| `eval/` | laptop | quick ground truth, detector benchmark, metrics, object-size study (`eval/README.md`) |
| `calibrate.py` | laptop | checkerboard calibration -> `calib.npz` (loaded automatically) |
| `snapshot.py` | laptop | save one frame (optionally with detections) |
| `CLAUDE.md` | -- | context and safety rules for Claude Code |

Logs: `latency_log.csv` on the Pi (capture -> command sent, Pi clock), `v1_log.csv` / `approach_log.csv` on the laptop.
Copy the Pi log:

```
scp ws@192.168.50.5:~/latency_log.csv ~/Desktop/ugv/
```

## 8. Tuning flags (fill in what works on our robot)

| Flag | Meaning | Our value |
|---|---|---|
| `--pan-sign` | -1 if gimbal pans away from target | ? |
| `--tilt-sign` | -1 if gimbal tilts away from target | ? |
| `--turn-sign` | -1 if chassis turns away from target | ? |
| `--drive-sign` | -1 if "forward" drives backward | ? |
| `--gimbal-spd` / `--gimbal-acc` | gimbal speed on ESP32 (0 = fastest) | 0 / 0 (the old 50 / 10 was a workaround for the overshoot, not needed with settle gating) |
| `--gain` | multiplier on the measured angular error per move | 0.8 for both, now with calibration. (Gain 2.0 worked before calibration because the assumed 65 deg FOV made every error ~1.85x too small -- see section 9) |
| `--max-step` | max gimbal change per correction, deg (approach) | 35 since 2026-10-24 (100 let one bad bearing swing the camera 55 deg; 8 capped tracking at ~20 deg/s) |
| `--miss-frames` / `--lost-frames` | missed detector frames ignored / held still (LOST) before searching again; frames, not seconds (a tiles frame takes 0.7 s) | 3 / 6 |
| `--local-offsets`, `--local-rounds` | search positions around the area where the target was last seen, and how often to repeat them before a full sweep | 0,-20,20,-40,40 / 2 |
| `--sweep`, `--look-frames`, `--sweep-dwell` | full sweep positions (snake order); sharp frames to check at each position; max s per position | -90..90 step 30 / 2 / 4.0 |
| `--spin-speed`, `--spin-time` | chassis turn after a failed full sweep | 0.05 / 1.2 s |
| `--acquire-conf` | first lock / re-acquisition: detector score needed | 0.15 (tracking afterwards: 0.05 next to the target) |
| `--colour-min`, `--no-colour-check` | first lock: min CLIP probability of the prompt's hue (red, blue, yellow, ...; not black/white/dark), among the prompt in 11 colours | 0.15 |
| `--confirm-frames`, `--confirm-window` | first lock: the candidate must pass in this many of that many frames, robot standing still (state CONFIRM, orange box) | 3 / 6 |
| `--lock-conf` | once locked, weaker detections (down to this) next to the last box also count; boxes elsewhere are ignored (no switching to another object) | 0.05 |
| `--recheck-every`, `--recheck-min`, `--recheck-fails` | while tracking a hue prompt: re-check the colour every N frames; min probability; drop the lock after this many failures in a row | 5 / 0.08 / 3 |
| `--trk-frames`, `--trk-score` | template tracker (`tracker.py`) bridges at most this many frames after the last real detection; min match score | 5 / 0.6 (0 = off) |
| `--trk-frames-close`, `--close-ratio` | tracker budget when the target is close (box >= this share of the image height) | 25 / 0.18 (run07: below ~1 m the detector hardly fires) |
| `--max-turn` | max track speed difference for turning | 0.035 (was 0.06: with ~1 frame/s it over-turned) |
| `--attr-check` (+ `--attr-conf`) | experimental: detect the noun, keep crops CLIP finds closer to the full prompt than to the noun | off (removes the target for "a dark box", see section 9) |
| `--no-tiles` | no zoomed tiles in SEARCH / while stopped after a miss (tiles cost ~7x per frame) | off |
| `--roi-px` | zoomed crop around the target while its box is lower than this, px | 130 (was 60; run08: the pouf was found almost only with zoom) |
| `--settle` | s to wait after a move is applied before trusting detections | 0.15 (lower values change nothing: the wait is dominated by command transit + next frame capture, ~65 ms/frame) |
| `--settle-dps` | assumed gimbal speed; adds `|move| / this` to the settle time | 200 for both (approach also worked with 100). Tracking speed is currently limited by the uncalibrated camera and the frame rate (~15 fps, ~0.4 s per correction cycle), not by these flags |
| `--no-settle` | old behaviour, correct on every detection (oscillates) | only for comparison |
| `--yaw-comp` | gimbal counter-rotation while chassis turns | 1.0 default |
| `--arrive-dist` | stop when the object's base on the floor is this close to the camera, m | 0.45 (2026-10-24; before, the 0.40 box-ratio rule stopped ~1.2 m from a chair) |
| `--cam-height` | camera lens height above the floor, m -- **measure it**, the distance scales with it | 0.25 (guess!). The S1-S6 recordings were made with the robot on a desk (~1.0 m) |
| `--slow-dist` | slow down over this distance before the stop point, m | 1.0 |
| `--arrive-ratio` | safety stop: box height / image height >= this (objects not on the floor, e.g. on a table) | 0.85 |

## 9. Problems we hit and fixes

- `source: not found` on the Pi: shell is `sh`. Use `. ~/ugv_rpi/ugv-env/bin/activate` or call `~/ugv_rpi/ugv-env/bin/python` directly.
- SSH "connection refused" to 192.168.4.1: that is the ESP32 network (`UGV`). Connect to `AccessPopup`, use 192.168.50.5.
- `laptop_v1.py` hangs with no window: Ultralytics checks internet on import. Fixed in code (`YOLO_OFFLINE=true`). If it fails at model loading, the model/CLIP wasn't downloaded -- run the `print('ok')` command on internet.
- Scripts must run on the right machine: `robot_bridge.py` / `gimbal_test.py` on the Pi only.
- **V1 camera swung back and forth on a stationary target (fixed 2026-10-10).** After a gimbal command it takes
  ~0.4 s (~6 frames) before the image shows the move. V1 computed "angle at capture + error" on every frame,
  so the same -24 deg error was added 6 times: pan went +35 -> -68 -> +93 ... (see `v1_log.csv`). Fix:
  *settle gating* -- after a move, ignore detections until a frame is captured with that move already applied
  (the frame header echoes the bridge's applied `pan_cmd`/`tilt_cmd`) plus `--settle` + `|move|/--settle-dps`.
  Same logic in `laptop_approach.py` (uses an index of sent commands, because yaw feed-forward changes the
  angle every frame; feed-forward keeps running while waiting). Log column `moving` = frame was gated.
- **Camera calibration (2026-10-11).** Two runs agree: fx = 267-273 px, fy = 264-274 px, cx ~ 331-338, cy ~ 241-243,
  horizontal FOV ~ 100 deg (not 65 deg as assumed before), strong barrel distortion (k1 ~ -0.21).
  - The old 65 deg guess means fx ~ 500, so error angles were ~1.85x too small -- that is why gain 2 "worked".
  - RMS is 2.0 px, not < 0.5 px. Accepted: 2 px at fx ~ 270 is ~0.4 deg, below the tracking deadband (1-1.5 deg).
    Likely causes if someone wants it lower: motion blur from the hand-held board, 640x480 JPEG stream,
    default 5-coefficient model on a 100 deg lens (try `cv2.CALIB_RATIONAL_MODEL`).
  - Both laptop scripts now undistort the box center (`cv2.undistortPoints`) before computing the angle.
    At the image edge this matters: true angle ~60 deg vs 48 deg pinhole-only (and 32 deg with the old guess).
- **`pan_fb` / `tilt_fb` from the ESP32 are not usable as the real gimbal angle**: seen `pan_fb = -180` while
  the command was -69. That is why the code uses the commanded angle + settle gating instead.
- **Approach mode camera jumps (fixed 2026-10-24).** The bridge echoes the new `pan_cmd` as soon as it forwards a
  command, but the servo takes ~0.4 s. Frames in between show the old view labelled with the new angle, so
  `pan_cmd + error` counts the error twice. The correction was gated, but `last_pan_seen` and the chassis bearing
  were still updated from those frames, and one missed detection (LOST) sent the gimbal there at full speed
  (`approach_log.csv`: -96 -> -151 deg, 14 jumps > 20 deg in 40 s). Now: bearing only from settled frames, short gaps
  ignored, LOST holds the gimbal, max step 35 deg, nearest-box association.
- **"Finds it but keeps rotating" (robot test 2026-10-24, `runs/gimba_dist.csv`).** Found in a frame taken mid-sweep
  -> direction not updated -> local search restarted at the old angle (57 deg) while the box was at 32 deg, three
  times in a row. Also 0.35 s / 1.0 s timeouts were shorter than one 0.7 s tiles frame, so one miss = LOST.
  Fixed: remembered search area (`area_pan`), timeouts in frames, slower stop-and-look sweep.
- **Lost the target up close (robot runs 2026-10-24, `runs/run05-06.csv`, red pouf).** Runs 1-3 arrived (stopped at
  0.44 / 0.43 / 0.45 m for 0.45 m). In 5-6 the detector found the pouf in only ~47% of tracking frames (score around
  0.10); on each miss the code switched to tiles (~1 frame/s) and kept turning with the last command -> the body
  over-turned (camera swung -125 -> +32 deg) and lost it. Fixed: lock-on hysteresis (`--lock-conf`), template
  tracker for up to 5 missed frames, body stops on a miss, tiles only in SEARCH, slower turning.
- **Locked onto the wrong object (run_10: "a blue chair" -> the red pouf, ARRIVED in 1.5 s).** First lock was as loose
  as tracking (one frame, score 0.10) and YOLO-World ignores colour words. Now: strict first lock (score 0.15, CLIP
  hue check, 3 of 6 frames standing still), relaxed tracking that ignores boxes away from the target. Checked on the
  lab2 chairs: "a blue chair" rejects all (<= 0.03), "a red chair" accepts only red ones (0.80-0.93).
- **Lock moved to another object while tracking (run11, ~39 s).** A box 5x smaller than the chair, ~150 px away, was
  'near' (centre within 200 px) -> new reference -> white box -> later the pouf. Now 'same object' = overlap, or close
  relative to the box size and similar size (weak boxes must overlap), using the box position predicted from the
  gimbal motion; plus a colour re-check every 5 frames while tracking.
- **YOLO-World ignores attribute words (2026-10-24).** "a yellow chair" boxes the red chair and the beige armchair;
  it acts as a "chair" detector. Tried: detect the noun, keep crops that CLIP finds closer to the full prompt than
  to the bare noun (`--attr-check`). Separates yellow from red chairs, but for "a dark box" it drops the real box
  (82% missed, the distractors are dark too). Not general -> off by default; distractors are V4's job (template).
- **Detector "sees" the target when it is not there.** With "a dark box" at conf 0.10, 76% of frames without the
  target still have a box (black devices, monitors) -> wrong lock in S4. Motivation for V4 (identity check).
- Approach mode: gimbal was too fast -> SPD/ACC limits + max step per update. Camera lost the target when the chassis turned -> yaw feed-forward (gimbal counter-rotates), gentler turning, local search around the last seen bearing. Still jerky -- the real fix is V2/V3.

## 10. Next steps (by owner, from the proposal)

**Arsen** -- gimbal control and fast loop
1. Camera calibration (`calibrate.py`), RMS < 0.5 px.
2. Latency numbers: mean and p95 of `latency_ms`, plus `det_ms`.
3. V2: CSRT tracker between detections + PID; detector in a separate thread so the gimbal updates every frame.
4. V3: Kalman filter (constant velocity on box center/size) with a frame/state history buffer; late detections applied at capture time and replayed to now.

**Ivan** -- detection and identity
1. Prompt study with YOLO-World (and OWLv2 as heavier alternative): which phrasings work, detection speed.
2. V4: store a template crop at first lock; on re-acquisition score candidates by CLIP similarity to text + template; tune threshold on validation sequences.

**Zakhar** -- data, evaluation, deployment
1. ~~Record ~30 sequences of 10-30 s covering S1-S6~~ -- 29/30 done, `S6_seq05` left (section 6).
2. Annotate in CVAT (every 5th frame + interpolation), split validation/test by scene.
3. Evaluation harness: replay recordings with throttled detector rate (1, 2, 5, 10 fps), compute center error, IoU, time in frame, recovery time, wrong-lock rate.
4. Run the pipeline on the Pi itself (`--robot 127.0.0.1`) and on a Jetson if the club has one.

## 11. Safety

- Test any driving change with the tracks off the ground first.
- Clear area, someone watching, hand on SPACE. No obstacle avoidance exists.
- The bridge caps track speed at 0.25 m/s and stops the tracks if no drive command arrives for 1.5 s. Don't raise these without agreeing as a team.
- Emergency stop from any terminal: `ssh ws@192.168.50.5 "pkill -f robot_bridge.py"`, or power off.


---

# UPDATE 2026-10-24 evening -- full current state (added by Arsen + Claude Code)

Everything above is kept as it was. Everything below describes the code and results as of the evening of
2026-10-24 and **takes precedence where it differs** (e.g. tuning values in section 19 vs section 8 above).
**If you are finishing the midterm, start with section 12.**

## 12. TL;DR for the person finishing the midterm (deadline: form by end of 2026-10-25, talk 2026-10-26)

**State of the code:** `main` + branch `search-fixes` (PR open -- merge it first). The robot is given a text prompt,
searches with the pan-tilt camera, confirms the object, drives to it and stops ~0.45 m in front of it. On 2026-10-24
it was tested on the real robot in 14 driving runs; 7 reached the right object (section 20.4).

**What still has to be done for the midterm (in this order):**
1. Merge the PR `search-fixes` into `main` on GitHub (the GitHub link in the form should show everything).
2. Fill in "who did what" (section 23) -- each person presents their own part; absent = 0 points.
3. One sentence on the **scope change**: the proposal says autonomous navigation is out of scope; now the main demo
   is "find the object by text and drive to it". The tracking study (V1-V4) is still the core.
4. Jetson: say "not available -> plan B: laptop + Pi" (or ask the UGV club).
5. Slides: 5-7 (max 10), PDF, file named from the surnames, e.g. `Botsko_Veresniuk_Zarytskyi.pdf`.
   Section 12 = slide-by-slide outline, section 20 = all result tables.
6. Rehearse once with a timer (5 min; every extra minute = -1 point).
7. Submit the form: PDF + `https://github.com/Starezax/ugv`.

Optional if there is robot time: copy `latency_log.csv` from the Pi (`scp ws@192.168.50.5:~/latency_log.csv runs/`)
and compute end-to-end latency (mean / p95 of `latency_ms`) -- the only "before midterm" item of the proposal that is
still half done. Record `S6_seq05` (`./run_seq.sh S6_seq05 lab2`, lights dimmed).

---

## 13. What the project is

A Waveshare UGV Beast with a pan-tilt camera gets a text description ("a blue chair"), finds that object, locks the
camera on it and drives up to it. The detector is open-vocabulary (YOLO-World): the target is changed by typing, no
training. The core difficulty (and the research question of the proposal): the detector is **slow** (~0.1 s per
frame on the laptop CPU, 0.7-1.1 s with zoom), delayed by Wi-Fi, and **unreliable** (flickers, ignores colour words,
confuses similar objects), while the gimbal and the chassis need a smooth, correct signal.

Variants from the proposal (each adds one component, measured against the previous one):

| Variant | What | Status 2026-10-24 |
|---|---|---|
| V1 | gimbal driven directly by the latest detection (baseline) | done, measured (section 20.1) |
| V2 | + fast tracker between detections + PID, detector in its own thread | **partly**: a template tracker bridges detector misses (`tracker.py`); no separate thread, no PID |
| V3 | + Kalman filter with delay compensation (late detections applied at capture time) | not started (settle gating + gimbal-motion prediction are simple forms of "use the right time") |
| V4 | + identity check (CLIP template + text) for re-acquisition / distractors | **partly**: CLIP colour check at first lock + colour re-check while tracking; no visual template yet |
| Extension -> now main demo | search + drive to the object (`laptop_approach.py`) | works on the robot (section 20.4) |

Proposal: `Proposal_Veresniuk_Botsko_Zarytskyi-1.pdf` (scenarios S1-S6, metrics, plan, risks).

## 14. Status

| Item | Status |
|---|---|
| Camera stream Pi -> laptop, gimbal + track control from Python | done (`robot_bridge.py`, ZeroMQ) |
| Camera calibration | done 2026-10-11, `calib.npz` (fx ~ 273 px, HFOV ~ 100 deg, RMS 2.0 px) -- used for pixel->angle and the ground distance |
| V1 baseline | done; oscillation fixed with settle gating (2026-10-10); measured on recordings (section 20.1) |
| Sequences S1-S6 | 29/30 recorded 2026-10-18 (`S6_seq05` missing); quick hand-checked GT on 298 frames (`eval/`) |
| Detector choice | measured: YOLO-World v2 s @640 vs m/l/x, 1280 input, tiles, OWLv2, OWL-ViT (section 20.2) |
| Far objects | measured (object-size study) and improved with zoom (section 20.3) |
| Search + approach on the robot | works; 14 driving runs on 2026-10-24, arrivals at 0.43-0.45 m (section 20.4) |
| Latency | detector time measured (102 ms median); Pi end-to-end `latency_log.csv` **not analysed** |
| Jetson | not confirmed |
| CVAT annotation | not done (quick GT instead) |
| V2 / V3 / V4 full versions | after midterm (section 24) |

## 15. Setup on a new laptop (Linux, on internet)

```
git clone git@github.com:Starezax/ugv.git && cd ugv
python3 -m venv venv && source venv/bin/activate
pip install -r requirements.txt
python -c "from ultralytics import YOLOWorld; m = YOLOWorld('yolov8s-worldv2.pt'); m.set_classes(['a chair']); print('ok')"
```
Wait for `ok` (downloads the YOLO-World weights and CLIP). CLIP ViT-B/32 is also expected in
`weights/clip/ViT-B-32.pt` (git-ignored; copy from Arsen's laptop, otherwise `clip` downloads it). The Pi side is
already set up (`~/robot_bridge.py`, venv `~/ugv_rpi/ugv-env`).

## 16. How to run

**Terminal 1 -- robot:**
```
ssh ws@192.168.50.5
pkill -f app.py                                         # the stock Waveshare app holds the UART and the camera
~/ugv_rpi/ugv-env/bin/python ~/robot_bridge.py --serial /dev/ttyAMA0
```
Expect `camera fps: ...` lines.

**Terminal 2 -- laptop:**
```
cd ~/ugv && source venv/bin/activate
# search + approach, gimbal only first (robot on a box):
python laptop_approach.py --robot 192.168.50.5 --prompt "a blue chair" --cam-height 0.27 --no-drive --log runs/test01.csv
# driving (floor, clear area, someone on SPACE):
python laptop_approach.py --robot 192.168.50.5 --prompt "a blue chair" --cam-height 0.27 --log runs/run15.csv
# V1 baseline (gimbal only):
python laptop_v1.py --robot 192.168.50.5 --prompt "a dark box"
```
`--cam-height` = camera lens height above the floor in metres (**measure it**; 0.27 was used on 2026-10-24).
Each run writes `runs/<name>.csv` (per-frame log) and `runs/<name>_args.json` (all settings incl. the prompt).

Keys (click the video window first): `q`/ESC = stop tracks and quit, SPACE = pause/resume driving (emergency stop),
`c` = stop, centre the camera, HOLD until SPACE. Ctrl+C in the terminal also stops.

On-screen box colours: **orange** = candidate being confirmed, **green** = detector, **cyan** = tracker.

**Without the robot** (tests of the laptop code):
```
python replay_bridge.py --seq rec/S1_seq06 --still 225 --sim --world-pan 50 --hide 22:32 &   # crude gimbal simulation
python laptop_approach.py --robot 127.0.0.1 --prompt "a dark box" --no-drive --headless --duration 45 --log /tmp/sim.csv
```
`--sim` places one recorded frame in a "world" at `--world-pan` deg; the camera view shifts with a simulated servo
(150 deg/s); `--hide A:B` removes the object for a while. Without `--sim` it just replays a recording.

**Recording sequences** (Zakhar's tool): `./run_seq.sh S6_seq05 lab2` (V1 + full-rate recording, 20 s).

**Evaluation** (offline; needs `rec/` = the recordings from Google Drive):
`python eval/run_detectors.py && python eval/metrics.py`, `python eval/size_study.py`. Details: `eval/README.md`.

## 17. How the search-and-approach code works now (`laptop_approach.py`, v7)

One loop iteration per received frame (always the newest frame; older ones are dropped).

### 17.1 Detection (`detector.py`)
- YOLO-World v2 **s**, the whole prompt as its only class, internal threshold 0.05 (filtered below).
- Three modes, chosen every frame:
  - `tiles`: whole frame + 4 overlapping tiles (2x2, 20% overlap), each upscaled to 640 -> ~1.8x zoom for small / far
    objects; ~0.7 s per frame (1.1 s on battery). Used in SEARCH, CONFIRM and while stopped after a miss.
  - `roi`: whole frame + a 320x240 crop around where the target should be, upscaled -> 2x zoom; ~0.3-0.45 s. Used while
    tracking a target lower than 130 px.
  - `full`: whole frame only; ~0.1-0.2 s. Tracking of large targets.
- Boxes from all crops are merged with NMS.

### 17.2 Strict first lock, relaxed tracking
- **Not locked** (SEARCH, CONFIRM, after a lost target): a box needs score >= 0.15 (`--acquire-conf`); if the prompt
  has a hue word (red, orange, yellow, green, blue, purple, pink, brown) CLIP must give that colour probability
  >= 0.15 (`--colour-min`) among the same prompt in 11 colours (the 8 hues + black, white, grey). Light/dark words
  (dark, black, white, grey) are not checked -- CLIP is unreliable there.
- **CONFIRM** (orange box, robot standing still): the same candidate (centre within 200 px of the previous one) must
  pass in 3 of 6 frames (`--confirm-frames`, `--confirm-window`); otherwise it is rejected and the search continues.
- **Locked** (TRACK / ARRIVED / LOST): a box counts only if it is the **same object** as the last box, *moved by the
  gimbal motion since* (~4.8 px per degree): IoU >= 0.3, or score >= 0.10 and 0.6-1.7x the height and centre closer
  than 0.75 x box size + 60 px. Weak boxes (0.05-0.10, `--lock-conf`) must overlap. Boxes elsewhere are ignored --
  it cannot switch to another object while tracking; a new object only through the strict first lock.
- **Template tracker** (`tracker.py`): when locked and the detector misses, the last detected patch is searched
  (normalised cross-correlation, 3 scales, score >= 0.6) around the predicted position; at most 5 frames after the
  last real detection (25 when the target is close: box >= 18% of the image height). Refreshed only by detections.
- **Colour re-check** (hue prompts): every 5th detection while locked; 3 failures (p < 0.08) in a row drop the lock.

### 17.3 Gimbal control (settle gating, from V1)
- A gimbal move needs ~0.4 s before the image shows it. Every command gets an index; the frame header echoes the angles
  applied at capture; a frame is "settled" only after the move is applied plus `--settle` + |move| / 200 deg/s.
- Only settled frames are used to compute the target bearing (`pan_cmd + error angle`; error angle from the pixel via
  the calibration, undistorted) and to make a correction: `new = old + 0.8 * (target - old)`, deadband 1.5 deg, max
  35 deg per step. Frames taken mid-move only keep the yaw feed-forward.
- Yaw feed-forward: while the chassis turns, the gimbal is counter-rotated by the estimated body rotation.

### 17.4 Chassis and arrival
- Bearing of the target relative to the body = settled gimbal pan + error angle; it must be < 2.5 s old to drive.
- Turn = 0.002 x bearing (deadband 5 deg), at most 0.035 (`--max-turn`); forward only if |bearing| < 12 deg.
- **Ground distance** to the object's base: `d = cam_height / tan(angle below horizon)`, angle = gimbal tilt + angle of
  the box's bottom edge (calibrated). Assumes the object stands on the floor.
- Speed 0.12 m/s, slowing over the last 1.0 m down to 25%. **ARRIVED** when d <= 0.45 m (`--arrive-dist`), or as a
  safety stop when the box is >= 85% of the image height (`--arrive-ratio`; objects not on the floor).

### 17.5 Losing and searching
- Up to 3 frames without the target (`--miss-frames`): body stops, camera holds, zoomed tiles. Up to 6
  (`--lost-frames`): LOST, still holding. Then SEARCH.
- SEARCH: first around the remembered area where the target was last seen (offsets 0, -20, +20, -40, +40 deg,
  2 rounds), then a full sweep -90..+90 deg in 30 deg steps (snake order), then (when driving) a short body turn and
  back to the remembered area. At each position it waits for 2 sharp (settled) frames (`--look-frames`, max 4 s).

### 17.6 Log columns (`runs/*.csv`)
`frame_id, t_capture, state, det_ms, found, box_ratio, dist_m, pan_cmd, tilt_cmd, yaw_ff_deg, L, R, moving, det_mode,
n_dets, src, conf, colour_p` -- `moving` = frame not settled; `src` = det / trk / empty; `conf` = score of the chosen
box; `colour_p` = CLIP colour probability (first-lock frames or re-check frames). Older logs have fewer columns.

## 18. Files

| File | Runs on | Purpose |
|---|---|---|
| `robot_bridge.py` | Pi | camera stream, command forwarding, latency log, speed cap + stop watchdog |
| `laptop_v1.py` | laptop | V1 baseline (gimbal only) |
| `laptop_approach.py` | laptop | search + confirm + track + drive (section 17) |
| `detector.py` | laptop | YOLO-World wrapper: full / tiles / roi modes, CLIP colour check, optional `--attr-check` |
| `tracker.py` | laptop/Jetson | template tracker bridging detector misses (GPU backend on the Jetson) |
| `track.py` | Jetson | gimbal tracking V1/V2/V3 in one script (section 25.5) |
| `view.py` | laptop | video window + keys for a headless run on the Jetson (`--view-port`) |
| `eval/sim_track.py` | Jetson | closed-loop V1/V2/V3 comparison on the simulator (section 25.6) |
| `tools/bench_jetson.py`, `tools/trk_compare.py`, `tools/trk_profile.py` | Jetson | detector benchmark; tracker GPU vs CPU check and profile |
| `requirements-jetson.txt` | -- | Python packages for the Jetson venv |
| `replay_bridge.py` | laptop | fake bridge: replay a recording, or `--sim` gimbal simulation (moving target, ground truth) |
| `record.py`, `run_seq.sh` | laptop | record every frame (+ V1 tracking) for S1-S6 |
| `calibrate.py` | laptop | checkerboard calibration -> `calib.npz` |
| `eval/` | laptop | quick GT, detector benchmark (incl. OWLv2), metrics, object-size study; `eval/README.md` |
| `runs/` | -- | robot run logs of 2026-10-24 (section 20.4) |
| `README.md` | -- | short project overview + results |
| `snapshot.py`, `gimbal_test.py` | -- | mentioned in old notes, **not in git** (whoever has them: push) |

## 19. Tuning flags (`laptop_approach.py`)

| Flag | Meaning | Value (2026-10-24) |
|---|---|---|
| `--cam-height` | camera lens height above the floor, m -- **measure it** | 0.25 default; 0.27 used on the robot |
| `--arrive-dist`, `--slow-dist` | stop distance to the object's base; slow down over this distance | 0.45 / 1.0 m |
| `--arrive-ratio` | safety stop: box height / image height | 0.85 |
| `--acquire-conf` | first lock: detector score | 0.15 |
| `--colour-min`, `--no-colour-check` | first lock: min CLIP probability of the prompt's hue | 0.15 |
| `--confirm-frames`, `--confirm-window` | first lock: passes needed / frames allowed | 3 / 6 |
| `--conf`, `--lock-conf` | locked: normal score / weak boxes (must overlap) | 0.10 / 0.05 |
| `--recheck-every`, `--recheck-min`, `--recheck-fails` | colour re-check while tracking (hue prompts) | 5 / 0.08 / 3 |
| `--trk-frames`, `--trk-frames-close`, `--close-ratio`, `--trk-score` | tracker budget far / close; "close" box share; min match | 5 / 25 / 0.18 / 0.6 |
| `--roi-px`, `--no-tiles` | zoomed crop for targets lower than this; disable tiles | 130 px / off |
| `--miss-frames`, `--lost-frames` | missed frames ignored (stopped) / held as LOST before searching | 3 / 6 |
| `--local-offsets`, `--local-rounds` | search around the remembered area | 0,-20,20,-40,40 / 2 |
| `--sweep`, `--look-frames`, `--sweep-dwell` | full sweep; sharp frames per position; max s per position | -90..90 step 30 / 2 / 4 |
| `--spin-speed`, `--spin-time` | body turn after a failed full sweep | 0.05 / 1.2 s |
| `--max-speed`, `--max-turn`, `--k-turn`, `--align-deg`, `--turn-deadband` | chassis | 0.12, 0.035, 0.002, 12 deg, 5 deg |
| `--gain`, `--deadband`, `--max-step` | gimbal correction | 0.8, 1.5 deg, 35 deg |
| `--settle`, `--settle-dps`, `--settle-timeout` | settle gating | 0.15 s, 200 deg/s, 1.5 s |
| `--yaw-comp`, `--track-width` | gimbal counter-rotation while the body turns | 1.0, 0.20 m |
| `--pan-sign`, `--tilt-sign`, `--turn-sign`, `--drive-sign` | flip if a direction is wrong | all 1 (correct on our robot) |
| `--attr-check` | experimental noun + CLIP "prompt vs noun" check | off (fails on "a dark box") |
| `--headless`, `--duration`, `--log` | tests / log file | -- |

## 20. Results (for the slides)

### 20.1 V1 baseline, closed loop (recorded runs, 298 hand-checked frames, one every 2 s)
| scenario | target in frame | centring error mean / p95 | near centre (<10 deg) |
|---|---|---|---|
| S1 slow | 100% | 10.5 / 34.2 deg | 69% |
| S2 fast | 96% | 17.7 / 39.4 deg | 33% |
| S3 occlusion | 90% | 10.0 / 50.5 deg | 74% |
| S4 leaves frame | 71% | 20.3 / 54.1 deg | 38% |
| S5 distractor | 94% | 14.0 / 37.6 deg | 43% |
| S6 low light | 100% | 10.9 / 41.8 deg | 66% |
| **all** | **92%** | **13.3 / 46.0 deg** | **56%** |

GT = one person picked the target box among detector candidates (not CVAT; method and limits in `eval/README.md`).
Proposal goal for the full system: >= 90% in frame in S1-S4 -- V1 misses it in S4.

### 20.2 Detector choice (open loop, same frames, laptop CPU)
| detector | ms/frame | correct lock | wrong lock | false alarm (target absent) |
|---|---|---|---|---|
| **YOLO-World s @640 (chosen)** | **102** | **78%** | 15% | 76% |
| YOLO-World s @1280 | 425 | 59% | 26% | 80% |
| YOLO-World s @640 + tiles | 693 | 78% | 18% | 88% |
| YOLO-World m / l / x @640 | 265 / 551 / 806 | 74 / 50 / 57% | 9 / 3 / 4% | 56 / 36 / 48% |
| OWLv2 B/16 (proposal's alternative) | 4179 | 41% | 57% | 96% |
| OWL-ViT B/32 | 418 | 12% | 60% | 76% |
| s @640 + `--attr-check` | 275 | 5% | 13% | 44% |

Takeaways: s@640 is the fastest and the best; bigger models are slower and miss more at the same threshold; OWLv2 is
40x slower and locks onto look-alikes (best only in low light, S6 84%). The detector almost always "sees" something
when the target is absent (76%) -> wrong locks; this motivated the strict first lock and V4.

### 20.3 Far objects (object-size study: images shrunk 1-4x = the scene 1-4x farther away)
| config | ms/frame | box 80+ px | 40-80 px | 20-40 px | < 20 px |
|---|---|---|---|---|---|
| full frame (V1) | 112 | 69% | 68% | 27% | 3% |
| + tiles (used in SEARCH) | 748 | 67% | 79% | 44% | 22% |
| + ROI zoom (used in TRACK) | 295 | 78% | 75% | 60% | 44% |
| 1280 input | 456 | 64% | 46% | 36% | 24% |

With our 100 deg lens a 0.4 m object is ~22 px tall at 5 m and ~11 px at 10 m -> the "can't find it beyond 5 m"
problem; zoom recovers a large part.

### 20.4 Robot runs 2026-10-24 (logs in `runs/`)
Prompts were not logged that day (fixed now: `<log>_args.json`); the prompt column is from the chat, `?` = not sure --
**the operator should correct it**.

| log | code version | prompt | result |
|---|---|---|---|
| gimbal01 | v4 (main) | "a dark box" | gimbal only; "finds it but keeps rotating" -> v5 |
| gimbal_dist | v5 | ? | gimbal only, distance check, tracked the whole 40 s |
| run01 | v5 | ? | **arrived, stopped at 0.44 m** |
| run02 | v5 | ? | **arrived, 0.43 m** (detector saw the object in 49% of tracking frames) |
| run03 | v5 | ? | **arrived, 0.45 m** (99% detection) |
| run04 | v5 | ? | never found the object (searched 72 s) |
| run05 | v5 | red pouf ? | lost it up close (47% detection) |
| run06 | v5 | red pouf | drove 4 m, lost it at ~0.8 m -> v6 |
| run07 | v6 | "a red pouf" | **arrived 0.45 m**, but 6 needless LOST below 1 m -> close-range tracker budget |
| run08 | v6+ | "a red pouf" | detector saw the pouf only in 14/142 frames (mostly via zoom) -> zoom while stopped, wider ROI |
| run_09 | v6+ | ? | **arrived 0.44 m**, 100% detection, no losses |
| run_10 | v6+ | "a blue chair" | **wrong object**: locked onto the red pouf, "arrived" 0.35 m in 1.5 s -> v7 strict first lock |
| run11 | v7 | "a blue chair" | first take (overwritten): found the blue chair, then switched to a white box and the pouf -> same-object test + colour re-check. The current `run11.csv` is a re-run with the final code |
| run12 | v7 final | ? (no hue word) | **arrived 0.45 m**, no camera jumps |
| run13 | v7 final | hue prompt ? | confirmed + tracked, colour check passing (0.46-0.86); stopped by the operator before arrival |
| run14 | v7 final | ? (no hue word) | **arrived** by the 85% safety stop at 0.56 m (big object); 9 camera swings > 20 deg; re-acquired later |

**Summary for the slide:** 7 of 14 driving runs reached the right object; 6 of them stopped by the distance rule at
0.43-0.45 m (goal 0.45 m), 1 by the size safety stop at 0.56 m. One run locked onto a wrong object (fixed since);
the other failures (not found / lost up close / switched object) each led to a fix in section 21.

## 21. Work log 2026-10-24 (what was tried, why, what came out)

Commits: `main` (PR #2, merged) and `search-fixes` (PR open). In time order:

1. **Repo + evaluation** (PR #2): README, `requirements.txt`, `eval/` with quick GT on the recordings, V1 metrics,
   detector benchmark, object-size study, OWLv2 / OWL-ViT benchmark (section 20).
2. **Camera jumps in approach mode** (`approach_log.csv`: one missed detection swung the camera -96 -> -151 deg,
   14 jumps > 20 deg in 40 s). Cause: the bridge echoes a new pan as soon as it forwards the command, the servo needs
   ~0.4 s; frames in between counted the error twice, and the bearing / LOST logic used those frames. Fix: bearing
   only from settled frames, LOST holds the camera, max step 35 deg, nearest-box association.
3. **Far objects**: zoomed tiles (search) and ROI (tracking) in `detector.py`; measured in 10.3.
4. **YOLO-World ignores colour words**: "a yellow chair" boxed the red chair and the beige armchair. Tried a CLIP
   "prompt vs noun" check (`--attr-check`): good on chairs, but removes the real target for "a dark box" (82% missed)
   -> left optional. Later replaced by the hue-only colour check (point 9).
5. **Arrive closer**: the old rule "box >= 40% of the image height" stopped ~1.2 m from a chair (metres from a person).
   New: ground distance from camera height + tilt + calibration, stop at 0.45 m. Robot runs: 0.43-0.45 m.
6. **Robot test "finds it but keeps rotating"** (gimbal01): it found the box in a frame taken mid-sweep, did not
   update the direction, and the local search restarted at 57 deg while the box was at 32 deg, 3x in a row; timeouts
   in seconds (0.35 s) were shorter than one 0.7 s zoom frame. Fix (v5): remembered search area, timeouts in frames,
   slower stop-and-look search (30 deg steps, 2 sharp frames per position); `replay_bridge.py --sim` to test it.
7. **Lost the pouf up close** (run05/06): the detector saw it in ~47% of frames; on each miss the body kept turning
   with the last command at ~1 frame/s and over-turned (camera swung -125 -> +32 deg). Fix (v6): template tracker
   (`tracker.py`), weak detections next to the target count, body stops on a miss, tiles only in search, slower turns.
   Bug found in simulation: the tracker budget reset itself (161 tracker-only frames) -> fixed to "frames since the
   last real detection".
8. **run07 / run08**: below ~1 m the detector hardly fires, and the tracker budget ran out while the tracker still had
   the pouf -> 25-frame budget for close targets. run08: the pouf was found almost only with zoom -> zoom while
   stopped after a miss, ROI for targets up to 130 px. The laptop was on battery (zoom 45% slower) -- plug it in.
9. **Wrong object** (run_10: "a blue chair" -> red pouf). Fix (v7): strict first lock -- score 0.15, CLIP hue check
   (the prompt in 11 colours; black / white / grey were added as alternatives after a dark box passed as "blue" with
   0.23), 3 of 6 frames standing still; relaxed tracking. Checked on the recorded lab2 chairs: "a blue chair" rejects
   all (<= 0.03), "a red chair" accepts only the red ones (0.80-0.93), "a yellow chair" most tan chairs (0.25-0.63).
10. **Switched objects while tracking** (run11 first take, ~39 s): a box 5x smaller than the chair, ~150 px away,
    counted as "near" (centre within 200 px), became the reference, then a white box, later the pouf. Fix: size-aware
    same-object test, reference moved by the gimbal motion (a 35 deg centring move shifts it ~170 px), colour re-check
    every 5 frames. runs 12-14 with this code: 2 arrivals, steady tracking, no wrong locks.
11. Each run now writes `<log>_args.json` with the prompt and all settings.

## 22. Slide outline (5-7 slides, 5 minutes)

1. **Problem + pipeline**: text -> YOLO-World on the laptop -> gimbal + chassis. Why hard: 0.1-1 s per detection,
   0.4 s gimbal delay, 100 deg lens (small far objects), detector flicker and colour blindness (diagram in README).
2. **Model choice**: table 10.2 (YOLO-World s vs m/l/x, 1280, OWLv2) -> s@640.
3. **Baseline + metrics**: table 10.1 (V1 per scenario); metrics = in frame %, centring error, correct / wrong lock.
4. **What failed and why -> fixes**: camera jumps, far objects (table 10.3), stopping too far, losing the target up
   close, wrong object (blue chair -> pouf). One line each with the measured effect.
5. **Robot results + progress vs proposal**: approach runs (10.4: 7/14 arrived at 0.43-0.45 m); proposal checklist
   (stream/control, calibration, V1, recordings done; latency half; Jetson no); who did what (section 23).
6. **Plan to the final**: V2 full (CSRT/KCF tracker + detector thread + PID), V3 Kalman + delay compensation, V4 visual
   template identity; experiments: 4 variants x S1-S6 x 5 runs, detector-rate study 1/2/5/10 fps, approach success
   rate at 2/4/6 m; CVAT annotation (OWLv2 as pre-annotator); plan B per risk; if all works: detector on the robot,
   chained goals ("go to the chair, then the door").

## 23. Who did what (fill in before the talk)

| Person | Proposal role | Done (fill in / correct) |
|---|---|---|
| Arsen Botsko | gimbal control, calibration, tracker + Kalman, latency, robot integration | robot bridge, approach mode, 2026-10-24 robot tests and fixes (with Claude Code), ... |
| Ivan Zarytskyi | detector experiments, prompt study, CLIP identity, re-acquisition | settle gating fix, camera calibration (commits 2026-10-10/11), ... |
| Zakhar Veresniuk | recordings, annotation, evaluation, deployment | `record.py` + `run_seq.sh`, 29/30 sequences S1-S6 (2026-10-18), ... |

## 24. Known issues and next steps

Known issues:
- The detector is the weak point: some objects (the red pouf) are recognised in < 50% of frames, worse up close; the
  score depends a lot on the wording ("pouf" is rare -- "ottoman", "stool" or "cushion" may work better).
- The colour check works for real hues only; "a dark box" vs other dark objects is not solved (needs the V4 template).
- The ground distance assumes the object stands on the floor; for objects on a table the 85% safety stop is used.
- Run 14 still showed camera swings > 20 deg while tracking a big, close object.
- No obstacle avoidance. No separate detector thread: the gimbal updates only as fast as the detector (1-9 Hz).

After the midterm (owners from the proposal):
- **Arsen**: V2 (CSRT/KCF from opencv-contrib or a better tracker + detector thread + PID), V3 Kalman with delay
  compensation, latency numbers from `latency_log.csv`.
- **Ivan**: V4 (visual template of the locked object + CLIP text; re-acquisition among look-alikes), prompt study.
- **Zakhar**: CVAT annotation (OWLv2 pre-annotation), evaluation harness for detector-rate replay, `S6_seq05`, run on
  the Pi itself / Jetson.
- Experiments: 4 variants x S1-S6 x 5 runs; approach success rate and stop distance at 2/4/6 m.

## 25. Jetson, V2/V3, live driving (2026-12-08)

Short version: the Jetson now runs the whole pipeline on the robot (detector on the GPU, about 3-4x faster than the
laptop CPU). The laptop is only for SSH and the video window. V2 and V3 are written (`track.py`) and compared
in a closed-loop simulator. The first driving run on the robot reached the target. Search now waits for a still image.

### 25.1 Hardware and network (what is set up now)

```
laptop --(Tailscale, any network)--> Jetson --(ethernet cable, 10.0.0.2 <-> 10.0.0.1)--> Pi --(UART)--> ESP32
```

| Device | Address | Login | Notes |
|---|---|---|---|
| Jetson Orin (8 GB) | **`100.104.194.27`** (Tailscale, fixed), Wi-Fi `WIFI-UCU` (DHCP, changes) | `admin`, passwordless sudo | hostname `admin`; JetPack 7.2.2 (L4T R39.2), Ubuntu 24.04, Python 3.12, CUDA 13.2, cuDNN 9.20, TensorRT 11.4 |
| Raspberry Pi | `10.0.0.1` on the cable (also still `192.168.50.5` on its `AccessPopup` hotspot) | `ws` | reached through the Jetson |

- **Tailscale** gives the Jetson a fixed address on any network (campus Wi-Fi changes its IP and blocks `.local`
  names). Install Tailscale on your own laptop and log in to the same Tailscale account to reach it (ask the
  account owner for access). SSH and Tailscale start at boot, so you only need to power the Jetson on; no login
  at a monitor is needed.
- Laptop `~/.ssh/config`:
  ```
  Host jetson
      HostName 100.104.194.27
      User admin
  Host ugv-pi
      HostName 10.0.0.1
      User ws
      ProxyJump jetson
  ```
- The cable link is the NetworkManager connection `ugv-pi-link` on the Jetson (10.0.0.2/24). A watchdog service
  (`ugv-link-watch.service`) re-negotiates the link if the Jetson's r8168 ethernet gets stuck.
- Wi-Fi priority on the Jetson: `WIFI-UCU` autoconnect priority 10, `AccessPopup` autoconnect off. (Before that
  it joined the Pi's hotspot at boot and was unreachable.)
- **Power mode:** set MAXN_SUPER (top-bar power menu or `nvpmodel`); check with `nvpmodel -q`. After one boot it
  was in 25W mode. The Jetson also runs from the robot battery.
- Software on the Jetson: `~/ugv` (same code as git) with `~/ugv/venv` (CUDA torch 2.14.1, ultralytics, CLIP,
  OpenCV, pyzmq). No pandas there; use plain `csv`.
- **Physical problem:** the Jetson is mounted in front of the camera and blocks part of the view. Move it.

### 25.2 Pi notes

- **The Pi has no internet, so its clock is wrong** (it was a month behind). Wall-clock times across Pi and Jetson are
  wrong until you set it. The latency log uses the Pi's own monotonic clock, so it is fine either way. From the
  laptop:
  ```
  ssh jetson 'ssh ws@10.0.0.1 "sudo -n date -u -s $(date -u +%Y-%m-%dT%H:%M:%S)"'
  ```
- Start the bridge (it does not start at boot):
  ```
  ssh ugv-pi
  pkill -f app.py
  nohup ~/ugv_rpi/ugv-env/bin/python ~/robot_bridge.py --serial /dev/ttyAMA0 > ~/bridge.log 2>&1 &
  ```
  **Gotcha:** `pkill -f app.py` inside `ssh host '...'` kills the SSH command itself (its own command line contains
  "app.py"). Run it in an interactive shell as above, or use `pkill -f "[a]pp.py"`.
- The bridge **overwrites** `~/latency_log.csv` on every start. Copy it after each run:
  `scp -o ProxyJump=jetson ws@10.0.0.1:latency_log.csv runs/latency/<name>.csv`
- The bridge caps track speed at 0.25 m/s (`--max-speed`), so `laptop_approach.py --max-speed 0.5` still drives at 0.25.
- `pan_fb` / `tilt_fb` read +-180 -- the known ESP32 quirk (section 9), ignored by the code.

### 25.3 How to run on the robot (Jetson)

Terminal 1 (on the Jetson):
```
ssh jetson
cd ~/ugv
# 1) check the lock without driving
venv/bin/python laptop_approach.py --robot 10.0.0.1 --prompt "a red backpack" --headless --view-port 5560 --no-drive --log runs/live_nodrive.csv
# 2) drive
venv/bin/python laptop_approach.py --robot 10.0.0.1 --prompt "a red backpack" --headless --view-port 5560 --max-speed 0.2 --max-turn 0.05 --arrive-dist 0.55 --log runs/live_drive.csv
# gimbal tracking only, V1/V2/V3
venv/bin/python track.py --robot 10.0.0.1 --prompt "a person" --variant v3 --headless --view-port 5560 --log runs/track_v3.csv
```
Terminal 2 (**on the laptop itself, not in the SSH session**; the Jetson session has no display and `view.py`
crashes there with a Qt "could not connect to display" error):
```
cd ~/ugv && venv/bin/python view.py --host 100.104.194.27
```
Keys in the view window: SPACE pause/resume driving, `c` stop + centre + hold, `q` stop and quit. Ctrl+C in
terminal 1 also stops the tracks. If commands stop arriving, the Pi stops the tracks within 1.5 s.

### 25.4 Measured on the Jetson

| What | Value |
|---|---|
| Detector, full frame (`yolov8s-worldv2`, GPU) | 32 ms median (laptop CPU: 102 ms) |
| Detector, search mode with 2x2 zoom tiles | ~125 ms |
| `laptop_approach.py` loop, camera-only run | 16 Hz (camera streams 20 fps, 47 KB JPEGs over the cable) |
| **End-to-end latency, capture -> command at the Pi** | **median 42.7 ms, p95 52.8 ms** (954 commands; one 9 s outlier = model warm-up) |
| Template tracker GPU vs CPU (`tools/trk_compare.py`), small / medium / large box | 9.8 / 18.3 / 20.0 ms vs 10.4 / 34.1 / 44.9 ms, same box in 228/228 cases |
| CLIP colour check, 4 boxes | ~57 ms on GPU (460 ms on the Jetson CPU) |

Log: `runs/latency/approach_nodrive_1208.csv`. The tracker can run while the detector thread also uses the GPU,
so in `track.py` it measured ~22 ms for a person-sized box.

### 25.5 `track.py` -- V1 / V2 / V3 in one script

`track.py --variant v1|v2|v3` (gimbal only, no driving). All three share the detector, the threads and the log
format, so the comparison is fair.

- **V1**: the control law of `laptop_v1.py` -- each detection moves the gimbal by `gain` x error, with settle gating.
- **V2**: detector in its own thread; the template tracker (`tracker.py`, GPU) on **every** frame; PID every frame on
  (target direction - current command). The target direction = estimated real gimbal angle at capture time + angle
  of the box in the image. The bridge only echoes the *commanded* angle (the servo needs ~0.3-0.5 s), so
  `GimbalModel` estimates the real angle with a rate-limited servo model (`--servo-dps 200 --servo-delay 0.05`,
  **not yet measured on the real gimbal**).
- **V3**: V2 + constant-velocity Kalman filter per axis with **delay compensation**: a late detection is applied at
  its capture time and the tracker measurements after it are replayed up to now; the command leads the target by
  `--lead 0.15` s with velocity feedforward.
- Safety logic (all learned the hard way in the simulator, see 25.7): measurements that jump farther than the target
  can move (`--assoc-deg 12` + `--max-target-dps 90` x age of the reference) are rejected; after 3 rejected
  measurements in a row the Kalman filter re-initialises (no "gate lock-out"); without measurements V3 extrapolates at most
  `--coast-s 0.3` s and then holds; the lock is dropped after `--lost-s` (scaled up for slow detectors).
- `--det-fps` / `--det-extra-ms` slow the detector on purpose (detector-rate study, slower devices).
- Log columns: `src` (det/trk), `meas_*` (measured direction), `est_*` (Kalman), `real_*` (servo model), `cmd_*`,
  `det_age_ms` (how old a detection is when it arrives), `det_ms`, `trk_ms`, `loop_ms`.

### 25.6 Closed-loop simulator and results

`replay_bridge.py --sim` now has `--motion sine:AMP:PERIOD` / `step:AMP:PERIOD` (the target moves), `--servo-delay`,
and `--target-u` + `--gt-log` (per-frame ground truth: true target direction minus where the camera points).
`eval/sim_track.py` runs every variant x detector rate, waits for the model, runs the simulator and scores it:

```
cd ~/ugv && venv/bin/python eval/sim_track.py --rates 1,2,5,0 --motion sine:20:6       # on the Jetson, ~10 min
```

The scene is `rec/S1_seq04` frame 0 with the prompt "a person" (one clean detection, score 0.74-0.80; for "a dark box"
the detector prefers the white box at 0.33 vs 0.19, which tests wrong locks -- V4's job -- not control).
`track.py --sim-camera` uses the simulator's linear camera model so the score measures control, not lens-model mismatch.

Mean absolute pointing error (deg), lower is better; sine 20 deg / 6 s = up to 21 deg/s, sine 30 deg / 3 s = up to 63 deg/s:

| Motion | Detector | V1 | V2 | V3 |
|---|---|---|---|---|
| slow sine | 1 Hz | 12.9 | 2.07 | **1.43** |
| slow sine | 2 Hz | 7.0 | 2.10 | **1.41** |
| slow sine | 5 Hz | 6.3 | 2.07 | **1.45** |
| slow sine | full (~20 Hz) | 4.0 | 2.06 | **1.44** |
| fast sine | 2 Hz | 19.7 | 9.1 | **4.9** |
| fast sine | 5 Hz | 27.9 | 6.0 | **4.8** |
| fast sine | full | 13.2 | 6.0 | **4.8** |

Takeaways: V1 depends heavily on the detector rate (it moves only on detections); V2/V3 hardly do (the tracker
fills the gaps), 2-6x better than V1 (most at low detector rates). V3's Kalman lead cuts the error by another
~30% (slow) / 20-45% (fast).

**Caveats -- re-run before quoting these on slides:**
- V1/V2 numbers come from the run before the last `track.py` fix (stale-reference gating, 25.7 item 4); V3 from the run
  after the Kalman fix but also before that last fix. The final code was only re-checked on 2 runs (slow sine, 1 Hz: V1
  10.8, V2 2.06 -- same as before); the full re-run was stopped. Run the command above for all motions:
  `--motion sine:20:6`, `--motion sine:30:3`, and `--rates 2,0 --motion sine:30:3 --extra "--det-extra-ms 300"`.
- Fast sine at 1 Hz and the slow-detector case (+300 ms) were broken before that fix and have no valid numbers yet.
- The simulator does pan only (`--no-tilt`), one still image, linear camera, ideal servo. Real-robot runs are needed:
  `track.py` with each variant while someone walks slowly back and forth in front of the robot (not done yet).
- The step test (target teleports 30 deg) mostly measures the deliberate "impossible jump -> wait ~1 s -> re-lock" rule.

Results: `runs/sim/*/summary.json`, per-run logs next to them (`*_gt.csv` ground truth, `*_track.csv`).

### 25.7 Bugs found and fixed today

1. **Tracker "perfect match" on flat areas** (`tracker.py`). In a flat image area (white wall, the simulator's grey) the
   normalised correlation is 0/0 and the GPU version returned score 1.000. The tracker locked onto the empty area, the
   gimbal turned to it, the area stayed there -> the gimbal ran away (to 98 deg). Now matches need texture
   (`min_std=4` grey levels). Also used by `laptop_approach.py`. CPU path: only the best match is checked (if it
   is flat, the frame counts as a miss).
2. **Kalman gate lock-out** (V3). With low process noise the filter fell behind a fast target, then rejected every
   measurement as an outlier and coasted away on a stale velocity. Fix: re-init after 3 rejections; `--kf-q`
   raised 400 -> 20000 (tuned in the simulator: higher was better for slow and fast motion).
3. **Simulator scoring bias**: the ground truth measured from the image centre (320 px), `track.py` aimed at the
   calibrated optical centre (330.6 px) through the lens model -> a constant ~2.5 deg "error" in every variant.
   Fixed with `--sim-camera`.
4. **Stale reference after a late detection** (V2 and V3). A detection 3 frames old reset the target position to where
   it was then; at 63 deg/s the fresh tracker positions were ~10 deg away and the jump gate rejected all of them. V2 stalled,
   V3 coasted away. Fix: the gate grows with the age of the reference; if the tracker agreed with the detection on that
   frame, only the template is refreshed and the newer tracker position is kept; V3 coasts at most 0.3 s.
5. **Search used frames taken while the camera was still moving** (`laptop_approach.py`). The settle wait after a
   search move was only a time estimate (0.15 s + move / 200 deg/s). Now, after that wait, the script also compares two
   consecutive frames (phase correlation on 160x120 grey, ~1 ms) and uses the frame only when the whole image moved
   less than `--steady-px 2` px. Flat images (no texture) skip the check; after `--steady-timeout 1.0` s it uses the frame
   anyway and prints `image not steady ... using it` (if that appears often, the gimbal wobbles: try
   `--gimbal-acc 50`). Simulator test with a slow servo: the old wait accepted frames still moving 8-10 px/frame; the new
   check rejected them after all 10 search moves. Not yet seen on the robot -- the `steady_px` log column will show the real
   settle behaviour.

### 25.8 Robot runs today

| Run | What | Result |
|---|---|---|
| `nodrive_1208` | camera only, "a computer mouse", robot on the desk | whole chain works at 16 Hz, tracks 0. **Locked the black power adapter** (score 0.06-0.08) instead of the mouse and called it ARRIVED (fills 55% of the frame) -- detector false positive, the known weak point. |
| `live_drive1` | driving, target a person, max 0.12 m/s | started 2.8 m away, tracked (TRACK 651 frames), stopped at **0.72 m** (closest measured 0.52 m), a few short LOST moments. **First successful approach on the robot.** |
| `live_drive2` | driving, max-speed 0.5 (capped to 0.25 by the bridge) | prompt was a person's name, which YOLO-World cannot detect -> searched the whole 65 s. This run showed the search using frames taken mid-move (fixed, 25.7 item 5). |

Logs: `runs/nodrive_1208.csv`, `runs/live_drive1.csv`, `runs/live_drive2.csv`.

Prompt tips from today: describe objects by colour + class ("a red backpack", "a red chair"); names of people do not
work; avoid small dark objects (a mouse becomes "the black power adapter").

### 25.9 Next steps

1. Re-run the simulator sweep with the final `track.py` (25.6) and update the table.
2. Robot runs of `track.py` V1/V2/V3 with a moving target (person walking slowly sideways, 2-3 m away), 3 runs each;
   compare the spread of the target around the image centre and the time it stays in view.
3. Measure the real gimbal (speed, delay, wobble) from the `steady_px` column / frame differences and set
   `--servo-dps` / `--servo-delay` in `track.py` (currently guesses).
4. Approach success rate at 2/4/6 m with the steady-frame search; then try `--max-speed 0.2`.
5. Move the Jetson out of the camera's view.
6. V4 (identity check) -- the adapter-vs-mouse lock shows why it is needed.

## 26. V4 identity check (2026-12-09, Ivan)

`track.py --variant v4` = V3 + a CLIP identity check. Branch `v4-identity`.

How it works:
- The detector thread also embeds each detection crop with CLIP ViT-B/32 (`TextDetector(identity=True).embed()`), at
  most `--id-max-cands 6` per frame. Cost on the laptop CPU: ~50 ms per detection (`id_ms`), so `det_ms` roughly
  doubles (56 -> 110 ms). Not measured on the Jetson yet (the colour check there was ~57 ms for 4 boxes on the GPU).
- First lock: same rule as V3 (most confident detection >= `--acquire-conf`). The **anchor** embedding is taken once the
  target is within `--id-anchor-deg 10` of the image centre (or the most centred one after `--id-anchor-s 3`); the
  console prints `template taken X deg off-centre, Y s after the lock`. Until then there is no identity check; LOST
  before that starts over. (At the edge of the 100 deg lens the crop is distorted, see 26.3.)
  Later detections that match the anchor at >= `--id-update-thr 0.90` join a small gallery (every 0.5 s at most,
  `--id-gallery 8`) to follow pose/light changes. New entries are compared with the anchor, not the gallery, so the
  template cannot drift step by step onto a look-alike (that happened in a first test with a gallery-wide check).
- While locked: a detection inside the association gate is used only if its similarity to the gallery is >=
  `--id-track-thr 0.75`; otherwise it is counted in `id_rej` and ignored (the tracker keeps going).
- After LOST the template is kept. Re-acquisition only takes candidates with similarity >= `--id-thr 0.85`, ranked by
  similarity + `--id-text-w 0.5` x CLIP text similarity; detector score >= `--id-reacq-conf 0.10` is enough because
  identity is checked. The console prints `RE-ACQUIRED (template sim ...)`.
- Key `f` (window or `view.py`) forgets the template and drops the lock, for a wrong first lock.
- New log columns: `id_sim` (similarity of the used detection), `id_txt` (its CLIP text similarity), `id_rej`
  (candidates rejected by identity on this frame), `id_ms`.

Simulator: `replay_bridge.py --swap A:B:IDX` shows frame IDX of the sequence as the world between A and B s
(e.g. the scene with the target painted out, look-alikes still there).

### 26.1 First numbers (laptop CPU, ultralytics `bus.jpg`, prompt "a person", 4 people)

CLIP image similarity, same person under box jitter (+-5% shift, +-10% size): **0.87-0.99**. Different people:
**0.54-0.83**. Text similarity is flat (0.21-0.23 for all four), as expected for a bare noun -- it only helps for
prompts with attributes. The thresholds above come from this one image: **tune them on the recordings**
(different views of the same object will score lower than box jitter).

Look-alike test (`--swap 6:14:1`: 0-6 s full scene, 6-14 s target painted out, 14-24 s target back; servo model
matched in sim and `track.py`, 150 deg/s):

| Segment | V3 | V4 |
|---|---|---|
| 0-6 s, target visible | locks target, mean error 3.1 deg | locks target, 4.2 deg |
| 6-14 s, target gone | **re-locks a look-alike** (person 2, ~20 deg away) | LOST, 120 look-alike candidates rejected, holds |
| 14-24 s, target back | stays on the look-alike, **22.2 deg** | `RE-ACQUIRED (template sim 1.00)`, **0.5 deg** |

Caveat: a still image, so the template match on return is trivially perfect (same pixels).

Regression check, target moving (`eval/sim_track.py --variants v3,v4 --rates 0,2 --motion sine:20:6 --seq <bus
scene> --target-u 117 --duration 20`, laptop CPU): CLIP makes detections ~50 ms older, the Kalman delay
compensation absorbs it -- no loss in pointing accuracy:

| Detector | V3 MAE / p90 (deg) | V4 MAE / p90 (deg) | det age V3 / V4 (ms) |
|---|---|---|---|
| full rate | 1.35 / 2.14 | 1.35 / 2.15 | 109 / 161 |
| 2 Hz | 1.37 / 2.11 | 1.35 / 2.12 | 109 / 161 |

### 26.2 Next steps for V4

1. Tune `--id-thr` / `--id-track-thr` / `--id-update-thr` on the recordings with look-alikes (S-scenarios with
   distractors): per sequence, embed the GT box of the target and all other detections, plot same-object vs.
   other-object similarity, pick thresholds (an `eval/` script).
2. Robot run: two people with similar clothes, one is the target; target walks out of view and back in while the
   other stays. Compare V3 vs V4 wrong-lock rate.
3. Measure `id_ms` on the Jetson; if too slow, embed only candidates inside the gate when locked.
4. The template tracker has no identity check: if it slides onto a look-alike, V4 only recovers after the detector
   stops confirming it (`--trk-max-s`) and LOST. A faster fix: drop the tracker when `id_rej` stays > 0 while the
   tracker is the only source.

### 26.3 First robot runs of track.py V2-V4: gimbal runaway, fixed (2026-12-09)

`track.py` V2/V3/V4 had never run on the robot. First V4 run: the gimbal swung to +-180 deg pan / 90 deg tilt
again and again (log `runs/track_log.csv` on the Jetson). Not the identity check -- the V2/V3 control loop.

Cause: the servo model (`--servo-dps 200 --servo-delay 0.05`, guesses) ran far ahead of the real gimbal. The target
bearing = model angle + angle in the image, so when the model is ahead, the target seems to move along with the
gimbal -> the command chases it -> positive feedback.

Measured with `gimbal_probe.py` (new; gimbal only, phase correlation of consecutive frames, 40 deg steps; log
`runs/gimbal_probe_acc0.csv` on the Jetson): the image starts moving **0.20-0.25 s after the header echo**, mean
speed **71-92 deg/s** (peak 117-135). Sending small steps every frame is barely slower than one big command.

Robot runs, V4, prompt "a black backpack" (static, scores 0.31-0.44), gimbal started 35 deg off (`/tmp/run_offset.sh`
on the Jetson), 20 s each, logs `runs/v4_bp_*.csv` on the Jetson:

| Settings | cmd_pan sd after 5 s | cmd_tilt sd | locked |
|---|---|---|---|
| old defaults (first run) | runaway to +-180 | runaway | 0.65 |
| servo 90 deg/s, 0.22 s | 13.9 (up to 145) | 7.0 | 0.10 |
| + `--max-step 4` (80 deg/s, below the servo) | 12.1 | 16.6 | 0.84 |
| + `--kp 0.2` | **1.6** | **0.8** | **1.00** |

These are the new defaults in `track.py`. The simulator numbers in 25.6 used kp 0.5 / max-step 15 / servo 200: re-run
the sweep with `eval/sim_track.py --servo-dps 90 --servo-delay 0.22` to match the robot. Not yet tested: moving
target, V2/V3 on the robot with the new defaults.

V4 finding: CLIP similarity of the same static backpack to its template was only **0.76-0.84**, because the anchor
was taken at the first lock, when the backpack was 35 deg off-centre (edge of the 100 deg lens, distorted). Since new
gallery entries must match the anchor at >= 0.90, the gallery never grew. One re-acquisition passed at 0.86, just
over `--id-thr 0.85`. Fix to do: take the anchor once the target is near the image centre (or the best detection
in the first ~2 s), and re-tune the thresholds on real data.

**Fixed the same day** (`--id-anchor-deg 10`, `--id-anchor-s 3`): same robot scenario, the template was taken 3.7 deg
off-centre 1.0 s after the lock; similarity of the backpack to its template **0.85-0.99, median 0.97** (before:
0.76-0.84, median 0.81), 0 detections of it rejected (before: 9); tracking unchanged (pan sd 1.5 deg, locked 100%).
The simulator look-alike test still passes (template at 8.7 deg off-centre, 142 look-alikes rejected, re-acquired).

### 26.4 Recorded robot tests: `run_test.sh` + `eval/score_track.py`

One command per test, on the Jetson (`cd ~/ugv`, Pi bridge running; gimbal only):
```
./run_test.sh <name> --prompt "a person" [--variant v4] [--duration 30] [--offset 35] [--scenario walk_sideways] \
              [--scene lab1] [--notes "..."] [-- extra track.py args]
venv/bin/python eval/score_track.py rec/<name> [rec/<other> ...]      # one row per run, markdown table
```
It runs `track.py` and `record.py` on the same stream; `rec/<name>/` gets every camera frame (replayable offline with
`replay_bridge.py --seq rec/<name>`), `track.csv`, `track_stdout.txt` (LOCK / LOST / RE-ACQUIRED) and `test.json`
(prompt, variant, scenario, args, code version: git commit, or file hashes on the Jetson, whose `~/ugv` is not a git
checkout). `--offset DEG` turns the gimbal first, so a static target starts off-centre (settle test, needs nobody).
Copy a test to the laptop: `scp -r jetson:ugv/rec/<name> rec/`.

`score_track.py` without labels: time to first lock, locked / tracked share, settle time (within 5 deg for 1 s), pointing
error of the tracked box after settling (mean, p90), command std (wobble), losses + recovery time, RUNAWAY flag,
V4 rejections / template similarity, latencies. With labels (`rec/<name>/gt.json` or `eval/gt.json`, keys
`<name>/<frame:06d>.jpg`, format of `eval/make_gt.py`): correct / wrong / missed share -- needed for wrong-lock tests.

Test set to record (S = scenario name for `--scenario`):

| S | Setup | People | Measures |
|---|---|---|---|
| `static_offset` | still object, `--offset 35` | none | settle, wobble |
| `walk_sideways` | person walks slowly sideways 2-3 m away, back and forth | 1 | following error, tracked share |
| `leave_return` | target walks out of view and back, a similar-looking person stays | 2 | wrong locks, re-acquisition (labels) |
| `crossing` | look-alike walks between camera and target | 2 | V4 keeps the lock (labels) |
| `low_light` | `walk_sideways` with the lights dimmed | 1 | robustness |

Scores of today's logs (`eval/score_track.py` on the 26.3 runs + `rec/bp_static_01`):

| run | locked | settle s | err mean | err p90 | sd pan | sd tilt | lost |
|---|---|---|---|---|---|---|---|
| first V4 run, old defaults | 0.66 | - | 29.6 | 46.5 | 83.2 | 37.1 | 16 (RUNAWAY) |
| servo 90 / 0.22 | 0.31 | - | 28.6 | 44.4 | 53.4 | 14.6 | 1 |
| + max-step 4 | 0.88 | - | 15.0 | 28.9 | 12.5 | 16.1 | 1 |
| + kp 0.2 | 1.00 | 2.5 | 1.3 | 1.9 | 1.65 | 0.86 | 0 |
| + centred template | 1.00 | 5.05 | 1.3 | 2.4 | 1.54 | 0.66 | 0 |
| `rec/bp_static_01` (run_test.sh) | 1.00 | 4.05 | 1.16 | 2.09 | 1.38 | 0.34 | 0 |

Settle time varies between runs (2.5-5 s; the start bearing differed by ~12 deg): repeat each test 3x before comparing.

### 26.5 Walk tests and the V4 identity fix (2026-12-10)

Recorded with `run_test.sh` (prompt "a person"): `walk_01` one person walks ~175 deg around the robot; `walk_02` two
people, one leaves and comes back; `walk_03` a second person crosses in front of the target. `c` was pressed in
walk_01 (21 s) and walk_03 (start) -- `c` = re-centre AND pause; use SPACE / q during tests.

Live (gimbal active): walk_01 pan error mean 2.8 / p90 5.8 deg at up to 35 deg/s; walk_02 2.0 / 3.9 deg.
walk_03 showed the V4 weakness: in the crossing the tracker and the detections slid onto the man in front, who
scored 0.80-0.98 against the target's template (target 0.84-0.99) -- one CLIP similarity does not tell two people in
the same room apart, and the same person turning / coming close drops as much (0.93 -> 0.86) as a swap (0.96 -> 0.88).

Fix (`track.py`, V4): among detections in the gate the best template match wins; a running CLIP similarity (EMA) is
compared with the target's own typical level (`--id-margin 0.07`), and a drop counts as "ID LOST" only if the torso
colour (HSV histogram, `torso_hist`) also stops matching the target's recent colour (`--id-colour-thr 0.35`;
same person vs 0.5 s earlier median 0.72-0.98, other people 0.01-0.24). Re-acquisition needs CLIP >= typical -
margin, a matching torso colour when visible, and `--id-confirm 2` detections in a row.

Offline evaluation: `eval/replay_eval.sh` replays recordings through `track.py` on the Jetson (GPU timing like the
robot; `replay_bridge.py --orig` sends the recorded frame ids + gimbal angles, so labels match and the gimbal model
sees what the robot did), then scores with `eval/gt_walks.json` (target box every 10th frame, checked by eye,
138 frames). Logs on the Jetson: `runs/replay/<tag>/`.

| Version (replays, 2-3 repeats each) | walk_03 correct / wrong | walk_01 correct / wrong | walk_01 false ID LOST per run |
|---|---|---|---|
| before (commit 0392aaa + logging fix) | 55% / **35%** | 72% / 1% | 0 |
| CLIP running similarity only, margin 0.05 / 0.07 / 0.09 | 74 / 5, 73 / 8, 74 / 14% | 61 / 0, 69 / 0, 69 / 4% | 4, 6-7, 2 |
| **+ torso colour (final)** | **99% / 0%** | 70% / 1% | 0.7 |

walk_02: with "a person" the replay's first lock is sometimes the other man, so it is scored as "stays on the person it
locked first": final version 3/3 runs, the target re-acquired when he came back. (The CLIP-only version re-acquired the
look-alike in 2/3 runs -- hence the colour check on re-acquisition.)

Still open: after the target walks out of the image, the template tracker clings to the background at the edge for
up to `--trk-max-s 3` s before LOST (walk_02, also V2/V3). Prompts with two people: describe the target ("a person in a
black t-shirt"), otherwise the first lock is whoever the detector likes best.

### 26.6 V1-V4 comparison: robot static test + simulator with the real servo (2026-12-10)

Run unattended on the Jetson (`runs/agenda_1210.sh`, log `runs/agenda_1210.log`). Pi had rebooted: bridge restarted and
clock set by hand (25.2).

**Robot, static target** (metal bottle ~2 m across the table, prompt "a vacuum flask" -- the only wording that found it;
`--imgsz 1280` because at 640 the tape roll in front scored 0.38 vs the bottle 0.12; start 35 deg off, alternating
+-35, variants interleaved per repeat, 5 repeats, 20 s each; `rec/bottle_v*_r*`, `runs/bottle_1210_score.md`):

| Variant | settled | settle s median (range) | err mean / p90 deg | cmd sd pan / tilt deg | failed |
|---|---|---|---|---|---|
| V1 | 5/5 | 2.0 (1.2-5.2) | 1.31 / 2.94 | 1.01 / 1.40 | 0 |
| V2 | 5/5 | **1.0 (0.9-1.1)** | **0.83 / 1.47** | **0.58 / 0.13** | 0 |
| V3 | 5/5 | 2.9 (1.1-4.8) | 0.87 / 1.65 | 1.45 / 0.78 | 0 |
| V4 | 4/5 | 1.9 (1.6-10.7) | 0.94 / 1.73 | 0.98 / 0.75 | 1 |

Static target: V2 best; the V3/V4 velocity lead adds some wobble on a target that does not move.
V4 failure (`bottle_v4_r4`): the template tracker found no texture on the ~20 px bottle, so control ran on 5 Hz
detections 200 ms old and overshot (-35 -> +17 -> -29 deg); after LOST the bottle sat 27 deg off-centre and scored below
the re-acquisition bar against the centred template (wide-lens distortion, see 26.3) -> held still for 17 s.

**Simulator** (`eval/sim_track.py --variants v1,v2,v3,v4 --servo-dps 90 --servo-delay 0.22`, new defaults kp 0.2,
max-step 4; `runs/sim/*_servo90_1210/`), mean absolute pointing error, deg:

| Motion | Detector | V1 | V2 | V3 | V4 |
|---|---|---|---|---|---|
| sine 20 deg / 6 s (<= 21 deg/s) | 1 / 2 / 5 / full Hz | 13.1 / 9.7 / 7.1 / 3.9 | 6.4 / 6.4 / 6.4 / 6.4 | 2.2 / 2.3 / 2.2 / 2.2 | 2.2 / 2.3 / 2.2 / 2.2 |
| sine 30 deg / 3 s (<= 63 deg/s) | 1 / 2 / 5 / full Hz | 28.8 / 44.0 / 42.1 / 38.2 | 18.1 / 18.3 / 18.2 / 18.0 | 11.5 / 11.6 / 11.2 / 10.8 | 11.4 / 11.3 / 11.1 / 10.9 |
| same, detector +300 ms | 2 / full Hz | 36.3 / 36.3 | 18.2 / 18.3 | 11.7 / 11.9 | 11.5 / 11.7 |

Moving target: V3/V4 1.6-3x better than V2 and 2-6x better than V1, insensitive to detector rate and +300 ms latency;
V4 = V3 (identity check costs ~50 ms detection age, no accuracy). These replace 25.6 (that simulated a 200 deg/s servo
with kp 0.5 / max-step 15). The new gentle gains cost V2 on moving targets (6.4 vs 2.1 deg) -- V3/V4 compensate with
the velocity feedforward. The fast sine is beyond the hardware (servo ~90 deg/s, command cap 80 deg/s).

`eval/score_track.py` fix: frames without a box are neutral in the settle window (V1 logs a box only on detection frames,
its settle time was never found before).

Open: (1) V4 re-acquisition at the image edge -- e.g. after LOST turn toward the best candidate and check identity once
it is centred; (2) V3/V4 overshoot when the tracker cannot follow a small object (detections only); (3) V2 gain for
moving targets.

### 26.7 V4 template from sharp frames (2026-12-10)

`bottle_v4_r4` (26.6) was not wide-lens distortion as first assumed: frame by frame, the template had been taken from a
**motion-blurred** frame while the gimbal swung (detector score 0.14), so every sharp view of the bottle scored below the
re-acquisition bar. Now the anchor is taken only from frames whose whole image moved < `--id-sharp-px 3` since the
previous frame (phase correlation of 160x120 grey, ~1 ms; measured in the image -- the servo model trails the real
gimbal by ~0.22 s, a model-speed rule still let a blurred template through) and with detector score >= `--acquire-conf`.
Gallery entries keep the old rule (>= 0.90 to the anchor), so following a walking person still updates the gallery.

| Check | before | after |
|---|---|---|
| live bottle, start +-35 deg, V4 x5 (`rec/bottle_v4fix3_r*`) | 4/5 held, one 17 s stall | **5/5 held, template sim 0.91-0.97, 0 rejections** |
| replay walk_01 correct / wrong | 70% / 1% | **76% / 2%** |
| replay walk_03 correct / wrong | 99% / 0% | 99% / 0% |
| replay walk_02 | stays on the first-locked man | same |

Also added, **off by default**: "look closer" (`--id-look-thr 0.75` to enable) -- after LOST, an off-centre candidate that
nearly matches is centred and re-checked, a failed check turns back and blocks that direction for 8 s. Meant for the real
but smaller edge effect (backpack 35 deg off: 0.76-0.84 vs a centred template). Not triggered in any live run yet; in
replays (where the camera cannot turn) it turned toward the other people, so test it live before enabling.

### 26.8 Re-recorded walks, colour-reference fix (2026-12-12)

Recorded with `run_test.sh`, V4 only: `walk_side_v4_01` (prompt "a person", one walker), `leave_v4_01` ("a person" --
the robot locked the man who stayed, so it became a look-alike-passes test), `cross_v4_01` ("a person in black", a man
in a light shirt crosses in front 3x). Labels added to `eval/gt_walks.json` (every 10th frame, checked by eye).

Live: walk_side 98% correct / 0% wrong (pan error mean 3.1, p90 6.1 deg while following from -40 to +63 deg); leave
100% / 0% (the other man walked right in front at 22 s, no switch); **cross 51% / 44%**: held the target through two
crossings, switched on the third (16.5 s). Mechanism (from the log): while the light-shirt man covered the target the
colour match fell to 0.54 and 0.38 -- above the 0.35 veto -- and those mixed crops were blended into the reference colour;
a few updates later the reference matched the light shirt (0.85-0.98) and the colour check approved the switch. Fix:
the reference colour follows a detection only if colour >= `--id-colour-update 0.7` AND CLIP is at the target's usual
level, blended at 10% instead of 30%.

Replays (2 repeats each; correct / wrong):

| Recording | before the fix | fix, margin 0.07 (default) | fix, margin 0.05 |
|---|---|---|---|
| walk_side_v4_01 | 92 / 0 | 91 / 1 | 92 / 0 |
| cross_v4_01 | 79 / 13 | 77 / 13 | 83 / 10 |
| walk_01 | ~75 / 1 (26.7) | 72 / 0 | 63 / 0 |
| walk_03 | 99 / 0 | 99 / 0 | 99 / 0 |
| walk_02, leave_v4_01 | no switch after the template | same | same |

Caveat: the live crossing switch does not reproduce in the replay even with the old code (the recorded camera already
followed the wrong man, the replay's first lock differs), so the fix rests on the logged mechanism, not on a replay win.
Margin stays 0.07 (0.05 costs walk_01 ~10 points). With "a person" and two people side by side the first lock is a coin
toss -- name the target ("a person in black").

### 26.9 Driving: `track.py --drive` with V1-V4 (2026-12-12)

`track.py --drive` (any variant) makes the chassis follow the target: turn so the target's pan goes to 0, drive until its
base on the floor is `--follow-dist` (1.0 m) away (ground-plane distance from the box's bottom edge, `--cam-height`), box
height >= 85% = safety stop. Drives only while locked on a fresh measurement; stops on LOST / ID LOST / pause; SPACE pauses
(tracks stop), c stops + re-centres, q quits; the bridge caps 0.25 m/s and stops the tracks if commands stop for 1.5 s.
`--max-speed` default 0.25 (= the bridge cap). Log columns `drive_l`, `drive_r`, `dist_m`. `run_live_set.sh` runs one
scenario with V1-V4 in a row (Enter between runs).

Live runs, one person walking around incl. sideways (`rec/drive_v*_01`, `_02`):

| Version | run 1 (laptop_approach turning: 0.002 / 0.035, stop beyond 12 deg) forward / turn in place | run 2 (0.004 / 0.08, arcs) |
|---|---|---|
| V1 | 62% / 35% | 89% / 3% |
| V2 | 61% / 38% | 88% / 11% |
| V3 | 70% / 30% | 79% / 3% |
| V4 | 75% / 24% | 47% / 0% (stood 53%: lost the person, below) |

Run 1 stopped to turn whenever the person was > 12 deg off and turned at most ~20 deg/s; now `--k-turn 0.004`,
`--max-turn 0.08` (~45 deg/s), forward speed fades out toward `--align-deg 40` (drives in arcs) and is reduced so forward +
turn stays within the bridge cap. V3/V4 needed less turning in place in run 1 (their prediction keeps the target nearer
the centre).

`drive_v4_02`: V4 dropped the person (ID LOST) when he walked far away -- a ~100 px box gave a torso patch of mostly
background, the colour "changed" -- and the frozen reference colour then blocked re-locking for 18 s. Fix: colour only from
boxes >= `--id-colour-min-px 120`; the reference counts only if updated within `--id-colour-fresh 5` s (a stale or
missing one neither confirms ID LOST nor blocks re-acquisition; CLIP + 2 confirmations decide). Replays: walks unchanged
within noise (walk_03 99/0, walk_side 93/0, cross 65-80 / 11-22), drive recordings locked 84-100% with either version; the
live loss does not reproduce in the replay (recorded camera stopped following), so it needs a live V4 drive to confirm.
Also fixed: `eval/replay_eval.sh` exited silently with REPEAT=1.

**Swinging and search (4-min free play run, V4 `--drive`, no recording).** After ~90 s the chassis and camera swung
left-right +-40-50 deg with a 2.5-3 s period and kept doing so. Cross-correlating the turn command with the target-pan rate
(play log + `drive_v*_02`) gives a body-turn -> image delay of **0.75 s** at **~550 deg/s per m/s** track difference.
With `--k-turn 0.004` the loop gain is 2.2 /s, gain x delay = 1.65 > pi/2: past the stability limit, so one fast turn
starts a limit cycle that `--max-turn` only bounds (a 0.75 s-delay simulation, `yawsim`, reproduces it). Fix: a Smith
predictor -- the turn is computed on the target pan minus the body turn sent in the last `--turn-pred 0.6` s
(`--turn-dps 550`). In the simulation it settles a 40 deg step in ~1.6 s without overshoot for plant delays 0.5-0.75 s
and gains 450-650; not yet confirmed live.
On LOST the tracker used to hold still. Now it searches for `--search-s 12` s in the direction the target went (sign of
its last pan velocity, else of its last pan): with `--drive` the chassis turns at `--search-turn 0.04` (~22 deg/s) and the
gimbal looks `--search-pan 40` deg ahead; gimbal-only it sweeps at `--search-dps 30` between +-`--search-range 90`.
Gimbal simulator (`replay_bridge.py --sim --hide`): LOST -> search -> re-acquired, V3 and V4.
Two more play runs (V4 `--drive`, 4 min + 1 min): most losses were **ID LOST**, not LOST -- the torso colour fell from
0.95 to ~0.1 within 2 s (turning round / light) and CLIP to 0.80 -- after which the one person in view (Ivan) scored
0.80-0.83 against the 0.85 re-acquisition bar and was rejected for 13-22 s, standing still. Now: the search also starts
after ID LOST if not re-acquired within `--search-idlost-wait 2` s, and the bar sinks `--id-relax 0.01`/s while lost
(to `--id-thr-min 0.78`). Replays (REPEAT=2, relax off vs on): walk_01 correct 69/47 -> 64/73%, walk_03 / walk_side /
cross unchanged; the bad repeats (walk_02_1, leave_1) come from the first lock landing on the other man (walk_02, no
loss at all) or from re-locks that scored >= 0.86 and passed the old bar too (leave) -- not from the lower bar.

### 26.10 Prompt study (`eval/prompt_study.py`, 2026-12-12)

Which wording makes YOLO-World pick the right person? 276 labelled walk frames (`eval/gt_walks.json`, target = Ivan in
a black jacket; another man in a grey t-shirt, other people, a dark coat on a rack), yolov8s-worldv2 at 640, as
track.py. Results in `eval/prompt_results.json`:

| prompt | recall | 1st lock right / wrong | wrong, >= 2 people | false lock, target absent | target ahead of others | CLIP text: target higher |
|---|---|---|---|---|---|---|
| a person | 100 | 74 / 26 | 34 | 80 | 73 | 57 |
| a man | 84 | 47 / 29 | 37 | 10 | 57 | 62 |
| a person in black | 100 | 69 / 30 | 38 | 50 | 68 | 44 |
| a person in a black t-shirt | 77 | 64 / 15 | 20 | 20 | 72 | 63 |
| a person in a black jacket | 71 | 59 / 5 | 7 | 20 | 74 | 39 |
| a person in a grey t-shirt (the OTHER man's look) | 68 | 59 / 4 | 5 | 10 | 75 | 69 |
| a pedestrian | 43 | 14 / 2 | 2 | 0 | 76 | 63 |

(%; "target ahead" = frames where the target and something else are both detected down to conf 0.01, % with the target
scoring higher -- independent of the confidence scale; CLIP = V4's `--id-text-w` term, target crop vs the other person's.)

- **Neither YOLO-World nor CLIP reads the clothes here.** The control prompt describing the other man picks the target
  as often as the one describing the target (75 vs 74% ahead; CLIP 69 vs 39%). The target wins ~3 of 4 frames with
  any person prompt because he is nearer / bigger / more central.
- **Attribute prompts only lower all scores.** Fewer wrong boxes pass the 0.15 lock threshold (26 -> 5% wrong) but the
  target is lost as well (recall 100 -> 71%) -- that is more LOST events while following, not better identity.
- "a person in black" also fires on the dark coat (false lock 50% of the frames without the target).
- Recommendation: prompt **"a person"** (all frames, highest confidence) and let V4's image template keep the identity
  -- with the attribute prompts used in the play runs ("a person in a black t-shirt", recall 77%) the detector missed
  the target in ~1 frame in 4. Limits: one target, one scene, 276 frames, 10 without the target.

## 27. Final state (2026-12-12)

What the project delivers (details in 25-26):
- **V1-V4 in one script** (`track.py --variant v1|v2|v3|v4`) on the Jetson Orin on the robot: detector 32 ms (GPU),
  capture -> command 43 ms median.
- **Static target, robot** (26.6, 5 runs each): V2 settles in 1.0 s with 0.83 deg error; V1 2.0 s / 1.31 deg; V3 2.9 s /
  0.87 deg; V4 (after 26.7) 5/5 held, template sim 0.91-0.97.
- **Moving target, simulator with the measured servo** (26.6): V3/V4 2.2 deg (slow) / 11 deg (fast) at any detector
  rate and with +300 ms latency; V2 6.4 / 18; V1 3.9-13 / 29-44, strongly rate-dependent.
- **Look-alikes, V4** (26.5-26.8): replayed crossing 55% -> 99% correct on walk_03; live: walk_side 98%, leave 100%,
  cross 51% (failure analysed and fixed, 26.8).
- **Gimbal runaway fixed** with the measured servo model (0.22 s, 90 deg/s) and gentler gains (26.3).
- **Driving** (`track.py --drive`, 26.9): the robot follows a person with any of V1-V4; with the faster arc steering it
  drove 79-89% of the time and turned in place only 3-11% (was 24-38%). Steering now predicts the 0.75 s body-turn delay
  (no left-right swing in simulation; the next free-play run looked fine to the operator, not measured) and LOST / ID LOST
  start a 12 s search toward where the target went. The bridge cap can be raised to 0.5 m/s (`robot_bridge.py
  --max-speed 0.5`, then `track.py --max-speed 0.4 --slow-dist 1.5`); not measured.
- **Prompt study** (26.10): YOLO-World and CLIP text do not read clothing; "a person" + V4's image template is the
  recommended setup.
- **Test tooling**: `run_test.sh` (recorded robot test), `run_live_set.sh` (V1-V4 in a row), `eval/score_track.py`,
  `eval/replay_eval.sh` + labels (`eval/gt_walks.json`), `eval/prompt_study.py`, `gimbal_probe.py`, simulator `--swap` /
  `--hide`; Jetson benchmarks in `tools/`.

Not done / known limits: V4's colour fix for far targets (26.9) confirmed in one live run only (`drive_v4_03`: no loss
at the start, locked 25.5 of 30 s, one ID LOST near the end); V1-V3 were not run on the
crossing / leave scenarios on the robot (only V4; all four in the driving runs); after the target
leaves the image the template tracker clings to the background for up to 3 s (`--trk-max-s`); V3/V4 overshoot when the
tracker cannot follow a small object; "look closer" (V4, opt-in) never tested live; prompt study (26.10) only on one
person target in one scene -- wording does not select the person, "a person" + V4 is the recommended setup.
