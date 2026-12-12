# Final defense: master file for the presentation and the poster

**Text-Guided Target Tracking with a Pan-Tilt Camera under Slow Open-Vocabulary Detection**
Arsen Botsko, Ivan Zarytskyi, Zakhar Veresniuk -- UCU, AI course 2026. State: 2026-12-13.

How to use this file: everything a slide or the poster needs is here -- the story, the numbers (with their source and
caveats), the figures (`docs/figures/`, regenerate with `python docs/make_figures.py`), a slide outline (section 12) and a
poster layout (section 13). Numbers come from `HANDOVER.md` (section in brackets) and the logs in `runs/` / `rec/`.
Quote the caveats with the numbers -- several results rest on one run or on a simulator.

---

## 1. One-paragraph pitch

We type "a person" or "a red backpack"; a Waveshare UGV Beast finds the object, keeps its pan-tilt camera locked on
it and can drive after it. The detector (YOLO-World) understands any text but is slow and late, the servo lags another
0.2 s, and the detector only knows the class, not *which* of two people is the target. We built four controllers of
increasing complexity -- V1 detection-driven baseline, V2 + tracker, V3 + Kalman with delay compensation, V4 + CLIP
identity -- ran them all on a Jetson Orin on the robot (43 ms capture-to-command) and measured what each one adds:
V3/V4 keep a moving target 2-6x closer to the image centre than V1 and do not care how slow the detector is; V4's
identity check turns a crossing look-alike from 35% wrong frames into 0%.

## 2. Problem and research question (proposal)

Open-vocabulary detectors are attractive for robots (change the target by typing, no training data) but poor at
*following*: on edge hardware they run at a few Hz with a delay, while a gimbal needs a smooth signal at camera rate.
Driving the gimbal from the latest detection lags, oscillates, and loses the target on occlusion; and with several
objects of the same class the detector does not know which one is the target.

**Research question:** how well can a slow, text-conditioned detector keep a pan-tilt camera locked on one specific
object, and what do a fast tracker, motion prediction and identity verification add?

Contribution (not a new detector or tracker): how known components are combined under delay, identity verification,
and measurement of the whole closed-loop system on real hardware.

## 3. Why it is hard -- the numbers

| Difficulty | Measured |
|---|---|
| Detector is slow | YOLO-World v2 s @640: 102 ms/frame on the laptop CPU, 32 ms on the Jetson GPU [20.2, 25.4] |
| ...and late | over Wi-Fi to the laptop: 100s of ms; on the Jetson capture -> command 43 ms median, 53 ms p95 [25.4] |
| Gimbal servo lags | image starts moving 0.20-0.25 s after the command, ~90 deg/s mean, no usable angle feedback from the ESP32 [26.3] |
| Body turn lags more | chassis turn -> visible in the image after 0.75 s (~550 deg/s per m/s track difference) [26.9] |
| Wide lens, small far objects | 100 deg HFOV; a 0.4 m object is ~22 px at 5 m; correct lock falls to 27% at 20-40 px, 3% below 20 px [20.3] |
| Detector always "sees" something | target absent: still a box in 76% of frames [20.2] |
| Detector does not read attributes | "a yellow chair" boxed red chairs [21]; clothing words do not pick the person (prompt study, section 7.7) |

## 4. System

Hardware: Waveshare UGV Beast (tracked), Raspberry Pi (camera + bridge) + ESP32 (servos, motors), USB camera 640x480
@20 fps on a pan-tilt module, NVIDIA Jetson Orin 8 GB mounted on the robot (cable to the Pi), operator laptop over
Tailscale (video window + keys only).

```mermaid
flowchart LR
  CAM[camera 20 fps] --> BR[Pi: robot_bridge.py<br/>timestamp at capture<br/>speed cap, stop watchdog]
  BR -- frames + header<br/>ZeroMQ, cable --> J
  subgraph J[Jetson Orin: track.py]
    DET[detector thread<br/>YOLO-World + CLIP crops] --> FAST[fast loop, every frame:<br/>tracker - Kalman + delay comp. -<br/>identity - gimbal PID - chassis]
  end
  J -- pan/tilt, L/R --> BR --> ESP[ESP32: servos + tracks]
  J -- annotated video --> VIEW[laptop view.py]
```

Design principles (each came from a failure on the robot):
- **Timestamp at capture** on the Pi; every detection is placed in time where its frame was taken.
- **Asynchronous**: the detector runs in its own thread; the fast loop runs on every frame and never waits for it.
- **Never trust the commanded angle**: a servo model (measured: 0.22 s delay, 90 deg/s) estimates where the camera really
  pointed when a frame was taken; the target direction = that angle + the angle in the image (calibrated lens).
- **Gate impossible measurements**: a detection farther than the target can have moved is rejected.
- One script (`track.py --variant v1..v4`), same detector, threads and log format -> a fair comparison.

## 5. Methods: V1 -> V4 (+ driving)

| | What it adds | Key detail |
|---|---|---|
| **V1** baseline | gimbal moved by gain x error on each detection | settle gating: wait until the servo has arrived before using the next detection (fixed the oscillation on a still target, 2026-10-10) |
| **V2** + tracker | template tracker on every frame (GPU, normalised correlation), detector in its own thread, PID every frame | tracker needs texture (flat wall gave a "perfect" 0/0 match and ran the gimbal away) [25.7] |
| **V3** + prediction | constant-velocity Kalman per axis, **delay compensation**: a late detection is applied at its capture time and the newer tracker measurements are replayed; velocity feedforward + lead | re-init after 3 rejected measurements (no gate lock-out); coast at most 0.3 s [25.5, 25.7] |
| **V4** + identity | CLIP ViT-B/32 embedding of the locked object (anchor + gallery); while locked: best template match in the gate, running similarity vs the target's own level; **ID LOST** only if CLIP drops AND torso colour stops matching; re-acquisition: CLIP + colour + 2 confirmations | template only from **sharp, centred** frames (a motion-blurred template broke re-acquisition) [26, 26.5, 26.7, 26.8] |
| **Search** (all) | on LOST: look where the target went (last velocity / side) for 12 s | V4: also after ID LOST; re-lock bar relaxes 0.85 -> 0.78 while lost [26.9] |
| **Driving** `--drive` (extension) | chassis follows: turns in arcs, stops at 1 m (ground distance from camera height + tilt + box bottom) | Smith predictor for the 0.75 s body-turn delay (without it a 2.8 s left-right limit cycle) [26.9] |

Earlier (midterm) extension, `laptop_approach.py`: search -> strict first lock -> track -> drive up to an object, stop
at 0.45 m by ground distance; CLIP hue check against wrong colours [17, 20.4].

## 6. Data and evaluation

| Set | What | Used for |
|---|---|---|
| S1-S6 recordings (Zakhar, 2026-10-18) | 29 sequences x 20 s, 15 fps, 2 rooms: slow, fast, occlusion, target leaves, distractor, low light | V1 baseline, detector benchmark, object-size study; quick GT on 298 frames (one per 2 s, box picked among candidates) [20] |
| Robot tests `run_test.sh` | track.py + every frame recorded + test.json; static bottle x 5 per variant; walks (sideways, leave, crossing); drives | closed-loop metrics; replayable offline [26.4-26.9] |
| `eval/gt_walks.json` | target box every 10th frame of 6 walk recordings, 276 frames, checked by eye | correct / wrong / missed lock share; prompt study |
| Simulator `replay_bridge.py --sim` | a still frame in a virtual world, the camera view follows a simulated servo (measured model), the target moves on a sine; `--swap` / `--hide` for look-alikes and losses | V1-V4 x detector rate (1, 2, 5 Hz, full, +300 ms) with exact ground truth [26.6] |
| Replay evaluation `eval/replay_eval.sh` | recordings replayed through the current code on the Jetson (recorded gimbal angles) | regression tests of V4 changes; perception only (the camera cannot react) [26.5] |

Metrics: pointing error (deg, mean / p90), settle time (within 5 deg for 1 s), command wobble (sd), locked / tracked
share, correct / wrong / missed share (labels), losses and recovery time, latency per stage; driving: share forward vs
turning in place.

## 7. Results

### 7.1 Detector choice (laptop CPU, 298 frames) [20.2]

| Detector | ms/frame | correct lock | false alarm, target absent |
|---|---|---|---|
| **YOLO-World s @640 (chosen)** | **102** | **78%** | 76% |
| YOLO-World m / l / x | 265 / 551 / 806 | 74 / 50 / 57% | 56 / 36 / 48% |
| YOLO-World s @1280 | 425 | 59% | 80% |
| OWLv2 B/16 (proposal's heavier alternative) | 4179 | 41% (ranks look-alikes first) | 96% |
| OWL-ViT B/32 | 418 | 12% | 76% |

Bigger is not better here; OWLv2 is 40x slower and locks onto look-alikes (best only in low light). On the Jetson GPU
the chosen model runs at 32 ms.

### 7.2 V1 baseline on the recordings [20.1]

Target in frame 92% overall (goal >= 90% in S1-S4), but **71% when the target leaves and returns (S4)**; centring
error 13.3 deg mean / 46 deg p95; only 33% of frames near the centre with fast motion (S2).

### 7.3 Moving target: V1-V4 in the simulator with the measured servo [26.6] -- `figures/sim_moving_target.png`

Mean pointing error, deg (detector 1 / 2 / 5 Hz / full rate):

| Motion | V1 | V2 | V3 | V4 |
|---|---|---|---|---|
| sine 20 deg / 6 s (<= 21 deg/s) | 13.1 / 9.7 / 7.1 / 3.9 | 6.4 (any rate) | **2.2** (any rate) | 2.2 |
| sine 30 deg / 3 s (<= 63 deg/s) | 28.8 / 44.0 / 42.1 / 38.2 | 18.0-18.3 | **10.8-11.6** | 10.9-11.4 |
| same, detector +300 ms late | 36.3 | 18.2 | 11.7 | 11.5 |

**Message:** V1 depends on the detector rate (it only moves on detections); the tracker removes that (V2), the Kalman
lead removes the lag (V3: 1.6-3x better than V2, 2-6x better than V1); V4's identity check costs ~50 ms of detection age
but no accuracy. The fast sine exceeds the hardware (servo ~90 deg/s). *Caveat: simulator, pan only, one still image.*

### 7.4 Static target on the robot [26.6] -- `figures/robot_static_target.png`

Metal bottle ~2 m away, gimbal starts 35 deg off, 5 runs per variant:

| Variant | settled | settle time median | error mean / p90 | wobble pan |
|---|---|---|---|---|
| V1 | 5/5 | 2.0 s | 1.31 / 2.94 deg | 1.01 deg |
| V2 | 5/5 | **1.0 s** | **0.83 / 1.47 deg** | **0.58 deg** |
| V3 | 5/5 | 2.9 s | 0.87 / 1.65 deg | 1.45 deg |
| V4 | 4/5 -> **5/5** after the sharp-template fix | 1.9 s | 0.94 / 1.73 deg | 0.98 deg |

**Message:** on a still target V2 is best; the V3/V4 velocity lead adds a little wobble. All variants are sub-degree
to ~1 deg once settled.

### 7.5 Look-alikes: V4 identity [26.5, 26.8] -- `figures/identity_crossing.png`

Replayed crossing test (`walk_03`, a second person walks in front of the target), share of labelled frames:

| Version | correct | wrong |
|---|---|---|
| V4 with one CLIP similarity threshold | 55% | **35%** |
| + running similarity vs the target's own level | 73% | 8% |
| **+ torso colour (final)** | **99%** | **0%** |

Live on the robot (V4): walking sideways 98% correct / 0% wrong (following from -40 to +63 deg pan); a look-alike walks
right past the target 100% / 0%; repeated crossing 51% / 44% (held two crossings, switched on the third -> mechanism
found in the log: the reference colour had been updated with mixed crops -> fixed). In the simulator (target painted
out, look-alikes stay): V3 re-locks a look-alike and stays on it (22 deg error after the target returns), V4 rejects 120
look-alike candidates and re-acquires the target (0.5 deg) [26.1].

Why CLIP alone was not enough: the same person turning around drops as much (0.93 -> 0.86) as a swap to another person
(0.96 -> 0.88); colour + a per-target running level separate them.

### 7.6 Driving (extension) [26.9] -- `figures/driving_steering.png`, `figures/steering_delay.png`

Following a walking person, share of the run: stop-and-turn steering 61-75% forward / 24-38% turning in place ->
arc steering **79-89% forward / 3-11% turning in place** (V1-V3; one run each).

Steering instability, found from a 4-minute free-play log: the robot swung +-40-50 deg with a 2.5-3 s period. Cause:
the body turn shows up in the image 0.75 s later (cross-correlation of turn command and target-bearing rate, 5 logs);
gain x delay = 1.65 > pi/2 -> past the stability limit. Fix: a Smith predictor (turn on the bearing minus the turn already
sent but not yet visible). Simulation: settles a 40 deg turn in ~1.6 s with no overshoot for delays 0.5-0.75 s; the
next live run looked stable to the operator (not measured). Also: when the target is lost the robot turns toward where
it went (12 s search).

### 7.7 Prompt study [26.10] -- `figures/prompt_study.png`

276 labelled frames, target dressed in black among other people (one in a grey t-shirt), a dark coat on a rack:

| Prompt | target found | first lock right / wrong | locks something when the target is absent | target ranked above others |
|---|---|---|---|---|
| a person | **100%** | 74 / 26% | 80% | 73% |
| a person in black | 100% | 69 / 30% | 50% (the coat) | 68% |
| a person in a black t-shirt | 77% | 64 / 15% | 20% | 72% |
| a person in a black jacket | 71% | 59 / 5% | 20% | 74% |
| a person in a grey t-shirt (*the other man*) | 68% | 59 / 4% | 10% | **75%** |

**Message:** neither YOLO-World nor CLIP's text score reads clothing here -- the prompt describing the *other* man ranks
the target first as often as the one describing the target. Clothing words only lower all scores: fewer wrong boxes, but
the target is missed in up to 1 frame in 4. Recommended: prompt "a person" + V4's image template for identity.
Objects: describe by colour + class, avoid names ("Ivan" is not detectable) and rare words ("a vacuum flask" was the
only wording that found a metal bottle) [25.8, 26.6].

### 7.8 Platform and latency [25.4]

| | Laptop CPU (midterm) | Jetson Orin GPU (final) |
|---|---|---|
| detector | 102 ms | 32 ms |
| template tracker, medium / large box | -- | 18-20 ms GPU (34-45 ms on the Jetson CPU) |
| CLIP identity / colour check | ~50 ms per crop | ~57 ms for 4 crops |
| capture -> command | Wi-Fi, 100s of ms | **43 ms median, 53 ms p95** |

### 7.9 Midterm approach runs [20.4]

14 drive-to-object runs (laptop, Wi-Fi): 7 reached the right object, 6 of them stopped at 0.43-0.45 m by the
ground-distance rule (goal 0.45 m); each failure led to a fix (search used moving frames, lost up close, wrong object).

## 8. What went wrong and what we learned (the "story" slides)

| Symptom on the robot | Cause | Fix | Lesson |
|---|---|---|---|
| Gimbal oscillates on a still target (V1) | new detection used before the servo arrived -> error counted twice | settle gating | act only on frames you know the camera state for |
| Camera jumps 55 deg on one missed detection | bridge echoes the command at once; frames taken mid-move used for the bearing | bearing only from settled / steady frames | the echo is not the position |
| **Gimbal runaway to +-180 deg** (first V2-V4 run) | servo model guessed 200 deg/s, 0.05 s; real 90 deg/s, 0.22 s -> target seemed to move with the camera -> positive feedback | measured the servo from the image (`gimbal_probe.py`), gentler gains (kp 0.2, max step 4) | measure the plant before tuning the controller |
| V4 never re-acquires a bottle | template taken from a motion-blurred frame | template only from sharp frames (phase correlation < 3 px) | what you store as identity must be clean |
| V4 switches to a crossing person | reference colour blended with mixed crops during the occlusion | update colour only when CLIP and colour agree it is the target | slow-updating references drift onto look-alikes |
| V4 drops a far-away person, then refuses him | ~100 px box -> torso patch mostly background; frozen colour blocked re-lock 18 s | colour only from boxes >= 120 px, reference expires after 5 s | every cue needs a validity range |
| Robot swings left-right while following | 0.75 s body-turn delay x high gain past the stability limit | Smith predictor | delay, not gain, limits a closed loop |
| Robot stands still after losing the person | ID LOST excluded from search; re-lock bar 0.85 vs 0.80-0.83 for the same person turned around | search after ID LOST, bar relaxes to 0.78 while lost | identity thresholds trade wrong locks for being stuck |

## 9. Proposal vs delivered

| Proposal item | Status |
|---|---|
| Camera streaming + gimbal control from Python | done (`robot_bridge.py`, ZeroMQ) |
| Camera calibration | done (`calib.npz`, fx ~273 px, HFOV ~100 deg) |
| Latency of the whole chain | done (43 ms capture -> command on the Jetson) |
| V1 baseline on the robot | done |
| Recordings (~30 sequences, S1-S6) | 29/30 recorded |
| CVAT annotation every 5th frame | **not done**; quick GT (298 frames) + walk labels (276 frames) instead |
| V2 tracker + PID, V3 Kalman + delay compensation | done (template tracker instead of CSRT; GPU) |
| V4 CLIP re-acquisition (template + text) | done, extended with running similarity + torso colour (the proposal's plan B for "CLIP does not separate instances") |
| Closed-loop runs, 5 per scenario x variant | partly: static x5 per variant; walks / crossing live with V4 only; driving one run per variant; moving targets compared in the simulator |
| Detector-rate study (1, 2, 5, 10 fps) | done in the simulator (1, 2, 5 Hz, full, +300 ms) |
| Detector comparison (YOLO-World vs OWLv2 / OWL-ViT) | done |
| Edge: Raspberry Pi measurement | **not done** (Jetson instead) |
| Jetson (extension) | done -- the whole pipeline runs on the robot (PyTorch CUDA; TensorRT export not done) |
| Ablation, failure analysis, demo | V1-V4 is the ablation ladder; failure analysis in section 8; demo: live following |
| Out of scope in the proposal: driving | done anyway as an extension (approach mode at the midterm, person following now) |

Goal "target in frame >= 90% of the time in S1-S4 with the full system": V1 alone reaches 92% overall but 71% in S4;
V4 was not run closed-loop on the S1-S4 recordings (they were recorded with V1). Closest evidence: V4 live walking
sideways 98% correct; re-acquisition after leaving works (walk_02, leave tests).

## 10. Limitations (say them before the committee does)

- Moving-target V1-V4 comparison is from the **simulator** (pan only, one still image, linear camera); on the robot V1-V4
  were compared on a static target and in single driving runs.
- One room, mostly one target person, one labeller; small numbers of runs (1-5) per condition.
- Replays cannot reproduce failures that depend on where the camera points (e.g. the live crossing switch).
- Live crossing with V4: 51% correct before the colour fix; the fix is verified on the logged mechanism and replays,
  not in a new live crossing run.
- Steering predictor and the 0.5 m/s speed: simulation + operator impression, not measured.
- V3/V4 overshoot when the tracker cannot follow a very small object; the tracker clings to the background for up to
  3 s after the target leaves.
- No obstacle avoidance; the ground-distance rule assumes the target stands on the floor.

## 11. Future work

1. Live repeats: crossing and leave tests with V1-V4, 5 runs each; measure the steering predictor.
2. Re-identification model (person ReID embedding) instead of generic CLIP + colour.
3. TensorRT FP16 export of the detector; measure the Raspberry Pi path.
4. A tracker with its own identity check (drop it when CLIP rejects it).
5. Closed-loop evaluation on more scenes / targets; proper CVAT annotation.

## 12. Slide outline (10-12 slides, ~10 minutes)

1. **Title** -- team, one-line pitch, photo of the robot with the Jetson.
2. **Problem** -- "type what to follow"; why a slow, late, class-only detector cannot drive a camera (section 3 table,
   3-4 numbers max).
3. **System** -- pipeline diagram (section 4), Jetson on the robot, 43 ms capture -> command.
4. **Four variants** -- V1 -> V4 ladder (section 5 table, one line each), what each fixes.
5. **Detector choice** -- 7.1 table or bar: YOLO-World s @640; bigger / OWLv2 is not better.
6. **Moving target** -- `figures/sim_moving_target.png`; message: V3/V4 rate-independent, 2-6x better than V1.
7. **Static target on the robot** -- `figures/robot_static_target.png`; V2 best when nothing moves.
8. **Identity** -- `figures/identity_crossing.png` + one live frame of the crossing; 35% -> 0% wrong.
9. **Driving** -- `figures/driving_steering.png` + `figures/steering_delay.png`: arcs, and the 0.75 s delay lesson.
10. **Prompt study** -- `figures/prompt_study.png`: wording does not pick the person.
11. **Lessons / failures** -- 3-4 rows of section 8 (runaway, blurred template, colour drift, steering delay).
12. **Proposal vs delivered + limits + demo** -- section 9 in brief, section 10 in 3 bullets, then the live demo.

Demo (Jetson, robot on the floor, bridge running):
```
venv/bin/python track.py --robot 10.0.0.1 --variant v4 --prompt "a person" --headless --view-port 5560 --drive
python view.py --host <jetson>          # laptop: video; SPACE pause, c stop, f forget target, q quit
```
Show: follow a walking person -> second person crosses (V4 stays) -> walk out of view (robot searches, re-acquires).
Backup if the robot fails: replay `rec/cross_v4_01` / `rec/drive_v4_03` frames as video.

## 13. Poster layout (A1 portrait suggestion)

| Block | Content | Figure / table |
|---|---|---|
| Header | title, team, UCU logos, one-line pitch | robot photo |
| 1 Problem | 3 bullets + "why hard" numbers (detector 32-102 ms, servo 0.22 s, body 0.75 s, 76% false alarms) | -- |
| 2 System | pipeline diagram, V1-V4 ladder | section 4 diagram, section 5 table (short) |
| 3 Moving target | V1-V4 vs detector rate | `sim_moving_target.png` |
| 4 Robot results | static target; identity crossing | `robot_static_target.png`, `identity_crossing.png` |
| 5 Driving | arcs + steering delay | `driving_steering.png`, `steering_delay.png` |
| 6 Prompt study | wording does not select the person | `prompt_study.png` |
| 7 Lessons | 4 rows of section 8 | -- |
| Footer | limitations (3 bullets), future work, repo link (github.com/ivan-in-a-nutshell/ugv), references [1-7] of the proposal | QR code to the repo |

## 14. Who did what (from the proposal roles and the commit history -- confirm before the talk)

| Person | Proposal role | Delivered |
|---|---|---|
| Arsen Botsko | gimbal control, calibration, tracker + Kalman, latency, robot integration | robot bridge, approach mode (search, strict lock, ground-distance arrival), midterm robot runs and fixes, quick GT + detector benchmark + object-size study + OWL benchmark, Jetson setup on the robot, V2/V3 in `track.py`, closed-loop simulator, steady-frame search, latency measurement |
| Ivan Zarytskyi | detector experiments, prompt study, CLIP identity, re-acquisition | settle gating, camera calibration, V4 identity (CLIP template, running similarity, torso colour, sharp template, search after ID LOST), measured servo model (`gimbal_probe.py`, fixed the runaway), recorded-test harness (`run_test.sh`, `score_track.py`, `replay_eval.sh`, walk labels), V1-V4 comparison, driving in `track.py` (arc steering, turn-delay predictor), prompt study |
| Zakhar Veresniuk | recordings, annotation, evaluation, deployment | recording system (`record.py`, `run_seq.sh`), 29 S1-S6 sequences |

## 15. Where each number lives

| Result | Source |
|---|---|
| Detector benchmark, V1 baseline, object size | `eval/README.md`, `eval/results.json`, `eval/size_results.json` |
| Simulator V1-V4 | `runs/sim/*_servo90_1210/summary.json` (Jetson), HANDOVER 26.6 |
| Static robot test | `rec/bottle_v*_r*`, `runs/bottle_1210_score.md` (Jetson) |
| Walk / crossing / leave, replays | `rec/walk_*`, `rec/*_v4_01`, `eval/gt_walks.json`, `runs/replay/<tag>/` (Jetson) |
| Driving | `rec/drive_v*_0*`, `runs/play_v4_drive_1212.csv` |
| Prompt study | `eval/prompt_results.json` |
| Latency | `runs/latency/approach_nodrive_1208.csv` |
