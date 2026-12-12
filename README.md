# Text-guided target tracking with a pan-tilt camera under slow open-vocabulary detection

A Waveshare UGV Beast keeps its pan-tilt camera locked on one object described by text ("a red backpack",
"a person") and, optionally, drives after it. The detector is open-vocabulary (YOLO-World), so the target is changed
by typing a sentence, without training data. The core problem: the detector is slow and its results arrive late
(30-100 ms per frame plus transport, at most a few Hz on weak hardware), the gimbal servo lags another 0.2 s, and the
detector only knows the class, not which of two similar objects is the target. The project builds fast components
around the detector and measures what each one adds (V1-V4).

Team: Arsen Botsko, Ivan Zarytskyi, Zakhar Veresniuk (UCU, AI course 2026). Proposal:
`Proposal_Veresniuk_Botsko_Zarytskyi-1.pdf`.

## Pipeline

```mermaid
flowchart LR
  subgraph Robot["UGV Beast"]
    CAM[USB camera 640x480, 20 fps] --> BR[robot_bridge.py on the Pi<br/>timestamp at capture, JPEG,<br/>speed cap + stop watchdog]
    BR -- UART JSON T:133 / T:1 --> ESP[ESP32<br/>gimbal + tracks]
    subgraph Jetson["Jetson Orin (on the robot)"]
      DET[detector thread<br/>YOLO-World s, text prompt<br/>+ CLIP crop embeddings V4] --> CTRL[track.py fast loop, every frame<br/>template tracker V2+, Kalman + delay<br/>compensation V3+, identity V4,<br/>gimbal PID, chassis follow]
    end
  end
  BR -- ZeroMQ 5555, cable<br/>frame + header --> DET
  BR --> CTRL
  CTRL -- ZeroMQ 5556<br/>pan/tilt, L/R --> BR
  CTRL -- 5560 annotated video --> VIEW[laptop: view.py<br/>video + keys]
```

End-to-end: detector 32 ms on the Jetson GPU (102 ms on a laptop CPU); capture -> command at the Pi 43 ms median,
53 ms p95.

## Variants (`track.py --variant v1|v2|v3|v4`, all in one script, same detector and log format)

| Variant | What it adds |
|---|---|
| V1 | baseline: each detection moves the gimbal by gain x error, with settle gating (wait until the servo has arrived) |
| V2 | detector in its own thread; template tracker (GPU) on every frame between detections; PID every frame |
| V3 | constant-velocity Kalman filter per axis with delay compensation: a late detection is applied at its capture time and the newer tracker measurements are replayed; velocity feedforward |
| V4 | V3 + identity: CLIP image template of the locked object (taken from a sharp, centred frame) + torso colour; rejects look-alikes while locked (ID LOST) and re-acquires only the same object |

Shared: a measured servo model (image moves 0.22 s after the command, ~90 deg/s), jump gate against impossible
measurements, search after a loss (gimbal sweep, or chassis turn with `--drive`) toward where the target went.

`--drive` (any variant): the chassis follows the target -- turns toward it in arcs, drives until the target's base on
the floor is `--follow-dist` (1.0 m) away (ground distance from camera height + tilt + the calibrated box bottom). The
turn uses a Smith predictor for the measured 0.75 s body-turn -> image delay (without it the robot swung left-right).

## Results

**Detector choice** (laptop CPU, 298 hand-checked frames of 29 recorded sequences): YOLO-World v2 **s @640** --
102 ms, correct lock 78%; m / l / x 265-806 ms and 50-74%; 1280 input 425 ms / 59%; OWLv2 4.2 s / 41% (locks on
look-alikes); OWL-ViT 12%. Without the target in view it still reports something in 76% of frames -> the reason for V4.

**V1 baseline on the recordings** (S1 slow ... S6 low light): target in frame 92%, centring error 13.3 deg mean,
46 deg p95; 71% in frame when the target leaves and returns (S4).

**Static target on the robot** (bottle 2 m away, gimbal starts 35 deg off, 5 runs each):

| Variant | settle time median | pointing error mean / p90 | command wobble pan |
|---|---|---|---|
| V1 | 2.0 s | 1.31 / 2.94 deg | 1.01 deg |
| V2 | **1.0 s** | **0.83 / 1.47 deg** | **0.58 deg** |
| V3 | 2.9 s | 0.87 / 1.65 deg | 1.45 deg |
| V4 | 1.9 s (4/5 held; 5/5 after the sharp-template fix) | 0.94 / 1.73 deg | 0.98 deg |

**Moving target, closed-loop simulator with the measured servo** (mean pointing error, deg; detector at 1 / 2 / 5 Hz /
full rate):

| Motion | V1 | V2 | V3 | V4 |
|---|---|---|---|---|
| sine 20 deg / 6 s (<= 21 deg/s) | 13.1 / 9.7 / 7.1 / 3.9 | 6.4 at any rate | **2.2** at any rate | 2.2 |
| sine 30 deg / 3 s (<= 63 deg/s) | 28.8-44.0 | 18.0-18.3 | **10.8-11.6** | 10.9-11.4 |
| same, detector +300 ms late | 36.3 | 18.2 | 11.7 | 11.5 |

On a moving target V3/V4 are 1.6-3x better than V2 and 2-6x better than V1, and do not depend on the detector rate
or latency; V1 depends on both. On a static target V2 is best (the velocity lead adds a little wobble).

**Look-alikes (V4, people)**: replayed crossing test (a second person walks in front of the target), correct / wrong
lock share: 55 / 35% before the identity fix -> **99 / 0%** with CLIP running similarity + torso colour. Live: walking
sideways 98% correct, look-alike walks past 100%, crossing 51% (switched on the 3rd crossing; mechanism found in the
log and fixed: the reference colour no longer follows mixed crops).

**Driving**: with arc steering the robot drove forward 79-89% of the time while following a walking person (stop-and-turn
version: 61-75% forward, 24-38% turning in place).

**Prompt study** (276 labelled frames, a person among other people): attribute words ("a person in a black jacket")
do not make YOLO-World or CLIP pick the described person -- the prompt describing the *other* man picks the target as
often (75 vs 74%); they only lower all scores (recall 100 -> 71%). Recommended: "a person" + V4's image template.

Method details and limits: `eval/README.md`.

## Repository

| File | Runs on | Purpose |
|---|---|---|
| `robot_bridge.py` | Pi | camera stream with capture timestamps, command forwarding to the ESP32, latency log, track speed cap + stop watchdog |
| `track.py` | Jetson (or laptop) | V1-V4 gimbal tracking, optional `--drive`; `--headless --view-port 5560` for `view.py` |
| `detector.py` | Jetson / laptop | YOLO-World wrapper (full / tiles / ROI), CLIP crop embeddings and colour check |
| `tracker.py` | Jetson / laptop | template tracker (normalised correlation, CUDA backend) |
| `view.py` | laptop | video window + keys for a headless run (SPACE pause, `c` stop + centre, `f` forget the target, `q` quit) |
| `run_test.sh`, `run_live_set.sh` | Jetson | recorded robot test (track.py + every frame to `rec/<name>/`); V1-V4 in a row |
| `record.py`, `run_seq.sh` | laptop | recording of the S1-S6 sequences (V1 tracking + every frame) |
| `replay_bridge.py` | any | fake bridge: replay a recording (`--orig` = recorded gimbal angles), or `--sim` gimbal simulator (`--motion`, `--hide`, `--swap`) |
| `gimbal_probe.py` | Jetson | measures the real servo delay / speed from the image |
| `calibrate.py`, `calib.npz` | laptop | checkerboard calibration (fx ~ 273 px, HFOV ~ 100 deg) |
| `laptop_v1.py`, `laptop_approach.py` | laptop | first versions: V1 baseline and search-and-approach mode (midterm) |
| `eval/` | any | ground truth, detector benchmark, metrics, simulator sweep (`sim_track.py`), test scoring (`score_track.py`), replay evaluation (`replay_eval.sh`), prompt study |
| `tools/` | Jetson | detector and tracker benchmarks |
| `runs/` | -- | robot run logs and simulator results |

## Quick start

On the robot's Pi (the bridge does not start at boot):
```
pkill -f "[a]pp.py"          # the stock Waveshare app holds the serial port
nohup ~/ugv_rpi/ugv-env/bin/python ~/robot_bridge.py --serial /dev/ttyAMA0 > ~/bridge.log 2>&1 &
```
On the Jetson (venv from `requirements-jetson.txt`, weights `yolov8s-worldv2.pt` and CLIP ViT-B/32 in `weights/clip/`):
```
venv/bin/python track.py --robot 10.0.0.1 --variant v4 --prompt "a person" --headless --view-port 5560
venv/bin/python track.py --robot 10.0.0.1 --variant v4 --prompt "a person" --headless --view-port 5560 --drive
```
On the laptop: `python view.py --host <jetson address>`.

Without the robot:
```
python replay_bridge.py --seq rec/walk_03 --orig --fps 20 &
python track.py --robot 127.0.0.1 --variant v4 --prompt "a person" --start-paused --duration 30
python replay_bridge.py --seq rec/S1_seq04 --sim --world-pan 20 --hide 40:45 &      # simulated gimbal
python track.py --robot 127.0.0.1 --variant v3 --prompt "a person" --duration 40
```

Recordings (`rec/`, every camera frame) are not in git; they are on the team Google Drive and on the Jetson.
