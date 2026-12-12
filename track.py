"""
track.py -- keeps the Pan-Tilt camera on a text-described object. One script, four variants (proposal V1-V4),
same detector, threads and log format, so the comparison is fair:

  V1  gimbal driven directly by the latest detection, settle gating (the control law of laptop_v1.py).
  V2  + detector in its own thread, template tracker (tracker.py) on EVERY frame between detections,
      PID on the angle error every frame.
  V3  + Kalman filter (constant velocity, per axis) on the target bearing, with delay compensation: a late
      detection is applied at its capture time and the tracker measurements after it are replayed up to now;
      the command leads the target by the control latency (velocity feedforward).
  V4  + identity check (CLIP): the detector thread also embeds each detection crop (CLIP ViT-B/32 image features).
      After the first lock the template (anchor embedding, never replaced) is taken from a sharp, confident view --
      the whole image moved < --id-sharp-px since the previous frame (phase correlation, measured, not the servo model:
      the real gimbal trails the model by ~0.22 s) and detector score >= --acquire-conf (bottle_v4_r4, 2026-12-10: a motion-blurred
      0.14 detection became the template, later sharp views scored below the bar) -- once the target is near the image
      centre (--id-anchor-deg; at the edge the 100 deg lens distorts it: a backpack 35 deg off-centre matched its
      centred self at only 0.76-0.84), or the most centred one after --id-anchor-s. Later confident matches go into a
      small gallery (pose / light changes). One detection does not tell two people in the same room apart (walk_03,
      2026-12-09: the target scored 0.90-0.99 against its template, the look-alike 0.80-0.98), a few in a row do:
      - while locked, among the detections inside the association gate the best template match is used (not the
        nearest), and a running average (EMA, --id-ema) of the similarity of the detections the lock follows is
        compared with the target's own typical level (median of its recent similarities): more than --id-margin
        below it AND the shirt colour (HSV histogram of the torso) no longer matches the target's recent colour
        (--id-colour-thr) = the tracker slid onto a look-alike (occlusion, crossing) -> "ID LOST", lock dropped.
        CLIP alone drops as much when the same person turns or comes close (walk_01: 0.93 -> 0.86) as for a
        look-alike (walk_03: 0.96 -> 0.88); the colour vs 0.5 s earlier separates them (same person median
        0.72-0.98, other people 0.01-0.24). Torso hidden (box cut at the top, too small) = colour unknown = keep;
      - re-acquisition (after LOST / ID LOST, template kept) takes the best template + --id-text-w x text match with
        similarity >= max(--id-thr, typical level - --id-margin) and, when the torso is visible, a matching colour,
        confirmed in --id-confirm detections in a row; it may
        accept weaker detector scores (--id-reacq-conf) because identity is checked.
      - look closer (opt-in, --id-look-thr 0.75; not yet tested live): at the image edge the 100 deg lens distorts the crop, so the target can score below the bar
        against its centred template (bottle 27 deg off-centre, 2026-12-10: held still 17 s). Not locked and no
        candidate passes, but one is close (>= --id-look-thr) and > --id-look-deg off-centre: turn to it without
        locking, check it once centred with the normal rules; if it fails, turn back and ignore that direction for
        --id-look-cooldown s.
      Key f (window / view.py) forgets the template (wrong first lock).
      det_ms includes the CLIP time; id_ms logs it separately.

Angles: everything is in gimbal-command degrees (pan right +, tilt up +). The bridge echoes the COMMANDED angle in
every frame header, but the servo needs ~0.3-0.5 s to get there (and the ESP32 feedback is unusable, HANDOVER 9),
so V2/V3 estimate the real angle at capture time with a rate-limited servo model (GimbalModel). The target bearing
is then  real angle at capture + angle of the box centre in the image  -- an absolute direction, which does not
change when the gimbal moves. V1 keeps the old  commanded angle + error  with settle gating (the baseline).

  python track.py --robot 10.0.0.1 --prompt "a red backpack" --variant v3 --headless --view-port 5560
  python track.py --robot 127.0.0.1 --prompt "a dark box" --variant v2 --det-fps 2 --no-tilt   (replay_bridge --sim)

--det-fps / --det-extra-ms slow the detector down on purpose (detector-rate study: 1, 2, 5, 10 Hz, or a slower
device). Stop with Ctrl+C, q in the window / view.py, or --duration.

--drive (any variant): the chassis follows the target -- it turns so the target's pan angle goes back to 0 and drives
forward until the target's base on the floor is --follow-dist away (ground-plane distance from the box's bottom edge,
as in laptop_approach.py), with a box-height safety stop (--arrive-ratio). It drives only while locked on a fresh
measurement (V4: identity checked), stops on ID LOST / pause; SPACE pauses (stops the tracks), c stops +
re-centres, q stops and quits; the bridge caps the speed (0.25 m/s) and stops the tracks if commands stop for 1.5 s.
Body turns look like target motion to V2-V4 (turn rate capped, --max-turn 0.08 = ~45 deg/s; V3/V4 predict it best).
It drives in arcs: forward speed fades out toward --align-deg of target pan instead of stopping to turn. A body turn
shows in the image ~0.75 s later (measured), so the turn is computed on the pan the target will have once the turns
already sent have happened (--turn-pred, --turn-dps), else the chassis swings left-right (play run 2026-12-12).
Search (--search-s): on LOST the camera looks on in the direction the target went -- with --drive the chassis turns
that way and the gimbal looks ahead (--search-pan), gimbal-only it sweeps (--search-dps, --search-range) -- and holds
after --search-s. After ID LOST it starts only if the target is not re-acquired within --search-idlost-wait s.
--start-paused never moves the gimbal (offline replays of recordings, eval/replay_eval.sh).
"""
import os

os.environ.setdefault("YOLO_OFFLINE", "true")
print("[0/3] importing libraries...", flush=True)
import argparse
import csv
import json
import math
import queue
import threading
import time
from collections import deque

import cv2
import numpy as np
import zmq

ap = argparse.ArgumentParser()
ap.add_argument("--robot", required=True)
ap.add_argument("--prompt", required=True)
ap.add_argument("--variant", choices=["v1", "v2", "v3", "v4"], default="v3")
ap.add_argument("--model", default="yolov8s-worldv2.pt")
ap.add_argument("--conf", type=float, default=0.10, help="detector threshold")
ap.add_argument("--imgsz", type=int, default=640,
                help="detector input size; 1280 = frame upscaled 2x for small / far objects (~3x slower)")
ap.add_argument("--acquire-conf", type=float, default=0.15, help="score needed for a first lock")
ap.add_argument("--assoc-deg", type=float, default=12.0,
                help="once locked, a detection must be within this angle of the expected target direction")
ap.add_argument("--max-target-dps", type=float, default=90.0,
                help="fastest target motion we believe in, deg/s: the association gate grows by this times the age "
                     "of the reference position")
ap.add_argument("--coast-s", type=float, default=0.3,
                help="V3: without measurements, extrapolate the estimated velocity at most this long, then hold")
ap.add_argument("--det-fps", type=float, default=0.0, help="max detector rate, Hz (0 = as fast as it can)")
ap.add_argument("--det-extra-ms", type=float, default=0.0, help="extra detector latency, ms (simulate a slower device)")
ap.add_argument("--calib", default="calib.npz")
ap.add_argument("--hfov", type=float, default=65.0, help="used only if calib.npz is missing")
ap.add_argument("--pan-sign", type=float, default=1.0)
ap.add_argument("--tilt-sign", type=float, default=1.0)
ap.add_argument("--no-tilt", action="store_true", help="pan only (replay_bridge --sim does not simulate tilt)")
ap.add_argument("--sim-camera", action="store_true",
                help="use replay_bridge --sim's camera model (linear 273 px/rad around the image centre, no lens "
                     "distortion) instead of calib.npz, so simulator scores measure control, not model mismatch")
ap.add_argument("--deadband", type=float, default=1.0, help="deg")
ap.add_argument("--lost-s", type=float, default=1.0, help="drop the lock after this long without any measurement")
# V1
ap.add_argument("--gain", type=float, default=0.8, help="V1: fraction of the error corrected per detection")
ap.add_argument("--settle", type=float, default=0.15, help="V1: s to wait after a move")
ap.add_argument("--settle-dps", type=float, default=200.0, help="V1: + |move| / this")
ap.add_argument("--settle-timeout", type=float, default=1.5)
# servo model (V2/V3). Measured on the robot 2026-12-09 with gimbal_probe.py (40 deg steps): the image starts moving
# 0.20-0.25 s after the header echo, mean speed 71-92 deg/s, peak 117-135. The old guesses (200 deg/s, 0.05 s) made the
# model run ahead of the real camera -> target bearing pushed along the move -> gimbal ran away to +-180 (HANDOVER 26.3).
ap.add_argument("--servo-dps", type=float, default=90.0, help="gimbal speed, deg/s (measured)")
ap.add_argument("--servo-delay", type=float, default=0.22, help="s from the header echo to the image moving (measured)")
# V2/V3 tracker + PID
ap.add_argument("--trk-score", type=float, default=0.6)
ap.add_argument("--trk-max-s", type=float, default=3.0, help="trust the tracker alone at most this long after a detection")
ap.add_argument("--kp", type=float, default=0.2,
                help="per frame, fraction of the error (0.5 oscillated +-20 deg on the robot with the 0.22 s servo delay)")
ap.add_argument("--ki", type=float, default=0.5, help="1/s")
ap.add_argument("--kd", type=float, default=0.0, help="s")
ap.add_argument("--i-max", type=float, default=10.0, help="deg*s, integral clamp")
ap.add_argument("--max-step", type=float, default=4.0,
                help="max command change per frame, deg; 4 x 20 fps = 80 deg/s, below the servo speed, so the command "
                     "never runs far ahead of the real gimbal (15 = 300 deg/s did)")
# V3 Kalman
ap.add_argument("--kf-q", type=float, default=20000.0, help="process noise: target angular acceleration, (deg/s^2)^2")
ap.add_argument("--kf-r-trk", type=float, default=1.0, help="tracker measurement noise, deg^2")
ap.add_argument("--kf-r-det", type=float, default=0.5, help="detector measurement noise, deg^2")
ap.add_argument("--kf-gate", type=float, default=16.0, help="reject measurements with Mahalanobis^2 above this")
ap.add_argument("--lead", type=float, default=0.15, help="V3: command leads the target by this much, s")
ap.add_argument("--max-vel", type=float, default=120.0, help="V3: cap on the estimated target speed, deg/s")
# V4 identity, CLIP image cosine to the template. bus.jpg test: same person under box jitter 0.87-0.99, other
# people 0.54-0.83 -- TUNE on the recorded sequences
ap.add_argument("--id-thr", type=float, default=0.85,
                help="V4: re-acquisition after LOST needs at least this similarity to the template")
ap.add_argument("--id-track-thr", type=float, default=0.75,
                help="V4: while locked, a detection in the gate must be at least this similar to the template")
ap.add_argument("--id-update-thr", type=float, default=0.90,
                help="V4: detections at least this similar to the ANCHOR (first-lock embedding) are added to the "
                     "gallery, at most every 0.5 s -- against the anchor, so the gallery cannot drift step by step")
ap.add_argument("--id-gallery", type=int, default=8, help="V4: anchor + this many - 1 recent embeddings")
ap.add_argument("--id-anchor-deg", type=float, default=10.0,
                help="V4: take the template from the first detection at most this far from the image centre")
ap.add_argument("--id-anchor-s", type=float, default=3.0,
                help="V4: if the target is not centred this long after the first lock, use the most centred one")
ap.add_argument("--id-margin", type=float, default=0.07,
                help="V4: running similarity this far below the target's typical level = look-alike (ID LOST); "
                     "also lowers the re-acquisition bar to (typical - margin)")
ap.add_argument("--id-ema", type=float, default=0.3, help="V4: weight of a new detection in the running similarity")
ap.add_argument("--id-colour-update", type=float, default=0.7,
                help="V4: the target's reference colour follows a detection only if it matches at least this well AND "
                     "CLIP is at the target's usual level (cross_v4_01: updating at >= 0.35 let the reference drift onto "
                     "the man crossing in front, then the colour check approved the switch)")
ap.add_argument("--id-colour-min-px", type=int, default=120,
                help="V4: colour only from boxes at least this tall, px (drive_v4_02: a person ~100 px tall far away gave a "
                     "torso patch of mostly background, the colour 'changed' and V4 dropped the right person)")
ap.add_argument("--id-colour-fresh", type=float, default=5.0,
                help="V4: the reference colour counts only if updated within this many s; a stale one neither "
                     "confirms ID LOST nor blocks re-acquisition (drive_v4_02: it blocked re-locking for 18 s)")
ap.add_argument("--id-colour-thr", type=float, default=0.35,
                help="V4: torso colour correlation with the target's recent colour below this confirms a look-alike "
                     "(ID LOST needs both CLIP and colour); 0 = CLIP only")
ap.add_argument("--id-ref-n", type=int, default=60, help="V4: typical level = median of this many recent similarities")
# play runs 2026-12-12 (--drive): after ID LOST the person stayed in view alone at template sim 0.80-0.83 and was
# rejected for 13-22 s (bar 0.85) -- the bar now sinks while the target stays lost
ap.add_argument("--id-relax", type=float, default=0.01,
                help="V4: the re-acquisition bar drops this much per second lost (0 = fixed bar)")
ap.add_argument("--id-thr-min", type=float, default=0.78, help="V4: ... but not below this")
ap.add_argument("--id-confirm", type=int, default=2,
                help="V4: re-acquisition needs the same candidate to match in this many detections in a row")
ap.add_argument("--id-sharp-px", type=float, default=3.0,
                help="V4: the template is taken only from frames whose whole image moved less than this since the "
                     "previous frame, px (fast swings blur the crop; slow following is fine)")
ap.add_argument("--id-look-thr", type=float, default=1.0,
                help="V4 look closer (opt-in, e.g. 0.75): off-centre candidates at least this similar get centred and "
                     "re-checked; 1 = off. Not yet tested live; in replays it also turned to look-alike people")
ap.add_argument("--id-look-deg", type=float, default=10.0, help="V4 look closer: only candidates this far off-centre")
ap.add_argument("--id-look-s", type=float, default=1.5, help="V4 look closer: s to confirm after the gimbal settled")
ap.add_argument("--id-look-cooldown", type=float, default=8.0,
                help="V4 look closer: after a failed look, ignore that direction this long, s")
ap.add_argument("--id-text-w", type=float, default=0.5,
                help="V4: weight of the CLIP text similarity when ranking re-acquisition candidates")
ap.add_argument("--id-reacq-conf", type=float, default=0.10,
                help="V4: detector score enough for re-acquisition when the template matches")
ap.add_argument("--id-max-cands", type=int, default=6,
                help="V4: CLIP-embed at most this many detections per frame (the most confident; the rest are "
                     "unverified and not used once a template exists)")
# output
# driving (--drive): chassis follows the target; defaults from laptop_approach.py (robot runs 2026-10-24 / 12-08)
ap.add_argument("--drive", action="store_true", help="drive the chassis after the target (default: gimbal only)")
ap.add_argument("--max-speed", type=float, default=0.25,
                help="m/s per track; the bridge caps it (robot_bridge.py --max-speed, default 0.25; the ESP32 takes up "
                     "to 0.5). Faster: start the bridge with --max-speed 0.5 and give --slow-dist 1.5 so it brakes in time")
# turning: drive_v*_01 (2026-12-12) with 0.002 / 0.035 (~20 deg/s) turned in place 24-38% of the time while a person
# walked sideways -- the robot stopped instead of following
ap.add_argument("--k-turn", type=float, default=0.004, help="track speed difference per degree of target pan")
ap.add_argument("--max-turn", type=float, default=0.08, help="max track speed difference for turning (~45 deg/s)")
ap.add_argument("--turn-deadband", type=float, default=5.0, help="don't turn the chassis if |target pan| < this, deg")
ap.add_argument("--align-deg", type=float, default=40.0,
                help="forward speed fades linearly from full at pan 0 to zero at this |target pan|, deg (drive in "
                     "arcs; was a hard 12 deg cut-off -> stop-and-turn)")
ap.add_argument("--follow-dist", type=float, default=1.0,
                help="m; stop when the target's base on the floor is this close (person: keep >= 1 m)")
ap.add_argument("--slow-dist", type=float, default=1.0, help="m; slow down over this distance before the stop point")
ap.add_argument("--cam-height", type=float, default=0.25, help="m; camera lens height above the floor")
ap.add_argument("--arrive-ratio", type=float, default=0.85, help="safety stop: box height / image height >= this")
ap.add_argument("--drive-meas-age", type=float, default=0.4, help="s; drive only on a measurement at most this old")
ap.add_argument("--drive-sign", type=float, default=1.0)
ap.add_argument("--turn-sign", type=float, default=1.0)
# play run 2026-12-12: body turn -> pan change in the image lags 0.75 s at ~550 deg/s per m/s of track speed difference
# (cross-correlation over play.csv and drive_v*_02). With --k-turn 0.004 that loop is past its stability limit
# (gain x delay > pi/2): a 2.8 s left-right swing that, once a fast turn starts it, keeps going.
ap.add_argument("--turn-pred", type=float, default=0.6,
                help="s; turn on the target pan minus the body turn sent but not yet visible in this window; 0 = off")
ap.add_argument("--turn-dps", type=float, default=550.0, help="body turn rate per m/s of track speed difference, deg/s")
ap.add_argument("--search-s", type=float, default=12.0, help="s; on LOST look for the target this long; 0 = just hold")
ap.add_argument("--search-idlost-wait", type=float, default=2.0,
                help="s; after ID LOST search only if not re-acquired within this (the target is likely nearby); "
                     "<0 = never search after ID LOST")
ap.add_argument("--search-turn", type=float, default=0.04,
                help="--drive search: track speed difference (0.04 = ~22 deg/s; faster blurs the frames)")
ap.add_argument("--search-pan", type=float, default=40.0, help="--drive search: gimbal looks this far ahead, deg")
ap.add_argument("--search-dps", type=float, default=30.0, help="gimbal-only search: sweep speed, deg/s")
ap.add_argument("--search-range", type=float, default=90.0, help="gimbal-only search: sweep to +-this pan, deg")
ap.add_argument("--log", default="track_log.csv")
ap.add_argument("--headless", action="store_true")
ap.add_argument("--view-port", type=int, default=0, help="publish annotated video for view.py (keys on port+1)")
ap.add_argument("--duration", type=float, default=0.0)
ap.add_argument("--start-paused", action="store_true",
                help="never send gimbal commands (SPACE resumes): replays of recordings, perception-only tests")
args = ap.parse_args()
V = int(args.variant[1])
if args.det_fps > 0:          # with a slow detector, don't drop the lock between two detections
    args.lost_s = max(args.lost_s, 2.5 / args.det_fps)
    args.trk_max_s = max(args.trk_max_s, 3.0 / args.det_fps)

# ---------------- camera model ----------------
K = dist = None
if os.path.exists(args.calib) and not args.sim_camera:
    d = np.load(args.calib)
    K, dist = d["K"], d["dist"]


def cam_params(w, h):
    if args.sim_camera:
        return 273.0, 273.0, w / 2, h / 2
    if K is not None:
        return K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    f = (w / 2) / math.tan(math.radians(args.hfov / 2))
    return f, f, w / 2, h / 2


def pixel_to_angles(u, v, fx, fy, cx, cy):
    """deg from the optical axis; lens distortion removed first (the lens is ~100 deg wide)."""
    if args.sim_camera:
        return math.degrees((u - cx) / fx), math.degrees((v - cy) / fy)
    if K is not None:
        x, y = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, dist)[0, 0]
    else:
        x, y = (u - cx) / fx, (v - cy) / fy
    return math.degrees(math.atan(x)), math.degrees(math.atan(y))


def box_bearing(box, real, cam):
    """box in a frame taken at gimbal angle `real` -> absolute (pan, tilt) direction of its centre."""
    ex, ey = pixel_to_angles((box[0] + box[2]) / 2, (box[1] + box[3]) / 2, *cam)
    return real[0] + args.pan_sign * ex, real[1] - args.tilt_sign * ey


def shift_box(box, real_from, real_to, cam):
    """where a static object's box moves when the gimbal turns from real_from to real_to (pinhole, small angles)."""
    du = -(real_to[0] - real_from[0]) / args.pan_sign * cam[0] * math.pi / 180
    dv = (real_to[1] - real_from[1]) / args.tilt_sign * cam[1] * math.pi / 180
    return [box[0] + du, box[1] + dv, box[2] + du, box[3] + dv]


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class GimbalModel:
    """Real gimbal angle from the commanded angles echoed in the headers: the servo starts `delay` s after the
    command shows up and turns at `dps` deg/s. Times are the Pi's capture clock."""

    def __init__(self, dps, delay):
        self.dps, self.delay = dps, delay
        self.real, self.t = None, None
        self.cmds = deque(maxlen=200)          # (t first seen, pan, tilt)

    def update(self, t, pan_cmd, tilt_cmd):
        if self.real is None:
            self.real, self.t = [pan_cmd, tilt_cmd], t
            self.cmds.append((t, pan_cmd, tilt_cmd))
            return tuple(self.real)
        if (pan_cmd, tilt_cmd) != self.cmds[-1][1:]:
            self.cmds.append((t, pan_cmd, tilt_cmd))
        active = self.cmds[0][1:]
        for tc, p, q in self.cmds:
            if tc <= t - self.delay:
                active = (p, q)
        step = self.dps * max(0.0, t - self.t)
        for i in (0, 1):
            self.real[i] += clamp(active[i] - self.real[i], -step, step)
        self.t = t
        return tuple(self.real)

    def moving(self):
        return any(abs(a - b) > 0.5 for a, b in zip(self.cmds[-1][1:], self.real))


class KF1D:
    """Constant-velocity Kalman filter for one angle, x = [angle, rate]."""

    def __init__(self, q, gate):
        self.q, self.gate = q, gate
        self.x = self.P = None
        self.rejects = 0

    def init(self, z, r):
        self.x = np.array([z, 0.0])
        self.P = np.diag([r, 50.0 ** 2])

    def predict(self, dt):
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        self.x = F @ self.x
        self.x[1] = clamp(self.x[1], -args.max_vel, args.max_vel)
        self.P = F @ self.P @ F.T + Q

    def update(self, z, r):
        s = self.P[0, 0] + r
        y = z - self.x[0]
        if y * y / s > self.gate:
            # gate lock-out guard: if the model fell behind (e.g. a sudden manoeuvre), every measurement looks
            # like an outlier and the filter would coast away on a stale velocity. A few in a row = trust them.
            self.rejects += 1
            if self.rejects >= 3:
                self.init(z, r)
                self.rejects = 0
            return False
        self.rejects = 0
        k = self.P[:, 0] / s
        self.x = self.x + k * y
        self.P = self.P - np.outer(k, self.P[0, :])
        return True


class Fusion:
    """V3: pan + tilt KF with a history so late detections are applied at their capture time and replayed."""

    def __init__(self):
        self.f = [KF1D(args.kf_q, args.kf_gate), KF1D(args.kf_q, args.kf_gate)]
        self.t = None
        self.hist = deque(maxlen=120)     # per frame: dict(t, z_trk, z_det, state_after)

    def ready(self):
        return self.t is not None

    def reset(self):
        self.__init__()

    def _snap(self):
        return [(k.x.copy(), k.P.copy()) for k in self.f], self.t

    def _load(self, snap):
        for k, (x, P) in zip(self.f, snap[0]):
            k.x, k.P = x.copy(), P.copy()
        self.t = snap[1]

    def _apply(self, t, z_trk, z_det):
        if self.t is None:
            z0, r0 = (z_det, args.kf_r_det) if z_det is not None else (z_trk, args.kf_r_trk)
            if z0 is None:
                return
            for k, z in zip(self.f, z0):
                k.init(z, r0)
            self.t = t
            return
        dt = t - self.t
        for k in self.f:
            k.predict(dt)
        self.t = t
        for z, r in ((z_trk, args.kf_r_trk), (z_det, args.kf_r_det)):
            if z is not None:
                for k, zi in zip(self.f, z):
                    k.update(zi, r)

    def step(self, t, z_trk):
        """new frame at capture time t with an optional tracker measurement."""
        self._apply(t, z_trk, None)
        self.hist.append({"t": t, "z_trk": z_trk, "z_det": None, "snap": self._snap()})

    def late_detection(self, t_det, z_det):
        """detection of the frame captured at t_det: roll back to just before it, apply, replay to now."""
        idx = next((i for i, h in enumerate(self.hist) if abs(h["t"] - t_det) < 1e-6), None)
        if idx is None:                                # frame too old or before the filter started
            if self.t is None:
                self._apply(t_det, None, z_det)
                self.hist.append({"t": t_det, "z_trk": None, "z_det": z_det, "snap": self._snap()})
            elif t_det >= self.t:
                self._apply(t_det, None, z_det)
            return
        if idx == 0:
            self.f = [KF1D(args.kf_q, args.kf_gate), KF1D(args.kf_q, args.kf_gate)]
            self.t = None
        else:
            self._load(self.hist[idx - 1]["snap"])
        self.hist[idx]["z_det"] = z_det
        for h in list(self.hist)[idx:]:
            self._apply(h["t"], h["z_trk"], h["z_det"])
            h["snap"] = self._snap()

    def predict_at(self, t):
        return [k.x[0] + k.x[1] * (t - self.t) for k in self.f], [k.x[1] for k in self.f]


# ---------------- V4 identity ----------------
class Identity:
    """V4: appearance memory of the locked object, CLIP image embeddings (unit vectors) of its detections. The first
    one (anchor) is never replaced and new entries must match it (--id-update-thr), so the gallery cannot drift onto
    a look-alike; the recent ones follow pose and light changes. Similarity = best cosine over the gallery."""

    def __init__(self, size):
        self.anchor, self.recent, self.t_add = None, deque(maxlen=max(1, size - 1)), -1e9
        self.cand, self.t_lock = None, None      # before the anchor: (off-centre deg, embedding), first lock time
        self.levels = deque(maxlen=args.id_ref_n)   # similarities of the lock while it looked like the target
        self.ema = None                             # running similarity of the current lock
        self.reacq = None                           # re-acquisition candidate: (pan, tilt, t, matches in a row)
        self.colour = None                          # recent torso colour histogram of the target
        self.t_colour = None                        # capture time of its last update
        self.t_lost = None                          # when the lock was lost (LOST / ID LOST), for --id-relax

    def ready(self):
        return self.anchor is not None

    def reset(self):
        self.__init__(self.recent.maxlen + 1)

    def drop_pending(self):
        """LOST before the template was taken: the next lock starts over."""
        if self.anchor is None:
            self.cand = self.t_lock = None

    def sim(self, f):
        return max(float(g @ f) for g in [self.anchor, *self.recent])

    def level(self):
        """typical similarity of the target to its template (None until there are 10 values)."""
        return float(np.median(self.levels)) if len(self.levels) >= 10 else None

    def thr_reacq(self, t=None):
        lv = self.level()
        thr = args.id_thr if lv is None else max(args.id_thr, lv - args.id_margin)
        if t is not None and self.t_lost is not None and args.id_relax > 0:
            thr = max(min(thr, args.id_thr_min), thr - args.id_relax * max(0.0, t - self.t_lost))
        return thr

    def new_track(self):
        self.ema, self.reacq = None, None

    def colour_corr(self, h, t=None):
        """torso colour correlation with the target's recent colour (None = unknown: no torso, no reference, or a
        reference not updated for --id-colour-fresh s)."""
        if h is None or self.colour is None:
            return None
        if t is not None and self.t_colour is not None and t - self.t_colour > args.id_colour_fresh:
            return None
        return float(cv2.compareHist(self.colour, h, cv2.HISTCMP_CORREL))

    def set_colour(self, h, t, blend=0.3):
        if h is not None:
            self.colour = h.copy() if self.colour is None else cv2.normalize((1 - blend) * self.colour + blend * h, None)
            self.t_colour = t

    def observe(self, s, col=None):
        """similarity (and torso colour correlation) of a detection the lock just used -> True when the lock no
        longer looks like the target: CLIP running similarity too low AND the colour does not match (when known)."""
        self.ema = s if self.ema is None else (1 - args.id_ema) * self.ema + args.id_ema * s
        lv = self.level()
        if lv is not None and self.ema < lv - args.id_margin:
            if args.id_colour_thr <= 0 or (col is not None and col < args.id_colour_thr):
                return True
            return False                                # same colours: pose / distance change, keep
        if lv is None or s >= lv - args.id_margin:      # keep look-alike values out of the typical level
            self.levels.append(s)
        return False

    def add(self, f, t, off, sharp=True):
        """embedding of a used detection, `off` deg from the image centre, `sharp` = image steady and a confident
        detection (only matters for the anchor; gallery entries must match the anchor anyway). Before the anchor: keep
        the most centred sharp one and make it the anchor once it is centred enough
        (or after --id-anchor-s); returns True then. After: join the gallery if it matches the anchor (rate-limited)."""
        if self.anchor is None:
            if self.t_lock is None:
                self.t_lock = t
            if not sharp:
                return False
            if self.cand is None or off < self.cand[0]:
                self.cand = (off, f)
            if off <= args.id_anchor_deg or t - self.t_lock >= args.id_anchor_s:
                self.anchor, self.t_add = self.cand[1], t
                return True
        elif t - self.t_add >= 0.5 and float(self.anchor @ f) >= args.id_update_thr:
            self.recent.append(f)
            self.t_add = t
        return False


def torso_hist(frame, box):
    """V4: HSV histogram of the torso (18-48% of the box height, middle half of the width), None when the box is
    cut at the top of the image or too small to show a torso."""
    x1, y1, x2, y2 = (int(round(v)) for v in box[:4])
    h, w = y2 - y1, x2 - x1
    if y1 <= 3 or h < args.id_colour_min_px or w < 12:
        return None
    roi = frame[y1 + int(0.18 * h):y1 + int(0.48 * h), max(0, x1 + w // 4):x2 - w // 4]
    if roi.size < 50:
        return None
    hist = cv2.calcHist([cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)], [0, 1, 2], None, [8, 4, 6], [0, 180, 0, 256, 0, 256])
    return cv2.normalize(hist, None).flatten()


# ---------------- detector thread ----------------
class DetectorThread(threading.Thread):
    """Runs the detector on the newest submitted frame; results come back with the frame's capture info."""

    def __init__(self, det):
        super().__init__(daemon=True)
        self.det, self.lock, self.ev = det, threading.Lock(), threading.Event()
        self.job, self.out = None, queue.Queue()

    def submit(self, frame, info):
        with self.lock:
            self.job = (frame, info)
        self.ev.set()

    def run(self):
        t_last = 0.0
        while True:
            self.ev.wait()
            if args.det_fps > 0:
                time.sleep(max(0.0, t_last + 1.0 / args.det_fps - time.monotonic()))
            with self.lock:
                frame, info = self.job
                self.ev.clear()
            t_last = time.monotonic()
            t0 = time.perf_counter()
            dets = self.det(frame, mode="full")
            ids, id_ms = None, None
            if V == 4:                    # (embedding, text similarity) per detection, None = not embedded
                t1 = time.perf_counter()
                k = min(len(dets), args.id_max_cands)
                ids = self.det.embed(frame, dets[:k]) + [None] * (len(dets) - k)
                id_ms = (time.perf_counter() - t1) * 1000.0
            if args.det_extra_ms > 0:
                time.sleep(args.det_extra_ms / 1000.0)
            self.out.put((frame, info, dets, ids, (time.perf_counter() - t0) * 1000.0, id_ms))


# ---------------- setup ----------------
ctx = zmq.Context()
sub = ctx.socket(zmq.SUB)
sub.setsockopt(zmq.CONFLATE, 1)
sub.setsockopt(zmq.SUBSCRIBE, b"")
sub.connect(f"tcp://{args.robot}:5555")
push = ctx.socket(zmq.PUSH)
push.connect(f"tcp://{args.robot}:5556")
view_pub = view_keys = None
if args.view_port:
    view_pub = ctx.socket(zmq.PUB)
    view_pub.setsockopt(zmq.SNDHWM, 2)
    view_pub.bind(f"tcp://*:{args.view_port}")
    view_keys = ctx.socket(zmq.PULL)
    view_keys.bind(f"tcp://*:{args.view_port + 1}")
    print(f"viewer stream on tcp://*:{args.view_port}", flush=True)

print("[1/3] loading model...", flush=True)
from detector import TextDetector  # noqa: E402  (after the prints: importing torch takes a while)

detector = TextDetector(args.prompt, model=args.model, conf=args.conf, imgsz=args.imgsz, identity=V == 4)
detector(np.zeros((480, 640, 3), np.uint8))          # warm-up (CUDA context, kernels)
if V == 4:
    detector.embed(np.zeros((480, 640, 3), np.uint8), [[0, 0, 64, 64, 1.0]])
dthread = DetectorThread(detector)
dthread.start()
tracker = None
if V >= 2:
    from tracker import TemplateTracker
    tracker = TemplateTracker(min_score=args.trk_score)
    print("tracker backend:", tracker.backend, flush=True)
fusion = Fusion() if V >= 3 else None
identity = Identity(args.id_gallery) if V == 4 else None
gimbal = GimbalModel(args.servo_dps, args.servo_delay)
print(f"[2/3] {args.variant} ready, waiting for frames from {args.robot}", flush=True)

log_f = open(args.log, "w", newline="")
log = csv.writer(log_f)
log.writerow(["frame_id", "t_capture", "variant", "locked", "src", "u", "v", "meas_pan", "meas_tilt",
              "est_pan", "est_tilt", "est_vpan", "real_pan", "real_tilt", "cmd_pan", "cmd_tilt", "sent",
              "det_frame", "det_age_ms", "det_ms", "trk_ms", "trk_score", "loop_ms", "conf",
              "id_sim", "id_txt", "id_rej", "id_ms", "id_col", "drive_l", "drive_r", "dist_m"])

cmd = None                 # last command we sent (pan, tilt)
lock = None                # dict(box, box_real, t_det, t_meas) while locked
pending = None             # V1 settle gating
integ, e_prev = [0.0, 0.0], [0.0, 0.0]
t_prev_frame = None
paused = args.start_paused
look = None                # V4 look closer: dict(bearing, hold, t_ready, t_end) while centring a candidate
look_block = []            # (pan, tilt, t_expiry) directions a failed look ruled out
last_seen = None           # (pan, pan velocity) of the target in the last locked frame: where to search
search = None              # dict(t0, dir) while searching after LOST
turn_hist = deque()        # (t, turn sent, dt): body turns not yet visible in the image (--turn-pred)
prev_small = None          # V4: previous frame, 160x120 grey, for the image-shift (blur) check
hann = cv2.createHanningWindow((160, 120), cv2.CV_32F)
t_start = time.monotonic()
first = True


def search_dir(seen):
    """+1 / -1: the way the target went (its last pan velocity if clear, else the side it was last seen on)."""
    lp, lv = seen
    return (1.0 if lv > 0 else -1.0) if abs(lv) > 10.0 else (1.0 if lp >= 0 else -1.0)


def send_drive(v, turn):
    """v = forward m/s, turn > 0 rotates the body toward positive pan. Zero unless --drive and not paused."""
    if not args.drive or paused:
        v, turn = 0.0, 0.0
    turn = clamp(turn, -args.max_turn, args.max_turn)
    v = max(0.0, min(v, args.max_speed - abs(turn)))   # keep each track within the cap, so the turn is not clipped
    left = args.drive_sign * (v + args.turn_sign * turn)
    right = args.drive_sign * (v - args.turn_sign * turn)
    push.send_json({"type": "drive", "L": left, "R": right})
    return left, right


def ground_dist(box, tilt_real, cam):
    """m along the floor to where the box's bottom edge meets it (object on the floor); None near the horizon."""
    _, below = pixel_to_angles((box[0] + box[2]) / 2, min(box[3], 2 * cam[3] - 1), *cam)   # + = below the axis
    depression = -args.tilt_sign * tilt_real + below
    return args.cam_height / math.tan(math.radians(depression)) if depression >= 2.0 else None


def send(hdr, pan, tilt):
    pan, tilt = clamp(pan, -180.0, 180.0), clamp(tilt, -30.0, 90.0)
    if args.no_tilt:
        tilt = hdr["tilt_cmd"]
    push.send_json({"frame_id": hdr["frame_id"], "t_capture": hdr["t_capture"], "pan": pan, "tilt": tilt,
                    "spd": 0, "acc": 0})
    return [pan, tilt]


def gate_deg(age_s):
    return args.assoc_deg + args.max_target_dps * abs(age_s)


def pick(dets, frame_real, cam, expect, gate=None, ids=None, dframe=None, t_frame=None):
    """detection to use -> ((det, bearing, index) or None, number of candidates rejected by the identity check,
    near miss for V4 look-closer: (bearing, sim, off-centre deg) or None).
    Locked: nearest to the expected direction inside the gate. Not locked: the most confident one above
    acquire-conf. V4 with a template (ids given): candidates must also look like the locked object; locked, the best
    template match inside the gate wins (look-alikes next to the target); not locked (re-acquisition) the best
    template + text match above Identity.thr_reacq()."""
    check = ids is not None and identity.ready()
    best, best_key, rejected, near = None, None, 0, None
    for i, dd in enumerate(dets):
        b = box_bearing(dd, frame_real, cam)
        s = identity.sim(ids[i][0]) if check and ids[i] is not None else None
        if expect is None:
            if not check:
                if dd[4] < args.acquire_conf:
                    continue
                key = dd[4]
            else:
                if dd[4] < args.id_reacq_conf:
                    continue
                if s is None or s < identity.thr_reacq(t_frame):
                    rejected += 1
                    off = math.hypot(b[0] - frame_real[0], 0 if args.no_tilt else b[1] - frame_real[1])
                    if s is not None and s >= args.id_look_thr and off > args.id_look_deg \
                            and not any(math.hypot(b[0] - q[0], b[1] - q[1]) < 8.0 for q in look_block) \
                            and (near is None or s > near[1]):
                        near = (b, s, off)
                    continue
                # torso colour must match the target's last known colour when both are visible (walk_02: the target
                # walked out, a look-alike with another shirt stayed and scored 0.92 on CLIP)
                col = identity.colour_corr(torso_hist(dframe, dd), t_frame) if dframe is not None else None
                if args.id_colour_thr > 0 and col is not None and col < args.id_colour_thr:
                    rejected += 1
                    continue
                key = s + args.id_text_w * ids[i][1]
        else:
            d_ang = math.hypot(b[0] - expect[0], 0 if args.no_tilt else b[1] - expect[1])
            if d_ang >= (gate or args.assoc_deg):
                continue
            if check:
                if s is None or s < args.id_track_thr:
                    rejected += 1
                    continue
                key = s - 0.001 * d_ang
            else:
                key = -d_ang
        if best is None or key > best_key:
            best, best_key = (dd, b, i), key
    return best, rejected, near


try:
    while True:
        if args.duration and time.monotonic() - t_start > args.duration:
            break
        if not sub.poll(2000):
            print("no frames for 2 s", flush=True)
            continue
        t_loop = time.perf_counter()
        hdr_b, jpg = sub.recv().split(b"\n", 1)
        hdr = json.loads(hdr_b)
        frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        h, w = frame.shape[:2]
        cam = cam_params(w, h)
        t = hdr["t_capture"]
        real = gimbal.update(t, hdr["pan_cmd"], hdr["tilt_cmd"])
        if first:
            cmd = [hdr["pan_cmd"], hdr["tilt_cmd"]]
            print(f"[3/3] receiving frames {w}x{h}", flush=True)
            first = False
        dt = (t - t_prev_frame) if t_prev_frame is not None else 0.05
        t_prev_frame = t

        # V1 settle gating (same as laptop_v1.py)
        if pending is not None:
            if pending["t_applied"] is None and abs(hdr["pan_cmd"] - pending["pan"]) < 0.05 \
                    and abs(hdr["tilt_cmd"] - pending["tilt"]) < 0.05:
                pending["t_applied"] = t
            if pending["t_applied"] is not None and t - pending["t_applied"] >= pending["settle"]:
                pending = None
            elif time.monotonic() - pending["t_sent"] > args.settle_timeout:
                pending = None

        shift_px = None
        if identity is not None:                 # V4: how much the whole image moved since the previous frame
            small = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (160, 120)).astype(np.float32)
            if prev_small is not None:
                (sdx, sdy), _ = cv2.phaseCorrelate(prev_small, small, hann)
                shift_px = 4.0 * math.hypot(sdx, sdy)         # in 640x480 pixels
            prev_small = small
        dthread.submit(frame, {"frame_id": hdr["frame_id"], "t": t, "hdr": hdr, "real": real, "shift_px": shift_px})

        src, z_meas, z_det_now, box_now, det_box = "", None, None, None, None
        det_frame = det_age = det_ms = trk_ms = trk_score = conf = None
        id_sim = id_txt = id_ms = id_col = None
        id_rej = 0
        sent = 0

        # ---- detections that finished since the last frame ----
        while not dthread.out.empty():
            dframe, info, dets, ids, det_ms, id_ms = dthread.out.get()
            det_frame, det_age = info["frame_id"], (t - info["t"]) * 1000.0
            if look is not None and info["t"] < look["t_ready"]:
                continue                                 # taken while the gimbal was turning to the candidate
            gate = None
            if lock is None:
                expect = None
            elif fusion is not None and fusion.ready():
                expect = fusion.predict_at(info["t"])[0]
            else:
                expect = box_bearing(lock["box"], lock["box_real"], cam)
                gate = gate_deg(lock.get("box_t", info["t"]) - info["t"])
            p, n_rej, near = pick(dets, info["real"] if V >= 2 else (info["hdr"]["pan_cmd"], info["hdr"]["tilt_cmd"]),
                                  cam, expect, gate, ids, dframe, info["t"])
            id_rej += n_rej
            if p is None:
                if near is not None and lock is None and look is None and not paused:
                    bn, sn, offn = near
                    hold = list(cmd)
                    cmd = send(hdr, bn[0], bn[1])
                    sent = 1
                    move = max(abs(cmd[0] - hold[0]), abs(cmd[1] - hold[1]))
                    t_ready = t + args.servo_delay + move / args.servo_dps + 0.3
                    look = {"bearing": bn, "hold": hold, "t_ready": t_ready, "t_end": t_ready + args.id_look_s}
                    print(f"LOOK: candidate {offn:.0f} deg off-centre, template sim {sn:.2f} < "
                          f"{identity.thr_reacq(info['t']):.2f} -- centring it to check", flush=True)
                continue
            dd, zb, i_det = p
            conf = dd[4]
            reacq = identity is not None and identity.ready()
            if identity is not None and ids[i_det] is not None:
                feat, id_txt = ids[i_det]
                id_sim = identity.sim(feat) if identity.ready() else None
                if reacq and lock is None:
                    # re-acquisition: the same candidate must match in --id-confirm detections in a row
                    rc = identity.reacq
                    same = rc is not None and math.hypot(zb[0] - rc[0], 0 if args.no_tilt else zb[1] - rc[1]) \
                        < gate_deg(info["t"] - rc[2])
                    n_ok = rc[3] + 1 if same else 1
                    identity.reacq = (zb[0], zb[1], info["t"], n_ok)
                    if n_ok < args.id_confirm:
                        continue
                    identity.new_track()
                hist = torso_hist(dframe, dd)
                id_col = identity.colour_corr(hist, info["t"])
                if reacq and lock is not None and identity.observe(id_sim, id_col):
                    print(f"ID LOST: running template sim {identity.ema:.2f} < typical {identity.level():.2f} - "
                          f"{args.id_margin:g}, torso colour "
                          f"{'-' if id_col is None else f'{id_col:.2f}'} (look-alike), dropping the lock", flush=True)
                    lock = None
                    integ = [0.0, 0.0]
                    tracker.reset()
                    fusion.reset()
                    identity.new_track()
                    identity.t_lost = info["t"]
                    if args.search_s > 0 and args.search_idlost_wait >= 0 and last_seen is not None and not paused:
                        search = {"t0": t + args.search_idlost_wait, "dir": search_dir(last_seen)}
                    continue
                ex, ey = pixel_to_angles((dd[0] + dd[2]) / 2, (dd[1] + dd[3]) / 2, *cam)
                off = abs(ex) if args.no_tilt else math.hypot(ex, ey)
                sharp = info["shift_px"] is not None and info["shift_px"] < args.id_sharp_px \
                    and dd[4] >= args.acquire_conf
                if identity.add(feat, info["t"], off, sharp):
                    identity.set_colour(hist, info["t"], blend=1.0)
                    print(f"template taken {identity.cand[0]:.1f} deg off-centre, "
                          f"{info['t'] - identity.t_lock:.1f} s after the lock", flush=True)
                elif reacq and lock is not None and hist is not None \
                        and (identity.level() is None or id_sim >= identity.level() - args.id_margin) \
                        and (identity.colour is None or id_col is None or id_col >= args.id_colour_update):
                    # CLIP says it is the target; colour matches well, or there is no fresh reference to compare with
                    identity.set_colour(hist, info["t"], blend=0.1)  # follow slow light / pose changes of the target
            if lock is None:
                lock = {"t_det": info["t"], "t_meas": info["t"], "trk_hist": deque(maxlen=60)}
                integ = [0.0, 0.0]
                what = f"RE-ACQUIRED (template sim {id_sim:.2f})" if reacq else "LOCK"
                print(f"{what} conf {conf:.2f} at pan {zb[0]:.1f} tilt {zb[1]:.1f}", flush=True)
                if look is not None:
                    print("LOOK confirmed: it is the target", flush=True)
                    look = None
                if reacq:
                    identity.t_lost = None
                    identity.observe(id_sim)        # starts the running similarity of the new lock
                    identity.set_colour(hist, info["t"], blend=1.0)  # its colour now (light may have changed)
            lock["t_det"] = info["t"]
            lock["t_meas"] = max(lock["t_meas"], info["t"])
            if V == 1:
                lock["box"], lock["box_real"] = dd[:4], (info["hdr"]["pan_cmd"], info["hdr"]["tilt_cmd"])
                lock["box_t"] = info["t"]
                src, box_now = "det", dd[:4]
                ex, ey = pixel_to_angles((dd[0] + dd[2]) / 2, (dd[1] + dd[3]) / 2, *cam)
                hp, ht = info["hdr"]["pan_cmd"], info["hdr"]["tilt_cmd"]
                new = [hp + (args.pan_sign * args.gain * ex if abs(ex) > args.deadband else 0.0),
                       ht - (args.tilt_sign * args.gain * ey if abs(ey) > args.deadband else 0.0)]
                if not paused and pending is None and new != [hp, ht]:
                    cmd = send(hdr, *new)
                    sent = 1
                    move = max(abs(cmd[0] - hdr["pan_cmd"]), abs(cmd[1] - hdr["tilt_cmd"]))
                    pending = {"pan": cmd[0], "tilt": cmd[1], "settle": args.settle + move / args.settle_dps,
                               "t_sent": time.monotonic(), "t_applied": None}
                z_meas = zb
            else:
                tracker.init(dframe, dd[:4])        # fresh appearance from the detected frame
                # the detection is a few frames old. If the tracker agreed with it on that frame, keep following
                # the tracker's (newer) position; only if it had drifted or had nothing, jump back to the detection.
                z_then = next((z for tt, z in lock["trk_hist"] if abs(tt - info["t"]) < 1e-6), None)
                agree = z_then is not None and math.hypot(z_then[0] - zb[0],
                                                          0 if args.no_tilt else z_then[1] - zb[1]) < 3.0
                if not agree or "box" not in lock:
                    lock["box"], lock["box_real"], lock["box_t"] = dd[:4], info["real"], info["t"]
                z_det_now, det_box = zb, shift_box(dd[:4], info["real"], real, cam)
                if fusion is not None:
                    fusion.late_detection(info["t"], zb)

        # ---- V2/V3: tracker on this frame ----
        z_trk = None
        if V >= 2 and lock is not None and tracker.tmpl is not None and t - lock["t_det"] <= args.trk_max_s:
            around = shift_box(lock["box"], lock["box_real"], real, cam)
            t0 = time.perf_counter()
            b, trk_score = tracker.update(frame, around=around)
            trk_ms = (time.perf_counter() - t0) * 1000.0
            if b is not None:
                z_new = box_bearing(b, real, cam)
                z_old = box_bearing(lock["box"], lock["box_real"], cam)
                jump = math.hypot(z_new[0] - z_old[0], 0 if args.no_tilt else z_new[1] - z_old[1])
                if jump <= gate_deg(t - lock.get("box_t", t)):   # farther than the target can move: false match
                    z_trk = z_new
                    lock["box"], lock["box_real"], lock["box_t"], lock["t_meas"] = b, real, t, t
                    lock["trk_hist"].append((t, z_new))
                    src, box_now = "trk", b
        if V >= 2:
            if z_trk is not None:
                z_meas = z_trk
            elif z_det_now is not None:
                z_meas, src, box_now = z_det_now, "det", det_box     # detection box moved to the current frame
        if fusion is not None and lock is not None:
            fusion.step(t, z_trk)

        # ---- V4 look closer: give up on a candidate that did not pass once centred ----
        look_block = [q for q in look_block if q[2] > t]
        if look is not None and lock is None and t > look["t_end"]:
            look_block.append((look["bearing"][0], look["bearing"][1], t + args.id_look_cooldown))
            if not paused:
                cmd = send(hdr, *look["hold"])
                sent = 1
            print(f"LOOK failed: not the target, back to pan {look['hold'][0]:.1f}, ignoring that direction for "
                  f"{args.id_look_cooldown:g} s", flush=True)
            look = None

        # ---- lost? ----
        if lock is not None and t - lock["t_meas"] > args.lost_s:
            if identity is not None:
                identity.t_lost = t
            if args.search_s > 0 and last_seen is not None and not paused:
                search = {"t0": t, "dir": search_dir(last_seen)}
                print(f"LOST (no measurement for {t - lock['t_meas']:.1f} s)", flush=True)
            else:
                print(f"LOST (no measurement for {t - lock['t_meas']:.1f} s), holding", flush=True)
            lock = None
            integ = [0.0, 0.0]
            if tracker is not None:
                tracker.reset()
            if fusion is not None:
                fusion.reset()
            if identity is not None:
                identity.drop_pending()
                identity.new_track()

        # ---- V2/V3 control: PID on (target direction - command), every frame ----
        est, vel = None, [0.0, 0.0]
        if V >= 2 and lock is not None:
            target = None
            if V >= 3 and fusion.ready():
                coasting = t - lock["t_meas"] > args.coast_s
                est, vel = fusion.predict_at(min(t, lock["t_meas"] + args.coast_s))
                if coasting:                 # no measurement for a while: hold, don't chase a stale velocity
                    vel = [0.0, 0.0]
                target = [est[i] + vel[i] * args.lead for i in (0, 1)]
            elif V == 2 and z_meas is not None:
                target = z_meas
            if target is not None and not paused:
                new = list(cmd)
                for i in (0, 1):
                    if i == 1 and args.no_tilt:
                        continue
                    e = target[i] - cmd[i]
                    if abs(e) < args.deadband and abs(vel[i]) < 2.0:
                        e_prev[i] = e
                        continue
                    integ[i] = clamp(integ[i] + e * dt, -args.i_max, args.i_max)
                    step = args.kp * e + args.ki * integ[i] * dt + args.kd * (e - e_prev[i]) / max(dt, 1e-3)
                    if V >= 3:
                        step += vel[i] * dt                     # feedforward: follow the estimated motion
                    e_prev[i] = e
                    new[i] = cmd[i] + clamp(step, -args.max_step, args.max_step)
                if max(abs(new[0] - cmd[0]), abs(new[1] - cmd[1])) > 0.05:
                    cmd = send(hdr, *new)
                    sent = 1

        if lock is not None:
            seen = est if est is not None else z_meas
            if seen is not None:
                last_seen = (seen[0], vel[0] if est is not None else 0.0)

        # ---- search after LOST: look on where the target went ----
        if search is not None and (lock is not None or look is not None or paused or t - search["t0"] > args.search_s):
            if lock is None and look is None and not paused:
                print(f"search: not found in {args.search_s:g} s, holding", flush=True)
            search = None
        searching = search is not None and t >= search["t0"]
        if searching:
            if not search.get("said"):
                search["said"] = True
                print(f"searching toward pan {'+' if search['dir'] > 0 else '-'} for {args.search_s:g} s", flush=True)
            sd = search["dir"]
            if args.drive:
                goal = sd * args.search_pan
            else:
                goal = cmd[0] + sd * args.search_dps * dt
                if abs(goal) >= args.search_range:
                    search["dir"] = -sd
                    goal = math.copysign(args.search_range, goal)
            new_pan = cmd[0] + clamp(goal - cmd[0], -args.max_step, args.max_step)
            if abs(new_pan - cmd[0]) > 0.05:
                cmd = send(hdr, new_pan, cmd[1])
                sent = 1

        # ---- --drive: chassis follows the target ----
        drv_l = drv_r = dist = None
        if args.drive:
            fwd = turn = 0.0
            # body turn already sent but not yet visible in the image
            while turn_hist and turn_hist[0][0] <= t - args.turn_pred:
                turn_hist.popleft()
            turn_pending = args.turn_dps * sum(tu * dtu for _, tu, dtu in turn_hist)
            if searching:
                turn = search["dir"] * args.search_turn
            elif lock is not None and not paused and look is None and t - lock["t_meas"] <= args.drive_meas_age:
                brg = est if est is not None else z_meas
                if brg is None and "box" in lock:
                    brg = box_bearing(lock["box"], lock["box_real"], cam)
                b, b_tilt = (box_now, real[1]) if box_now is not None else (lock.get("box"), lock.get("box_real", real)[1])
                if brg is not None and b is not None:
                    dist = ground_dist(b, b_tilt, cam)
                    ratio = (b[3] - b[1]) / h
                    bp = brg[0] - turn_pending                 # target pan once the pending turn has happened
                    turn = 0.0 if abs(bp) < args.turn_deadband else args.k_turn * bp
                    arrived = (dist is not None and dist <= args.follow_dist) or ratio >= args.arrive_ratio
                    if not arrived and abs(bp) < args.align_deg:
                        if dist is not None:
                            fwd = args.max_speed * clamp((dist - args.follow_dist) / args.slow_dist, 0.25, 1.0)
                        else:
                            fwd = args.max_speed * max(0.3, 1.0 - ratio / args.arrive_ratio)
                        fwd *= 1.0 - abs(bp) / args.align_deg           # arc: less forward the more it must turn
            drv_l, drv_r = send_drive(fwd, turn)     # every frame (zeros too): the bridge stops if commands stop
            if args.turn_pred > 0:
                turn_hist.append((t, (drv_l - drv_r) / (2.0 * args.drive_sign * args.turn_sign), dt))

        loop_ms = (time.perf_counter() - t_loop) * 1000.0
        u = v = None
        if box_now is not None:
            u, v = (box_now[0] + box_now[2]) / 2, (box_now[1] + box_now[3]) / 2
        f = lambda x: "" if x is None else f"{x:.3f}"  # noqa: E731
        log.writerow([hdr["frame_id"], f"{t:.6f}", args.variant, int(lock is not None), src, f(u), f(v),
                      f(z_meas[0] if z_meas else None), f(z_meas[1] if z_meas else None),
                      f(est[0] if est else None), f(est[1] if est else None), f(vel[0] if est else None),
                      f(real[0]), f(real[1]), f(cmd[0]), f(cmd[1]), sent, det_frame if det_frame is not None else "",
                      f(det_age), f(det_ms), f(trk_ms), f(trk_score), f(loop_ms), f(conf),
                      f(id_sim), f(id_txt), id_rej, f(id_ms), f(id_col), f(drv_l), f(drv_r), f(dist)])

        # ---- display ----
        if not args.headless or view_pub is not None:
            if box_now is not None:
                c = (0, 255, 0) if src == "det" else (255, 200, 0)
                cv2.rectangle(frame, (int(box_now[0]), int(box_now[1])), (int(box_now[2]), int(box_now[3])), c, 2)
            cv2.drawMarker(frame, (int(cam[2]), int(cam[3])), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
            state = "PAUSED" if paused else ("LOCKED " + src if lock else ("SEARCHING" if searching else "no target"))
            if args.drive:
                state += f"  drive L {drv_l or 0:+.2f} R {drv_r or 0:+.2f}" + (f" {dist:.1f} m" if dist is not None else "")
            if identity is not None:
                state += " id " + (f"{id_sim:.2f}" if id_sim is not None else
                                   ("set" if identity.ready() else "none"))
            cv2.putText(frame, f"{args.variant} {state}  pan {cmd[0]:.1f} tilt {cmd[1]:.1f}  loop {loop_ms:.0f} ms",
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            keys = []
            if view_pub is not None:
                ok, enc = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                try:
                    view_pub.send(enc.tobytes(), zmq.NOBLOCK)
                except zmq.Again:
                    pass
                while True:
                    try:
                        keys.append(view_keys.recv(zmq.NOBLOCK).decode()[:1])
                    except zmq.Again:
                        break
            if not args.headless:
                cv2.imshow(f"track {args.variant}", frame)
                keys.append(chr(cv2.waitKey(1) & 0xFF))
            if any(k in ("q", "Q", "\x1b") for k in keys):
                break
            if any(k in ("c", "C") for k in keys):
                paused, cmd = True, send(hdr, 0.0, 0.0)
                send_drive(0.0, 0.0)
                print("re-centred, PAUSED (SPACE to resume)", flush=True)
            if identity is not None and any(k in ("f", "F") for k in keys):
                identity.reset()
                lock, look, look_block = None, None, []
                integ = [0.0, 0.0]
                search = None
                tracker.reset()
                fusion.reset()
                print("template forgotten, lock dropped (next lock = new target)", flush=True)
            if " " in keys:
                paused = not paused
                print("PAUSED" if paused else "RESUMED", flush=True)
except KeyboardInterrupt:
    pass
if args.drive:
    for _ in range(5):                          # make sure the tracks stop
        push.send_json({"type": "drive", "L": 0, "R": 0})
        time.sleep(0.05)
log_f.close()
print("log:", args.log, flush=True)
# exit at once: a normal interpreter shutdown with the detector thread still holding CUDA aborts with
# "terminate called without an active exception" (harmless, but it looks like a crash and exits non-zero)
os._exit(0)
