#!/usr/bin/env bash
# run_test.sh -- one recorded robot test: track.py (any variant) + record.py on the same camera stream.
# Runs ON THE JETSON (cd ~/ugv), the Pi bridge must be running. Gimbal only, never drives.
#
#   ./run_test.sh <name> --prompt "a person" [--variant v4] [--duration 30] [--offset 35]
#                 [--scenario walk_sideways] [--scene lab1] [--notes "..."] [-- extra track.py args]
#
#   ./run_test.sh bp_static_01 --prompt "a black backpack" --offset 35 --scenario static_offset --duration 20
#   ./run_test.sh walk_01 --prompt "a person" --scenario walk_sideways --notes "Ivan, 2.5 m, slow" -- --kp 0.3
#
# --offset DEG turns the gimbal to pan DEG before the start (target starts off-centre: settle test).
# Everything of one test lands in rec/<name>/ (git-ignored):
#   frames/ frames.csv meta.json   from record.py (every camera frame, replayable offline)
#   track.csv track_stdout.txt     from track.py (closed-loop log, LOCK / LOST / RE-ACQUIRED events)
#   test.json                      prompt, variant, scenario, all args, code version (git commit or file hashes)
# Score it: python eval/score_track.py rec/<name> [rec/<other> ...]
set -euo pipefail
cd "$(dirname "$0")"

usage() { sed -n '2,18p' "$0"; exit 1; }
NAME=${1:-}
[[ -z "$NAME" || "$NAME" == -* ]] && usage
shift
PROMPT="" VARIANT=v4 DURATION=30 OFFSET="" SCENARIO="" SCENE=lab NOTES=""
EXTRA=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --prompt) PROMPT=$2; shift 2 ;;
        --variant) VARIANT=$2; shift 2 ;;
        --duration) DURATION=$2; shift 2 ;;
        --offset) OFFSET=$2; shift 2 ;;
        --scenario) SCENARIO=$2; shift 2 ;;
        --scene) SCENE=$2; shift 2 ;;
        --notes) NOTES=$2; shift 2 ;;
        --) shift; EXTRA=("$@"); break ;;
        *) echo "unknown option $1"; usage ;;
    esac
done
[[ -z "$PROMPT" ]] && { echo "--prompt is required"; exit 1; }
ROBOT=${ROBOT:-10.0.0.1}
PY=${PY:-venv/bin/python}
DIR=rec/$NAME
[[ -e "$DIR" ]] && { echo "$DIR already exists -- pick another name (never overwrite a recording)"; exit 1; }
for f in track.py detector.py tracker.py record.py calib.npz "$PY"; do
    [[ -e "$f" ]] || { echo "missing $f in $(pwd) -- copy it from the repo first"; exit 1; }
done
# another tracker would fight over the gimbal (match python processes only, not this script's own command line)
if pgrep -ax "python[0-9.]*" | grep -E "track\.py|laptop_approach|laptop_v1|gimbal_probe"; then
    echo "a tracker is already running (above) -- stop it first"; exit 1
fi

if [[ -n "$OFFSET" ]]; then
    "$PY" - "$ROBOT" "$OFFSET" <<'PY'
import json, sys, time, zmq
c = zmq.Context(); s = c.socket(zmq.SUB); s.setsockopt(zmq.SUBSCRIBE, b""); s.setsockopt(zmq.CONFLATE, 1)
s.setsockopt(zmq.RCVTIMEO, 3000); s.connect(f"tcp://{sys.argv[1]}:5555")
p = c.socket(zmq.PUSH); p.connect(f"tcp://{sys.argv[1]}:5556")
h = json.loads(s.recv().split(b"\n", 1)[0])
p.send_json({"frame_id": h["frame_id"], "t_capture": h["t_capture"], "pan": float(sys.argv[2]), "tilt": 0.0,
             "spd": 0, "acc": 0})
time.sleep(2.0)                     # 40 deg at ~90 deg/s + 0.22 s delay, with margin
print(f"gimbal at pan {sys.argv[2]}", flush=True)
PY
fi

TMP=$(mktemp -d)
"$PY" -u track.py --robot "$ROBOT" --prompt "$PROMPT" --variant "$VARIANT" --headless --view-port 5560 \
    --duration "$DURATION" --log "$TMP/track.csv" "${EXTRA[@]}" > "$TMP/track_stdout.txt" 2>&1 &
TRACK=$!
trap 'kill $TRACK 2>/dev/null || true' EXIT
# start recording when the model is loaded (track.py's --duration clock starts there too)
until grep -q "ready, waiting" "$TMP/track_stdout.txt"; do
    kill -0 $TRACK 2>/dev/null || { cat "$TMP/track_stdout.txt"; echo "track.py died"; exit 1; }
    sleep 0.2
done
echo "track.py $VARIANT ready, recording $DURATION s to $DIR (watch: view.py --host <jetson>)"
"$PY" -u record.py --robot "$ROBOT" --name "$NAME" --scene "$SCENE" --prompt "$PROMPT" \
    --notes "$NOTES" --duration "$DURATION" --no-preview | grep -E "RECORDING|saved|no frame" || true
wait $TRACK || true
trap - EXIT
mkdir -p "$DIR"            # keep the track log even if record.py failed
grep -v -i -E "warn|terminate called" "$TMP/track_stdout.txt" > "$DIR/track_stdout.txt" || true
mv "$TMP/track.csv" "$DIR/track.csv"
rm -rf "$TMP"

# code version: git commit if this is a checkout, else hashes of the files that decide the behaviour
COMMIT=$(git rev-parse --short HEAD 2>/dev/null || echo "")
HASHES=$(sha1sum track.py detector.py tracker.py 2>/dev/null | awk '{printf "%s%s:%s", (NR>1?",":""), $2, substr($1,1,10)}')
T_NAME=$NAME T_PROMPT=$PROMPT T_VARIANT=$VARIANT T_SCENARIO=$SCENARIO T_SCENE=$SCENE T_NOTES=$NOTES \
T_DURATION=$DURATION T_OFFSET=$OFFSET T_ARGS="${EXTRA[*]:-}" T_COMMIT=$COMMIT T_HASHES=$HASHES \
"$PY" - "$DIR/test.json" <<'PY'
import json, os, sys
e = lambda k: os.environ.get("T_" + k, "")
json.dump({"name": e("NAME"), "prompt": e("PROMPT"), "variant": e("VARIANT"), "scenario": e("SCENARIO"),
           "scene": e("SCENE"), "notes": e("NOTES"), "duration_s": float(e("DURATION")),
           "offset_deg": float(e("OFFSET")) if e("OFFSET") else None, "track_args": e("ARGS"),
           "git_commit": e("COMMIT") or None, "file_hashes": e("HASHES")}, open(sys.argv[1], "w"), indent=2)
PY
grep -E "LOCK|LOST|RE-ACQ|template" "$DIR/track_stdout.txt" || echo "(never locked)"
echo "saved $DIR -- score: $PY eval/score_track.py $DIR"
