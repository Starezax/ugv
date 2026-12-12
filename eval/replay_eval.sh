#!/usr/bin/env bash
# replay_eval.sh -- replays recorded tests (rec/<name> from run_test.sh) through track.py and scores them, so a code or
# parameter change can be checked on the same footage. Perception only (detector, tracker, V4 identity): the replay
# does not react to gimbal commands; replay_bridge.py --orig sends the recorded gimbal angles, so track.py's gimbal model
# sees what the robot did. Run it where the recordings are; on the Jetson the timing matches the robot (GPU).
#
#   eval/replay_eval.sh <tag> rec/walk_01 rec/walk_02 ... [-- extra track.py args]
#   TRACK=track_old.py eval/replay_eval.sh old rec/walk_*          (another version of track.py)
#   GT=eval/gt_walks.json REPEAT=3 eval/replay_eval.sh new rec/walk_*
#
# Logs: runs/replay/<tag>/<name>[_<rep>].csv, scored with eval/score_track.py --gt $GT at the end.
set -euo pipefail
cd "$(dirname "$0")/.."
TAG=${1:?usage: eval/replay_eval.sh <tag> rec/<name>... [-- extra track.py args]}
shift
SEQS=()
while [[ $# -gt 0 && "$1" != "--" ]]; do SEQS+=("$1"); shift; done
[[ "${1:-}" == "--" ]] && shift
EXTRA=("$@")
PY=${PY:-$( [[ -x venv/bin/python ]] && echo venv/bin/python || echo python3 )}
TRACK=${TRACK:-track.py}
VARIANT=${VARIANT:-v4}
GT=${GT:-eval/gt_walks.json}
REPEAT=${REPEAT:-1}
OUT=runs/replay/$TAG
mkdir -p "$OUT"
if pgrep -ax "python[0-9.]*" | grep -E "track|replay_bridge|approach"; then
    echo "a tracker or replay is already running (above) -- stop it first"; exit 1
fi

LOGS=()
for seq in "${SEQS[@]}"; do
    name=$(basename "$seq")
    prompt=$("$PY" -c "import json,sys; print(json.load(open(sys.argv[1]))['prompt'])" "$seq/test.json")
    n=$(ls "$seq/frames" | wc -l)
    dur=$("$PY" -c "print($n / 20.0 + 2.0)")
    for rep in $(seq 1 "$REPEAT"); do
        if [[ $REPEAT -gt 1 ]]; then log=$OUT/${name}_$rep.csv; else log=$OUT/$name.csv; fi
        "$PY" -u "$TRACK" --robot 127.0.0.1 --prompt "$prompt" --variant "$VARIANT" --headless --duration "$dur" \
            --log "$log" "${EXTRA[@]}" > "${log%.csv}_stdout.txt" 2>&1 &
        trk=$!
        until grep -q "ready, waiting" "${log%.csv}_stdout.txt"; do
            kill -0 $trk 2>/dev/null || { tail -5 "${log%.csv}_stdout.txt"; echo "track died"; exit 1; }
            sleep 0.2
        done
        "$PY" replay_bridge.py --seq "$seq" --orig --fps 20 > /dev/null 2>&1
        wait $trk || true
        echo "$name rep $rep: $(grep -E -c "LOCK|RE-ACQ" "${log%.csv}_stdout.txt") locks, $(grep -c "ID LOST" "${log%.csv}_stdout.txt" || true) ID LOST, $(grep -c "^LOST" "${log%.csv}_stdout.txt" || true) LOST"
        LOGS+=("$log")
    done
done
# labels are keyed <name>/<frame>.jpg: score_track takes the name from the log file name (strip _<rep>)
"$PY" - "$GT" "${LOGS[@]}" <<'PY'
import json, os, re, subprocess, sys
gt, logs = sys.argv[1], sys.argv[2:]
for lg in logs:          # one labels file per log, keyed by the log's own name
    name = re.sub(r"_\d+$", "", os.path.splitext(os.path.basename(lg))[0])
    stem = os.path.splitext(os.path.basename(lg))[0]
    g = {k.replace(name + "/", stem + "/", 1): v for k, v in json.load(open(gt)).items() if k.startswith(name + "/")}
    json.dump(g, open(lg[:-4] + "_gt.json", "w"))
PY
for lg in "${LOGS[@]}"; do "$PY" eval/score_track.py "$lg" --gt "${lg%.csv}_gt.json" | sed -n 3p; done \
    | (echo "| run | var | 1st lock s | locked | tracked | settle s | err mean | err p90 | sd pan | sd tilt | lost | recov s | id rej | id sim | det age ms | correct | wrong | missed |"; echo "|---|"; cat)
