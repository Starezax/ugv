#!/usr/bin/env bash
# run_live_set.sh -- one scenario with all four variants in a row (live V1-V4 comparison). Runs ON THE JETSON (cd ~/ugv),
# Pi bridge running. Waits for Enter before each run so the people can get back to their start positions.
# The variant order rotates with the repeat number, so no variant always goes first (people get tired / bored).
#
#   ./run_live_set.sh walk_side "a person in a black t-shirt"        # repeat 1 -> walk_side_v1_01 ... walk_side_v4_01
#   ./run_live_set.sh cross "a person in a black t-shirt" 2          # repeat 2 -> cross_*_02
#
# Scenarios (what the people do once the script prints "recording 30 s"):
#   walk_side   target walks slowly back and forth 2-3 m away, a few steps closer / further
#   leave       target + look-alike in view; ~8 s target walks fully out (>= 5 s), comes back ~18-20 s
#   cross       target stands / walks slowly; the look-alike walks between camera and target 2-3 times
# Rules: target clearly in view and still for 2-3 s at the start; never press c (pauses the gimbal); q stops a run.
# Score afterwards: venv/bin/python eval/score_track.py rec/<scenario>_v*_<rep>
set -euo pipefail
cd "$(dirname "$0")"
SCEN=${1:?usage: ./run_live_set.sh <walk_side|leave|cross> "<prompt>" [repeat]}
PROMPT=${2:?give the prompt, e.g. \"a person in a black t-shirt\"}
REP=$(printf "%02d" "${3:-1}")
case "$SCEN" in walk_side) S=walk_sideways ;; leave) S=leave_return ;; cross) S=crossing ;; *) echo "unknown scenario $SCEN"; exit 1 ;; esac
ORDER=(v1 v2 v3 v4)
k=$(( (10#$REP - 1) % 4 ))
ORDER=("${ORDER[@]:$k}" "${ORDER[@]:0:$k}")
for v in "${ORDER[@]}"; do
    name="${SCEN}_${v}_${REP}"
    if [[ -e "rec/$name" ]]; then echo "rec/$name exists, skipping"; continue; fi
    read -r -p "== $name ($v): people in start positions? Enter = go, s = skip " ans < /dev/tty
    [[ "$ans" == "s" ]] && continue
    ./run_test.sh "$name" --prompt "$PROMPT" --variant "$v" --scenario "$S" --duration 30 || echo "run failed: $name"
done
echo "done -- score: venv/bin/python eval/score_track.py rec/${SCEN}_v*_${REP}"
