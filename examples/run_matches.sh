#!/bin/bash
# Runs N matches (fresh simulator each time) of play_match.py and counts "[Score]" lines from the simulator log.
# usage: examples/run_matches.sh [N] [seconds] [outdir]
N=${1:-10}; SECS=${2:-60}; OUT=${3:-/tmp/matches}
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; mkdir -p "$OUT"
PY=${PYTHON:-/usr/local/bin/python3}
for i in $(seq 1 "$N"); do
  pkill -f simulator/build/simulator; sleep 2
  ( cd "$ROOT" && ROBOCUP_AUTOSTART=1 ./run_simulator.sh > "$OUT/sim_$i.log" 2>&1 & )
  sleep 5
  ( cd "$ROOT/examples" && PYTHONPATH=../python timeout $((SECS + 60)) "$PY" -u play_match.py "$SECS" > "$OUT/py_$i.log" 2>&1 )
  Y=$(grep -c "Goal in the blue goal" "$OUT/sim_$i.log"); B=$(grep -c "Goal in the yellow goal" "$OUT/sim_$i.log")
  echo "match $i: yellow $Y : $B blue" | tee -a "$OUT/summary.txt"
done
pkill -f simulator/build/simulator
