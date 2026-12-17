#!/bin/bash
# Repeats test_collisions.py N times, fresh simulator each time. usage: run_collision_repeats.sh [N] [outdir]
N=${1:-20}; OUT=${2:-/tmp/coll}; ROOT="$(cd "$(dirname "$0")/.." && pwd)"; mkdir -p "$OUT"
PY=${PYTHON:-/usr/local/bin/python3}
for i in $(seq 1 "$N"); do
  pkill -f simulator/build/simulator; sleep 2
  ( cd "$ROOT" && ROBOCUP_AUTOSTART=0 ./run_simulator.sh > "$OUT/sim_$i.log" 2>&1 & ); sleep 5
  ( cd "$ROOT/examples" && PYTHONPATH=../python timeout 150 "$PY" -u test_collisions.py > "$OUT/run_$i.log" 2>&1 ); rc=$?
  echo "run $i exit $rc: $(grep -i 'min' "$OUT/run_$i.log" | tr '\n' ' ' | cut -c1-200)" | tee -a "$OUT/summary.txt"
done
pkill -f simulator/build/simulator
