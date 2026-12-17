#!/usr/bin/env bash
# No argument: reanalyse saved evidence. A new directory: run ten fresh games.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
evidence="$root/docs/personal-project/evidence/sc9"
python="${PYTHON:-}"
if [[ -z "$python" ]]; then
    while IFS= read -r candidate; do
        if "$candidate" -B -c 'import numpy, cv2, grpc' 2>/dev/null; then
            python="$candidate"
            break
        fi
    done < <(type -ap python3)
fi
if [[ -z "$python" ]]; then
    echo "Set PYTHON to an interpreter with python/requirements.txt installed." >&2
    exit 1
fi
out="${1:-$evidence}"
movie=Edge-UGAMM_01h10-01h19.mp4
if [[ $# -gt 1 ]]; then
    echo "Usage: $0 [new-directory]" >&2
    exit 2
fi
if [[ $# -eq 1 ]]; then
    mkdir "$out"
    cp "$evidence/$movie" "$evidence/manual.csv" "$out/"
    cmake --build "$root/simulator/build"
    caffeinate -di "$python" -B "$root/examples/record_sc9.py" "$out"
fi
"$python" -B "$root/examples/track_sc9.py" "$out/$movie" "$out" --scan
"$python" -B "$root/examples/measure_match_feel.py" "$out"
"$python" -B "$root/examples/check_sc9.py" "$out"
