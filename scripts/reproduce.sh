#!/usr/bin/env bash
# Reproduces the headline result from a fresh clone: build, test, track the nuScenes
# validation set with configs/best.json, score it with the official devkit, and check
# that AMOTA is 0.667.
#
# Usage: scripts/reproduce.sh
# Needs: data/v1.0-trainval (nuScenes tables), the CenterPoint detection file in
# data/detections/, CMake, Ninja, a C++17 compiler, and Python 3 with nuscenes-devkit.
# Output: results/reproduce/ (submission, scorer output, logs)
set -euo pipefail
cd "$(dirname "$0")/.."

expected="0.667"
detections="data/detections/infos_val_10sweeps_withvelo_filter_True.json"
tables="data/v1.0-trainval"
out="results/reproduce"
start=$(date +%s)

echo "[1/4] Checking inputs"
missing=0
[ -d "$tables" ] || { echo "  missing: $tables (nuScenes v1.0-trainval metadata tables)"; missing=1; }
[ -f "$detections" ] || { echo "  missing: $detections (CenterPoint val detections)"; missing=1; }
python3 -c "import nuscenes" 2>/dev/null || { echo "  missing: nuscenes-devkit (activate .venv or pip install nuscenes-devkit)"; missing=1; }
[ "$missing" -eq 0 ] || exit 1
echo "  ok"

echo "[2/4] Building (Release) and running tests"
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build build > /dev/null
ctest --test-dir build --output-on-failure | grep -E "tests passed|tests failed"

echo "[3/4] Tracking the validation set with configs/best.json"
mkdir -p "$out"
./build/apps/run_tracker "$detections" "$tables" "$out/submission.json" configs/best.json \
  > "$out/run.log"
echo "  done, log in $out/run.log"

echo "[4/4] Scoring with the official nuScenes devkit (about 15 minutes)"
scripts/evaluate.sh "$out/submission.json" "$out/eval" > "$out/eval.log" 2>&1

python3 - "$out/eval/metrics_summary.json" "$expected" "$(( $(date +%s) - start ))" <<'PY'
import json, sys
m = json.load(open(sys.argv[1]))
expected, seconds = float(sys.argv[2]), int(sys.argv[3])
amota = m["amota"]
print(f"  AMOTA {amota:.3f}  recall {m['recall']:.3f}  IDS {int(m['ids'])}  ({seconds // 60} min {seconds % 60} s)")
if abs(amota - expected) < 0.0005:
    print(f"PASS: AMOTA matches {expected}")
else:
    print(f"FAIL: expected {expected}, got {amota:.3f}")
    sys.exit(1)
PY
