#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${JSBSIM_ROOT:?Set JSBSIM_ROOT to the JSBSim install prefix first}"
BUILD="${AYEX_BUILD_DIR:-$ROOT/build-v053-reproduced}"
OUT="${AYEX_VALIDATION_OUT:-$ROOT/out/v0.5.3-reproduced}"
GENERATOR_ARGS=()
if command -v ninja >/dev/null 2>&1; then
  GENERATOR_ARGS=(-G Ninja)
fi

rm -rf "$BUILD" "$OUT"
mkdir -p "$OUT/jsbsim/deterministic" "$OUT/jsbsim/monte_carlo" "$OUT/logs"

cmake -S "$ROOT" -B "$BUILD" "${GENERATOR_ARGS[@]}" -DCMAKE_BUILD_TYPE=Release | tee "$OUT/logs/configure.txt"
cmake --build "$BUILD" -j | tee "$OUT/logs/build.txt"
ctest --test-dir "$BUILD" --output-on-failure | tee "$OUT/logs/ctest.txt"

AYEX_BUILD_DIR="$BUILD" JSBSIM_ROOT="$JSBSIM_ROOT" \
  "$ROOT/jsbsim_validation/scripts/build_runner.sh" | tee "$OUT/logs/build_jsbsim_runner.txt"

RUNNER="$ROOT/jsbsim_validation/jsbsim_closed_loop"
for scenario in nominal crosswind combined airspeed_loss high_speed_abort; do
  "$RUNNER" \
    --models "$ROOT/jsbsim_validation/models" \
    --scenario "$scenario" \
    --seed 42 \
    --duration 65 \
    --csv "$OUT/jsbsim/deterministic/${scenario}.csv" \
    --json "$OUT/jsbsim/deterministic/${scenario}.json"
done

python3 "$ROOT/jsbsim_validation/run_monte_carlo.py" \
  --runner "$RUNNER" \
  --models "$ROOT/jsbsim_validation/models" \
  --library-dir "$BUILD" \
  --count-per-scenario 100 \
  --seed-base 1000000 \
  --workers "${AYEX_MC_WORKERS:-8}" \
  --duration 65 \
  --runner-timeout 5 \
  --runs-csv "$OUT/jsbsim/monte_carlo/runs.csv" \
  --summary-json "$OUT/jsbsim/monte_carlo/summary.json"

echo "v0.5.3 reproduced evidence: $OUT"
