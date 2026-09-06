#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$ROOT/out/v0.4-reproduced"

"$ROOT/scripts/build_and_test.sh"
"$ROOT/scripts/sanitize_test.sh"
rm -rf "$OUT"
mkdir -p "$OUT/scenarios" "$OUT/monte_carlo"

for scenario in nominal crosswind motor_degradation combined airspeed_failure; do
  "$ROOT/build/ayex_hybrid_sim" \
    --scenario "$scenario" \
    --duration 45 \
    --seed 42 \
    --csv "$OUT/scenarios/${scenario}.csv" \
    --summary-json "$OUT/scenarios/${scenario}.json"
done

"$ROOT/build/ayex_hybrid_monte_carlo" \
  --scenario nominal --count 1000 --seed-base 20000 --duration 45 \
  --csv "$OUT/monte_carlo/nominal_1000.csv" \
  --summary-json "$OUT/monte_carlo/nominal_1000_summary.json"

"$ROOT/build/ayex_hybrid_monte_carlo" \
  --scenario combined --count 1000 --seed-base 40000 --duration 45 \
  --csv "$OUT/monte_carlo/combined_1000.csv" \
  --summary-json "$OUT/monte_carlo/combined_1000_summary.json"

"$ROOT/build/ayex_hybrid_monte_carlo" \
  --scenario airspeed_failure --count 500 --seed-base 60000 --duration 45 \
  --csv "$OUT/monte_carlo/airspeed_failure_500.csv" \
  --summary-json "$OUT/monte_carlo/airspeed_failure_500_summary.json"

echo "Full v0.4 validation results: $OUT"
