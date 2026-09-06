#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$ROOT/out/demo-v0.4"

"$ROOT/scripts/build_and_test.sh"
rm -rf "$OUT"
mkdir -p "$OUT/scenarios" "$OUT/monte_carlo" "$OUT/plots"

for scenario in nominal crosswind motor_degradation combined airspeed_failure; do
  "$ROOT/build/ayex_hybrid_sim" \
    --scenario "$scenario" \
    --duration 45 \
    --seed 42 \
    --csv "$OUT/scenarios/${scenario}.csv" \
    --summary-json "$OUT/scenarios/${scenario}.json"
done

"$ROOT/build/ayex_hybrid_monte_carlo" \
  --scenario nominal \
  --count 100 \
  --seed-base 10000 \
  --duration 45 \
  --csv "$OUT/monte_carlo/nominal_100.csv" \
  --summary-json "$OUT/monte_carlo/nominal_100_summary.json"

"$ROOT/build/ayex_hybrid_monte_carlo" \
  --scenario combined \
  --count 100 \
  --seed-base 20000 \
  --duration 45 \
  --csv "$OUT/monte_carlo/combined_100.csv" \
  --summary-json "$OUT/monte_carlo/combined_100_summary.json"

"$ROOT/build/ayex_hybrid_monte_carlo" \
  --scenario airspeed_failure \
  --count 50 \
  --seed-base 30000 \
  --duration 45 \
  --csv "$OUT/monte_carlo/airspeed_failure_50.csv" \
  --summary-json "$OUT/monte_carlo/airspeed_failure_50_summary.json"

if python3 -c 'import matplotlib' >/dev/null 2>&1; then
  MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/ayex-mpl}" \
    python3 "$ROOT/tools/plot_hybrid_telemetry.py" \
      "$OUT/scenarios/combined.csv" \
      --output-dir "$OUT/plots" \
      --prefix combined \
      --title "AYEX VTOL combined stress"
  MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/ayex-mpl}" \
    python3 "$ROOT/tools/plot_hybrid_monte_carlo.py" \
      "$OUT/monte_carlo/combined_100.csv" \
      --output-dir "$OUT/plots" \
      --prefix combined_100 \
      --title "AYEX VTOL combined stress"
else
  echo "matplotlib not installed; telemetry CSV and JSON reports were still generated."
fi

echo "Demo results: $OUT"
