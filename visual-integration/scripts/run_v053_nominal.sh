#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h:h}"
source_dir="${1:-$project_dir/..}"
runner="$project_dir/.runtime/jsbsim_closed_loop"
if [[ ! -x "$runner" ]]; then
  "$project_dir/scripts/build_v053_macos.sh" "$source_dir"
fi

mkdir -p "$project_dir/out"
summary="$project_dir/out/v053-nominal-$(date +%Y%m%d-%H%M%S).json"
"$project_dir/scripts/run_live_v053.sh" "$runner" \
  --models "$source_dir/jsbsim_validation/models" \
  --scenario nominal --seed 42 --duration 65 --json "$summary"

echo "Acceptance summary: $summary"
