#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h:h}"
exec "$project_dir/scripts/run_verified_physics.sh" "${1:-${VISUAL_SPEED:-1}}"
