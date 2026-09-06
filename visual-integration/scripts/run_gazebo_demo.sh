#!/bin/zsh
set -euo pipefail
project_dir="${0:A:h:h}"
python_bin="$project_dir/.venv/bin/python"
if [[ ! -x "$python_bin" ]]; then
  echo "Run scripts/install_macos.sh --with-gazebo first."
  exit 1
fi

"$project_dir/scripts/run_gazebo.sh" &
gz_pid=$!
trap 'kill $gz_pid 2>/dev/null || true' EXIT INT TERM
for _ in {1..80}; do
  if GZ_IP=127.0.0.1 gz service -l 2>/dev/null | grep -q '/world/ayex_visual/set_pose'; then
    break
  fi
  sleep 0.25
done
"$python_bin" "$project_dir/tools/telemetry_to_gazebo.py" --demo --speed "${1:-1}"
