#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h:h}"
runtime_dir="$project_dir/.runtime"
world="$project_dir/gazebo/worlds/ayex_visual.sdf"

if ! command -v gz >/dev/null 2>&1; then
  echo "Gazebo Harmonic is not installed. Run scripts/install_macos.sh --with-gazebo"
  exit 1
fi

mkdir -p "$runtime_dir"
export GZ_SIM_RESOURCE_PATH="$project_dir/gazebo/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_IP="${GZ_IP:-127.0.0.1}"

gz sim --force-version 8 -s -r -v 2 "$world" >"$runtime_dir/gazebo-server.log" 2>&1 &
server_pid=$!
echo "$server_pid" >"$runtime_dir/gazebo-server.pid"

cleanup() {
  kill "$server_pid" 2>/dev/null || true
  wait "$server_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

for _ in {1..80}; do
  if gz service -l 2>/dev/null | grep -q '/world/ayex_visual/set_pose'; then
    break
  fi
  if ! kill -0 "$server_pid" 2>/dev/null; then
    echo "Gazebo server stopped during startup. See $runtime_dir/gazebo-server.log"
    exit 1
  fi
  sleep 0.25
done

if ! gz service -l 2>/dev/null | grep -q '/world/ayex_visual/set_pose'; then
  echo "Gazebo server did not become ready. See $runtime_dir/gazebo-server.log"
  exit 1
fi

echo "Gazebo server ready."
if [[ "${GZ_HEADLESS:-0}" == "1" ]]; then
  wait "$server_pid"
else
  echo "Opening the macOS GUI as a separate process..."
  gz sim --force-version 8 -g
fi
