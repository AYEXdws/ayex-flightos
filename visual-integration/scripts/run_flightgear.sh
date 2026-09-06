#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h:h}"
out_dir="$project_dir/out"
mkdir -p "$out_dir"

fgfs_bin="${FGFS_BIN:-/Applications/FlightGear.app/Contents/MacOS/FlightGear}"
if [[ ! -x "$fgfs_bin" ]]; then
  fgfs_bin="$(command -v fgfs || true)"
fi
if [[ -z "$fgfs_bin" || ! -x "$fgfs_bin" ]]; then
  echo "FlightGear not found. Run scripts/install_macos.sh first."
  exit 1
fi

if nc -z 127.0.0.1 5501 >/dev/null 2>&1; then
  echo "Reusing the running FlightGear simulation on ports 5500/5501."
  exit 0
fi

fg_root="${FG_ROOT_PATH:-}"
if [[ -z "$fg_root" && -f "$project_dir/.runtime/fgdata-2024.1.7/defaults.xml" ]]; then
  fg_root="$project_dir/.runtime/fgdata-2024.1.7"
fi
if [[ -z "$fg_root" && -f "$project_dir/../../work/fgdata_2024_1/defaults.xml" ]]; then
  fg_root="${project_dir:A:h:h}/work/fgdata_2024_1"
fi
if [[ -z "$fg_root" || ! -f "$fg_root/defaults.xml" ]]; then
  echo "Matching FlightGear 2024.1.7 data was not found."
  echo "Run: ./scripts/install_macos.sh --download-data"
  echo "Or set FG_ROOT_PATH to the extracted data directory."
  exit 1
fi

if [[ -f "$out_dir/flightgear.pid" ]]; then
  old_pid="$(<"$out_dir/flightgear.pid")"
  if kill -0 "$old_pid" 2>/dev/null; then
    echo "FlightGear is already running (PID $old_pid)."
    exit 0
  fi
fi

env -u FG_LAUNCHER "$fgfs_bin" \
  --launcher=0 \
  --fg-root="$fg_root" \
  --fg-scenery="$fg_root/Scenery" \
  --fg-aircraft="$project_dir/flightgear/Aircraft" \
  --aircraft=AYEX-Tilt \
  --fdm=null \
  --native-fdm=socket,in,60,,5500,udp \
  --telnet=5501 \
  --airport=BIKF \
  --runway=11 \
  --timeofday=noon \
  --disable-ai-models \
  --disable-real-weather-fetch \
  --disable-terrasync \
  --disable-sound \
  --prop:/sim/startup/xsize=1280 \
  --prop:/sim/startup/ysize=800 \
  "$@" \
  >"$out_dir/flightgear.log" 2>&1 &

fg_pid=$!
echo "$fg_pid" > "$out_dir/flightgear.pid"
echo "FlightGear started (PID $fg_pid). Log: $out_dir/flightgear.log"
