#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h:h}"
if (( $# < 1 )); then
  echo "Usage: $0 /path/to/ayex_jsbsim_sim [simulator arguments...]"
echo "The runner appends: --csv <telemetry path>, then replays the real result to FlightGear."
  exit 2
fi

sim_binary="$1"
shift
if [[ ! -x "$sim_binary" ]]; then
  echo "Simulator binary is not executable: $sim_binary"
  exit 1
fi

mkdir -p "$project_dir/out"
run_stamp="$(date +%Y%m%d-%H%M%S)"
telemetry_csv="$project_dir/out/v053-live-$run_stamp.csv"

"$project_dir/scripts/run_flightgear.sh"

connected=0
for _ in {1..600}; do
  if nc -z 127.0.0.1 5501 >/dev/null 2>&1; then
    connected=1
    break
  fi
  sleep 0.25
done
if (( ! connected )); then
  echo "FlightGear did not open its telemetry port within 150 seconds."
  exit 1
fi

python_bin="$project_dir/.venv/bin/python"
if [[ ! -x "$python_bin" ]]; then
  python_bin="$(command -v python3)"
fi

"$sim_binary" "$@" --csv "$telemetry_csv"
"$python_bin" "$project_dir/tools/telemetry_to_flightgear.py" \
  --csv "$telemetry_csv" --speed "${VISUAL_SPEED:-1}"
