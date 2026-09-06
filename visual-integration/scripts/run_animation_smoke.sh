#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h:h}"
speed="${1:-1}"

"$project_dir/scripts/run_flightgear.sh"

echo "FlightGear launcher appears only on first use: select AYEX dual tilt-rotor VTOL and click Fly."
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

"$python_bin" "$project_dir/tools/telemetry_to_flightgear.py" --demo --speed "$speed"
