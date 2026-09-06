#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h:h}"
python_bin="$project_dir/.venv/bin/python"
if [[ ! -x "$python_bin" ]]; then
  python_bin="$(command -v python3)"
fi

cd "$project_dir"
"$python_bin" -m unittest discover -s tests -v
"$python_bin" tools/validate_assets.py
