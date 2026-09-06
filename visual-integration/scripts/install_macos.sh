#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h:h}"
with_gazebo=0
with_jsbsim=0
download_data=0
for option in "$@"; do
  case "$option" in
    --with-gazebo) with_gazebo=1 ;;
    --with-jsbsim) with_jsbsim=1 ;;
    --download-data) download_data=1 ;;
    *) echo "Unknown option: $option"; exit 2 ;;
  esac
done

if [[ "$(uname -m)" != "arm64" ]]; then
  echo "Warning: this setup was verified on Apple Silicon; detected $(uname -m)."
fi

if ! command -v brew >/dev/null 2>&1; then
  echo "Homebrew is required: https://brew.sh"
  exit 1
fi

if [[ ! -x /Applications/FlightGear.app/Contents/MacOS/FlightGear ]]; then
  brew install --cask flightgear
fi

python3 -m venv --system-site-packages "$project_dir/.venv"
"$project_dir/.venv/bin/python" -m pip install --upgrade pip
if [[ -s "$project_dir/requirements.txt" ]]; then
  "$project_dir/.venv/bin/python" -m pip install -r "$project_dir/requirements.txt"
fi

if (( download_data )); then
  runtime_dir="$project_dir/.runtime"
  archive="$runtime_dir/FlightGear-2024.1.7-data.txz"
  fgdata_dir="$runtime_dir/fgdata-2024.1.7"
  mkdir -p "$runtime_dir" "$fgdata_dir"
  if [[ ! -f "$fgdata_dir/defaults.xml" ]]; then
    curl -L --fail --retry 3 --continue-at - \
      -o "$archive" \
      "https://sourceforge.net/projects/flightgear/files/release-2024.1/FlightGear-2024.1.7-data.txz/download"
    tar -xf "$archive" -C "$fgdata_dir" --strip-components=1
  fi
  echo "FlightGear data: $fgdata_dir"
fi

if (( with_gazebo )); then
  brew tap osrf/simulation
  if brew help trust >/dev/null 2>&1; then
    brew trust osrf/simulation
  fi
  if ! brew install gz-harmonic; then
    if brew list --versions gz-harmonic >/dev/null 2>&1 && gz sim --versions >/dev/null 2>&1; then
      echo "Gazebo Harmonic is installed; continuing despite a non-Gazebo Homebrew link warning."
    else
      exit 1
    fi
  fi
fi

if (( with_jsbsim )); then
  brew install cmake ninja
  jsbsim_source="$project_dir/.runtime/jsbsim-source"
  jsbsim_build="$project_dir/.runtime/jsbsim-build"
  jsbsim_prefix="$project_dir/.runtime/jsbsim-prefix"
  if [[ ! -f "$jsbsim_prefix/lib/libJSBSim.a" ]]; then
    if [[ ! -d "$jsbsim_source/.git" ]]; then
      git clone --filter=blob:none https://github.com/JSBSim-Team/jsbsim.git "$jsbsim_source"
    fi
    git -C "$jsbsim_source" checkout 9a0b0282
    cmake -S "$jsbsim_source" -B "$jsbsim_build" -G Ninja \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$jsbsim_prefix" \
      -DBUILD_SHARED_LIBS=OFF -DBUILD_DOCS=OFF -DBUILD_PYTHON_MODULE=OFF
    cmake --build "$jsbsim_build" --parallel
    cmake --install "$jsbsim_build"
  fi
  echo "JSBSim 1.3.2.dev1 prefix: $jsbsim_prefix"
fi

echo "AYEX visual integration dependencies are ready."
