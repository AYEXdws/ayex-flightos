#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h:h}"
source_dir="${1:-$project_dir/..}"
runtime_dir="$project_dir/.runtime"
build_dir="$runtime_dir/v053-build"
runner="$runtime_dir/jsbsim_closed_loop"
jsbsim_root="${JSBSIM_ROOT:-$runtime_dir/jsbsim-prefix}"

if [[ ! -f "$source_dir/CMakeLists.txt" ]]; then
  echo "v0.5.3 source not found: $source_dir"
  exit 1
fi
if [[ ! -f "$jsbsim_root/lib/libJSBSim.a" ]]; then
  echo "JSBSim prefix not found. Run: ./scripts/install_macos.sh --with-jsbsim"
  exit 1
fi

mkdir -p "$runtime_dir"
cmake -S "$source_dir" -B "$build_dir" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_dir" --parallel
ctest --test-dir "$build_dir" --output-on-failure

JSBSIM_ROOT="$jsbsim_root" \
AYEX_BUILD_DIR="$build_dir" \
AYEX_JSBSIM_RUNNER="$runner" \
  "$source_dir/jsbsim_validation/scripts/build_runner.sh"

echo "Real v0.5.3 JSBSim runner: $runner"

