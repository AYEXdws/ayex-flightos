#!/usr/bin/env bash
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
: "${JSBSIM_ROOT:?Set JSBSIM_ROOT to a JSBSim install prefix containing include/JSBSim and lib/libJSBSim.a}"

OUT="${AYEX_JSBSIM_RUNNER:-$REPO/jsbsim_validation/jsbsim_closed_loop}"
FLIGHT_BUILD="${AYEX_BUILD_DIR:-$REPO/build}"
CXX="${CXX:-c++}"
JSBSIM_LIB="${JSBSIM_LIB:-$JSBSIM_ROOT/lib/libJSBSim.a}"

if [[ ! -f "$JSBSIM_LIB" ]]; then
  echo "Missing JSBSim static library: $JSBSIM_LIB" >&2
  exit 2
fi
if [[ ! -d "$JSBSIM_ROOT/include/JSBSim" ]]; then
  echo "Missing JSBSim headers: $JSBSIM_ROOT/include/JSBSim" >&2
  exit 2
fi

case "$(uname -s)" in
  Darwin) BRIDGE_NAME="libayex_flight_bridge.dylib" ;;
  *)      BRIDGE_NAME="libayex_flight_bridge.so" ;;
esac
if [[ ! -f "$FLIGHT_BUILD/$BRIDGE_NAME" ]]; then
  echo "Missing FlightOS shared library: $FLIGHT_BUILD/$BRIDGE_NAME" >&2
  echo "Build the project first and/or set AYEX_BUILD_DIR." >&2
  exit 2
fi

"$CXX" -std=c++17 -O2 -Wall -Wextra -Wpedantic \
  -I"$REPO/include" -I"$JSBSIM_ROOT/include" -I"$JSBSIM_ROOT/include/JSBSim" \
  "$REPO/jsbsim_validation/jsbsim_closed_loop.cpp" \
  "$JSBSIM_LIB" \
  -L"$FLIGHT_BUILD" -layex_flight_bridge \
  -Wl,-rpath,"$FLIGHT_BUILD" -lpthread -ldl -lm -o "$OUT"

echo "$OUT"
