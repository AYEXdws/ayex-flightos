#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cmake --preset sanitize -S "$ROOT"
cmake --build --preset sanitize
ctest --preset sanitize --test-dir "$ROOT/build-sanitize"
