#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CXX="${CXX:-c++}"
for sketch in "$ROOT"/examples/*/*.ino; do
  echo "[syntax] $(basename "$sketch")"
  "$CXX" -x c++ -std=c++11 -fsyntax-only \
    -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror \
    -DARDUINO=10819 -I"$ROOT/test/host_stubs" -I"$ROOT/test/mocks" -I"$ROOT/src" "$sketch"
done

BUILD="$(mktemp -d)"
trap 'rm -rf "$BUILD"' EXIT
for example in 1 2 3 4 5 6; do
  "$CXX" -std=c++11 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror \
    -DARDUINO=10819 "-DEXAMPLE_CASE=$example" \
    -I"$ROOT/test/host_stubs" -I"$ROOT/test/mocks" -I"$ROOT/src" \
    "$ROOT/src/HBridgeMotor.cpp" "$ROOT/test/mocks/mock_hal.cpp" \
    "$ROOT/test/native/test_example_failures.cpp" -o "$BUILD/example"
  "$BUILD/example"
done
