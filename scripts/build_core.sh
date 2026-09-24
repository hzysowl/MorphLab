#!/usr/bin/env bash
# Build MorphFlight core standalone (no ROS, no MuJoCo).
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(dirname "$SCRIPT_DIR")"
CORE_DIR="$ROOT_DIR/core"
BUILD_DIR="$CORE_DIR/build"

echo "==> Configuring MorphFlight core"
cmake -S "$CORE_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release

echo "==> Building"
cmake --build "$BUILD_DIR" -j"$(nproc)"

echo "==> Running tests"
cd "$BUILD_DIR" && ctest --output-on-failure

echo "==> MorphFlight core OK"