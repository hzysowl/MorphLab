#!/usr/bin/env bash
# Build MorphFlight MuJoCo backend standalone (no ROS runtime).
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(dirname "$SCRIPT_DIR")"
BACKEND_DIR="$ROOT_DIR/backends/mujoco"
BUILD_DIR="$BACKEND_DIR/build"

echo "==> Configuring MuJoCo backend"
cmake -S "$BACKEND_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release

echo "==> Building"
cmake --build "$BUILD_DIR" -j"$(nproc)"

echo "==> Running tests"
cd "$BUILD_DIR" && ctest --output-on-failure

echo "==> MorphFlight MuJoCo backend OK"
