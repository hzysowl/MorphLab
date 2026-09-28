#!/usr/bin/env bash
# Record a Cart-Pole run to MCAP.
#
# Usage:
#   ./scripts/record_cartpole.sh [duration_seconds] [exp_name]
#
# Example:
#   ./scripts/record_cartpole.sh 20 exp002_noise
set -e

DURATION="${1:-15}"
EXP_NAME="${2:-cartpole_run}"
ROOT="$HOME/MorphFlightLab"
BAG_DIR="$ROOT/logs/$EXP_NAME"

# Clean old recording
rm -rf "$BAG_DIR"
mkdir -p "$BAG_DIR"

# Start the node in the background
source ~/.bashrc
ros2 launch morphflight_experiments cartpole.launch.py > /tmp/cartpole_node.log 2>&1 &
NODE_PID=$!
echo "[rec] node started (pid=$NODE_PID), log=/tmp/cartpole_node.log"

# Give it 2 s to come up
sleep 2

# Start recording
echo "[rec] recording $DURATION s to $BAG_DIR/run"
timeout "$DURATION" ros2 bag record -s mcap -o "$BAG_DIR/run" /cartpole/state || true

# Stop the node
kill "$NODE_PID" 2>/dev/null || true
pkill -f cartpole_node 2>/dev/null || true

echo "[rec] done. Check with: ros2 bag info $BAG_DIR/run"
ros2 bag info "$BAG_DIR/run"
