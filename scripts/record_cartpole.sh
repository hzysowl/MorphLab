#!/usr/bin/env bash
# Record a Cart-Pole run to MCAP.
#
# Usage:
#   ./scripts/record_cartpole.sh [duration_seconds] [exp_name]
set -e

DURATION="${1:-15}"
EXP_NAME="${2:-cartpole_run}"
ROOT="$HOME/MorphFlightLab"
BAG_DIR="$ROOT/logs/$EXP_NAME"

rm -rf "$BAG_DIR"
mkdir -p "$BAG_DIR"

# --- Start sim node in background ---
source ~/.bashrc
ros2 launch morphflight_experiments cartpole.launch.py > /tmp/cartpole_node.log 2>&1 &
NODE_PID=$!
echo "[rec] node started (pid=$NODE_PID), log=/tmp/cartpole_node.log"
sleep 2

# --- Start recorder in background ---
echo "[rec] recording $DURATION s to $BAG_DIR/run"
ros2 bag record -s mcap -o "$BAG_DIR/run" /cartpole/state > /tmp/cartpole_bag.log 2>&1 &
BAG_PID=$!

# Wait the requested duration
sleep "$DURATION"

# --- Graceful shutdown: send SIGINT once, wait up to 15 s ---
echo "[rec] sending SIGINT to recorder (pid=$BAG_PID)"
kill -INT "$BAG_PID" 2>/dev/null || true

# Wait for the recorder to flush metadata
for i in $(seq 1 15); do
    if ! kill -0 "$BAG_PID" 2>/dev/null; then
        echo "[rec] recorder exited after ${i}s"
        break
    fi
    sleep 1
done

# If still alive, force kill
if kill -0 "$BAG_PID" 2>/dev/null; then
    echo "[rec] recorder did not exit, force killing"
    kill -9 "$BAG_PID" 2>/dev/null || true
fi

# --- Stop sim node ---
kill "$NODE_PID" 2>/dev/null || true
pkill -f cartpole_node 2>/dev/null || true
sleep 1

echo "[rec] done"
ls -la "$BAG_DIR/run" 2>&1
echo "---"
ros2 bag info "$BAG_DIR/run" 2>&1
