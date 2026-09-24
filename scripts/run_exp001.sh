#!/usr/bin/env bash
# Run MorphFlightLab exp001 end-to-end.
#
# Usage:
#   Terminal A:  ./scripts/run_exp001.sh bridge     # 启动 pj_bridge（后台常驻）
#   Terminal B:  ./scripts/run_exp001.sh run        # 跑实验 + 录制 MCAP
#   Terminal C:  ./scripts/run_exp001.sh replay     # 回放最新一次录制
#
# Prereq: source 顺序已在脚本内固定，无需手动 source。
set -e

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EXP_YAML="$ROOT_DIR/experiments/vector_pendulum/exp001.yaml"
BAG_DIR="$ROOT_DIR/logs/exp001/exp001_step_response_bag"

source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$ROOT_DIR/ros2_ws/install/setup.bash"
source "$HOME/ws_pj_bridge/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

case "${1:-help}" in
  bridge)
    echo "[run_exp001] starting pj_bridge (Ctrl+C to stop)"
    exec ros2 run pj_bridge pj_bridge_ros2
    ;;
  run)
    echo "[run_exp001] launching experiment: $EXP_YAML"
    exec ros2 launch morphflight_experiments exp001.launch.py
    ;;
  replay)
    if [ ! -d "$BAG_DIR" ]; then
      echo "[run_exp001] no recording found at $BAG_DIR"
      echo "[run_exp001] run './scripts/run_exp001.sh run' first"
      exit 1
    fi
    echo "[run_exp001] replaying $BAG_DIR (Ctrl+C to stop)"
    exec ros2 bag play "$BAG_DIR" --loop
    ;;
  *)
    cat <<USAGE
MorphFlightLab exp001 runner

Usage: $0 <command>
  bridge    Start pj_bridge (keep running in terminal A)
  run       Launch exp001 + record MCAP (terminal B)
  replay    Replay latest MCAP recording (terminal C)

Typical workflow:
  Terminal A:  $0 bridge
  Terminal B:  $0 run
  Terminal C:  $0 replay
USAGE
    ;;
esac
