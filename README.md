# MorphFlightLab

Research platform for morphing aerial robots.

**V0.1 scope**: pure C++ core layer + Vector-Thrust Pendulum minimal loop
on MuJoCo, reusing the existing ROS 2 → PlotJuggler 4 observation chain.

---

## What works today

| Layer | Component | Verified |
|---|---|---|
| Core (C++) | 6 data structs + `PhysicsBackend` | ✅ 9/9 ctest |
| MuJoCo backend | `VectorPendulumMujocoBackend` (MuJoCo 3.12.0) | ✅ 8/8 ctest |
| ROS 2 adapter | `/morphflight/vector_pendulum/{state,command}` | ✅ |
| Visualization | WSL ROS 2 → pj_bridge → Windows PJ4 | ✅ |
| Experiment | exp001 step response, MCAP recording + replay | ✅ |

---

## Reproduce exp001 in 5 minutes

**Prerequisite**: WSL2 Ubuntu 22.04, ROS 2 Humble, MuJoCo 3.12.0 (via
`mujoco_vendor`), pj_bridge, and PlotJuggler 4 on Windows are already installed
and working. See `docs/` for setup details.

### Terminal A — observation bridge

    ~/MorphFlightLab/scripts/run_exp001.sh bridge

Wait for: `Returning N topics to client` in the log.

### Terminal B — run experiment

    ~/MorphFlightLab/scripts/run_exp001.sh run

Expected output:

    [exp] t=0.00s  thrust=20.0  tilt=0.0
    [exp] t=1.00s  thrust=20.0  tilt=0.2
    [exp] t=2.00s  thrust=20.0  tilt=-0.2
    ...
    [exp] done

### Windows PJ4 — observe

1. Connect `ws://localhost:9090`
2. Expand `morphflight/vector_pendulum/state`
3. Drag `theta`, `alpha_cmd`, `alpha_actual`, `thrust_cmd`, `fx`, `fz` into plots

### Terminal C — replay

    ~/MorphFlightLab/scripts/run_exp001.sh replay

PJ4 should show the same curves as the live run.

---

## Build from scratch

    # Core only (no ROS, no MuJoCo)
    bash scripts/build_core.sh

    # MuJoCo backend (no ROS)
    bash scripts/build_backend_mujoco.sh

    # ROS 2 packages
    cd ros2_ws
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash
    colcon build --symlink-install

---

## Directory layout

    core/               Pure C++ types + PhysicsBackend interface (no ROS/MuJoCo)
    backends/mujoco/    MuJoCo implementations of PhysicsBackend
    ros2_ws/src/        ROS 2 packages: msgs / bridge / experiments
    models/             MJCF models
    experiments/        Experiment YAML definitions
    logs/               MCAP recordings (gitignored)
    docs/               Coordinate conventions, workflow, setup notes
    scripts/            One-shot build / run helpers

---

## What is deliberately NOT in V0.1

- PX4 / ArduPilot / Betaflight adapters
- DRAGON / LEGION models
- Cable-driven or tilt-rotor with morphing
- NMPC / RL / system identification
- Actuator identification

The directory skeleton (`core` / `robots` / `backends` / `ros2_ws`) is designed
to accommodate these incrementally via an `adapters/` layer without moving
existing code.
