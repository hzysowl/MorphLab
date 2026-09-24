# Experiment Workflow

## Purpose

Define a stable YAML schema for MorphFlightLab experiments so that:
- parameters are never hard-coded in source
- the same experiment can later be replayed against different flight-control
  adapters (PX4, ArduPilot, custom) in identical physical conditions
- results are comparable across adapters

## YAML Schema

    name: <string>                     # unique experiment id
    description: <string>              # human readable
    parameters:
      servo_tau: <float>               # [s] servo first-order time constant
      physics_dt: <float>              # [s] physics step
      publish_rate_hz: <int>           # state publish rate
      duration_s: <float>              # total run length

    sequence:                          # time-ordered commands
      - [<t_seconds>, <thrust_N>, <tilt_rad>]
      ...

    record:
      topics: [<topic>, ...]           # topics to capture
      output_dir: <path>               # where MCAP goes

## Rules

1. All quantities in SI units. Angles in radians. Frame conventions
   defined in `docs/coordinate_system.md`.
2. `sequence` entries must be sorted by `t_seconds`; ties are not allowed.
3. `duration_s` must be >= last sequence time.
4. Output directory is created if missing.
5. Recording is MCAP (`-s mcap`) so single file, easy to share.

## Future: multi-adapter comparison

When `adapters/` is introduced (post-V0.1), an experiment gains an optional
field:

    adapters:
      - px4
      - ardupilot
      - dragon_lab

The runner will execute the same `sequence` once per adapter and store one
MCAP per adapter under `output_dir/<adapter>/`. Comparison tools can then
diff them under identical `parameters`.

**V0.1 does not implement this.** It documents the intended contract so that
`morphflight_msgs` and `PhysicsBackend` are not designed in a way that
forecloses it.

## Current experiments

| ID | File | Purpose |
|----|------|---------|
| exp001 | `experiments/vector_pendulum/exp001.yaml` | Tilt step response, fixed thrust |
