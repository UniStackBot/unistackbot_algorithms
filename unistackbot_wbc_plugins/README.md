# unistackbot_wbc_plugins

Morphology-blind Pinocchio + Hierarchical QP (HQP) whole-body control and Ruckig online trajectory generation (OTG) library and ABI v6 `ControlAlgorithm` plugin (`unistackbot_wbc_plugins/wbc_arm`).

## Features

- **Morphology-Blind Kinematic Chains**: Dynamically builds a reduced Pinocchio model from any URDF matching `AlgorithmConfig::command_resources` and `end_effectors`, supporting single-arm, dual-arm, and dual-arm + torso whole-body configurations without hardcoded joint or link names.
- **Preallocated Pure-Eigen Dense QP Solver (`EigenAdmmQpSolver`)**: Scaled ADMM with cached LDLT factorization, adaptive penalty updates, and Schur-complement active-set KKT polishing behind a pluggable `QpSolver` interface.
- **Strict 3-Level Hierarchical QP (HQP)**:
  1. End-effector position tracking (with adaptive SVD singularity damping).
  2. End-effector orientation tracking in the strict null space of Level 1.
  3. Null-space posture regularization in the strict null space of Levels 1 and 2.
  - Discrete jerk/acceleration braking-envelope soft joint limits and optional sphere-sphere / sphere-plane self-collision velocity barriers + smoothstep repulsion.
- **Synchronized Joint & Multi-EE Cartesian OTG**: Uses `unistackbot_common::ruckig` for time-synchronized N-DoF joint trajectories and `4*K`-DoF multi-EE Cartesian trajectories (3K translation + K geodesic SLERP rotation progress DoFs), plus bounded `kStop` braking and `PlanResultDelivery` receipts.

## Plugin Export

- Symbol: `unistackbot_wbc_plugins/wbc_arm`
- Recommended execution mode: `async_worker` (`rt_safe = false`)
- Supported commands: `kJointServo`, `kCartesianServo`, `kJointPlan`, `kCartesianPlan`, `kCartesianPlanOffset`, `kCancelPlan`, `kStop`, `kResume`.

## Build & Test

```bash
colcon build --packages-up-to unistackbot_wbc_plugins
ctest --test-dir build/unistackbot_wbc_plugins --output-on-failure
```
