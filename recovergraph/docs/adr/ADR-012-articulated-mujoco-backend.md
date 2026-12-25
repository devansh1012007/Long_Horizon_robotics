# ADR-012: Articulated MuJoCo backend

- **Status:** Proposed — deferred to Milestone 1
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §3.1, Milestone 1 (open decisions 6/10)

## Context

The existing MuJoCo backend moves a mocap hand (§2): an end-effector
abstraction adequate for recovery research but not for articulated
visualization, joint telemetry or servo-faithful behaviour. Milestone 1
requires at least one non-mocap articulated arm in simulation while the
existing backend remains available (ADR-001, Milestone 1 acceptance).

## Decision

- Keep the existing mocap research backend unchanged: formal evaluation
  results must stay reproducible (§9.5, Milestone 1 acceptance).
- Add an articulated MuJoCo backend as a separate `rgsim.articulated`
  module (Milestone 1), generated from the robot profile/URDF so the
  same model drives the simulator, the digital twin and the firmware
  configuration — the IRobots YAML->MJCF generation pattern.
- The articulated backend implements the same `RobotAdapter` contract
  (via `kinematic_sim`-style adapter) and the same `joint_order`, so a
  task definition runs unchanged across backends (§21.17).
- Joint-state animation in Robot Studio reads the profile joint ordering,
  never an independent hard-coded model (§10.10).

## Consequences

+ Research comparisons (mocap vs articulated) stay cleanly separated by
  backend labels (§3.1).
- Deferred: no articulated MJCF generation exists yet; the kinematic
  simulation adapter covers algorithm development in the meantime.

## Test requirements

Milestone 1 acceptance: FK/IK tests cover reachable/unreachable/limit
cases; animation uses profile joint ordering; existing research result
records unchanged.
