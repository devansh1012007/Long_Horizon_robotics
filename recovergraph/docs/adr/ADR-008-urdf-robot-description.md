# ADR-008: Robot description format and URDF support

- **Status:** Proposed
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §4.4-4.5 (open decisions 2/10)

## Context

The kinematic research backend moves an abstract end effector (§2), which
cannot represent an articulated arm. Milestone 1 requires URDF ingestion,
FK/IK, joint limits and trajectory profiles without mandating 6 DOF
(§4.4).

## Decision

- URDF is the primary articulated robot description format. A minimal,
  strict parser (`rg_robot/kinematics/urdf.py`) reads the kinematic subset
  (links, joints, origins, axes, limits) and refuses files it cannot
  fully understand. Full URDF/mesh support for the visual twin is a
  Milestone 4 concern.
- `Kinematics` (§4.4) provides FK over the chain, a damped-least-squares
  IK behind a common interface (analytic/MoveIt solvers remain swappable
  for ROS-compatible arms), a finite-difference Jacobian and conditioning
  checks. IK never returns NaN and reports unreachable/limit failures as
  first-class results.
- The profile's `joint_order` is the single ordering authority; the
  parser refuses chain/frame mismatches.
- 4-7 axis arms are representable; the chain length is data.

## Consequences

+ FK/IK unit tests cover reachable, unreachable, joint-limit and singular
  cases on a 2R reference chain (§17.1).
+ The articulated safety supervisor and planner share one model.
- Numerical IK is slower than analytic solvers; fine for tabletop arms,
  revisit for high-rate control.

## Test requirements

FK/IK round-trips, unreachable poses, singular configurations,
joint-limit violations, coordinate frames, joint ordering (§17.1).
