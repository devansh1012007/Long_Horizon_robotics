# ADR-012: Articulated MuJoCo backend

- **Status:** Accepted for Milestone 1; integration review is part of this change
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §3.1, §4.4-4.5 and Milestone 1

## Context

The existing MuJoCo research backend moves a mocap hand (§2): an end-effector
abstraction adequate for recovery research but not for articulated
visualization, joint telemetry or servo-faithful behaviour. Milestone 1
requires at least one non-mocap articulated arm in simulation while the
existing backend remains available (ADR-001).

## Decision

- Keep the existing mocap research backend unchanged: formal evaluation
  results must stay reproducible (§9.5, Milestone 1 acceptance).
- Add a separate rgsim.articulated package that builds a MuJoCo model from
  a validated RobotProfile and its URDF chain. Profile joint_order is
  authoritative and must match the base-to-tool URDF order exactly.
- Model movable URDF joints as MuJoCo hinge/slide joints and attach bounded
  position actuators using each profile actuator's limits. Reject unsupported
  joint types, malformed axes, missing model files, profile/URDF order
  mismatches and profile limits wider than finite URDF limits.
- Until URDF visual/collision meshes are imported, generate capsule links
  from successive joint origins. This produces an articulated,
  dimensionally grounded preview, not a faithful mesh or collision model.
- Expose joint positions, velocities, link transforms and tool pose in
  renderer-neutral frames, with environment=mujoco_simulation. Robot Studio
  (Milestone 4) consumes these frames and maps them using profile joint order.
- Keep this surface outside rgsim.backends.make_world: the existing mocap
  simulation and archived recovery experiments must not change.

## Consequences

+ A six-axis reference model and a two-axis test model share the same
  profile-driven generation path; joint count is data, not a constant.
+ The model can be moved through MuJoCo position actuators and queried for
  animation frames without ROS 2 or physical hardware.
+ Core tests can validate the XML without MuJoCo; the integration test
  compiles and steps the model when the optional simulation dependency exists.
- Capsule geometry is a visual/physics approximation until URDF geometry
  import and link collision review are implemented.
- This does not provide hardware commissioning, an independent safety case,
  real-robot control or a Robot Studio frontend.

## Validation requirements

- FK parity with the existing URDF Kinematics implementation.
- Profile order, joint limits and unsupported joints are fail-closed.
- MuJoCo model compiles, direct state setting updates frame transforms, and
  bounded position control advances simulation time.
- Existing mocap research backend and archived result files remain unchanged.
