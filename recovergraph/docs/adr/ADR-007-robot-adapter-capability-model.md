# ADR-007: Robot adapter and capability model

- **Status:** Proposed
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §4.1-4.2 (open decisions 1/10 in §19)

## Context

The research core (rg_core, rgsim) is end-effector-abstracted; hardware was
out of scope for v1 (ADR-006). The platform must now support arms with
different joint counts, actuator types, frames, grippers and protocols
without touching the task, perception or recovery pipelines (§1.2). The
IRobots project demonstrated the pattern: a pure core with the robot as
typed data, but hard-wired to one 5-DOF topology.

## Decision

Adopt a standard adapter contract (`recovergraph/rg_robot`):

- `RobotAdapter` is the only path from RecoverGraph commands to actuator
  communication (§7.1). Mandatory: lifecycle + introspection; every motion
  operation defaults to `UnsupportedCapabilityError` so adapters state
  exactly what they support.
- `RobotCapabilities` manifests (§4.2) are declared from connected
  hardware, mirrored by the ESP32 hello message, and gated in the skill
  library; unsupported commands are rejected, never degraded.
- Versioned `RobotProfile` YAML (§4.3) carries joint order, limits,
  kinematic model, gripper, workspace, safety requirements and
  communication; profile validation fails closed.
- Registries map adapter keys to factories; the default registry lazily
  registers the built-in `kinematic_sim` and `esp32_servo` backends.
- A `SimulatedEsp32Device` speaks the wire protocol for conformance tests
  without hardware (absorbing IRobots' emulator pattern).

## Consequences

+ A new arm integrates via an adapter + profile, not pipeline changes.
+ Capability honesty is testable (`test_rg_robot.py`).
- Adapter conformance suite must be maintained; two backends now exist
  (simulation, ESP32) and ROS 2 is stubbed until Milestone 6.

## Test requirements

Adapter contract tests via the simulated device (§17.1): malformed,
stale, out-of-range, duplicate, watchdog and e-stop rejections.
