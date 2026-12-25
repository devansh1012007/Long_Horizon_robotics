# ADR-009: Local runtime versus cloud execution boundary

- **Status:** Proposed
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §3.2, §11, §12 (open decisions 3/10)

## Context

The existing stack is a cloud research console (Next.js dashboard + FastAPI
engine). Robot operation cannot depend on it: the local runtime must keep
enforcing safety limits when the browser closes, auth fails, the camera
stream drops or the internet is gone (§3.2).

## Decision

- A local robot runtime is authoritative for execution. The browser may
  request actions; the runtime decides (§3.2).
- The topology is fixed (§11.1): browser -> HTTPS/WebSocket -> application
  gateway -> authenticated session/command relay -> local runtime ->
  local serial/TCP/ROS 2 -> controller. The runtime establishes the
  outbound connection; the robot controller never exposes a public
  inbound port.
- The runtime never treats remote commands as trusted: operator, robot,
  session, command id, sequence, expiry and mode are validated locally
  (§11.3).
- One operator at a time holds a control lease per robot (`rg_runtime`
  sessions, §11.2); expired leases stop accepting manual motion.
- Execution environment labels (kinematic_simulation / mujoco_simulation /
  hardware) are carried by every adapter and never silently switched
  (§3.1). Hardware results never mix with simulation statistics (§9.5).

## Consequences

+ The existing research engine and console stay unchanged; the robotics
  subsystem is additive.
+ Local-only operation remains possible (§15.1).
- A gateway service implementation is still pending (Milestone 2+); the
  boundary and its rules are pinned now to prevent architecture drift.

## Test requirements

Lease single-holder/expiry tests, environment-label tests, state-machine
no-auto-resume tests (§17.1).
