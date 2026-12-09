# ADR-013: Safety supervisor architecture

- **Status:** Proposed
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §8 (open decisions 7/10)

## Context

The current `rg_core.safety.SafetySupervisor` checks Cartesian workspace,
end-effector speed and object clearance on an end-effector abstraction —
not an articulated-robot supervisor (§2, §8.2). Safety must be independent
of the task optimizer: recovery may choose among safe actions but cannot
trade away a constraint (§8).

## Decision

- Keep `rg_core.safety` unchanged for research episodes (its assumptions
  are baked into published results).
- Add an independent articulated supervisor in `rg_runtime.safety`
  (§8.2) that composes motion-level validation (joint position/velocity
  limits, finiteness, joint ordering, workspace over the full sampled
  path) with runtime checks (stale perception, calibration-version
  match, hardware fault state, robot-to-object and robot-to-table
  clearance via FK link positions).
- Fail closed: a profile without a kinematic model yields
  `model_unavailable` and the trajectory is rejected — unverifiable means
  unapproved (§8.2). Checks that genuinely cannot run yet (link-level
  self-collision pending collision geometry) are reported as
  `not_evaluated`, never silently passed.
- Verdicts use the §8.3 wire shape (`accepted`, `reason`, `violations`,
  `checked_profile_version`, `checked_calibration_version`) and must be
  persisted in the execution ledger before any motion reaches an adapter.
- The four-layer protection model (§8.1) maps to: physical e-stop (firm),
  firmware watchdog/limits, this supervisor, task/application layer.
  E-stop reset requires the explicit state-machine path — no automatic
  motion resumption (§8.4).

## Consequences

+ One supervisor code path for simulation and hardware; rejection
  reasons are machine-readable and operator-visible.
+ Existing research safety tests keep passing unchanged.
- Link-level self-collision waits on collision geometry (Milestone 1);
  clearances use link point positions as an interim approximation.

## Test requirements

§17.1 safety list: workspace violation, joint-limit violation, velocity
violation, stale scene, invalid calibration — in `test_rg_runtime.py`;
state-machine transitions in the same file.
