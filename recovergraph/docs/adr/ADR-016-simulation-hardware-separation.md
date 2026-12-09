# ADR-016: Simulation and hardware evaluation separation

- **Status:** Proposed
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §3.1, §9.5, §20 (open decisions 10/10)

## Context

RecoverGraph's scientific claims rest on reproducible simulation results
(`recovergraph/experiments/results/`). Hardware executions are noisier,
slower and physical; mixing them into existing result tables would
invalidate comparisons (§9.5, §20 non-goal: "mixing simulated and
physical evaluation statistics").

## Decision

- Every execution declares its environment (kinematic_simulation /
  mujoco_simulation / hardware, §3.1); the attribute is enforced on the
  adapter, carried on the belief state (`RobotTelemetry.environment`),
  stamped on every ledger entry and displayed in Robot Studio.
- Simulation data is never presented as physical measurement (§3.1); the
  simulated adapter's telemetry is labelled by its environment and the
  supervisor/ledger record it.
- Hardware experiments get their own environment labels, datasets, run
  metadata and result summaries (§9.5); the physical evaluator uses
  camera observations only, never simulator truth (§5.6).
- Existing formal evaluation results remain reproducible and unchanged:
  the research engine, rgsim backends and rg_core recovery algorithms
  are untouched (ADR-006's "identical ledger/diagnosis/recovery code
  path" constraint holds: hardware reuses rg_core recovery via the
  extended belief state, §9.1).

## Consequences

+ Papers keep their numbers; hardware work cannot contaminate them.
+ The recovery engine is exercised on real data without algorithm forks.
- Two result tracks double some analysis bookkeeping.

## Test requirements

Belief-state legacy round-trip tests (old payloads load unchanged);
environment labels asserted in adapter tests; supervisor verdicts carry
checked profile/calibration versions.
