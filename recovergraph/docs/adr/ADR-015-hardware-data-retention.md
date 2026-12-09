# ADR-015: Hardware data retention

- **Status:** Proposed
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §13, §15.4 (open decisions 9/10)

## Context

The research dashboard persists jobs/episodes in SQLite via Prisma
(`prisma/schema.prisma`). Hardware operation adds robots, profiles,
calibrations, sessions, leases, executions, trajectories, safety
verdicts, observations and recovery events (§13). The execution record
must contain the complete sequence of plans, commands, observations,
safety decisions and outcomes (§21.16).

## Decision

- Extend the Prisma schema additively with the §13 entities
  (Robot, RobotProfile, RobotCalibration, Camera, DeviceSession,
  ControlLease, RobotExecution, TaskDefinition, MotionCommand,
  Trajectory, SafetyVerdict, PerceptionFrame, ObjectObservation,
  RobotEvent, RecoveryEvent), each scoped by an indexed `userId`. The
  appended models intentionally avoid new relations to existing models
  so the research tables and migrations stay untouched.
- Telemetry and observations persist by default; video storage is
  optional and configurable (§13) — never unlimited camera recordings.
- The runtime-side ledger persists as JSONL (append-only, §9.2) with the
  six distinct stages (planned, accepted, command_sent, driver_acked,
  measured, effect_verified); the DB models are the queryable mirror.
- Version tracking (§15.4): profile version, calibration version,
  adapter/firmware versions ride on every execution record; a profile
  change triggers revalidation.

## Consequences

+ Research data model and existing migrations unaffected; hardware data
  is owner-scoped and auditable.
- Relations/migration wiring for the new models is follow-up work with
  the dashboard team; the ledger JSONL is the source of truth meanwhile.

## Test requirements

Ledger JSONL round-trip tests (`test_rg_runtime.py`); ownership scoping
tests land with the gateway service.
