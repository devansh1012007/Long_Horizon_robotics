# RecoverGraph M9: crash-safe task persistence

## Problem

Before M9, the execution ledger was durable but the verified manipulation
manager kept task definitions, dependency state and per-step outcomes only in
the process-local \`_runs\` dictionary. Restarting Robot Studio therefore lost
the task model needed to interpret durable command/effect records.

## Storage model

When a per-robot \`ledger_path\` is configured, Robot Studio derives a sibling
\`<ledger-stem>.tasks.sqlite3\` database. The database is scoped by robot ID
and stores the validated task graph and operator-supplied step plans, step
statuses, attempt counts, last outcomes/recovery summaries, invariant state,
task status, a monotonically increasing revision and an append-only event row
for each committed revision.

Each state snapshot and its event are committed in one SQLite transaction.
The database uses WAL mode, a full synchronous durability setting and a
revision compare-and-swap so a stale manager cannot silently overwrite a newer
snapshot. Task history is available through the authenticated
\`GET /api/v1/robots/{robot_id}/tasks/{task_id}/history\` route.

## Restart reconciliation

A fresh manager restores task definitions and the last persisted state. It
does not invoke adapters, cameras, planners or motion commands during restore.

For any task that is not already completed:

- A step persisted as \`executing\` becomes \`recovery_required\` with reason
  \`runtime_restarted_during_step\`.
- Previously \`verified\` steps become \`stale\`, because physical conditions may
  have changed while the application was down.
- Pending steps remain pending; they still require a fresh precondition check,
  current lease and explicit operator confirmation.
- The task status becomes \`interrupted\` until stale effects are revalidated.

An operator must revalidate stale/recovery-required steps from a new persisted
camera observation and current gripper state. If an effect cannot be confirmed,
the task remains in recovery-required state; the operator must diagnose and
create a new approved plan rather than replaying the old command. No command
IDs are resubmitted and no trajectory resumes automatically.

Completed tasks remain historical records. Tasks whose persisted profile
fingerprint no longer matches the active robot profile are archived as blocked
history and are not attached to the current runtime.

## Failure semantics

- Task creation is not reported durable unless both snapshot and initial event
  commit successfully.
- The \`step_execution_started\` snapshot commits before the runtime is armed
  or a command is sent.
- A task state persistence failure before motion blocks the step before the
  adapter call.
- If a post-motion task snapshot cannot be committed, the M7 execution ledger
  remains the durable record of command/acknowledgement/verification evidence;
  the task is blocked in memory and the last durable snapshot remains
  interrupted after restart.
- Concurrent writers use revision checks. A stale writer receives a conflict
  rather than overwriting a later revision.
- Existing installations without a configured \`ledger_path\` keep their
  previous in-memory task behavior and are explicitly reported as non-durable.

## Security and physical boundary

The database is local operational state, not a cryptographic audit trail.
Use M7's hash-chained execution ledger and M8's separately stored signed
checkpoints for forensic integrity. Task history is tenant-scoped at the
gateway. File permissions and host backups remain operator responsibilities.

This milestone does not automatically resume tasks, infer a physical robot
state from stored commands, or replace fresh observations, active control
leases, explicit confirmations, the independent safety supervisor or a
physical emergency-stop circuit.
