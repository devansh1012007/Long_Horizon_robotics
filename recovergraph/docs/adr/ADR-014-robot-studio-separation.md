# ADR-014: Robot Studio frontend separation

- **Status:** Proposed — scaffold only
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §10, §11 (open decisions 8/10)

## Context

The existing Next.js dashboard (`src/`) is a research console for
experiments, leaderboards and episodes. Operating a physical robot needs
a different interaction model: 3D digital twin, live camera, jog
controls, calibration wizard, task builder, execution timeline and
recovery console (§10). Extending the research console would drag robot
operating into an experiment UI (§10.1).

## Decision

- Robot Studio is a dedicated operator application under `apps/robot-studio`
  with its own navigation and workflows (§10.2-10.11). This change adds
  only the scaffold (`apps/robot-studio/README.md`); the app itself is
  Milestone 4.
- It may share identity, backend services and design-system components
  with the research console, but not its application shell (§11).
- The backend surface it consumes is pinned by §12.2 (robot registry,
  control lease, commands, stop, tasks, executions, events) and the
  WebSocket event names in §12.3.
- Absorption note: IRobots' zero-dependency control console (stdlib HTTP
  + vanilla JS, plan approval, e-stop, live state/frame APIs, loopback
  binding) is the reference for a minimal operator UI and the pattern
  for the local fallback console.

## Consequences

+ Research console scope stays intact; no risk to the published
  dashboard flows.
- Two frontends exist; shared component extraction is deliberate future
  work once Robot Studio's shape is proven.

## Test requirements

Milestone 4 acceptance criteria (§16): disconnected robots visibly
disconnected, manual commands require a lease, releasing jog stops the
request, unsafe commands show useful rejection reasons, planned/measured/
simulated motion visually distinct.
