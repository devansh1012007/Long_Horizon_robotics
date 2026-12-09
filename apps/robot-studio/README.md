# RecoverGraph Robot Studio (scaffold)

**Status:** scaffold — Milestone 4 (§16). No application code yet; this
document pins the product surface so the implementation cannot drift.

Robot Studio is the dedicated operator application for real robot
operation (§10, ADR-014): hardware discovery, calibration, live control,
3D animation, task execution and recovery. It is separate from the
research console in `../../src/`, with its own navigation, layout,
interaction model and workflows (§10.1). It may share identity, backend
services and design-system components with the research console.

## Planned structure (§10.0)

```
apps/robot-studio/
  app/                 application shell + navigation (§10.2)
  components/          shared UI components (design-system)
  features/
    device-manager/    robot registry, profiles, discovery (§10.4)
    camera-view/       live feed, overlays, frame health (§10.5)
    calibration/       guided wizard (§10.6)
    robot-viewer/      3D articulated digital twin (§10.10)
    manual-control/    joint/Cartesian jog, gripper, lease (§10.5)
    task-builder/      visual task graph + NL input (§10.7)
    execution-monitor/ executions + timelines (§10.8)
    recovery-console/  what was expected/observed/wrong/next (§10.9)
    history/           execution and event history
  lib/                 API + WebSocket clients (§12.2, §12.3)
```

## Design direction (§10.1)

Professional robotics workstation, not a themed admin dashboard: strong
information hierarchy, large robot visualization, restrained accent
(dark graphite workspace, cyan/teal for live system state, amber for
warnings, red reserved for stop/fault), monospaced telemetry, clean
sans-serif navigation. No fabricated live-looking data when the robot is
disconnected; a frozen camera frame is visibly frozen; simulated and
measured motion are visually distinct (§10.10).

## Non-negotiable interaction rules (§10.5)

- Jog controls are hold-to-run; releasing the control stops the request.
- Manual commands require an active control lease (§11.2).
- Every manual command passes the local safety supervisor; the UI offers
  no bypass.
- The active control mode is always visible; autonomous execution needs
  an explicit transition.
- The browser is never a low-level motor controller (§20).

## Reference pattern

IRobots' zero-dependency control console (stdlib HTTP + one vanilla-JS
file: plan review → approve/step/run, prominent e-stop, joint bars vs
limits, predicates grid, loopback-only binding) is the reference for a
minimal local fallback console and for the plan-approval flow (see
`../../recovergraph/docs/robotics/irobots-absorption-plan.md`).
