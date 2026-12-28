# RecoverGraph Robot Studio

**Milestone:** M4 operator workspace · **Route:** `/studio`

Robot Studio is the operator-facing application for inspecting registered
robots, runtime state, camera observations, calibration, articulated
kinematics and supervised manual control. It is separate from the research
console at `/`, but reuses its authenticated user session.

## Implemented surface

- Overview and account-scoped robot registry.
- Robot profile, adapter capability and commissioning inspection.
- Live-control workstation with camera panel, profile-derived articulated
  viewer, joint telemetry and safety interlocks.
- Interactive orbit/zoom views of forward-kinematic joint frames and profile
  workspace bounds.
- Freshness/quality/registered-camera-identity-gated live camera preview. It
  can display an uncalibrated camera before initial setup. Preview polling does
  not run detection or write the observation archive; missing or stale frames
  are explicitly shown as unavailable/frozen; no sample image is substituted.
- Planar tabletop calibration wizard: measured pixel/workspace point pairs,
  configured RMS gate, pending immutable artifact and a separate operator-approval
  action. Approval does not silently activate a calibration version; the trusted
  host must load it into PerceptionService and align the robot profile version.
- Exclusive control lease with 128-bit session IDs, heartbeat, expiry handoff cleanup and explicit arming acknowledgement.
- Bounded hold-to-run joint jog slices with pointer or keyboard hold/release,
  blur/focus-loss and visibility-change software stop.
- Local-runtime loopback gateway with server-side app-session authentication,
  a per-runtime user allow-list and no browser-supplied serial/adapter creation.

The M5 Tasks workspace is now wired to the local verified-manipulation API.
Autonomous/background task execution, IK-based trajectory generation,
Cartesian jog and arbitrary gripper actuation remain unavailable. Gripper
open/close is only allowed as an explicitly declared sub-action inside an
operator-approved task step, and only when the robot profile and adapter both
declare gripper support. The browser never calls an adapter directly.

## Architecture

```text
Browser (/studio)
   |
   | same-origin session cookie
   v
Next.js /api/robot-studio/*
   |
   | loopback only + server-side gateway secret
   v
FastAPI Robot Studio local gateway (127.0.0.1:8765)
   |
   | explicitly registered runtime + per-user allow-list
   v
LocalRobotRuntime -> independent safety supervisor -> RobotAdapter
   |
   +-- ManipulationTaskManager -> task DAG / one confirmed step at a time
   +-- PerceptionService -> persisted pre/post observations / effect verification
   +-- ExecutionLedger -> append-only JSONL action, gripper and outcome records
   +-- LeaseManager -> single active control session per robot
```

The Next.js proxy rejects non-loopback runtime URLs. The gateway secret is
never sent to the browser. The Python gateway must not be exposed on a public
interface; remote access is intended to terminate at the authenticated Next.js
application and then reach a local edge gateway over a separately secured
deployment topology.

## Local setup

Install the optional gateway dependencies alongside the project:

```bash
pip install -e "recovergraph[dev,camera,hardware,studio]"
bun install
bunx prisma generate
```

Generate a private gateway secret:

```bash
python -c "import secrets; print(secrets.token_urlsafe(48))"
```

Add the same secret to the Python gateway process and the Next.js server
environment. Do not add it to any `NEXT_PUBLIC_*` variable.

```dotenv
# .env.local (Next.js server)
ROBOT_STUDIO_RUNTIME_URL=http://127.0.0.1:8765
ROBOT_STUDIO_GATEWAY_TOKEN=<generated-secret>

# Python local gateway process
ROBOT_STUDIO_GATEWAY_TOKEN=<same-generated-secret>
ROBOT_STUDIO_PORT=8765
ROBOT_STUDIO_BOOTSTRAP=my_robot_host:build_registry
```

Implement `build_registry()` in a trusted local module. It must construct
only the adapters intended for this host, start the camera/perception service,
and register each runtime with the exact RecoverGraph user IDs allowed to
inspect/control it. The robot adapter itself remains disconnected until an
authorized operator uses **Connect** in Robot Studio:

```python
from pathlib import Path
from rg_runtime.studio_api import RobotStudioRegistry
from rg_runtime.local import LocalRobotRuntime

def build_registry():
    registry = RobotStudioRegistry()

    # Construct these from host-owned configuration, never browser input:
    profile = load_validated_robot_profile()
    adapter = build_configured_adapter(profile)
    runtime = LocalRobotRuntime(
        profile,
        adapter,
        commissioning=load_validated_commissioning_record(profile),
        safety_supervisor=build_independent_safety_supervisor(profile),
        # Required for M5 verified task execution. Use one private JSONL file
        # per physical/simulated robot and ensure the host can append to it.
        ledger_path=(
            Path.home() / ".local" / "state" / "recovergraph" / "ledger"
            / f"{profile.robot.id}.jsonl"
        ),
    )
    perception = build_configured_perception_service(profile)
    perception.start()  # opens the trusted host camera for display preview / observation

    registry.register(
        runtime,
        perception=perception,
        calibration_store=build_calibration_store(),
        camera_id="camera-001",
        authorized_user_ids={"<RecoverGraph User.id>"},
    )
    return registry
```

The helper functions above represent deployment-specific host configuration;
they are not supplied by this generic milestone. A runtime is not discoverable
until the bootstrap explicitly registers it. An empty registry is a valid
observe-only configuration.

Start the gateway and Next.js app in separate terminals on the same machine:

```bash
python -m rg_runtime.studio_api
bun run dev
```

Sign in to RecoverGraph at `/`, then open
[`http://localhost:3000/studio`](http://localhost:3000/studio).

The `ROBOT_STUDIO_RUNTIME_URL` value must remain a loopback address:
`127.0.0.1`, `localhost`, or `::1`. Running the Next.js server and local
gateway in separate Docker containers does not satisfy this loopback topology
by default; use a same-network local process layout or a deliberately designed
host-network arrangement rather than opening the robot gateway to the LAN.

## Operation and safety

1. The local runtime must be preconfigured and registered with an allow-list
   of authenticated RecoverGraph user IDs.
2. The selected runtime must report a successful adapter handshake and fresh
   telemetry before a lease can be acquired.
3. A single operator acquires the per-robot manual lease. The page renews it
   periodically; lease expiry or release blocks further commands.
4. Manual control requires a separate explicit arming acknowledgement.
   Merely registering a runtime does not connect or arm its robot adapter.
5. A jog is a 120 ms bounded joint-space trajectory slice, with position,
   velocity, telemetry and local supervisor checks. Releasing the control,
   pointer/keyboard release or cancellation, browser focus loss or page exit
   requests software stop. The device/runtime watchdog remains a separate backstop.
6. Physical jog is blocked when the hardware adapter does not declare measured
   joint feedback. Commanded servo setpoints are not rendered as measured
   robot pose.
7. The browser's software stop is not a physical emergency stop. The UI does
   not expose a remote physical e-stop reset.

The profile's joint order, positions, limits and kinematic model are the
authority for the viewer and controls. If a model, current joint state or
camera observation is missing, the affected view is unavailable rather than
filled with fabricated state.

### M5 verified manipulation boundary

The Tasks workspace registers an operator-authored task DAG and bounded
joint-space trajectories per subgoal. A pick plan has an approach trajectory,
an explicit gripper close, and a separate post-grasp lift trajectory. Creating
a task is plan-only; it does not
arm or move the robot. Every step and every recovery motion requires its own
explicit confirmation while the same operator holds the current robot lease.
The runtime re-checks lease ownership between trajectory segments and the
software-stop route can cancel a running task out-of-band.

Before motion, the local manager checks the supported task preconditions:
`reachable(object_class)` from a fresh high-confidence camera track,
`gripper_empty` from gripper telemetry, and `holding(object_class)` from
both gripper state and a visible lifted object. Unknown predicates fail closed.
A trajectory must use the exact robot-profile joint order, start close to
current joint telemetry, remain within configured duration/point bounds, and
pass the independent local safety supervisor. Physical hardware execution is
blocked unless measured joint feedback is advertised.

Pick steps require `reachable(object_class)` and `gripper_empty` before
motion, then execute an approach trajectory, one explicit gripper close and a
separate lift trajectory. Before the lift path can start, a fresh persisted
observation must still see the expected object class/track with confidence at
least 0.90 and age no greater than 0.50 seconds, and the gripper must report
`closed` or `holding`. The safety supervisor reviews the lift against a new
scene snapshot with the object marked as held. A place step requires a
`holding(object_class)` precondition, an in-workspace target pose, a
place trajectory and one explicit gripper open command; completion requires
both the camera pose predicate and an `open` gripper state.

The adapter must advertise gripper capability and the robot profile must
define valid width limits. Force commands are disabled because no calibrated
force limit is available. Unknown preconditions are rejected. A downstream
step is marked stale even when it had previously been verified if an upstream
effect it depended on becomes uncertain.

Task DAG invariants are evaluated from the calibrated current scene.
The live verifier supports `gripper_empty`, `holding(object)`,
`in(object,region)` and `on(object,support)` / `on(object,table)`.
An invariant must be declared as `<predicate> must hold until end` and
must be established by a matching subgoal effect before it becomes active.
`in()` requires the complete axis-aligned object box to fit inside the
tracked region box (with a 1 cm measurement margin). `on()` requires the
object footprint to be supported and bottom-to-top contact within the
configured tolerance; `on(object,table)` is checked against the configured
workspace table height. `holding()` and `gripper_empty` require both current
zero-miss object/gripper telemetry. These are conservative camera-derived
geometric checks, not mesh-level semantic understanding; unavailable
dimensions or uncertain tracks fail the invariant. Unsupported invariant
forms or invariants without a matching verified producer effect are rejected
at task registration.

Active invariants are rechecked before each later trajectory and after each
step. Losing one marks its producer subgoal stale, invalidates dependent DAG
state, and blocks the next action until the invariant is re-established and
the relevant step is revalidated. The Tasks panel shows pending versus active
invariants.

Every step starts with a durable approval record in the configured
`ledger_path`. Trajectory segments, gripper acknowledgement/telemetry and
post-action verification/diagnosis are appended to that per-robot JSONL ledger
and fsynced. If the ledger is missing or cannot be written, the runtime blocks
motion or refuses to mark a step verified. Restrict filesystem permissions:
the ledger contains robot positions, object observations and execution
metadata.

When an effect is not verified, RecoverGraph diagnoses the observation,
invalidates affected task-graph state and records a recovery proposal. It does
not retry automatically and does not synthesize a recovery trajectory. The
operator may reobserve/revalidate without motion, escalate, or explicitly
approve a proposed recovery action for which a separate operator-authored,
profile-ordered trajectory was supplied in the task plan. Recovery uses the
same lease, arming, supervision, stop and ledger checks.

**Persistence boundary:** task definitions and per-step UI state are held in
the local gateway process memory and are lost if that process restarts. The
execution ledger is durable and append-only, but it is not yet a task-resume
database. Re-register task plans after a gateway restart; do not infer a
completed task from an in-memory state that no longer exists. Automatic
resume/replay is deliberately not provided.

Task trajectories are authored and reviewed outside this workspace. M5 does
not generate IK, collision-free paths, grasp poses or autonomous task plans.
No physical robot, camera, gripper, ESP32 teleoperation or emergency-stop
validation is claimed by passing software CI.

### Calibration boundary

This wizard fits a planar tabletop homography from at least four measured
pixel/workspace correspondences. It stores a pending immutable calibration
version and requires a separate explicit approval action. The calibration
store enforces the 5 mm configured RMS gate.

This is not a full camera calibration flow. General 3D RGB-D pose estimation
still needs calibrated camera intrinsics and measured camera-to-robot
extrinsics. Physical camera mounting, robot base/tool transforms, workspace
limits and emergency-stop circuits must be independently validated before
physical motion can be enabled.

## Verification

Run the local tests and checks:

```bash
python -m pytest recovergraph/tests/test_robot_studio_api.py -q
python -m pytest recovergraph/tests -q
python -m pytest engine/tests -q
bun run typecheck
bun run lint
bun run build
```

The GitHub Actions workflow additionally builds the default non-actuating
ESP32 firmware and the engine/dashboard container images. Passing software
checks is not physical robot validation.
