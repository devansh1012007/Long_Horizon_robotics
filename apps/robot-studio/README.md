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

Tasks, automation, execution history, Cartesian jog and gripper actuation are
not enabled in this milestone. They remain visibly unavailable until their
runtime APIs and independent safety checks are implemented. The browser does
not call an adapter directly.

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
   +-- PerceptionService -> camera / approved calibration / observation store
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
