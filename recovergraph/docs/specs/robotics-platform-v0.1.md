<!--
Provenance: RecoverGraph robotics platform product & engineering specification v0.1
(proposed architecture), committed verbatim as the requirements source for the
robotics platform scaffold. Implemented scope: Milestone 0 + the IRobots algorithm
absorption (see docs/robotics/irobots-absorption-plan.md and ADRs 007-016).
-->
# RecoverGraph Robotics Platform
## Full hardware-agnostic robot manipulation, perception, control and operator experience

**Document type:** Product and Engineering Specification  
**Version:** 0.1 — Proposed architecture  
**Target repository:** `devansh1012007/Long_Horizon_robotics`  
**Primary objective:** Absorb and supersede the useful capabilities of IRobots inside RecoverGraph.  
**Scope:** Simulation, articulated robot models, camera perception, calibration, ESP32-based control, hardware adapters, visual animation, autonomous task execution, recovery, and a dedicated web-based control application.

---

# 1. Product vision

RecoverGraph should evolve from a research system for long-horizon robot recovery into a complete, modular robotics platform.

A user should be able to:

1. Connect a supported robotic arm.
2. Configure its mechanical model, actuators, gripper and operating limits.
3. Connect a camera and calibrate the workspace.
4. See the real robot, camera feed and detected objects in a unified interface.
5. Control the robot manually using a web-based control panel.
6. Preview movements in an animated 3D digital twin.
7. Give the robot a task in natural language or through a visual task builder.
8. Have RecoverGraph understand the task, plan the required manipulation steps, execute them and verify the results.
9. Detect failed actions, diagnose what happened and attempt a safe recovery.
10. Inspect the entire execution afterwards, including camera observations, planned trajectories, actual robot telemetry, safety decisions and recovery events.

The platform should support different robot designs through an adapter architecture rather than being permanently tied to one specific arm.

## 1.1 The intended product

RecoverGraph should have three distinct but integrated surfaces:

| Surface | Responsibility |
|---|---|
| RecoverGraph Research Console | Research experiments, evaluations, system comparisons, episode analysis and scientific results. |
| RecoverGraph Robot Studio | Hardware discovery, calibration, live control, 3D animation, task execution and robot operations. |
| RecoverGraph Robot Runtime | Local hardware communication, perception, motion execution, safety supervision and telemetry. |

These are not three independent robotics systems. They share robot descriptions, task definitions, telemetry formats, safety decisions and the RecoverGraph recovery engine.

## 1.2 The meaning of hardware-agnostic

The platform should aim to support any arm for which a reliable driver and sufficient mechanical information are available.

It should not claim that every robot is immediately plug-and-play.

A robot needs a supported communication interface, a usable kinematic model, defined actuator limits, a control adapter and an appropriate safety configuration.

A new arm should be integrable by implementing an adapter and supplying a robot profile—not by modifying the task planner or recovery algorithms.

**Core design principle:** changing the robot should not require rewriting the RecoverGraph task, perception or recovery pipeline.

---

# 2. Existing RecoverGraph architecture and integration constraints

The current repository already contains useful foundations:

- `recovergraph/rg_core/`: belief states, divergence detection, diagnosis, recovery, task graphs, safety checks and episode storage.
- `recovergraph/rgsim/`: kinematic and MuJoCo simulation backends.
- `recovergraph/ros2_ws/src/`: ROS 2 message definitions and scaffolding for perception, task planning, skill execution, recovery and safety.
- `engine/`: FastAPI research engine and bounded worker pool.
- `src/`: Next.js dashboard, authentication, job management, telemetry and operational interface.

The existing documentation explicitly keeps physical hardware out of scope. ADR-006 describes a deferred hardware stretch, while ADR-002 proposes a Franka Panda as an initial model target rather than establishing permanent arm-specific architecture.

There are also important implementation constraints:

1. The current research belief state primarily represents end-effector pose, object estimates and gripper state. General joint-space telemetry needs to be added.
2. The present simulation world is based on an end-effector abstraction. The MuJoCo backend currently moves a mocap hand rather than representing a general articulated arm.
3. The current safety supervisor checks Cartesian workspace, end-effector speed and object-clearance constraints. It does not yet constitute a full articulated robot safety supervisor.
4. The current ROS 2 interfaces provide a useful integration foundation, but the physical hardware pipeline still needs implementation.
5. The existing dashboard is an experiment console. It should not become the only interface for operating a physical robot.

**Required architectural decision:** retain the current research engine and research evaluations. Add a new robotics subsystem alongside them. The new hardware system must reuse the recovery logic without silently changing the assumptions behind existing research results.

---

# 3. High-level architecture

The system should be split into a cloud/application layer and a local robotics layer.

```text
                     USER / OPERATOR
                            |
                 RECOVERGRAPH ROBOT STUDIO
                            |
                   HTTPS / WebSocket
                            |
                 APPLICATION API GATEWAY
                            |
              ROBOT REGISTRY / SESSION MANAGER
                            |
               SECURE LOCAL ROBOT CONNECTION
                            |
                 RECOVERGRAPH ROBOT RUNTIME
                  (LOCAL EDGE COMPUTER)
                            |
       +--------------------+--------------------+
       |                    |                    |
   PERCEPTION           ROBOT MODEL          TASK ENGINE
       |                    |                    |
   Camera Input          Kinematics         Task Graph
   Calibration           Trajectory         Skill Planner
   Detection             Gripper            State Machine
   Tracking              Capabilities       Execution Queue
       |                    |                    |
       +--------------------+--------------------+
                            |
                    SAFETY SUPERVISOR
                            |
                     MOTION EXECUTOR
                            |
                    ROBOT ADAPTER LAYER
                            |
            +---------------+---------------+
            |               |               |
          ESP32           ROS 2          Vendor SDK
            |               |               |
        Servo Arm      ROS-compatible    Industrial Arm
            |              Arm                 |
            +---------------+------------------+
                            |
                       PHYSICAL ARM

                  CAMERA / ESP32-CAM
                            |
                   LOCAL CAMERA SERVICE
                            |
                     PERCEPTION STACK
                            |
                     BELIEF STATE
                            |
                    RECOVERGRAPH CORE
```

The simulator must implement the same robot and execution interfaces as the physical backends.

This allows the application to run the same task pipeline against a simulated arm, an ESP32-controlled arm or a ROS 2/vendor-supported arm.

## 3.1 Three execution environments

Every execution must explicitly declare its environment.

| Environment | Purpose | Physical commands |
|---|---|---|
| Kinematic simulation | Fast algorithm development and testing | Never |
| MuJoCo simulation | Physics-based manipulation and collision testing | Never |
| Hardware | Real robot execution and telemetry | Only through an approved local adapter |

The environment must be clearly displayed in Robot Studio. Simulation data must never be presented as physical measurements.

A hardware session must never silently switch to a simulation backend or vice versa.

## 3.2 Local runtime is authoritative

The local runtime is responsible for actual robot execution.

It must continue enforcing safety limits if:

- The browser closes.
- The cloud application becomes unreachable.
- The internet connection drops.
- A WebSocket disconnects.
- A user loses authentication.
- A camera stream fails.
- The robot controller reports an error.

The browser is allowed to request actions. The local runtime decides whether those actions can be executed.

---

# 4. Hardware abstraction and robot compatibility

This is one of the most important parts of the project.

The platform must not assume that every robot has the same number of joints, actuator type, coordinate system, gripper or control protocol.

## 4.1 Robot Adapter Interface

Create a standard adapter contract.

Suggested package:

```text
recovergraph/
  rg_robot/
    interfaces/
      robot_adapter.py
      camera_adapter.py
      gripper_adapter.py
      controller_adapter.py
    registry/
      adapter_registry.py
      robot_registry.py
    profiles/
      robot_profile.py
    adapters/
      esp32/
      ros2/
      simulation/
      vendor/
```

Every robot adapter should expose a common set of operations:

```python
class RobotAdapter:
    def discover(self): ...
    def connect(self, profile): ...
    def disconnect(self): ...

    def get_capabilities(self): ...
    def get_robot_state(self): ...

    def validate_configuration(self): ...
    def move_to_joint_positions(self, positions, limits): ...
    def execute_joint_trajectory(self, trajectory): ...
    def execute_cartesian_trajectory(self, trajectory): ...

    def command_gripper(self, command): ...

    def stop(self, stop_mode): ...
    def reset_fault(self): ...

    def get_telemetry(self): ...
```

The interface is a conceptual contract, not a requirement that all adapters implement every capability.

An adapter must explicitly declare unsupported operations. For example, an open-loop servo arm may support position commands but not measured joint torque or verified joint position.

The runtime must never fabricate missing sensor information.

## 4.2 Capability discovery

When a device connects, the adapter should provide a capability manifest.

Example:

```json
{
  "device_id": "arm-001",
  "adapter": "esp32_servo",
  "protocol_version": "1.0",
  "actuator_count": 6,
  "joint_control": true,
  "joint_feedback": false,
  "cartesian_control": true,
  "gripper": true,
  "velocity_control": false,
  "trajectory_buffering": true,
  "emergency_stop_input": true,
  "camera": false
}
```

Capabilities must be based on the connected hardware and driver configuration.

A command should be rejected if it requires an unsupported capability.

## 4.3 Robot profiles

Each robot should have a versioned profile.

Example:

```yaml
robot:
  id: desktop-arm-001
  name: Desktop Servo Arm
  manufacturer: custom
  model: six_axis_servo_arm
  adapter: esp32_servo

kinematics:
  model_type: urdf
  model_path: models/desktop_arm.urdf
  base_frame: base_link
  tool_frame: tool0
  joint_order:
    - base_joint
    - shoulder_joint
    - elbow_joint
    - wrist_joint_1
    - wrist_joint_2
    - wrist_joint_3

actuators:
  - joint: base_joint
    type: servo_pwm
    channel: 0
    min_position: -1.2
    max_position: 1.2
    max_velocity: 0.4

gripper:
  type: parallel_jaw
  max_width: 0.08

workspace:
  min: [-0.20, -0.20, 0.02]
  max: [0.20, 0.20, 0.35]

safety:
  require_calibration: true
  require_camera: true
  maximum_command_age_ms: 500
```

These values are illustrative. The calibration and commissioning workflow must derive or validate the actual values for the robot.

The profile must contain:

- Joint names and order.
- Joint position limits.
- Velocity and acceleration limits.
- Actuator mappings.
- Kinematic model.
- Link geometry and collision geometry.
- Base and tool coordinate frames.
- Gripper model.
- Workspace boundaries.
- Camera relationship and extrinsic transform.
- Communication configuration.
- Stop behavior.
- Sensor availability.
- Calibration state and profile version.

Profiles should support import, export, duplication and version history.

## 4.4 Kinematics engine

Implement an arm-independent kinematic layer.

Required functionality:

- Forward kinematics.
- Inverse kinematics.
- Joint-space interpolation.
- Cartesian trajectory conversion.
- Joint-limit checking.
- Singularity detection or conditioning checks.
- Tool-center-point transformation.
- End-effector pose estimation.
- Collision geometry support.
- Reachability checks.

Use URDF as the main articulated robot description format.

The system should support multiple IK implementations behind a common interface. ROS-compatible robots may use MoveIt 2. Other arms may use an appropriate numerical or analytical solver.

The interface should not assume six degrees of freedom. Four-, five-, six- and seven-axis arms should be representable, subject to the capabilities of the selected solver and profile.

## 4.5 Robot model visual representation

A robot profile should include:

- URDF or equivalent kinematic description.
- Meshes or simplified visual geometry.
- Joint hierarchy.
- Link transforms.
- Collision geometry.
- Tool and gripper geometry.

The frontend should load the visual model independently of the driver.

A robot without a detailed visual mesh should still display through a simplified generated model.

---

# 5. Camera and visual perception pipeline

The camera is a first-class subsystem, not an optional picture feed.

It supplies observations for object detection, position estimation, tracking and task verification.

## 5.1 Camera sources

Support camera input through adapters:

1. USB webcams.
2. Laptop or edge-computer cameras.
3. Raspberry Pi camera interfaces.
4. ESP32-CAM.
5. RTSP/IP cameras.
6. ROS 2 camera topics.
7. Depth or RGB-D cameras.

The perception pipeline must not depend on one camera manufacturer.

ESP32-CAM should generally be treated as a camera source. It should not be required to perform expensive object detection or robot planning itself.

The local edge computer should handle image processing.

## 5.2 Camera service

Suggested structure:

```text
rg_perception/
  cameras/
    camera_source.py
    usb_camera.py
    rtsp_camera.py
    esp32_cam.py
    ros_camera.py
  calibration/
    intrinsics.py
    extrinsics.py
    homography.py
    marker_calibration.py
  detection/
    detector.py
    geometric_detector.py
    model_detector.py
  tracking/
    object_tracker.py
    identity_manager.py
  estimation/
    pose_estimator.py
    uncertainty.py
  verification/
    outcome_verifier.py
```

Every captured frame should have:

- Camera ID.
- Frame ID.
- Capture timestamp.
- Image dimensions.
- Calibration version.
- Camera health.
- Frame quality indicator.

A frame should not be used for autonomous decisions if it is stale, incomplete or associated with an invalid calibration.

## 5.3 Calibration workflow

Robot Studio must provide a guided calibration wizard.

### Step 1 — Camera setup

Display the camera feed.

Allow the user to choose:

- Camera source.
- Resolution.
- Frame rate.
- Exposure.
- Camera position description.
- Stream type.

Show a live connection indicator and frame timestamp.

### Step 2 — Intrinsic calibration

Where required, calibrate camera intrinsics using a known calibration board.

Store:

- Focal parameters.
- Principal point.
- Distortion coefficients.
- Image dimensions.
- Calibration error.

### Step 3 — Workspace calibration

Use AprilTags, ArUco markers or a defined calibration target.

The user should see detected markers highlighted directly in the camera feed.

The application should calculate the transformation between the camera and robot coordinate systems.

For an initial tabletop setup, a homography can map image points to the calibrated table plane.

For general 3D manipulation, the application must use suitable depth information, multi-view estimation or another validated 3D measurement method. A single RGB image and planar homography are not sufficient for arbitrary 3D object poses.

### Step 4 — Robot-to-camera calibration

The system must establish:

- Camera frame.
- Robot base frame.
- Tool frame.
- Workspace frame.
- Transformation between these frames.

The wizard should display calibration quality and reprojection error.

A pilot tabletop configuration should target a reprojection RMS of 5 mm or better. The acceptable tolerance must be recalculated for each application and arm.

### Step 5 — Validation

Before enabling autonomous operation:

- Validate marker positions.
- Validate workspace boundaries.
- Validate the robot's reachable region.
- Check frame freshness.
- Check calibration consistency.
- Show a final calibration report.

The user must explicitly approve the calibration.

Calibration changes must increment the calibration version. Existing trajectories must not silently use an older version.

## 5.4 Object detection

Support multiple perception implementations:

- Geometric color-based detection.
- Marker-based detection.
- Lightweight object detection model.
- Optional custom model.
- Future depth-based instance segmentation.

The platform should have a baseline detector that can function without a large ML model.

Each detected object should contain:

```json
{
  "object_id": "object-012",
  "class": "red_cube",
  "position": [0.12, -0.08, 0.025],
  "orientation": [0.0, 0.0, 0.3],
  "dimensions": [0.05, 0.05, 0.05],
  "confidence": 0.94,
  "covariance": [0.0001, 0.0001, 0.0002, 0.01],
  "visible": true,
  "last_seen": 1780000000.0
}
```

Use the existing `ObjectEst` and ROS 2 `ObjectEstimate` concepts as the starting point, extending them where necessary.

## 5.5 Object tracking

Object IDs must remain stable across frames where possible.

Track:

- Object identity.
- Position.
- Orientation.
- Visibility.
- Velocity estimate.
- Confidence.
- Last observation.
- Occlusion status.

An object that disappears behind the arm should not immediately be assumed to have disappeared from the workspace.

The tracker should expose tentative, confirmed and lost states.

For crowded scenes, use a global assignment approach rather than relying only on greedy nearest-neighbour association.

## 5.6 Camera-assisted outcome verification

After every manipulation action:

1. Request a new camera observation.
2. Detect the relevant objects.
3. Update the object tracker.
4. Estimate the new object state.
5. Compare it to the expected effect.
6. Calculate confidence and divergence.
7. Pass the updated belief into RecoverGraph.

This is how the physical pipeline should reuse the existing detection, diagnosis and recovery algorithms.

The physical evaluator must not use privileged simulator ground-truth positions.

---

# 6. ESP32 controller and actuator architecture

The ESP32 setup should be a supported hardware backend, not a universal replacement for every robot controller.

Its main job is reliable low-level actuator communication.

## 6.1 Responsibilities

The ESP32 firmware should manage:

- Actuator communication.
- Servo or motor driver output.
- Joint target updates.
- Local trajectory buffering where supported.
- Watchdog supervision.
- Command sequence validation.
- Limit enforcement.
- Controller health.
- Emergency-stop input handling.
- Telemetry reporting.

It should not run the RecoverGraph task planner, Bayesian diagnosis or expensive camera perception.

Those belong on the local edge computer.

## 6.2 Supported actuator families

Design the firmware and adapter around driver modules.

Initial support can include:

| Driver | Intended hardware |
|---|---|
| PWM servo | Common hobby servo arms |
| Smart servo bus | Servos with serial position/telemetry interfaces |
| Step/direction | Suitable stepper motor drivers |
| Custom driver | Project-specific motor electronics |

The adapter must declare which measurements the hardware genuinely supports.

For example, a hobby servo without an encoder should not report its commanded angle as a measured joint angle.

## 6.3 Local command protocol

Create a versioned, framed protocol between the local runtime and ESP32.

The first implementation can use JSON Lines over USB serial or a TCP connection. An additional binary transport can be introduced later if measurements show a need.

Every message should include:

- Protocol version.
- Device ID.
- Firmware boot ID.
- Message type.
- Sequence number.
- Command ID where applicable.
- Timestamp.
- Payload.

Example command:

```json
{
  "version": 1,
  "type": "trajectory_segment",
  "device_id": "arm-001",
  "boot_id": "boot-abc",
  "sequence": 1042,
  "command_id": "cmd-018",
  "valid_for_ms": 400,
  "positions": [0.2, -0.4, 0.8, 0.1, 0.3, 0.0],
  "duration_ms": 800
}
```

Example acknowledgement:

```json
{
  "version": 1,
  "type": "ack",
  "sequence": 1042,
  "command_id": "cmd-018",
  "status": "accepted"
}
```

The firmware must reject:

- Invalid protocol versions.
- Duplicate or stale sequence numbers.
- Invalid joint counts.
- Non-finite values.
- Out-of-range commands.
- Expired commands.
- Unrecognized drivers.
- Commands while in a fault or emergency-stop state.

The firmware should return a clear rejection reason.

## 6.4 Watchdog and network failure

The ESP32 must have a local watchdog.

If the host stops sending valid heartbeats or the connection fails:

1. Stop accepting new motion commands.
2. Finish or abort buffered motion according to a validated device-specific policy.
3. Transition to the configured safe state.
4. Publish the fault once communication returns.

A universal stop action must not be assumed. For some mechanisms, holding position is safer than removing torque; for other mechanisms, torque removal may be required.

This must be configured and physically validated for each actuator system.

Use hardware watchdog support where available.

## 6.5 Emergency stop

Emergency stop must be treated as a hardware design requirement.

The system needs:

- A physical emergency-stop input.
- A hardware or firmware path that cannot be bypassed by normal task execution.
- Clear stop-state telemetry.
- A local reset process.
- A documented behavior for power loss and communication loss.

The browser's stop control is a software stop request. It is not a replacement for a physical emergency-stop circuit.

Remote software must never be able to override a physically asserted emergency stop.

## 6.6 ESP32-CAM relationship

ESP32-CAM should be supported separately from the actuator-controller firmware.

The platform may use:

- One ESP32 for actuators.
- One ESP32-CAM for camera capture.
- A laptop or edge computer for orchestration.

The camera and actuator paths must remain logically independent.

Failure of the camera must not disable the hardware watchdog. Failure of the actuator board must not cause the camera service to report false robot movement.

---

# 7. Motion planning and articulated robot execution

The platform must translate task-level actions into safe robot-specific movement.

## 7.1 Motion planning pipeline

```text
Task-level action
       |
       v
Select robot capability
       |
       v
Resolve object target
       |
       v
Convert target to robot coordinates
       |
       v
Generate grasp / approach pose
       |
       v
Inverse kinematics
       |
       v
Joint-space trajectory generation
       |
       v
Trajectory validation
       |
       v
Independent safety supervisor
       |
       v
Robot adapter
       |
       v
Motion execution
       |
       v
Telemetry + camera observation
       |
       v
Effect verification
```

No task planner, LLM or browser component should directly command an actuator.

## 7.2 Standard manipulation skills

Create a standard skill library.

Initial skills:

- Observe workspace.
- Move to home.
- Move to joint configuration.
- Move to Cartesian pose.
- Open gripper.
- Close gripper.
- Approach object.
- Pick object.
- Lift object.
- Move while holding.
- Place object.
- Release object.
- Retreat.
- Reobserve.
- Probe object.
- Recover from failed grasp.

Every skill should have:

- Preconditions.
- Parameters.
- Supported capability requirements.
- Motion-generation method.
- Safety requirements.
- Expected effect.
- Timeout.
- Verification strategy.
- Failure classifications.
- Recovery suggestions.

Skills must be robot-independent at the task level. The adapter and motion planner determine how an individual arm realizes them.

## 7.3 Grasp synthesis

The grasp system should combine:

- Object position.
- Object dimensions.
- Object orientation.
- Gripper dimensions.
- Robot reachability.
- Approach direction.
- Table clearance.
- Collision geometry.
- Uncertainty.

A grasp candidate should include:

- Target pose.
- Approach pose.
- Contact pose.
- Retreat pose.
- Gripper width.
- Required clearance.
- Confidence.
- Expected constraints.

The system should reject candidates that are unreachable or outside the robot's validated workspace.

## 7.4 Trajectory generation

Implement:

- Trapezoidal velocity profiles.
- Triangular profiles for short movements.
- Joint synchronization.
- Velocity limits.
- Acceleration limits.
- Jerk limits where supported.
- Time parameterization.
- Trajectory sampling for safety inspection.

Use the current robot model to determine joint and end-effector movement.

A Cartesian command must be converted to a valid joint trajectory before physical execution.

## 7.5 Execution policy

For the initial hardware implementation:

- Execute bounded trajectory segments.
- Verify the robot state between meaningful manipulation stages.
- Do not continue an autonomous task using stale object estimates.
- Do not assume a movement succeeded because the driver accepted the command.
- Require post-action observation before advancing to dependent task steps.

This supports RecoverGraph's existing long-horizon recovery design.

---

# 8. Safety architecture

Safety must be independent of the task optimizer.

The recovery engine may choose among safe actions. It must not be able to negotiate away a safety constraint because a particular recovery has lower estimated cost.

## 8.1 Four layers of protection

| Layer | Responsibility |
|---|---|
| Physical hardware | Emergency-stop circuit, physical limits and appropriate motor-level protections |
| Firmware | Watchdog, driver limits, command validation and device fault handling |
| Local safety supervisor | Kinematic and trajectory validation, collision checks, scene freshness and motion constraints |
| Task/application layer | Permissions, execution state, operator approval and recovery-loop limits |

A failure in one layer must not silently disable the remaining layers.

## 8.2 Articulated safety supervisor

Extend `recovergraph/rg_core/safety.py` with articulated-model checks.

Required checks:

- Finite numerical values.
- Joint position limits.
- Joint velocity limits.
- Joint acceleration limits.
- Tool and gripper limits.
- End-effector workspace.
- Robot self-collision.
- Robot-to-table clearance.
- Robot-to-object clearance.
- Link-level collision geometry.
- Singularities or unsafe conditioning.
- Trajectory timing.
- Stale or uncertain perception.
- Configuration and calibration version.
- Hardware fault state.

Safety inspection must cover the complete planned path, not only its endpoint.

## 8.3 Independent supervisor

The local runtime should run the safety supervisor separately from the task executor.

The executor must request an explicit approval for a trajectory.

The supervisor must return:

```json
{
  "accepted": false,
  "reason": "joint_limit_violation",
  "violations": [
    {
      "joint": "elbow_joint",
      "actual": 2.1,
      "limit": 1.8
    }
  ],
  "checked_profile_version": 3,
  "checked_calibration_version": 5
}
```

Only an accepted trajectory may proceed to the adapter.

Safety rejection must be visible in Robot Studio and persisted in the execution record.

## 8.4 Safety state machine

Required states:

- Disconnected.
- Connected.
- Unconfigured.
- Calibration required.
- Idle.
- Armed.
- Executing.
- Paused.
- Recovering.
- Faulted.
- Emergency stopped.

Transitions must be explicit.

An emergency stop or serious communications failure must not lead to automatic motion resumption.

The reset procedure must require a local hardware reset where applicable, valid telemetry, operator acknowledgement and a fresh safety assessment.

## 8.5 Human presence and physical safety

A normal RGB camera, a web interface and an ESP32 watchdog do not establish safety certification.

The initial product should be restricted to appropriately controlled test environments.

Where human access is possible, additional validated protective equipment and sensing are required. The robot must not rely on ordinary object detection as its only human-protection mechanism.

No feature in this specification should be marketed as a certified safety function without the relevant engineering and certification work.

---

# 9. RecoverGraph integration

The robotics pipeline should reuse the existing research core rather than develop a second recovery engine.

## 9.1 Unified belief state

Extend the belief model with:

- Joint positions.
- Joint velocities.
- Joint covariance or uncertainty where measurable.
- End-effector pose.
- End-effector covariance.
- Gripper state.
- Object estimates.
- Robot health.
- Camera health.
- Calibration version.
- Observation age.
- Execution mode.

Maintain compatibility with existing `BeliefState` serialization.

## 9.2 Unified execution ledger

Every physical action must produce a ledger entry.

Suggested fields:

```json
{
  "execution_id": "exec-001",
  "step_id": "step-004",
  "robot_id": "arm-001",
  "skill": "pick_object",
  "environment": "hardware",
  "planned_target": {},
  "trajectory_id": "traj-009",
  "safety_verdict": "accepted",
  "command_id": "cmd-018",
  "adapter_status": "completed",
  "observation_id": "obs-120",
  "effect_verified": false,
  "failure_reason": "object_not_lifted"
}
```

The ledger must distinguish:

- Planned movement.
- Accepted movement.
- Commanded movement.
- Driver acknowledgement.
- Measured or estimated movement.
- Verified physical effect.

These are not equivalent events.

## 9.3 Failure diagnosis

Connect real hardware failures to the existing fault vocabulary where appropriate:

- Failed grasp.
- Object slip.
- Perception mismatch.
- Positioning error.
- Collision or unexpected contact.
- Controller failure.
- Stale task assumption.

The system should also add hardware-specific fault labels when the current model cannot adequately describe a failure.

The diagnosis should use actual observations and available telemetry, not simulator truth.

## 9.4 Recovery actions

Potential recovery actions:

- Reobserve.
- Recalibrate or request calibration.
- Re-estimate object pose.
- Retry with a modified approach.
- Change grasp orientation.
- Reduce movement speed.
- Probe object position.
- Replan affected task dependencies.
- Return to a safe pose.
- Escalate to operator.

The recovery planner must choose only actions whose required capabilities and safety conditions are available.

## 9.5 Research separation

Hardware experiments must have their own environment labels, datasets, run metadata and result summaries.

Do not append physical outcomes to an existing simulation result table as though they were equivalent.

Existing formal evaluation results should remain reproducible and unchanged.

---

# 10. RecoverGraph Robot Studio — dedicated web application

This is a major product requirement, not a small dashboard extension.

Build a dedicated operator application for actual robot operation.

Suggested location:

```text
apps/
  robot-studio/
    app/
    components/
    features/
      device-manager/
      camera-view/
      calibration/
      robot-viewer/
      manual-control/
      task-builder/
      execution-monitor/
      recovery-console/
      history/
```

The existing research console should remain focused on experiment creation and analysis.

Robot Studio should have its own navigation, application layout, interaction model and workflows. It may share identity, backend services and design-system components.

## 10.1 Design direction

The interface should feel like a polished robotics workstation.

Avoid a generic admin-dashboard appearance.

Design requirements:

- Strong information hierarchy.
- Large and useful robot visualization.
- Excellent spacing.
- Minimal but meaningful colour.
- Clear live connection status.
- Detailed telemetry without visual clutter.
- Responsive layout for desktop and tablet.
- Consistent visual language across every page.
- No fabricated live-looking data when the robot is disconnected.

Suggested visual direction:

- Dark graphite or deep slate workspace.
- Light neutral panels for secondary configuration.
- A restrained cyan or teal accent for active system information.
- Amber for warnings.
- Red reserved for stop and fault states.
- Monospaced typography for joint values, timestamps and technical telemetry.
- Clean sans-serif typography for navigation and task information.

It should look like a professional robotics engineering product, not a themed gaming application.

## 10.2 Application navigation

The main navigation should contain:

1. Overview.
2. Robots.
3. Live Control.
4. Calibration.
5. Tasks.
6. Automation.
7. Executions.
8. Recovery History.
9. Device Settings.
10. System Operations.

The active robot should be visible throughout the application.

A global robot selector should let the operator switch between connected or registered devices.

## 10.3 Overview page

The landing page should immediately answer:

- Which robots are available?
- Which robot is currently selected?
- Is the runtime connected?
- Is the camera available?
- Is calibration valid?
- Is the arm idle or executing?
- Are any faults active?
- What was the last execution?
- Is an operator currently controlling the device?

Suggested layout:

**Top row:** system health, active robot, runtime connection, camera state.

**Main area:** robot cards with miniature visual previews and their operational state.

**Lower area:** recent executions, recent faults, calibration status and device events.

Include a clear action to open Robot Studio's live-control workspace.

## 10.4 Robot management page

Each registered robot should have a dedicated profile page.

Show:

- Robot identity.
- Manufacturer and model.
- Adapter type.
- Number of joints.
- Connected controller.
- Firmware version.
- Capabilities.
- Gripper type.
- Kinematic model.
- Workspace.
- Calibration state.
- Last connection.
- Last fault.

Actions:

- Add robot.
- Discover device.
- Import robot profile.
- Edit profile.
- Validate model.
- Connect or disconnect.
- Run diagnostic.
- Configure gripper.
- View firmware and driver details.

The interface must distinguish a registered robot from a currently connected robot.

## 10.5 Live Control workspace

This should be the flagship page.

Suggested desktop layout:

```text
+---------------------------------------------------------------+
| RecoverGraph Studio | ARM-001 | CONNECTED | CAMERA | STOP     |
+-------------+------------------------------+----------------+
|             |                              |                |
| NAVIGATION  |       3D ROBOT VIEW          | CAMERA FEED    |
|             |                              |                |
| Robots      |  Robot + workspace           | Object IDs     |
| Control     |  Animated movement           | Bounding boxes |
| Calibration|  Trajectory preview           | Calibration    |
| Tasks       |  Planned vs actual            | Frame health   |
| History     |                              |                |
|             +------------------------------+----------------+
|             | JOINT / CARTESIAN CONTROL     | TELEMETRY      |
|             | Jog controls, speed, gripper  | Joint values   |
|             |                              | State / Events |
+-------------+------------------------------+----------------+
| EXECUTION TIMELINE | SAFETY VERDICTS | RECOVERY EVENTS       |
+---------------------------------------------------------------+
```

The exact proportions should adapt to the screen.

### Main 3D view

Must include:

- Robot model.
- Base frame.
- Tool frame.
- Joint positions.
- Workspace boundary.
- Table or floor geometry.
- Detected object locations.
- Collision geometry, where available.
- Planned trajectory.
- Actual trajectory.
- Grasp pose.
- Camera viewing direction.
- Coordinate axes.

Provide:

- Rotate camera.
- Pan.
- Zoom.
- Top view.
- Side view.
- Front view.
- Reset view.
- Toggle labels.
- Toggle trajectory.
- Toggle workspace.
- Toggle object overlays.

### Camera panel

Show the actual camera image.

Overlays should include:

- Object bounding boxes.
- Object names and IDs.
- Confidence.
- Detected position.
- Calibration markers.
- Workspace boundary.
- Last-frame timestamp.
- Camera latency or frame age.

The user should be able to pause the visual feed, capture a frame and inspect the detection output.

A frozen image must be visibly marked as frozen.

### Joint control panel

For each joint display:

- Joint name.
- Current measured position, or explicitly labelled commanded/estimated position.
- Minimum and maximum.
- Position slider.
- Jog left and right.
- Velocity limit.
- Joint health if available.

Include a joint-space and Cartesian-space mode.

Cartesian jog controls should support X, Y and Z, and orientation axes only when the robot model and control adapter support them.

### Gripper control

Display:

- Gripper state.
- Current width.
- Commanded width.
- Measured force if supported.
- Open and close controls.
- Configured limits.

Do not display measurements that the connected hardware cannot actually provide.

### Manual-control safety

- Jog actions must use a hold-to-run or deadman-style interaction.
- Releasing the jog control must stop the jog request.
- Control speed must be limited.
- Only one operator may hold the control lease for a robot.
- Every manual command must pass the local safety supervisor.
- Show the currently active control mode prominently.
- Require explicit transition into autonomous execution.

The interface must not provide a way to bypass the local safety supervisor.

## 10.6 Calibration page

Provide a step-by-step wizard.

Steps:

1. Select robot.
2. Select camera.
3. Verify camera feed.
4. Calibrate camera intrinsics where required.
5. Detect workspace markers.
6. Establish the workspace frame.
7. Calibrate robot base-to-camera transform.
8. Verify tool centre point.
9. Verify workspace dimensions.
10. Run validation.
11. Save calibration.

Each step should have:

- Explanation.
- Live visual guide.
- Current status.
- Error details.
- Retry action.
- Save or continue action.

Display calibration results using actual computed values.

## 10.7 Task builder

The user should be able to build a task without writing code.

Initial visual task operations:

- Select object.
- Pick object.
- Move to location.
- Place object.
- Wait.
- Observe.
- Verify.
- Repeat.
- Conditional branch.
- Recover or escalate.

The visual task graph should resemble a node-based workflow editor.

Each node should expose its parameters and expected effect.

Example:

```text
Observe workspace
        |
        v
Find red cube
        |
        v
Can reach target?
        |
        +---- No ---> Reposition / Escalate
        |
       Yes
        |
        v
Pick red cube
        |
        v
Verify grasp
        |
        +---- Failed ---> Diagnose / Recover
        |
       Passed
        |
        v
Move to blue tray
        |
        v
Place object
        |
        v
Verify placement
        |
        v
Complete
```

Provide a natural-language task input as an additional method.

Natural-language planning should produce an inspectable task graph. The user must be able to review the planned steps before execution.

## 10.8 Execution page

Every execution should have its own detail page.

Show:

- Task description.
- Robot and profile version.
- Environment.
- Camera and calibration versions.
- Start and finish time.
- Overall status.
- Current task node.
- Planned versus actual trajectory.
- Camera observations.
- Robot telemetry.
- Safety decisions.
- Divergence events.
- Diagnosis.
- Recovery attempts.
- Final outcome.

The execution timeline must support selecting any event and inspecting the corresponding state and observation.

## 10.9 Recovery Console

This is a distinctive RecoverGraph feature.

When something goes wrong, show:

**What was expected?**

The predicted effect of the previous action.

**What was observed?**

The camera and telemetry observations.

**What is likely wrong?**

The diagnosis with confidence values and relevant evidence.

**What has become invalid?**

The affected task-graph dependencies.

**What can RecoverGraph do?**

Candidate recovery actions, their costs, capability requirements and safety verdicts.

**What happened next?**

The selected action and verification result.

Provide a human escalation path when autonomous recovery is not justified.

## 10.10 Animation and visualization requirements

Use a real articulated digital twin, not a decorative pre-rendered animation.

Recommended frontend rendering stack:

- Three.js.
- React Three Fiber.
- Robot visual models loaded from URDF or generated link geometry.
- glTF for optimized static geometry where useful.

The renderer should support:

1. Live joint-state animation.
2. Interpolated motion preview.
3. Planned trajectory visualization.
4. Actual trajectory visualization.
5. Ghost robot showing a proposed end configuration.
6. Gripper opening and closing.
7. Object motion.
8. Workspace and collision overlays.
9. Camera frustum.
10. Task-step animation.

Use visually distinct styles for:

- Planned state.
- Estimated state.
- Measured robot state.
- Simulation state.

Do not make simulated movement look like a physical robot movement without a clear simulation label.

The renderer should maintain the selected robot profile and joint ordering. Animation must not use an independent hard-coded joint model.

## 10.11 Tablet and mobile behavior

Desktop is the primary engineering workspace.

Tablet should support:

- Robot status.
- Camera view.
- Execution inspection.
- Limited manual controls.

Mobile should prioritize:

- Status.
- Alerts.
- Emergency-stop state visibility.
- Execution monitoring.

Do not assume a phone is appropriate for unrestricted teleoperation.

---

# 11. Separate web-based control and networking

Robot Studio must be a separate operator-facing application from the research dashboard.

The existing research console can remain where it is. Robot Studio should have a separate route or deployable frontend and its own application shell.

The applications may share account management and backend services.

## 11.1 Connection topology

Preferred topology:

```text
Browser
   |
   | HTTPS / WebSocket
   |
Application Gateway
   |
   | authenticated session / command relay
   |
Local Robot Runtime
   |
   | local serial / TCP / ROS 2
   |
ESP32 or robot controller
```

The local runtime should establish an outbound authenticated connection for remote operation, rather than requiring the robot controller to expose a public inbound port.

For a browser operating on the local network, a direct authenticated local gateway connection may be offered.

Remote high-frequency teleoperation must not depend on unpredictable cloud round trips. Motion execution and low-level control remain local.

## 11.2 Control lease

Only one active operator should hold the control lease for a robot.

A lease contains:

- User ID.
- Robot ID.
- Session ID.
- Granted time.
- Expiry.
- Last heartbeat.
- Control mode.

If the lease expires, the local runtime must stop accepting new manual motion requests.

Other users may observe the robot, camera and event feed without acquiring control.

## 11.3 Remote command security

A remote request should include:

- Authenticated operator.
- Robot ID.
- Session ID.
- Command ID.
- Sequence number.
- Expiration.
- Requested control mode.

Use secure transport, device authentication and narrowly scoped authorization.

The local runtime must validate the command independently.

Do not let a public internet endpoint directly address a motor-driver port.

---

# 12. Backend services and APIs

Keep the research engine separate from real-time robot execution.

Suggested service structure:

```text
engine/
  research_engine.py

recovergraph/
  rg_core/
  rg_robot/
  rg_perception/
  rg_motion/
  rg_runtime/
  rgsim/

apps/
  robot-studio/

services/
  robot_gateway/
  device_registry/
```

The names can be adapted to the existing project conventions.

## 12.1 Core runtime services

### Device Registry

Owns registered robots, robot profiles, adapters and connection status.

### Robot Session Manager

Owns connection sessions, control leases and authorization.

### Camera Service

Owns camera discovery, capture, frame health and calibration.

### Perception Service

Owns detection, tracking and belief updates.

### Motion Service

Owns kinematics, trajectory generation and capability checks.

### Safety Service

Independently approves or rejects planned motion.

### Execution Service

Orchestrates tasks, skills, commands and observations.

### Telemetry Service

Collects hardware status, command acknowledgements, camera health and execution events.

## 12.2 Suggested application APIs

The existing authenticated Next.js gateway can expose the browser-facing API.

| Method | Endpoint | Purpose |
|---|---|---|
| GET | `/api/robots` | List registered robots |
| POST | `/api/robots` | Register robot |
| GET | `/api/robots/{id}` | Get robot profile and status |
| PATCH | `/api/robots/{id}` | Update robot metadata |
| POST | `/api/robots/{id}/connect` | Request connection |
| POST | `/api/robots/{id}/disconnect` | Disconnect |
| GET | `/api/robots/{id}/capabilities` | Read adapter capabilities |
| POST | `/api/robots/{id}/calibration` | Start calibration |
| GET | `/api/robots/{id}/camera` | Read camera health/configuration |
| POST | `/api/robots/{id}/control-lease` | Request operator control |
| DELETE | `/api/robots/{id}/control-lease` | Release operator control |
| POST | `/api/robots/{id}/commands` | Submit validated manual command |
| POST | `/api/robots/{id}/stop` | Request software stop |
| POST | `/api/robots/{id}/tasks` | Create task execution |
| GET | `/api/executions` | List executions |
| GET | `/api/executions/{id}` | Inspect execution |
| GET | `/api/executions/{id}/events` | Read execution timeline |

Emergency-stop reset must not be implemented as a normal unrestricted remote endpoint.

## 12.3 Real-time events

Use WebSocket or Socket.IO events for status and telemetry.

Suggested events:

```text
robot:connected
robot:disconnected
robot:status
robot:health
robot:fault

camera:frame_status
camera:calibration
perception:objects

control:lease_granted
control:lease_expired

motion:planned
motion:accepted
motion:started
motion:progress
motion:completed
motion:aborted

safety:accepted
safety:rejected

task:started
task:step
task:completed
task:failed

recovery:diagnosis
recovery:candidate
recovery:selected
recovery:completed

execution:completed
execution:escalated
```

Events should carry timestamps, robot IDs, execution IDs and correlation IDs.

High-frequency joint state and camera streams should use separate channels or suitable transport so that event history does not become a bottleneck.

---

# 13. Persistent data model

Extend the existing Prisma database with new entities.

Suggested logical models:

| Entity | Important fields |
|---|---|
| Robot | ID, owner, name, model, adapter, connection state |
| RobotProfile | Robot ID, version, kinematic model, limits, capabilities |
| RobotCalibration | Robot ID, camera ID, transforms, validation metrics |
| Camera | ID, source type, configuration, connection status |
| DeviceSession | Robot ID, runtime ID, session state, last heartbeat |
| ControlLease | Robot ID, user ID, expiry, mode |
| RobotExecution | Robot ID, task, environment, status, start/end time |
| TaskDefinition | Name, graph, parameters, version |
| MotionCommand | Command ID, trajectory ID, status, profile version |
| Trajectory | Waypoints, timing, validation result |
| SafetyVerdict | Command ID, accepted state, reasons, checked configuration |
| PerceptionFrame | Camera ID, timestamp, calibration version |
| ObjectObservation | Frame ID, object ID, pose, dimensions, confidence |
| RobotEvent | Execution ID, event type, payload, timestamp |
| RecoveryEvent | Diagnosis, candidates, selected action, result |

All robot-related records must be scoped to the correct owner or organization.

Use migrations and preserve the current research dashboard data.

Video storage should be optional and configurable. Store telemetry and observations by default, not unlimited camera recordings.

---

# 14. Authentication, roles and auditability

Suggested roles:

| Role | Permissions |
|---|---|
| Owner | Register devices, manage profiles, grant access, configure hardware |
| Administrator | Manage robots, profiles, users and executions |
| Operator | Calibrate and operate assigned robots |
| Researcher | Submit experiments and inspect permitted results |
| Viewer | View status, telemetry and execution history |

Sensitive operations should be audit logged:

- Robot registration.
- Profile changes.
- Calibration changes.
- Control lease grants.
- Manual movement.
- Autonomous task start.
- Safety rejection.
- Stop request.
- Emergency-stop state changes.
- Fault reset.
- Firmware update.

Never place device credentials, serial keys or network secrets in browser-accessible configuration.

---

# 15. Operational requirements

## 15.1 Local operation

The robot runtime should be installable on a Linux edge computer.

A local installation must be able to:

- Discover configured hardware.
- Connect to camera sources.
- Run perception.
- Execute a locally submitted task.
- Enforce safety rules.
- Record telemetry.
- Stop safely without internet access.

The cloud application is not a mandatory dependency for local safety and motion control.

## 15.2 Health monitoring

Expose health information for:

- Runtime process.
- Adapter connection.
- Robot controller.
- ESP32 firmware.
- Camera.
- Perception pipeline.
- Calibration.
- Safety supervisor.
- Motion executor.
- Task executor.

A single green "online" badge is not sufficient.

Each subsystem should have an independent status and last-seen timestamp.

## 15.3 Logs and diagnostics

Every component should expose structured logs with:

- Timestamp.
- Component.
- Robot ID.
- Execution ID.
- Command ID.
- Severity.
- Event type.
- Reason.

Provide a diagnostic bundle that can be downloaded without exposing secrets.

## 15.4 Firmware and configuration management

Track:

- ESP32 firmware version.
- Robot profile version.
- Adapter version.
- Calibration version.
- Runtime version.
- Motion-planner version.

A profile change should trigger revalidation and, where necessary, recalibration.

Do not apply unvalidated firmware updates during an active execution.

---

# 16. Proposed implementation milestones

Implement the project in carefully separated stages.

## Milestone 0 — Architecture and safety foundation

**Objective:** Establish the interfaces and system boundaries before adding physical movement.

Deliverables:

- `rg_robot` package.
- Robot adapter contract.
- Robot profile schema.
- Capability manifest.
- Environment and execution-mode separation.
- Extended belief state schema.
- Safety supervisor interface.
- Architecture decision records.
- Hardware connection security model.

Acceptance criteria:

- A fake robot adapter passes the common adapter contract tests.
- The existing kinematic and MuJoCo research workflows still work.
- Simulation and hardware commands cannot cross execution boundaries.
- Unsupported capabilities are rejected explicitly.

## Milestone 1 — Articulated robot model and animation

**Objective:** Replace the assumption of a point end-effector with a reusable articulated robot model.

Deliverables:

- URDF ingestion.
- Forward kinematics.
- Inverse kinematics interface.
- Joint limits.
- Trajectory profiles.
- Articulated MuJoCo backend.
- Robot model viewer.
- Joint-state animation.
- Planned versus actual visualization.

Acceptance criteria:

- At least one non-mocap articulated arm can be loaded in simulation.
- FK/IK tests cover reachable, unreachable and joint-limit cases.
- Animation uses actual profile joint ordering.
- The existing mocap simulation remains available as a separate backend.
- Existing research result records remain unchanged.

## Milestone 2 — Local runtime and ESP32 integration

**Objective:** Establish real hardware communication using a reference servo arm.

Deliverables:

- Local runtime process.
- ESP32 adapter.
- Firmware protocol.
- Device discovery.
- Connection and heartbeat.
- Firmware watchdog.
- Command acknowledgement.
- Joint-level telemetry where supported.
- Local diagnostic commands.
- Physical emergency-stop input integration appropriate to the reference setup.

Acceptance criteria:

- The ESP32 rejects malformed, stale and out-of-range commands.
- Duplicate command IDs do not cause repeated movements.
- A lost connection causes the configured safe response.
- The local runtime can execute a bounded trajectory without cloud connectivity.
- Firmware and host logs share traceable command IDs.
- No physical movement occurs before commissioning checks pass.

## Milestone 3 — Camera and perception integration

**Objective:** Enable the arm to understand its workspace.

Deliverables:

- Camera source adapters.
- ESP32-CAM support.
- Calibration wizard.
- Workspace mapping.
- Object detector.
- Object tracker.
- Object pose estimator.
- Confidence and uncertainty.
- Camera observation persistence.

Acceptance criteria:

- Camera timestamps and connection state are visible.
- Calibration failures block autonomous task execution.
- The reference tabletop calibration meets its configured tolerance.
- Object IDs persist through representative movement and occlusion tests.
- Stale frames cannot silently update the current belief state.
- The physical state estimator uses observed information rather than simulator truth.

## Milestone 4 — Robot Studio frontend

**Objective:** Deliver the dedicated operator application.

Deliverables:

- Overview page.
- Robot management.
- Live control workspace.
- 3D articulated viewer.
- Live camera panel.
- Calibration wizard.
- Joint-space controls.
- Cartesian controls.
- Gripper panel.
- Telemetry timeline.
- Safety state display.
- Control lease.
- Responsive layouts.

Acceptance criteria:

- The operator can identify the selected robot and its actual state.
- A disconnected robot is visibly disconnected.
- Manual commands require an active control lease.
- Releasing jog control stops the jog request.
- Unsafe commands display a useful rejection reason.
- Planned, measured and simulated motion are visually distinct.
- Camera and robot model remain synchronized to the current profile and calibration.

## Milestone 5 — End-to-end manipulation

**Objective:** Run the same RecoverGraph task and recovery pipeline against simulation and the reference hardware.

Initial task:

1. Observe the workspace.
2. Identify a known object.
3. Estimate its pose.
4. Generate a grasp candidate.
5. Validate reachability.
6. Plan an approach.
7. Validate the complete trajectory.
8. Execute a bounded motion.
9. Close the gripper.
10. Observe the result.
11. Verify the grasp.
12. Move to a target region.
13. Place the object.
14. Verify the placement.
15. Complete the task.

Deliverables:

- Skill library.
- Task execution state machine.
- Camera-based effect verification.
- Fault mapping.
- Diagnosis integration.
- Recovery candidate generation.
- Operator escalation.

Acceptance criteria:

- Failed grasp is distinguishable from successful grasp.
- Perception failure is distinguishable from controller failure.
- Dependent task assumptions are invalidated after an unexpected event.
- Recovery actions pass the same safety approval process as ordinary actions.
- Failed autonomous recovery produces an explicit escalation.
- All actions and observations are persisted.

## Milestone 6 — Generalized robot compatibility

**Objective:** Move beyond the first reference arm.

Deliverables:

- ROS 2 / ros2_control adapter.
- Vendor SDK adapter interface.
- Additional actuator drivers.
- Robot profile import/export.
- Capability-based UI.
- Adapter conformance suite.
- Model compatibility reports.

Acceptance criteria:

- A second arm can be integrated through a new adapter and profile without modifying the RecoverGraph task or diagnosis algorithms.
- The UI hides or disables controls that the robot cannot support.
- The same benchmark task definition can be run on both supported arms.
- No profile is accepted without validated limits and coordinate conventions.

---

# 17. Test and evaluation strategy

Testing must cover each subsystem independently and the complete task pipeline.

## 17.1 Unit tests

Robot model:

- FK/IK round-trip.
- Unreachable poses.
- Singular configurations.
- Joint-limit violations.
- Coordinate-frame conversion.
- Joint ordering.
- Gripper limits.

Trajectory:

- Velocity limits.
- Acceleration limits.
- Timing.
- Synchronization.
- Non-finite points.
- Empty and malformed trajectories.

Camera:

- Calibration computation.
- Reprojection error.
- Invalid markers.
- Missing frames.
- Stale frames.
- Intrinsic/extrinsic consistency.

Tracking:

- Object ID persistence.
- Occlusion.
- Object crossing.
- Detection loss.
- Reappearance.
- Ambiguous association.

ESP32 protocol:

- Valid commands.
- Malformed messages.
- Sequence gap.
- Duplicate command.
- Stale command.
- Watchdog.
- Disconnection.
- Emergency-stop input.
- Firmware restart.

Safety:

- Workspace violation.
- Joint-limit violation.
- Link collision.
- Self-collision.
- Velocity violation.
- Stale scene.
- Invalid calibration.
- Unsupported adapter capability.

## 17.2 Integration tests

Use a simulated camera and fake hardware adapter to test the complete pipeline.

Required cases:

- Normal pick and place.
- Failed detection.
- Incorrect object pose.
- Failed grasp.
- Object slip.
- Camera disconnection.
- Controller timeout.
- Joint-limit rejection.
- Collision rejection.
- Recovery success.
- Recovery exhaustion.
- Operator escalation.

## 17.3 Hardware acceptance tests

Begin with a controlled, low-risk test environment.

For the first reference arm:

- Verify every configured joint individually.
- Validate the mechanical zero positions.
- Validate workspace boundaries.
- Check camera-to-robot mapping.
- Confirm command/acknowledgement behavior.
- Validate stop behavior for the specific mechanism.
- Exercise communication loss and watchdog scenarios.
- Perform repeated bounded pick-and-place tests.
- Verify that physical observations, not intended commands, determine the outcome.

A successful demonstration is not equivalent to a safety certification.

## 17.4 Performance targets

Initial targets for planning and product quality:

| Measurement | Initial target |
|---|---|
| Local status refresh | 10 Hz or better where supported |
| UI control request updates | Approximately 10–20 Hz for jog requests |
| Camera preview | 15 FPS minimum for the reference setup, subject to hardware |
| Local event visibility | Under 250 ms p95 on the reference LAN |
| Object observations | Timestamped and freshness-checked |
| Calibration | Configurable measured error threshold |
| Trajectory validation | Complete before physical execution |
| Web control | Never required for low-level motor timing |
| Runtime restart | Must not cause an unexpected motion restart |

These are product targets, not guaranteed hardware capabilities. The initial implementation must measure and report actual performance.

---

# 18. Repository structure proposal

The existing repository should evolve toward the following structure:

```text
Long_Horizon_robotics/
|
|-- engine/
|   |-- research_engine/
|
|-- recovergraph/
|   |
|   |-- rg_core/
|   |   |-- belief.py
|   |   |-- diagnosis.py
|   |   |-- divergence.py
|   |   |-- recovery.py
|   |   |-- safety.py
|   |   |-- task_graph.py
|   |   `-- episode_db.py
|   |
|   |-- rg_robot/
|   |   |-- interfaces/
|   |   |-- profiles/
|   |   |-- registry/
|   |   |-- kinematics/
|   |   |-- trajectory/
|   |   |-- gripper/
|   |   `-- adapters/
|   |
|   |-- rg_perception/
|   |   |-- cameras/
|   |   |-- calibration/
|   |   |-- detection/
|   |   |-- tracking/
|   |   `-- estimation/
|   |
|   |-- rg_motion/
|   |   |-- planner/
|   |   |-- skills/
|   |   |-- grasp/
|   |   `-- validation/
|   |
|   |-- rg_runtime/
|   |   |-- execution/
|   |   |-- sessions/
|   |   |-- telemetry/
|   |   |-- safety/
|   |   `-- gateway/
|   |
|   |-- rgsim/
|   |   |-- kinematic/
|   |   |-- mujoco/
|   |   `-- articulated/
|   |
|   `-- ros2_ws/
|       `-- src/
|           |-- rg_msgs/
|           |-- rg_robot/
|           |-- rg_perception/
|           |-- rg_exec/
|           |-- rg_task/
|           |-- rg_recovery/
|           `-- rg_sim/
|
|-- firmware/
|   |-- esp32_controller/
|   |-- actuator_drivers/
|   `-- protocol/
|
|-- apps/
|   `-- robot-studio/
|       |-- app/
|       |-- components/
|       |-- features/
|       `-- lib/
|
|-- src/
|   `-- existing research console
|
|-- scripts/
|-- docs/
|   |-- robotics/
|   |-- architecture/
|   |-- safety/
|   |-- hardware/
|   `-- adr/
|
`-- tests/
    |-- adapters/
    |-- perception/
    |-- motion/
    |-- safety/
    |-- runtime/
    `-- e2e/
```

The structure is a target architecture. Do not move all existing files immediately just to match the diagram. Introduce modules incrementally and preserve working interfaces.

---

# 19. Important architecture decisions to record

Create ADRs for:

1. Robot adapter and capability model.
2. Robot description format and URDF support.
3. Local runtime versus cloud execution boundary.
4. ESP32 actuator protocol.
5. Camera and calibration architecture.
6. Articulated MuJoCo backend.
7. Safety supervisor architecture.
8. Robot Studio frontend separation.
9. Hardware data retention.
10. Simulation and hardware evaluation separation.

Each ADR should document alternatives, trade-offs, consequences and test requirements.

---

# 20. Explicit non-goals

The following should not be part of the initial implementation:

- Claiming universal compatibility without adapters.
- Using the browser as a low-level motor controller.
- Replacing the existing research engine.
- Replacing the current recovery algorithms.
- Making a specific robot brand mandatory.
- Treating camera detections as guaranteed ground truth.
- Treating ESP32 as a complete industrial robot controller.
- Building a complex multi-robot fleet scheduler before single-arm control works.
- Introducing a large ML model when a deterministic baseline is sufficient.
- Claiming physical safety certification.
- Mixing simulated and physical evaluation statistics.
- Implementing every industrial vendor integration in the first release.

---

# 21. Definition of a successful first release

The first meaningful release should demonstrate one complete, honest end-to-end workflow:

1. A user opens Robot Studio.
2. The system discovers a configured reference robotic arm.
3. The user connects the camera.
4. The user calibrates the workspace.
5. The application loads the articulated robot model.
6. The user sees a live camera feed and animated digital twin.
7. The user manually jogs the robot under the configured control limits.
8. The user submits a pick-and-place task.
9. RecoverGraph generates a task graph.
10. The planner calculates joint-space movement.
11. The independent supervisor approves or rejects the trajectory.
12. The local runtime executes an accepted trajectory.
13. The camera observes the physical result.
14. RecoverGraph verifies whether the action succeeded.
15. A failed action triggers diagnosis and safe recovery or operator escalation.
16. The execution record contains the complete sequence of plans, commands, observations, safety decisions and outcomes.
17. The same task can be executed against a supported simulator without changing its task definition.

That is the point at which RecoverGraph becomes substantially more than a recovery research engine.

---

# 22. Recommended first build order

The first implementation should not begin by building the full web interface or connecting a real arm immediately.

The recommended dependency order is:

**First:** robot profile, adapter contract, articulated kinematics and joint-state model.

**Second:** articulated MuJoCo backend and synchronized 3D visualization.

**Third:** local runtime, capability discovery, ESP32 protocol and watchdog.

**Fourth:** camera service, calibration and object tracking.

**Fifth:** dedicated Robot Studio frontend, including live visualization and manual control.

**Sixth:** connect the physical execution pipeline to the existing RecoverGraph task, verification, diagnosis and recovery algorithms.

**Seventh:** add a second robot through a separate adapter to prove that the abstraction is real.

The first reference hardware target should be a small, well-understood arm with a documented actuator mapping and a controllable test workspace. A ROS 2-compatible arm should be the next compatibility target.

## Final architectural rule

**RecoverGraph Core decides what should happen. The Robot Model determines what the arm can do. The Motion Planner determines how to do it. The Safety Supervisor determines whether it is allowed. The Local Runtime executes it. The Camera and Telemetry determine what actually happened. Robot Studio lets the operator understand and control the entire process.**

Every feature should fit into this division of responsibility.