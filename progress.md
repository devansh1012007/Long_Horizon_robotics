# RecoverGraph implementation progress

Updated: 2026-12-28

## Execution baseline

- Repository: `devansh1012007/Long_Horizon_robotics`
- Current work branch: `phase/m8-signed-ledger-checkpoints`
- Base: `main` at M7 merge commit `a9e56300489950efd87bf7e2d26852dbf3974362`
- Integrated milestone stack: M1–M7; PRs #12–#18 are closed as merged into `main`.
- Plan of record: `recovergraph/docs/specs/robotics-platform-v0.1.md`
- Migration reference: `recovergraph/docs/robotics/irobots-absorption-plan.md`
- Camera integration guide: `recovergraph/docs/robotics/camera-perception.md`
- Implementation rule: preserve the published RecoverGraph research path and keep hardware, simulation, commanded telemetry and measured telemetry explicitly separated.

## Milestone 1 — articulated model and animation

Implemented on `phase/m1-articulated-mujoco`:

- [x] Added `rgsim.articulated` as a separate platform simulator; the research backend factory remains unchanged.
- [x] Added profile-driven MJCF generation from a URDF serial chain.
- [x] Preserved profile `joint_order` as the only joint-order authority.
- [x] Added hinge/slide joints, bounded position actuators and profile limit validation.
- [x] Added articulated MuJoCo state and renderer-neutral animation frames.
- [x] Added the bundled six-axis desktop-arm URDF.
- [x] Added generator and MuJoCo integration tests.
- [x] Added optional simulation dependency and package registration.
- [x] Updated ADR-012 and the RecoverGraph README.
- [x] Required CI passed on the M1 branch (workflow 51747523416).
- [x] PR #12 merged into `main` as `4106799dee2c` after all four CI jobs passed.

## Milestone 2 — local runtime and ESP32 integration

Implemented on `phase/m2-local-esp32-runtime`; PR #13 was merged into `main` as `f3bfa63746d1`.

- [x] Hardened envelope decoding, finite timestamps, required boot identity, monotonic sequence handling and command IDs.
- [x] Added canonical command fingerprints and simulator idempotency: same ID/same content replays the response; conflicting content is rejected.
- [x] Required local-reset authorization for watchdog/e-stop fault recovery; software cannot clear an asserted physical e-stop.
- [x] Added explicit `esp32_protocol_simulation` environment labeling and removed fabricated initial joint positions.
- [x] Preserved commanded-versus-measured telemetry semantics for open-loop servo setups.
- [x] Added bounded trajectory segment execution and correlated command acknowledgements.
- [x] Added offline local runtime, commissioning validation, operator arming, fresh telemetry and JSONL execution ledger.
- [x] Added local CLI for serial discovery, profile checks, status and bounded trajectory execution.
- [x] Added serial firmware protocol parser, device-side bounds/watchdog/e-stop/idempotency logic and native C++ conformance tests.
- [x] Added PlatformIO reference build.
- [x] Default firmware config remains non-actuating: zero joints, output disabled, no assumed pins or PWM endpoints.
- [x] CI workflow 51773007809 passed: engine/research tests, dashboard build, native protocol + PlatformIO build, and engine/dashboard container builds.
- [x] PR #13 merged into `main` after PR #12; all four CI jobs passed on its head.

## Milestone 3 — camera and perception integration

Implemented on `phase/m3-camera-perception`; PR #14 was merged into `main` as `74fe434ac9ec`.

- [x] Reused USB and ESP32-CAM camera sources rather than duplicating them.
- [x] Replaced the RTSP stub with an OpenCV/FFmpeg RTSP/RTSPS adapter, configurable dimensions, bounded backend timeout parameters, failure accounting and credential-redacted health.
- [x] Strengthened `CameraFrame` metadata and validation: finite timestamps, quality bounds, valid RGB dimensions, optional aligned depth map and calibration-version checks.
- [x] Added versioned calibration artifacts with atomic writes and retained history.
- [x] Added chessboard intrinsics capture, tabletop DLT fitting, ArUco-marker correspondence fitting and explicit operator approval.
- [x] Enforced the configured reprojection RMS threshold; unapproved/invalid calibration cannot drive the default perception service.
- [x] Added resolution-change reset for a new calibration capture session.
- [x] Added an observation archive for RGB/depth frames, frame metadata, detections, tracks and estimates with atomic publication and SHA-256 integrity checks.
- [x] Added a capture→gate→detect→track→estimate→persist perception service.
- [x] Rejected stale, future-dated, degraded, low-quality, wrong-camera, wrong-resolution and wrong-calibration-version frames before detector/tracker updates.
- [x] Added measured 3D camera-to-robot extrinsics fitting via Kabsch, with non-collinear correspondence validation and RMS gate.
- [x] Persisted versioned 3D rotation/translation, RMS, coordinate-frame labels and approval in calibration artifacts; RGB-D projector construction now requires an approved matching calibration. No depth or transform is fabricated.
- [x] Added RGB-D pixel back-projection using calibrated intrinsics and explicit rigid camera-to-robot extrinsics, with lens-distortion correction and covariance propagation.
- [x] Carried detection covariance into tracks and inflated pose uncertainty with observation age; missed tracks are not marked visible.
- [x] Bound detector extrinsics to the active calibration version; an older detector calibration is rejected before detection.
- [x] Staged tracker changes transactionally; failed detection, estimation or observation persistence cannot partially update the live tracker.
- [x] Added expiring safety-scene export; only persisted observations within the freshness window are motion-review usable.
- [x] Added M3 tests for RTSP, calibration approval/gates, planar and 3D extrinsics, RGB-D pipeline use, resolution mismatch, persistence integrity, freshness gates, depth projection and visibility/uncertainty.
- [x] Added camera/perception setup guide: `recovergraph/docs/robotics/camera-perception.md`.
- [x] Full CI passed on commit `bc872c6ce3dcff64df70af59ada6dc1cd5910bc1`, workflow `51775582515`: engine/research + RecoverGraph pytest, dashboard build, native protocol/PlatformIO firmware build, and engine/dashboard container builds.
- [ ] Physical camera calibration and robot-mounted camera validation — not performed.
- [x] M3 PR #14 merged into `main` after M2; all four CI jobs passed on its head.

### M3 hardware boundary

- Camera and perception code is observation-only. It does not issue actuator commands.
- The tabletop pipeline provides a planar mapping. It does not claim arbitrary 3D pose estimation without valid depth or multi-view data.
- RGB-D projection requires matching camera intrinsics and a separately calibrated camera-to-robot transform.
- A calibration failure, stale frame, wrong resolution or wrong version blocks perception output from being used for motion review.
- No claim is made that physical camera hardware, ArUco calibration, camera-to-arm extrinsics or closed-loop manipulation have been tested.

## Milestone 4 — Robot Studio operator application

Implemented on `phase/m4-robot-studio`; PR #15 was merged into `main` as `33338814fada` after all four CI jobs passed.

- [x] Added a separate Robot Studio app at `/studio`; the research console at `/` remains unchanged.
- [x] Added operator navigation for Overview, Robots, Live Control, Calibration, Tasks, Automation, Executions, Recovery History, Device Settings and System Operations.
- [x] Added owner/allow-list scoped robot registry; runtimes must be explicitly registered with trusted RecoverGraph user IDs.
- [x] Added a FastAPI local gateway bound to `127.0.0.1`, with a high-entropy shared secret, server-side authenticated operator ID and no browser-visible gateway credential.
- [x] Added a same-origin Next.js proxy that uses the existing application session, requires exact same-origin JSON mutations, rejects non-loopback upstreams and redirects, streams mutation bodies with a 64 KiB cap, and separates read/jog/normal-mutation rate buckets.
- [x] Added live robot profile, adapter capability, fault, connection, telemetry and commissioning inspection. Missing device state is shown as missing.
- [x] Added a display-only live camera preview with freshness/quality/registered-camera-identity checks; it can show the camera before initial calibration. Preview polling does not run detections or write the observation archive; large frames are downscaled before transport. Motion review remains calibration-gated and persisted.
- [x] Added planar tabletop calibration workflow with measured pixel/workspace correspondence inputs, immutable pending fit, RMS display and separate operator approval. Resolution changes create a new version without deleting history.
- [x] Added interactive articulated FK view with orbit/zoom and view presets; positions are computed from the selected profile's URDF and joint order. Workspace bounds are shown.
- [x] Distinguished measured joint feedback from commanded setpoints throughout telemetry and viewer state. No open-loop physical jog without measured feedback.
- [x] Added single-operator lease acquisition, periodic heartbeat, ownership checks, revalidation under the per-robot lock, expiry cleanup and lease release. Expired armed state is reconciled before a new operator can acquire; session IDs use 128-bit randomness.
- [x] Moved blocking FastAPI adapter/camera endpoints to synchronous thread-pool handlers; camera uses a separate lock so preview work cannot occupy the robot-control lock.
- [x] Added explicit arming acknowledgement and bounded 120 ms hold-to-run joint jog slices that pass LocalRobotRuntime and the independent safety supervisor.
- [x] Added stop on pointer or keyboard release/cancel, blur/visibility loss and page exit. A separate software-stop action remains available.
- [x] Added server-side future-telemetry, joint-order, profile limit, velocity, stale perception, camera calibration and hardware fault gates by reusing existing runtime/supervisor code.
- [x] Added API tests for authentication, tenant isolation, exclusive leases, expiry handoff, explicit arming, jog bounds, open-loop hardware rejection, release/stop, calibration approval-versus-activation, and disconnect ownership versus observer software-stop permissions.
- [x] Added preview tests proving display captures do not invoke the detector, mutate tracker state or persist observations.
- [x] Added local deployment configuration and [Robot Studio operations/safety guide](apps/robot-studio/README.md).
- [x] Full CI passed on code/test commit `dfabe8398ae0b9f7f4100174ce91fbee22eac508`, workflow `51926568790`.
- [x] Full CI passed again on the final documentation head `e51d89dfc1ead53fe70296e55a67a8fc602ce71d`, workflow `51927022590`: engine/research pytest, dashboard production build, native ESP32 protocol + PlatformIO firmware build, engine/dashboard container builds, and GHCR Compose config validation.
- [ ] Physical camera, articulated arm, e-stop and ESP32 teleoperation validation — not performed.

### M4 hardware and feature boundary

- The local gateway only uses preconfigured runtime objects; a browser cannot choose serial ports, adapters, pins, actuator maps or commissioning files.
- The Python gateway is loopback-only. The Next.js proxy is same-host; separate Docker containers do not satisfy the default loopback topology without an intentional host-network/process arrangement.
- The camera panel uses a non-persistent frame-preview path. Motion review continues to require a separate full perception sample persisted atomically with detections/tracks/estimates.
- The viewer is a profile-driven forward-kinematics projection, not a mesh-based URDF renderer. It does not visualize collision meshes, planned-vs-measured trajectory overlays or a camera frustum.
- Planar calibration is implemented. Camera intrinsics and 3D camera-to-robot extrinsics still need the M3 workflow and physical measurements.
- Cartesian jog, gripper commands, task authoring, autonomous execution, execution ledger timeline and recovery history are not enabled in this milestone; the UI marks these workflows as unavailable rather than showing fabricated activity.
- An authorized observer can request a software stop, but only the active lease owner can disconnect the robot while a control lease is held. Browser software stop is not a physical emergency-stop circuit or remote reset.
- No physical robot, camera, or actuator test is claimed.

## Milestone 5 — Verified manipulation and outcome-driven recovery

Implemented on `phase/m5-verified-manipulation`; PR #16 was merged into `main` as `e1c4b8550ea4` after all four CI jobs passed on head `5e1feeea1195630d3a88de161b79b46afe56c658`.

- [x] Added a per-robot `ManipulationTaskManager` that accepts an operator-authored task DAG and an explicit profile-ordered trajectory for each subgoal.
- [x] Added task registration, inspection, single-step execution, recovery approval and no-motion revalidation endpoints to the loopback Robot Studio gateway.
- [x] Added a Tasks workspace in Robot Studio. Plan registration does not move the robot; each normal step and recovery action has its own explicit confirmation.
- [x] Validates trajectory joint order, finite values, ordered timestamps, start time, maximum samples/duration, and current joint state before motion.
- [x] Checks supported preconditions from current camera/robot state: `reachable(object_class)`, `gripper_empty`, `holding(object_class)`, `in(object,region)` and `on(object,support/table)`. Unknown predicates fail closed.
- [x] Activates task invariants only after their matching producer effect is verified; rechecks them before every later motion and after each step. Invariant loss stales the producer and downstream DAG state.
- [x] Geometry-based `in()` and `on()` checks use current confirmed 3D tracks, complete object footprint and conservative contact tolerances; unsupported forms and invariants without a matching producer are rejected.
- [x] Added profile-bounded gripper open/close/width commands through LocalRobotRuntime. Requires adapter gripper capability and a profile gripper specification; force commands remain disabled without a calibrated force limit.
- [x] Pick is sequenced as approach trajectory → explicit gripper close → fresh persisted pre-lift camera/gripper check → separate supervised lift trajectory. Pick preconditions require `reachable(object_class)` and `gripper_empty`; place requires `holding(object_class)`, an in-workspace target pose, a release command and final pose/open-gripper verification.
- [x] Outcome verification binds detector class/object identity, fresh persisted observation, minimum 0.90 track confidence, 0.50 s observation age, lifted/target-pose predicate and required gripper telemetry. Previously verified downstream task steps are invalidated when a carried upstream effect becomes uncertain.
- [x] Requires a writable per-robot JSONL execution ledger before manipulation; appends and fsyncs the approval record before actuator motion, and persists trajectory, gripper, verification and diagnosis events.
- [x] Failed effects are diagnosed, affected task graph state is marked stale, and a recovery proposal is recorded. No automatic retries or generated recovery motions are performed.
- [x] Recovery motion requires a proposed action, a separately operator-authored trajectory, the current lease and another explicit confirmation. Revalidation uses a fresh persisted observation and no motion.
- [x] Added a stop-generation cancellation token, serialized runtime execution lock and per-segment lease revalidation. Software stop remains out-of-band; Connect and lease acquisition are blocked during adapter teardown.
- [x] Exposed post-step task invariant failures at the top level of each step outcome and task failure record, in addition to the camera verification detail.
- [x] Updated Robot Studio's Tasks workspace to render broken invariants and clearly explain that dependent steps are stale pending reobservation/revalidation.
- [x] Added simulation/API tests for successful pick plus gripper close, failed effect/no auto-retry, stale and low-confidence observations, class mismatch, release-state verification, explicit confirmation, lease requirement, missing ledger, missing gripper capability, concurrent jog/task stop, occluded pre-lift target, invariant geometry/producer binding and later-step invariant breakage.
- [x] Added a task plan submission body cap of 1 MiB; other gateway mutations retain their 64 KiB cap.
- [x] Updated [Robot Studio operations/safety guide](apps/robot-studio/README.md) with ledger bootstrap and M5 boundaries.
- [x] Full CI passed on current M5 code head `59fb0d9d26ad4d6dd01c8e3b839d8971c513b9da`, workflow `51940217448`: engine + RecoverGraph pytest, dashboard build, native protocol + PlatformIO ESP32 firmware build, engine/dashboard container images, and GHCR Compose validation.
- [ ] Physical arm, gripper, camera, ESP32 and emergency-stop validation — not performed.

### M5 persistence and hardware boundary

- Task definitions and task step state are currently held in local gateway process memory and are lost on restart. The append-only execution ledger is durable, but there is no automatic task resume/replay database yet.
- The task runner executes supplied trajectories; it does not generate IK, grasp poses, collision-free paths or autonomous plans.
- Only `reachable(object_class)`, `gripper_empty` and `holding(object_class)` preconditions are supported. Unknown preconditions are rejected.
- Gripper force control is disabled. Pick/place verification needs real gripper telemetry as well as the independent camera track; an adapter that only acknowledges a command without reporting gripper state cannot complete a verified grasp.
- The supervisor remains authoritative for every supplied trajectory. Hardware execution requires measured joint feedback, approved/active calibration, fresh persisted perception and a complete commissioning record.
- Stop is out-of-band and can interrupt between bounded trajectory segments. A stop during an active segment leaves the runtime paused/blocked; it does not automatically resume.
- No physical manipulation or teleoperation test is claimed.

## Milestone 6 — generalized robot compatibility

Ported to `phase/m6-generalized-robot-compatibility-rebased` directly on the verified M5 head. PR #17 was merged into `main` as `26925868e621`; the original development branch was left unchanged.

- [x] Added a ROS 2 `ros2_control` adapter with a lazily loaded `rclpy` transport, profile-bound joint/action names, measured joint-state validation, gripper routing and e-stop monitoring.
- [x] Added a vendor SDK adapter contract and normalization layer. Proprietary vendor drivers must implement the narrow driver interface; no specific vendor SDK or physical arm is claimed tested.
- [x] Added a compatibility report that checks profile validity, the trusted loaded URDF chain, joint order and limits, adapter identity/capabilities, measured feedback, gripper support and physical e-stop availability.
- [x] Bound compatibility-report environments to adapter type: `ros2` and `vendor_sdk` remain hardware-only, `kinematic_sim` remains simulation-only, and the ESP32 adapter may explicitly use `esp32_protocol_simulation`; unknown or downgraded environment labels now block readiness.
- [x] Restricted the ESP32 `esp32_protocol_simulation` label to the exact in-memory `PipeTransport`; serial and TCP transports are rejected if a caller tries to label them as simulation. Added a serial-constructor regression test.
- [x] Made adapter environment provenance immutable across ESP32, ROS 2, vendor SDK and kinematic simulation adapters; a caller cannot relabel a connected physical adapter as simulation after construction. Added assignment-rejection tests.
- [x] Added tests proving physical ESP32/ROS 2 profiles cannot be relabelled as simulation to bypass measured-feedback/e-stop requirements.
- [x] Hardened the compatibility report to return explicit blockers for malformed adapter identifiers rather than raising during environment-policy lookup; added coverage for an unhashable adapter field.
- [x] Added JSON/YAML profile round-trip, import validation and read-only export in Robot Studio. Imported content is dry-run validation only; it does not replace the active runtime profile or commission hardware.
- [x] Added calibrated SI-to-driver mappers for PWM servos, smart-servo encoder ticks and step/direction outputs, plus an example six-axis ROS 2 profile/URDF and profile-specific benchmark trajectories.
- [x] Extended PWM servo calibration with a per-channel direction flag so mirrored/reversed servo installations are representable without changing joint-space conventions; default direction remains forward and reverse endpoint/midpoint behaviour is tested.
- [x] Fixed per-channel calibration routing: actuator mappers are now selected by actuator type and channel, so different joints can use independent endpoint/tick/step calibrations. A type-wide mapper remains available as a compatibility fallback.
- [x] Added regression tests for multi-channel PWM calibration, missing and duplicate channel mappings, invalid channel identifiers and strict integer encoder/stepper settings.
- [x] Hardened the ROS 2 adapter boundary to reject mismatched trajectory timestamp/sample arrays and negative `time_from_start` values rather than truncating or forwarding malformed durations.
- [x] Added regression tests proving malformed ROS 2 trajectories are rejected before the transport receives any action.
- [x] Closed a ROS 2 stop race: stop requests are generation-tracked while a FollowJointTrajectory goal is awaiting controller acceptance; a late-accepted goal is cancelled before the transport waits for its execution result.
- [x] Strengthened ROS 2 stop confirmation: both active-goal cancellation and the pending-acceptance race now require a non-empty `goals_canceling` response from the controller; an empty/rejected cancel response surfaces as a transport fault instead of being reported as a successful stop.
- [x] Added a test for a completed cancel-service response that does not confirm cancellation.
- [x] Added a threaded transport regression test that issues stop while goal acceptance is pending and verifies the goal is cancelled and never reported successful.
- [x] Made a configured ROS 2 e-stop monitor fail closed when its sample is missing, stale or future-dated: the adapter reports a device fault while preserving the separate asserted-e-stop signal.
- [x] Added tests for stale and future e-stop samples, and for distinguishing a fresh asserted e-stop from monitor loss.
- [x] Fixed telemetry age semantics so future timestamps remain negative instead of being clamped to zero; local robot execution and the shared telemetry buffer now reject future-dated samples as invalid/stale.
- [x] Added tests for future-dated vendor telemetry and telemetry-buffer timestamps, ensuring clock skew cannot masquerade as fresh feedback.
- [x] Fixed three M6 CI regressions: removed an unbound invariant variable from the older task manager, corrected a ROS 2 test to assert canonical profile-order output for differently ordered dictionaries, and changed the non-finite profile API test to send raw JSON so server validation is exercised.
- [x] Hardened the vendor adapter's gripper telemetry boundary: command capability may exist without feedback (reported as `None`, never fabricated); any supplied GripperReading is type-checked, widths must be finite and within profile limits, and measured force must be finite and non-negative.
- [x] Added vendor adapter tests for command-only gripper capability with missing feedback, NaN/out-of-range commanded or measured width, and invalid force readings.
- [x] Extended per-channel calibration regression coverage to smart-servo encoder ticks and step/direction pulse counts/frequencies, with different calibration values on adjacent channels.
- [x] Made RobotCapabilities manifests strict at construction/deserialization: capability flags must be real booleans, actuator_count must be a non-negative integer, and identity/version fields must be non-empty strings. This prevents values such as JSON `"false"` from being coerced into a truthy safety capability.
- [x] Froze RobotCapabilities after validation so callers cannot mutate an established adapter manifest (for example, flipping emergency_stop_input or joint_feedback after handshake); added an immutability regression test.
- [x] Added tests for string/integer/null capability flags, invalid actuator counts, direct constructor validation and valid false-valued round trips.
- [x] Closed a Robot Studio authorization gap: profile validation now requires both the gateway token and an operator ID allow-listed for at least one registered robot; the registry exposes only a boolean authorization check, not robot membership details.
- [x] Existing authorization regression test verifies an unknown operator receives 401 from the global profile-validation endpoint.
- [x] Moved vendor driver connection into the guarded lifecycle block so a partially successful vendor connect is stopped/disconnected on handshake failure; added a test that simulates this partial-open failure.
- [x] Hardened low-level actuator input parsing to reject booleans and strings as PWM calibration or joint position/velocity numbers; added tests for these coercion cases.
- [x] Hardened the shared `positions_match_profile` guard and physical-adapter duration parameters so boolean/string values cannot be converted into joint targets or one-second commands; added common, ESP32 and ROS 2 regression tests.
- [x] Hardened `JointTrajectory` construction before NumPy conversion: joint names must be unique/non-empty; times, positions and optional velocities must be finite real numeric arrays (not booleans/strings); velocity shape must match positions; timestamps must be non-negative and strictly increasing. Added malformed-array regression tests.
- [x] Hardened the verified-manipulation task-plan parser before NumPy conversion, including trajectory times/positions, expected-effect vectors and scalar tolerances/lift heights; API-level tests confirm malformed booleans/strings are rejected with 422 before any robot or gripper command.
- [x] Hardened vendor telemetry type checks for measured/commanded/velocity values, joint/device fault flags and timestamps; vendor durations now require real numeric values and finite timestamped state.
- [x] Promoted asserted vendor per-joint fault flags into the top-level `RobotState.fault_active` and populated a fault reason when the vendor controller omits one; added coverage proving the runtime-facing robot fault is not lost during joint reordering.
- [x] Routed vendor `TelemetrySample.state` through the same strict profile-aware validator as `get_robot_state()`; sequence/extras are type-checked, and measured/commanded/velocity values are bounded by actuator position/velocity limits before the sample can reach runtime freshness checks. Added streaming-sample and bounds tests.
- [x] Added ROS 2 gripper-joint feedback range enforcement: a measured gripper width outside the registered profile bounds sets a device fault, and only a subsequent valid gripper sample clears the adapter fault. Added an out-of-range/recovery regression test.
- [x] ROS 2 now advertises gripper capability only while the configured gripper joint is present in the live joint-state stream; missing feedback disables gripper commands instead of letting a later pick/place fail after approach motion.
- [x] Added a regression test for disappearing gripper joint feedback and specific `UnsupportedCapabilityError` behaviour.
- [x] Fixed RobotProfile safety-flag import coercion: `require_calibration` and `require_camera` now retain their input types so validation rejects quoted booleans and numeric substitutes instead of applying Python truthiness. Added JSON/YAML regression tests.
- [x] Removed pre-validation integer/float coercions from profile import and made numeric validation reject booleans and strings. This now covers profile/calibration versions, command-age limits, actuator limits, gripper widths and workspace bounds; added field-by-field malformed-value tests.
- [x] Enforced strict gripper command width types in ESP32, ROS 2 and vendor adapters, rejecting booleans/strings before transport or SDK calls; ESP32 also rejects unsupported force commands. Task-plan and recovery-plan parsing now use the same finite, profile-bounded numeric width validator.
- [x] Added regression tests for bool/string widths across all hardware adapters and task-plan parsing.
- [x] During the clean M6 integration, retained M5's active-invariant evaluator and its regression tests, then layered M6 hardware-readiness gates on top. Do not use the older, unre-based branch as the integrated implementation.
- [x] Extended CI push triggers to `phase/**` so stacked milestone branches can run the same full test/build gates before they are merged into one another.
- [x] Added workflow concurrency keyed by PR number or branch ref, cancelling superseded full-suite runs so the latest phase head receives CI capacity instead of leaving every intermediate push queued.
- [x] Fixed vendor adapter identity across the runtime boundary: namespaced provider identifiers (`vendor:<provider>`) are accepted for profiles configured as `vendor_sdk`, while lookalike unscoped prefixes are rejected by the adapter and compatibility report.
- [x] Added a LocalRobotRuntime integration test proving a vendor adapter with a namespaced provider identity can complete the runtime handshake and retain its provider identifier in diagnostics.
- [x] M6 CI passed on rebased head `30147cafdf317085c1ee2faea264bbd62b1e829b`: all four jobs passed in push run `52288111266` and PR run `52291108592` (Python/RecoverGraph tests, dashboard, ESP32 firmware, container images and GHCR Compose validation).
- [ ] Physical ROS 2 controller, vendor SDK, actuator calibration, second-arm and emergency-stop commissioning — not performed.

### M6 integration boundary

- The ROS 2 profile is an illustrative compatibility fixture, not a commissioned robot configuration.
- The vendor adapter is an interface for future vendor-specific implementations, not a bundled proprietary driver.
- Profile import remains non-activating; changing a live profile requires a separate trusted-host commissioning and approval process.
- The compatibility report is diagnostic and does not replace the independent runtime safety supervisor.
- The original `phase/m6-generalized-robot-compatibility` branch retains its historical M4 ancestry; the rebased integration branch was merged through PR #17. `main` now contains the M5 active-invariant evaluator and M6 compatibility gates.

## Next phases

- M1–M7 are merged into `main` (PRs #12–#18); merge commits are recorded in the integration summary below.
- M8 — signed audit checkpoints — is the current software milestone, adding an offline Ed25519 trust anchor to M7's hash-chained ledger.
- Physical ROS 2/vendor/second-arm commissioning and emergency-stop validation remain a separate hardware acceptance activity.

## Verification policy

- Preserve dependency order for future stacked milestones; retarget each PR to `main` after its predecessor is merged.
- Do not remove tests or weaken safety gates to obtain green CI.
- Report local/CI test outcomes separately from physical hardware validation.
- Never describe commanded hobby-servo values as measured joint feedback.


## Milestone 7 — Tamper-evident execution ledger and read-only replay

Merged into `main` through PR #18 as `a9e563004899`; final code head was `b0f4e6e3b0e41e7006d37d6b4d97236cf3da44d7`. Scope is software-only forensic integrity; it does not claim physical commissioning or automatic motion replay.

- [x] Add versioned SHA-256 hash chaining to newly appended JSONL ledger rows, with canonical JSON, previous-hash linkage and monotonic physical-row sequence.
- [x] Preserve old JSONL as readable legacy data while reporting it as legacy_unsealed; anchor any new sealed suffix to the exact legacy prefix bytes.
- [x] Use a rolling digest across every raw legacy row so sealing a suffix commits to the entire multi-row legacy prefix, not only its final row.
- [x] Keep M7 draft-v1 logs readable while writing v2 integrity records with full-prefix anchoring.
- [x] Preserve compatibility with both unmerged M7 v1 draft layouts (last-row-only and rolling-prefix anchors).
- [x] Verify and load the same byte snapshot to avoid a file-change gap between integrity validation and event parsing.
- [x] Refuse appends to malformed, truncated or hash-invalid ledgers. Fsync appended records before returning.
- [x] Validate the JSONL schema, reject duplicate JSON keys and non-finite JSON constants, and detect payload edits, row deletion/reordering and trailing truncation.
- [x] Add recovergraph-ledger verify and recovergraph-ledger replay; replay is read-only event inspection and never loads robot adapters or sends commands.
- [x] Full push and PR CI passed on exact final head `b0f4e6e3b0e41e7006d37d6b4d97236cf3da44d7`: runs `52297595862` and `52297605660`, all four jobs green in each.

### M7 integrity boundary

- A pure legacy file is readable but not cryptographically verified. The verifier never upgrades historical rows to verified.
- A mixed legacy/sealed file reports legacy_unsealed; its newly sealed suffix is verified against an anchor derived from the exact legacy prefix bytes.
- The chain detects row/content modification, deletion/reordering within the chain and partial-line truncation. Complete trailing-row deletion is detectable only when verify is given an independently stored expected chain tip. It cannot prevent an attacker with write access from rewriting the whole file and constructing a new chain.
- M7 itself is not a digital signature, authenticated timestamp, WORM store or remote audit service. M8 adds an offline Ed25519 signature over a checkpoint; independent retention of both checkpoint and public key is still required.
- Replay means chronological inspection of recorded events only. It does not execute commands or reproduce robot motion.


## Integration summary — M1 through M7 merged

All platform milestones M1–M7 have been merged into \`main\` in dependency order:

| PR | Milestone | Merge commit |
|---:|---|---|
| #12 | M1 articulated MuJoCo model | \`4106799dee2c\` |
| #13 | M2 local runtime and ESP32 | \`f3bfa63746d1\` |
| #14 | M3 camera and perception | \`74fe434ac9ec\` |
| #15 | M4 Robot Studio | \`33338814fada\` |
| #16 | M5 verified manipulation and recovery | \`e1c4b8550ea4\` |
| #17 | M6 generalized compatibility | \`26925868e621\` |
| #18 | M7 tamper-evident ledger | \`a9e563004899\` |

Each PR's exact head passed all four CI gates before merge: Python/RecoverGraph
tests, dashboard build, ESP32 protocol/firmware build, and container image plus
GHCR Compose validation. Physical commissioning remains unperformed.

## Milestone 8 — signed execution-ledger checkpoints

Active on \`phase/m8-signed-ledger-checkpoints\`, based on M7 merge commit
\`a9e56300489950efd87bf7e2d26852dbf3974362\`.

- [x] Add optional Ed25519 signing support using canonical JSON and SHA-256 public-key fingerprints.
- [x] Sign the exact chain tip, physical line count, sealed-entry count, algorithm, key ID and UTC creation time.
- [x] Verify both the signature and that the current ledger exactly matches the signed checkpoint.
- [x] Refuse to sign empty or legacy-unsealed logs; reject malformed checkpoint JSON, duplicate keys, invalid signatures, wrong keys and changed ledgers.
- [x] Write checkpoint files atomically and refuse accidental overwrite unless \`--force\` is supplied.
- [x] Keep cryptography as an optional extra; M7 verify/replay remain available without it.
- [ ] Run M8 tests and full CI on the branch and stacked PR head.
- [ ] Review key custody, rotation, independent checkpoint retention and recovery procedures.

### M8 trust boundary

- Ed25519 verifies that the checkpoint was signed by the private key matching
  the supplied public key and that signed checkpoint fields have not changed.
  It does not establish a trusted timestamp or physical sensor/actuator truth.
- Store the private key outside the repository and ledger host. Store exported
  checkpoints and the public key independently of the ledger host.
- A party able to compromise the signing key or replace the ledger, checkpoint
  and public key together can defeat this trust model. Key custody and external
  retention remain operator responsibilities.
- M8 does not alter motion control, robot adapters or physical safety claims.


## Milestone 9 — crash-safe manipulation task persistence

Active on \`phase/m9-crash-safe-task-persistence\`, based on M8 merge commit
\`8bebc3115b71d0c9a5e8f722d70ec6f8cf9761c8\`.

- [x] Add per-robot SQLite task snapshots and append-only transition events.
- [x] Commit each task snapshot and its event in one FULL-synchronous WAL transaction.
- [x] Use monotonically increasing task revisions and compare-and-swap updates.
- [x] Persist task definitions, plans, step attempts/outcomes, invariants and task status.
- [x] Restore definitions after restart without invoking robot adapters or issuing motion.
- [x] Reconcile in-flight steps as \`recovery_required\` and prior verified effects as \`stale\`.
- [x] Keep pending steps behind fresh precondition, lease, safety and explicit-confirmation gates.
- [x] Add an authenticated, tenant-scoped task history endpoint.
- [ ] Run M9 tests and full push/PR/container CI on the current head.
- [ ] Exercise repeated process interruptions and task-store I/O failures.

### M9 safety boundary

- Task restoration never resumes a trajectory or resubmits a command ID.
- SQLite is operational task state, not a signed forensic audit log.
- M7 remains authoritative for command/effect evidence; M8 signed checkpoints can externally anchor its chain tip.
- A profile fingerprint change archives the old task rather than attaching it to the current runtime.


## Milestone 10 — exclusive local hardware runtime ownership

Merged as PR #21 from \`phase/m10-exclusive-hardware-runtime\`, based on M9 merge commit
\`d25b9ed6d69f1587e983d841e922af04fe9e3f59\`.

- [x] Add a non-blocking OS advisory lock keyed by robot ID for hardware runtimes.
- [x] Acquire exclusive ownership before calling the hardware adapter's \`connect()\`.
- [x] Keep the lock for the full adapter session; release only after successful adapter teardown.
- [x] Retain the lock if teardown cannot be confirmed, and expose lock path/owner metadata in diagnostics.
- [x] Use a stable per-user default path and allow an explicit lock path for deployment coordination.
- [x] Add same-process and cross-process lock tests plus runtime integration tests for adapter exclusion and handshake-failure cleanup.
- [x] Run M10 Python/RecoverGraph, dashboard, ESP32 firmware and container/Compose CI on both push and PR heads (all four jobs green; runs #366 and #367).
- [ ] Validate lock behavior on the target Linux edge host and through the actual service supervisor.

Merged commit: `8f1ce9f475b92eed6be3d07b3e0feba5aa4a162a` (2026-12-28).
Verified workflows: [push run #366](https://github.com/devansh1012007/Long_Horizon_robotics/actions/runs/52322642780) and [PR run #367](https://github.com/devansh1012007/Long_Horizon_robotics/actions/runs/52322652636); all four required jobs passed on commit `673a702281ec24924371e54e32c028c684ff3ece`.

### M10 boundary

- Advisory locks coordinate cooperating processes on the same host and shared lock path.
- They do not coordinate machines using different paths, different per-user roots,
  or programs that directly access the robot controller without this runtime.
- The lock is not an emergency stop, safety supervisor, calibration record or hardware certification.


## Milestone 11 — URDF link-level self-collision

Merged as PR #22 from `phase/m11-urdf-self-collision`, based on the M10 implementation
head `673a702281ec24924371e54e32c028c684ff3ece`.

- [x] Preserve per-link URDF collision primitives and collision-frame origins for the selected base-to-tool chain.
- [x] Parse and validate sphere, cylinder, box and mesh collision declarations; reject malformed dimensions, non-finite origins, duplicate link names and unsupported primitives.
- [x] Expose complete base/child link transforms from the kinematics model.
- [x] Implement conservative enclosing-sphere checks for sphere/cylinder/box primitives, excluding directly adjacent links.
- [x] Densify piecewise-linear trajectories at up to 20 ms intervals and reject paths that exceed the 50,000-sample budget.
- [x] Fail closed when a configured collision model is partial or contains unsupported mesh geometry; require collision geometry by default.
- [x] Keep legacy no-geometry test fixtures explicit through `require_collision_geometry=False`; verdict remains marked `not_evaluated`.
- [x] Add unit and supervisor integration tests for geometry parsing, transforms, collision pairs, path sampling and fail-closed behavior.
- [x] Run full M11 Python/RecoverGraph, dashboard, firmware and container CI on both push and PR heads; all four jobs passed in [push run #408](https://github.com/devansh1012007/Long_Horizon_robotics/actions/runs/52326384289) and [PR run #409](https://github.com/devansh1012007/Long_Horizon_robotics/actions/runs/52326391441).
- [ ] Validate collision geometry against an actual arm, tool and payload; physical validation has not been performed.

Merged commit: `efd5ec39d8da59ab3c672244025d39b89313c95f` (2026-12-28).

### M11 safety boundary

- Bounding spheres enclose supported primitives; this can conservatively reject safe poses.
- Mesh geometry is parsed but not evaluated; any mesh-containing chain is blocked instead of silently treated as clear.
- Direct parent/child link pairs are excluded. Accurate URDF collision geometry and correct tool/payload modelling remain operator responsibilities.
- This software check does not replace rated guarding, controller safety functions or an emergency stop.



## Milestone 12 — link-volume scene collision checks

Merged through PR #23 from `phase/m12-link-scene-clearance`, based on the M11 merge commit
`efd5ec39d8da59ab3c672244025d39b89313c95f`.

- [x] Replace joint-frame-point obstacle checks with collision-volume checks for every URDF link in the selected chain.
- [x] Reuse M11 collision-frame transforms and conservative enclosing-sphere representation for sphere, cylinder and box geometry.
- [x] Check every sampled trajectory configuration against spherical scene obstacles, using the configured clearance margin.
- [x] Preserve the held-object exclusion only when the scene explicitly names a non-empty held object.
- [x] Fail closed for missing/incomplete/unsupported link geometry and malformed obstacle records.
- [x] Add utility and supervisor integration tests for off-joint link-volume collisions, held-object exclusion, malformed obstacle records and unsupported geometry.
- [x] Run full CI on both exact push and PR heads: Python/RecoverGraph tests, dashboard build, ESP32 firmware, container images and Compose validation all passed.
- [ ] Validate scene obstacle sizing, tool/payload models and clearance decisions on an actual arm.

Merged commit: `5a3dfaa42a5e7acb1ebd4da8f3a8790b4c524d6a` (2026-12-28).

Verified exact-head workflows:
- [Push CI #431](https://github.com/devansh1012007/Long_Horizon_robotics/actions/runs/52337208639) — all four jobs passed on `2f0f483c14d01f2cfe79e3cf5beb0512d68e8c36`.
- [PR CI #432](https://github.com/devansh1012007/Long_Horizon_robotics/actions/runs/52337218552) — all four jobs passed on the same source head.

### M12 boundary

- Robot links and scene obstacles are represented by conservative spheres; false rejections are possible.
- Mesh asset resolution is not included in M12; unresolved mesh geometry is blocked. M13 adds a separate, explicit local-resource ingestion path.
- Point-cloud/occupancy collision, oriented scene primitives and attached-object geometry are not included.
- This is sampled software collision checking, not a safety-rated protective function or physical certification.

## Milestone 13 — bounded URDF mesh resource ingestion

Active on `phase/m13-urdf-mesh-resources`, opened as draft PR #24 against `main`
after M12 merged as `5a3dfaa42a5e7acb1ebd4da8f3a8790b4c524d6a`. M13 adds local
mesh asset resolution without weakening the fail-closed behavior for unresolved geometry.

- [x] Resolve relative mesh paths beneath the source URDF directory or an explicit resource root.
- [x] Resolve `package://` URIs only through an explicit package-to-directory allow-list.
- [x] Restrict absolute and `file://` paths to allow-listed roots; resolve symlinks before checking containment.
- [x] Reject network URI schemes, remote file hosts, unsupported extensions, missing files and path escapes.
- [x] Parse local OBJ and ASCII/binary STL vertex data without invoking shell commands or fetching remote assets.
- [x] Enforce configurable file-size, vertex and face limits before creating collision bounds.
- [x] Apply URDF mesh scale and compute a conservative sphere centre/radius from the actual scaled mesh vertices.
- [x] Apply the mesh proxy's off-origin local centre through collision-origin and link transforms for both self-collision and scene clearance.
- [x] Add regression tests for relative/package paths, traversal, symlink escapes, malformed indices, resource limits, STL formats, scaling and transformed proxy centres.
- [x] Document resolver configuration and the collision approximation.
- [ ] Run M13 Python/RecoverGraph, dashboard, firmware and container CI on both push and PR heads.
- [ ] Review mesh fixture behavior against a representative robot description package.
- [ ] Validate real robot collision assets, tools, payloads and clearance behavior on physical hardware.

### M13 safety and geometry boundary

- M13 performs local mesh ingestion and uses a conservative enclosing sphere; it does not perform triangle-triangle or triangle-obstacle distance queries.
- A long or concave mesh can have a loose proxy and reject collision-free paths. The proxy encloses all loaded mesh vertices after URDF scale.
- Only local STL and OBJ files are supported. Network loading and implicit ROS package discovery are intentionally absent.
- Attached payloads are not yet modeled as moving collision bodies. Scene objects remain spherical and M11/M12 trajectory checks remain sampled.
- This remains software collision analysis, not continuous-time proof, a safety-rated protective function or physical commissioning.
