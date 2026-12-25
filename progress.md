# RecoverGraph implementation progress

Updated: 2026-12-25

## Execution baseline

- Repository: `devansh1012007/Long_Horizon_robotics`
- Current work branch: `phase/m3-camera-perception`
- M3 base: `phase/m2-local-esp32-runtime`
- Dependency chain: M1 PR #12 → M2 PR #13 → M3 camera/perception work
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
- [ ] PR #12 merge — still open; do not merge M2 or M3 before this dependency is resolved.

## Milestone 2 — local runtime and ESP32 integration

Implemented on `phase/m2-local-esp32-runtime`; PR #13 is open and stacked on PR #12.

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
- [ ] PR #13 merge — still open; PR #12 must be merged first.

## Milestone 3 — camera and perception integration

Implemented on `phase/m3-camera-perception`; CI validation and PR review are pending.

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
- [ ] Full CI on the latest M3 branch head — pending. An earlier M3 CI snapshot passed engine tests, the complete RecoverGraph Python suite and dashboard build; firmware/container checks and subsequent hardening commits are being revalidated.
- [ ] Physical camera calibration and robot-mounted camera validation — not performed.
- [x] Opened stacked M3 PR #14 against M2 PR #13.

### M3 hardware boundary

- Camera and perception code is observation-only. It does not issue actuator commands.
- The tabletop pipeline provides a planar mapping. It does not claim arbitrary 3D pose estimation without valid depth or multi-view data.
- RGB-D projection requires matching camera intrinsics and a separately calibrated camera-to-robot transform.
- A calibration failure, stale frame, wrong resolution or wrong version blocks perception output from being used for motion review.
- No claim is made that physical camera hardware, ArUco calibration, camera-to-arm extrinsics or closed-loop manipulation have been tested.

## Next phases

1. Milestone 4 — dedicated Robot Studio frontend, camera live view, calibration wizard UI, 3D articulated viewer, lease-gated manual controls and hold-to-run jog.
2. Milestone 5 — end-to-end manipulation with camera outcome verification, diagnosis and recovery.
3. Milestone 6 — second-arm/vendor adapter conformance and compatibility report.

## Verification policy

- Keep M1, M2 and M3 PRs stacked until their dependencies are merged in order.
- Do not remove tests or weaken safety gates to obtain green CI.
- Report local/CI test outcomes separately from physical hardware validation.
- Never describe commanded hobby-servo values as measured joint feedback.
