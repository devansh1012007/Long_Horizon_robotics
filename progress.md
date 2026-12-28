# RecoverGraph implementation progress

Updated: 2026-12-25

## Execution baseline

- Repository: devansh1012007/Long_Horizon_robotics
- Working branch: phase/m2-local-esp32-runtime
- Base: phase/m1-articulated-mujoco (stacked on PR #12; do not merge this branch before PR #12)
- Plan of record: recovergraph/docs/specs/robotics-platform-v0.1.md
- Migration reference: recovergraph/docs/robotics/irobots-absorption-plan.md
- Research spec: recovergraph/docs/spec.md
- Implementation rule: preserve the published recovery research path and keep hardware, simulation and measured telemetry explicitly separated.

## Documentation audit

Reviewed the root README and project governance/deployment docs, the RecoverGraph research spec and README, the robotics platform specification and milestone definitions, IRobots absorption plan, ADRs 001-016, ESP32 protocol specification, API/production docs, Robot Studio scaffold, firmware reference README, literature audit, pre-registration and paper draft.

Phase findings:

- Platform Milestone 0 and IRobots absorption P0/P0.5 are documented as complete.
- Platform Milestone 1 is implemented on phase/m1-articulated-mujoco and PR #12 is open; its latest Actions run (51747523416) completed successfully.
- Platform Milestone 2 is next: local runtime and ESP32 integration.
- Existing host protocol and simulated device were useful foundations, but the simulator did not deduplicate command IDs and the ESP32 sketch had no serial parser/handshake.
- Firmware and local runtime must fail closed: no physical actuator output before explicit commissioning and calibrated PWM configuration.

## Milestone 1 — articulated model and animation

Implemented on the prerequisite branch:

- [x] Added rgsim.articulated as a separate platform simulator; research backend factory remains unchanged.
- [x] Added profile-driven MJCF generation from a URDF serial chain.
- [x] Preserved profile joint_order as the only joint-order authority.
- [x] Added hinge/slide joints, bounded position actuators and explicit axis/profile limit validation.
- [x] Added articulated MuJoCo state and renderer-neutral animation frames.
- [x] Added the bundled six-axis desktop-arm URDF.
- [x] Added generator and MuJoCo integration tests.
- [x] Added the optional simulation dependency and package registration.
- [x] Updated ADR-012 and the RecoverGraph README.
- [x] GitHub Actions passed on the prerequisite branch head (workflow 51747523416).
- [ ] PR #12 merge — still open; this Milestone 2 PR is intentionally stacked on PR #12.

## Milestone 2 — local runtime and ESP32 integration

### Implemented so far on this branch

- [x] Hardened protocol envelope decoding, identity/boot checks and monotonic sequence handling.
- [x] Added command-ID idempotency to the simulated device: same ID + same payload replays the acknowledgement; same ID + different payload is rejected.
- [x] Validated heartbeat messages instead of exempting them from sequence/device checks.
- [x] Made remote fault reset unable to clear an asserted physical e-stop; watchdog reset requires a local-reset authorization.
- [x] Corrected the simulator environment label so it is not reported as physical hardware.
- [x] Removed fabricated zero joint readings at adapter connection time and retained commanded-versus-measured telemetry honesty.
- [x] Added bounded trajectory waypoint execution with an acknowledgement for each segment.
- [x] Added a local runtime process API with commissioning, explicit operator arming, fresh telemetry, independent safety review and JSONL command ledger.
- [x] Added local CLI commands for serial discovery, profile validation, device status and trajectory execution without cloud services.
- [x] Added an unapproved commissioning template; it cannot authorize hardware motion.
- [ ] ESP32 serial firmware implementation and native protocol-core conformance tests — in progress.
- [ ] PCA9685 actuator output generation from board-specific commissioning data — in progress; physical output remains disabled by default.
- [ ] Full local test suite and GitHub Actions — pending.

### Safety boundary

- The firmware's default configuration has actuator output disabled.
- Real actuator output must require a generated configuration with approved per-joint PWM endpoints, profile-matched limits, a physical e-stop input and a dedicated local reset input.
- No pulse widths, GPIO pins, zero offsets or mechanical limits are guessed.
- The local runtime requires the commissioning record, current device telemetry, explicit operator acknowledgement and an independent safety verdict before sending a hardware trajectory.
- Open-loop hobby servo telemetry is labelled commanded, never measured.
- No hardware is connected or commanded in this work session.

## Next phases

1. Milestone 3 — real camera capture, intrinsics/extrinsics calibration and camera-derived object estimates.
2. Milestone 4 — dedicated Robot Studio frontend, 3D viewer, lease-gated manual controls and hold-to-run jog.
3. Milestone 5 — end-to-end manipulation with camera verification and RecoverGraph diagnosis/recovery.
4. Milestone 6 — second-arm/vendor adapter conformance and compatibility report.


## M2 validation note (2026-12-25)

- The first CI run reported protocol envelope and adapter environment mismatches.
- Patched required boot IDs/finite timestamps/command IDs, explicit protocol-simulation labeling, and removed the duplicate boot_id from the simulator HELLO payload.
- Latest CI result is pending; no test result is marked green without an observed completed Actions check.
