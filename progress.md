# RecoverGraph implementation progress

Updated: 2026-12-25

## Execution baseline

- Repository: devansh1012007/Long_Horizon_robotics
- Working branch: phase/m1-articulated-mujoco
- Plan of record: recovergraph/docs/specs/robotics-platform-v0.1.md
- Migration reference: recovergraph/docs/robotics/irobots-absorption-plan.md
- Research spec: recovergraph/docs/spec.md
- Implementation rule: preserve the published recovery research path and keep hardware, simulation and measured telemetry explicitly separated.

## Documentation audit

Reviewed the root README and project governance/deployment docs, the RecoverGraph research spec and README, the robotics platform specification and milestone definitions, IRobots absorption plan, ADRs 001-016, ESP32 protocol specification, API/production docs, Robot Studio scaffold, firmware reference README, literature audit, pre-registration and paper draft.

Key phase findings:

- Platform Milestone 0 and IRobots absorption P0/P0.5 are documented as complete.
- Platform Milestone 1 is next: articulated robot model and animation.
- URDF ingestion, FK/IK, profiles and synchronized joint trajectories already exist.
- The existing rgsim.MuJoCoWorld remains a mocap-hand research backend. ADR-012 explicitly deferred a separate profile-generated articulated model.
- Milestones 2-6 (physical ESP32 bring-up, camera capture/calibration, Robot Studio frontend, end-to-end manipulation and second-arm compatibility) are not prerequisites for this phase and remain deferred.

## Milestone 1 — articulated model and animation

### Implemented in this branch

- [x] Added rgsim.articulated as a separate platform simulator; the research backend factory is not modified.
- [x] Added profile-driven MJCF generation from a URDF serial chain.
- [x] Preserved the profile joint_order as the only joint-order authority.
- [x] Added hinge/slide joints, bounded position actuators and explicit validation of axes and profile/URDF limits.
- [x] Added an articulated MuJoCo world with direct state initialization, bounded position control and renderer-neutral animation frames (joint state, link transforms, tool pose, time and environment label).
- [x] Added a bundled six-axis desktop-arm URDF matching the existing example profile path.
- [x] Added tests for MJCF structure, profile-order and limit rejection, malformed axes, FK parity and MuJoCo control/frames.
- [x] Added the optional simulation dependency extra and package registration.
- [x] Updated ADR-012 and the RecoverGraph research README to describe the implementation and current mesh-fidelity limitation.

### Verification

- [ ] Local full repository test suite — not run here: GitHub hostname resolution is unavailable in this execution environment, so the repository could not be cloned.
- [x] Engine service suite — passed in GitHub Actions (10 tests).
- [x] RecoverGraph suite — passed in GitHub Actions with MuJoCo installed, including the new articulated-model integration tests.
- [x] Dashboard build — passed in GitHub Actions.
- [x] Engine image build, dashboard image build and GHCR Compose configuration validation — passed on implementation commit a5ab351d480e5f0d832a17a5aa2d0215c1411c21 (workflow 51747153373).
- [ ] Exact current PR head f644a7b58a7667ecbc581c1dee9ee8cd1b5d56be — Python and dashboard checks passed; the container job is rerunning after the final documentation-only commit.
- [x] Existing research-result archive is unchanged by this branch; no files under experiments/results were modified.

### Known limitations

- URDF visual/collision meshes are not imported yet; generated capsules are inferred from joint offsets and intended for articulated simulation/animation, not calibrated collision geometry.
- Robot Studio frontend is Milestone 4; this phase exposes renderer-neutral frames only.
- No physical hardware is connected or commanded. ESP32 bring-up remains Milestone 2.
- This branch must not be merged until CI has compiled the MJCF with MuJoCo and the existing research/engine/dashboard CI gates are green.

## Next phases (not started)

1. Milestone 2 — local runtime and ESP32 integration, including physical-board watchdog/acknowledgement acceptance.
2. Milestone 3 — real camera capture, intrinsics/extrinsics calibration and camera-derived object estimates.
3. Milestone 4 — dedicated Robot Studio frontend, 3D viewer, lease-gated manual controls and hold-to-run jog.
4. Milestone 5 — end-to-end manipulation with camera verification and RecoverGraph diagnosis/recovery.
5. Milestone 6 — second-arm/vendor adapter conformance and compatibility report.
