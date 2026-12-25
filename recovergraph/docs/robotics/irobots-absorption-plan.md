# IRobots → RecoverGraph absorption plan

**Document type:** Capability absorption and migration plan
**Version:** 0.1
**Date:** 2026-12-10
**Source repository:** `devansh1012007/IRobots` (MIT-licensed, "IRobots v2")
**Target repository:** this repository (RecoverGraph)
**Objective:** absorb and supersede the useful capabilities of IRobots
inside RecoverGraph (platform spec §1), without forking a second
robotics stack.

---

## 1. What IRobots actually is

IRobots v2 is a hardware-free research artifact for LLM-driven
manipulation of a *specified* (not assembled) 5-DOF servo arm: an ESP32 +
PCA9685 arm (specification only) and a real ESP32-CAM (stock Espressif
CameraWebServer). Its active code is a pure-Python core
(`ros2_ws/src/irobots_core`) with kinematics, safety, trajectories,
skills, an agent layer, perception and simulators, plus a
94-test/3,011-LOC test suite. Its own "Status and limits" table is
honest: the arm was never assembled, the real-camera evaluation is
`pending_operator_capture`, the live ROS graph never ran, and the ESP32
firmware is a protocol skeleton (no WiFi/TCP/servo output). The frozen
`legacy/` tree documents why v1 failed (fabricated success messages,
`px/30` magic calibration, e-stop that dropped torque).

That honesty matters for absorption: **the algorithms and contracts are
the assets; no physical hardware knowledge transfers.**

## 2. Capability map (source → RecoverGraph target)

| # | IRobots asset (path) | Value | RecoverGraph target (this PR) | Disposition |
|---|---|---|---|---|
| 1 | Analytic 5-DOF FK/IK (`irobots_core/kinematics.py`) | HIGH | `rg_robot/kinematics/` | **Superseded**: generic URDF-chain FK + damped-least-squares IK (§4.4); IRobots' IKResult discipline (REACHABLE/UNREACHABLE/JOINT_LIMIT/SINGULAR, never NaN) is preserved verbatim |
| 2 | Safety supervisor (`irobots_core/safety.py`) | HIGH | `rg_runtime/safety/` + `rg_motion/validation/` | **Absorbed and split**: link-position (not just TCP) table/objects/base-column checks; verdicts-as-first-class-outcomes; rg_core Cartesian supervisor kept untouched for research |
| 3 | Trapezoidal trajectories (`irobots_core/trajectory.py`) | HIGH | `rg_robot/trajectory/` | **Absorbed**: synchronized multi-joint trapezoids, duration a pure function of displacement/limits; extended with time-stretch synchronization |
| 4 | Robot model as typed data + provenance (`robot_model.py`, `config/robot.yaml`) | HIGH | `rg_robot/profiles/` | **Generalized**: versioned RobotProfile (§4.3) with commissioning-required validation; provenance tags adopted as a practice note |
| 5 | Skill registry, LLM-never-emits-coordinates invariant (`skills.py`) | HIGH | `rg_motion/skills/` | **Absorbed**: skill library with capability gating (§7.2); the coordinate-free planner rule becomes the platform's §7.1 boundary |
| 6 | E-stop holding pose (`estop.py`) | HIGH | `rg_runtime/execution/state_machine.py` + protocol `stop` | **Absorbed**: hold-position policy validated per mechanism (§6.4); no limp-drop PWM |
| 7 | NDJSON arm protocol + conformance suite (`arm/protocol.py`, `protocol_core.h`) | MEDIUM | `rg_robot/adapters/esp32/protocol.py` + `simulated_device.py` | **Adopted and versioned**: spec §6.3 envelope (version/device/boot/sequence/command_id/valid_for_ms); rejection taxonomy extended; device-side rules implemented once, shared with the simulated device |
| 8 | Arm emulator + bridge (`arm/emulator.py`, `arm_bridge_node.py`) | MEDIUM | `SimulatedEsp32Device` + `PipeTransport` | **Absorbed**: in-memory wire pair for CI hardware-free conformance (§17.2) |
| 9 | DLT homography calibration w/ 5 mm RMS gate (`perception/homography.py`) | HIGH | `rg_perception/calibration/homography.py` | **Absorbed**: DLT via SVD, Hartley normalization added, RMS gate kept; refuse-don't-fallback rule kept |
| 10 | Contact-edge D/2 correction (`perception/homography.py`) | HIGH | `GeometricDetector` (`contact_correction_m`) | **Absorbed** (§7.3) |
| 11 | Geometric detector (`perception/geometric.py`) | HIGH | `rg_perception/detection/geometric_detector.py` | **Absorbed**: HSV segmentation + bottom-centre back-projection; connected-component extraction made pure-numpy (CI without cv2) |
| 12 | IoU/centroid tracker (`perception/tracker.py`) | HIGH | `rg_perception/tracking/object_tracker.py` | **Superseded**: tentative/confirmed/lost lifecycle kept; association upgraded to global optimal assignment (Hungarian) with velocity-predicted gating, so crossing objects keep IDs (§5.5) — a weakness of greedy/IoU association IRobots shares |
| 13 | Camera-source abstraction + "camera-unavailable is an outcome" (`perception/camera_source.py`) | HIGH | `rg_perception/cameras/` | **Absorbed**: `CameraSource` contract; failed capture returns None, never a stale frame; ESP32-CAM stills via stdlib HTTP |
| 14 | Height estimation (probe/prior/vanishing-point) | MEDIUM | — (deferred) | **Planned**: Milestone 3; the probe skill is in the skill library, the 3-tier estimator is follow-up |
| 15 | Grasp synthesis (`perception/grasp.py`) | MEDIUM | `rg_motion/grasp/synthesis.py` | **Absorbed**: top-down candidate, hover/retreat heights, width check; generalized to any profile workspace |
| 16 | Outcome predicates (`perception/outcomes.py`) | HIGH | `rg_perception/verification/outcome_verifier.py` | **Absorbed**: typed effects + rg_core fault-vocabulary mapping (§9.3) |
| 17 | Zero-dependency web console (`web/`, `web_node.py`) | HIGH | `apps/robot-studio/README.md` (reference pattern) | **Planned**: its loopback-binding, plan-approval, e-stop-first layout is the design reference for Milestone 4 and the local fallback console |
| 18 | YAML→MJCF generation + deterministic sims (`sim/`) | MEDIUM | `rgsim/articulated/` (ADR-012) | **Planned**: generation-from-profile pattern adopted for the articulated MuJoCo backend |
| 19 | Replay w/ SHA-256 action-log (`replay.py`) | MEDIUM | ledger JSONL (§9.2) | **Partially absorbed**: hash-verifiable replay is a follow-up on the ledger |
| 20 | Agent/LLM layer (OpenAI tool-calling, repair+fallback) | MEDIUM | — (deferred) | **Planned**: Milestone 5 natural-language task input (§10.7); the repair/fallback client design is the reference |
| 21 | Eval harness (subprocess kill, McNemar) | MEDIUM | — | **Planned**: hardware experiment track (§9.5) reuses the separation discipline, not the code |
| 22 | ESP32-CAM firmware + capture tooling | LOW-MED | — | **Referenced**: stock Espressif firmware (Apache-2.0, credited); `/capture` stills workflow adopted |
| 23 | Legacy v1 (`legacy/`) | LOW | — | **Not absorbed** (its own rule); PCA9685/e-stop-ISR wiring notes remain useful for firmware bring-up |
| 24 | CAD archives | LOW | — | **Not absorbed**: no recoverable joint frames (their own docs say so) |

## 3. Practices adopted wholesale

- Rejection is a first-class outcome (safety, IK, camera, device) — never
  an exception swallowed by a caller, never a fabricated success.
- Capability honesty: hobby servos without encoders report commanded
  angles as commanded, never as measured (§4.1).
- Calibration gates refuse instead of falling back (5 mm RMS).
- Refuse-don't-degrade everywhere: unsupported capability → explicit
  error; unverifiable safety check → fail closed.
- Privileged (simulator) truth never grades physical outcomes (§5.6).

## 4. What IRobots cannot contribute (and why)

- **Real-hardware bring-up**: the firmware never drove servos; the ESP32
  sketch's TCP server/NDJSON parser/PCA9685 output do not exist.
  RecoverGraph Milestone 2 owns that work (`firmware/esp32_controller/`
  starts it here, marked as a reference skeleton).
- **Real-camera data**: zero operator-captured frames exist; the
  sim-to-real gap is unmeasured. RecoverGraph's calibration wizard
  (Milestone 3) must capture its own data.
- **Intrinsics/distortion calibration**: IRobots only calibrated the
  table plane. The intrinsics layer here is new (cv2-guarded).
- **ROS 2 integration**: nominal in IRobots (plain classes, no rclpy);
  our rg_msgs surface and node scaffolding predate it and stay the
  integration path.

## 5. Migration phases (aligned with §16 milestones)

| Phase | Scope | This PR |
|---|---|---|
| P0 (M0) | Adapter contract, profiles, capability manifests, extended belief state, supervisor interface, ADRs 7-16 | **Complete** |
| P0.5 | IRobots algorithm absorption: kinematics, safety, trajectory, tracker, calibration, grasp, verifier | **Complete** (this PR) |
| P1 (M1) | Articulated MuJoCo backend from profiles; 3D twin animation | Scaffolded (ADR-012) |
| P2 (M2) | ESP32 firmware bring-up, runtime process, watchdog on real board | Skeleton + conformance suite |
| P3 (M3) | Calibration wizard data capture, height estimation, real frames | Calibration math complete |
| P4 (M4) | Robot Studio app | Scaffold + reference pattern |
| P5 (M5) | Wire physical pipeline into rg_core task/diagnosis/recovery end-to-end | Interfaces ready (verifier → fault vocabulary; ledger → episode storage) |

## 6. Risks

1. **Topology assumptions**: IRobots' kinematics/safety assumed one
   5-DOF chain; anything we absorbed was re-derived from profiles/URDF,
   but the coverage beyond tabletop arms is unproven until Milestone 6's
   second arm.
2. **AGPL exposure**: YOLO-World stays out of the critical path (§20,
   ADR-011); the model-detector stub keeps it that way deliberately.
3. **Same-name collision**: IRobots' ROS package `rg_perception` and the
   new core package share a name with the pre-existing ROS node package
   here; resolved in-test via explicit module resolution
   (`scripts/ros_e2e.py`), and a real ROS 2 workspace disambiguates via
   ament. Long-term the node package may rename.
4. **Firmware gap**: until Milestone 2, "hardware" runs only against the
   conformance device; no physical claim is made anywhere.
