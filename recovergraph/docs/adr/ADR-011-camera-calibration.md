# ADR-011: Camera and calibration architecture

- **Status:** Proposed
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §5 (open decisions 5/10)

## Context

Perception must not depend on one camera vendor (§5.1). IRobots validated
a table-plane pipeline: DLT homography with an RMS gate (refuse, never
fall back), a deterministic geometric detector on the critical path
(YOLO-World kept AGPL-off-critical-path), tentative/confirmed/lost
tracking, and outcome predicates. It lacked intrinsics calibration and
3D estimation.

## Decision

- Camera sources implement one `CameraSource` contract (`rg_perception/
  cameras`): USB (cv2), ESP32-CAM stills (stdlib HTTP, MJPEG parser
  included), with RTSP and ROS 2 stubs failing loudly until Milestones
  3/6. Failed captures return `None`, never stale frames.
- Frames carry camera id, frame id, timestamp, dimensions, calibration
  version, health and quality (§5.2); `is_usable` gates stale/mismatched/
  degraded frames out of autonomous decisions.
- Calibration layers (§5.3): intrinsics (chessboard, cv2 optional),
  planar homography via DLT with a 5 mm RMS gate in metres, ArUco marker
  correspondences, and rigid camera->robot extrinsics via Kabsch for 3D.
  A homography is explicitly table-plane-only; arbitrary 3D poses require
  depth or multi-view (§5.3).
- Detection: the deterministic `GeometricDetector` (colour segmentation
  + pure-numpy connected components + bottom-centre back-projection with
  the D/2 contact correction) is the baseline; the ML detector is
  deliberately deferred (§20).
- Tracking: global optimal assignment (Hungarian) with velocity-predicted
  gating so crossing objects keep identities (§5.5).
- Verification: camera-assisted outcome verification maps failures to
  the rg_core fault vocabulary (§5.6, §9.3) and never uses simulator
  ground truth.

## Consequences

+ The baseline pipeline runs and is testable without OpenCV in CI (only
  colour segmentation needs cv2).
+ Calibration failures block autonomous execution rather than degrade.
- RGB-only table-plane pose estimation is a documented limitation until
  depth/multi-view lands.

## Test requirements

§17.1 camera/tracking lists: calibration computation, reprojection error,
stale frames, ID persistence, occlusion, crossing, detection loss,
reappearance, ambiguous association — covered in `test_rg_perception.py`.
