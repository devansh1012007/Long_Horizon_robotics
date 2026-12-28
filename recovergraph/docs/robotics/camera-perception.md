# RecoverGraph camera and perception integration

This guide describes the Milestone 3 camera path. It reuses the existing
USB and ESP32-CAM sources, DLT tabletop calibration, deterministic geometric
detector, multi-object tracker and physical outcome-verification code. M3
adds RTSP capture, a versioned calibration workflow, RGB/depth observation
persistence, a calibrated RGB-D projection helper and a single fail-closed
perception service.

This software path does not establish physical safety. It produces
observation-derived estimates for subsequent planning and independent safety
review. It does not command actuators.

## Supported camera sources

Install the optional OpenCV contribution package when using USB, RTSP,
chessboard calibration or ArUco detection:

```bash
cd recovergraph
pip install -e ".[camera,dev]"
```

| Source | Implementation | Notes |
|---|---|---|
| USB / laptop webcam | `UsbCameraSource` | OpenCV VideoCapture; device index configurable. |
| ESP32-CAM | `Esp32CamSource` | HTTP `/capture` JPEG stills and MJPEG frame extraction; edge computer performs detection. |
| RTSP / RTSPS | `RtspCameraSource` | OpenCV FFmpeg backend; bounded open/read timeout parameters where the backend exposes them. |
| ROS 2 camera topic | Existing adapter scaffold | ROS 2 integration is not enabled by this milestone. |

Example RTSP source:

```python
from rg_perception.cameras import RtspCameraSource

camera = RtspCameraSource(
    "rtsp://camera-host:554/live",
    camera_id="overhead-cam",
    open_timeout_s=5.0,
    read_timeout_s=1.0,
)
camera.open()
try:
    frame = camera.capture(calibration_version=0)
    if frame is None:
        raise RuntimeError("camera did not provide a new frame")
    print(frame.to_dict())
    print(camera.health())
finally:
    camera.close()
```

Do not put credentials or stream tokens into logs. The RTSP health record
omits user information and query parameters. A failed read returns `None`;
the previous frame is never returned under a new timestamp.

## Calibration workflow

A calibration belongs to one camera ID and one image resolution. Persisted
artifacts are versioned under the configured calibration directory:

```text
<root>/<camera-id>/
  calibration-v000001.json
  calibration-v000002.json
  current.json
```

The store writes complete JSON documents atomically. It never overwrites
prior version snapshots. A calibration artifact includes the camera
resolution, intrinsics when captured, tabletop homography, reprojection
error, configured error gate, creation time, version and operator approval.

### Tabletop calibration from measured correspondences

The initial tabletop path is a planar camera-to-table mapping. Supply at
least four well-distributed image points and their measured table-plane
coordinates in metres. Do not use simulator ground truth as real camera
measurements.

```python
from rg_perception.calibration import CalibrationStore, CalibrationWizard

store = CalibrationStore("data/calibration")
wizard = CalibrationWizard(
    "overhead-cam",
    store,
    max_reprojection_rms_m=0.005,
)

image_points = [
    (120, 90), (520, 90), (120, 390), (520, 390),
]
table_points_m = [
    (0.00, 0.00), (0.40, 0.00), (0.00, 0.30), (0.40, 0.30),
]

pending = wizard.fit_tabletop(
    image_points,
    table_points_m,
    image_width=640,
    image_height=480,
    approve=False,
)
assert not pending.usable_for_planar_perception

# A separate, explicit operator decision creates a new approved version.
approved = wizard.approve_current("operator-id")
assert approved.usable_for_planar_perception
```

A fit above the configured RMS gate raises `CalibrationError`. An
unapproved fit is stored for review, but cannot be loaded with
`require_approved=True` or used by the default `PerceptionService`.
Changing image resolution requires a new calibration capture session; call
`wizard.reset_capture_state()` before collecting the new observations. Old
versions remain available.

### Calibration from ArUco markers

Configure a mapping from known marker IDs to their measured tabletop
positions. Marker centers are detected from the camera frame; unknown marker
IDs are ignored. At least four configured markers must be visible.

```python
pending = wizard.fit_tabletop_from_markers(
    frame,
    {
        10: (0.00, 0.00),
        11: (0.40, 0.00),
        12: (0.00, 0.30),
        13: (0.40, 0.30),
    },
    approve=False,
)
```

Approval is still a separate operation. The wizard can also collect at least
three complete chessboard views for camera intrinsics. Intrinsics alone do
not establish a tabletop mapping or a general camera-to-robot 3D transform.

### Calibrating general 3D camera-to-robot extrinsics

For RGB-D or multi-view 3D perception, first collect camera intrinsics, then
measure the same non-collinear 3D calibration points in the camera optical
frame and robot base frame. The fit uses a Kabsch rigid transform and a
separate RMS gate. Do not derive 3D coordinates from the tabletop homography
or simulator ground truth.

```python
import numpy as np

from rg_perception.calibration import CalibrationStore, CalibrationWizard

store = CalibrationStore("data/calibration")
wizard = CalibrationWizard(
    "overhead-cam",
    store,
    max_extrinsics_rms_m=0.005,
)

# The wizard must already contain intrinsics from chessboard calibration.
camera_points_m = np.asarray([
    [0.00, 0.00, 0.00],
    [0.10, 0.00, 0.00],
    [0.00, 0.10, 0.00],
    [0.00, 0.00, 0.10],
])
robot_base_points_m = measured_robot_frame_points

pending_3d = wizard.fit_camera_to_robot(
    camera_points_m,
    robot_base_points_m,
    image_width=640,
    image_height=480,
    camera_frame="overhead_camera_optical",
    robot_base_frame="arm_base",
    tool_frame="arm_tool0",
    workspace_frame="table_workspace",
    approve=False,
)
assert not pending_3d.usable_for_3d_perception

approved_3d = wizard.approve_current("operator-id")
assert approved_3d.usable_for_3d_perception
depth_projector = approved_3d.depth_pose_estimator()
```

The wizard requires at least three non-collinear measured 3D point pairs,
matching image dimensions and explicit camera/base frame names. Rotation,
translation, RMS, RMS threshold, frame names and calibration version are
stored in the immutable version snapshot. Approval creates a new version;
the prior artifact remains available. `depth_pose_estimator()` refuses
unapproved or version-mismatched artifacts and supplies the explicitly
calibrated transform to RGB-D projection. Tool/workspace frame names are
recorded as metadata; this camera-to-base fit does not estimate a separate
camera-to-tool transform.



## Perception path

`PerceptionService` composes a camera source, detector, tracker,
pose estimator, calibration artifact and optional observation store.

```python
from rg_perception import (
    CalibrationStore,
    CameraObservationStore,
    PerceptionService,
    RtspCameraSource,
)
from rg_perception.detection import GeometricDetector

store = CalibrationStore("data/calibration")
calibration = store.load_current(
    "overhead-cam",
    require_approved=True,
)
extrinsics = calibration.planar_extrinsics()
detector = GeometricDetector(extrinsics)

camera = RtspCameraSource(
    "rtsp://camera-host:554/live",
    camera_id="overhead-cam",
)
service = PerceptionService(
    camera,
    detector,
    calibration=calibration,
    observation_store=CameraObservationStore("data/observations"),
    max_frame_age_s=0.5,
    min_frame_quality=0.2,
)
service.start()
try:
    result = service.observe()
    if not result.usable_for_motion_review:
        raise RuntimeError(
            f"perception is not current/approved: {result.reason}")
    scene = result.to_safety_scene()
finally:
    service.stop()
```

Before running the detector or updating tracks, the service checks:

1. camera availability and a new frame result;
2. camera identity and calibrated image resolution;
3. frame health, finite/non-future capture time and maximum age;
4. frame quality threshold;
5. exact active calibration version and explicit planar approval;
6. complete RGB image shape and dimensions.

A rejected frame does not update the tracker or estimates. A calibration
failure returns a reason and blocks the observation path. A safety scene
expires when the frame exceeds its maximum age; callers must treat that as a
hard stop rather than reusing a cached scene.

## RGB-D pose projection

For an aligned depth map, `DepthPoseEstimator` back-projects a pixel with
camera intrinsics. Supply the estimator from an approved versioned 3D
calibration using `calibration.depth_pose_estimator()`; the output covariance
is propagated from pixel/depth measurement uncertainty.

```python
from rg_perception.estimation import DepthPoseEstimator

estimator = DepthPoseEstimator(
    intrinsics,
    rotation_camera_to_robot=rotation_camera_to_robot,
    translation_camera_to_robot=translation_camera_to_robot,
)
estimate = estimator.project_frame_pixel(frame, u=320, v=240)
print(estimate.position, estimate.cov_diag)
```

A tabletop homography is not used as a substitute for missing depth or a
general 3D transform. Missing/invalid depth, out-of-frame pixels, malformed
calibration and non-rigid transforms are rejected. Distortion coefficients
are applied through calibrated lens undistortion when present.

## Observation persistence

`CameraObservationStore` stores append-only records grouped by camera:

- RGB frame and optional aligned depth array in an NPZ container;
- frame ID, capture timestamp, dimensions, camera ID, quality, health and
  calibration version;
- serialized detections, tracks and object estimates;
- SHA-256 checksums for RGB and depth data.

Each record is prepared in a temporary directory and atomically published.
The loader checks identity, dimensions and checksums. Corrupt or incomplete
records are rejected rather than silently treated as observations.

Example:

```python
record = observation_store.save(
    frame,
    detections=result.detections,
    tracks=result.tracks,
    estimates=result.estimates,
)
loaded = observation_store.load(record.camera_id, record.record_id)
```

## Failure semantics and current boundaries

| Condition | Result |
|---|---|
| Camera disconnected or capture failed | No frame; camera health reports unavailable/failure. |
| Stale, future-dated, degraded or low-quality frame | Reject; tracker is not updated. |
| Camera ID or resolution mismatch | Reject; no detection or tracking update. |
| Missing, unapproved or wrong-version calibration | Reject; no detection or tracking update. |
| Invalid detector output | Perception result rejected; no motion-usable scene. |
| Observation persistence fails | Result is not motion-review usable. |
| Old scene reused after expiry | `to_safety_scene()` raises. |
| No RGB-D data or uncalibrated 3D transform | RGB-D projection raises; no fabricated depth. |

The RGB-D helper is a reusable point-projection primitive; an arbitrary
detector must still provide valid object geometry, class identity and
uncertainty before the scene can be used. This milestone does not claim
physical camera testing, robot-mounted extrinsics validation, detector
accuracy against a labeled dataset or closed-loop hardware manipulation.
