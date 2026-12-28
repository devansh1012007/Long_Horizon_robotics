"""rg_perception: camera and visual perception (platform spec §5).

Camera inputs, calibration, detection, tracking and pose estimation form a
single observation path. Stale or uncalibrated frames must not drive
physical decisions.
"""
from .calibration.workflow import (
    CalibrationArtifact,
    CalibrationStore,
    CalibrationWizard,
)
from .cameras.camera_source import CameraFrame, CameraSource, FrameHealth
from .cameras.rtsp_camera import RtspCameraSource
from .detection.detector import Detection, Detector
from .estimation.pose_estimator import DepthPoseEstimator, PoseEstimator
from .observations import CameraObservationStore, ObservationStoreError
from .pipeline import PerceptionResult, PerceptionService
from .tracking.object_tracker import ObjectTracker, Track, TrackState

__all__ = [
    "CalibrationArtifact", "CalibrationStore", "CalibrationWizard",
    "CameraFrame", "CameraObservationStore", "CameraSource", "DepthPoseEstimator",
    "Detection", "Detector", "FrameHealth", "ObjectTracker", "ObservationStoreError",
    "PerceptionResult", "PerceptionService", "PoseEstimator", "RtspCameraSource",
    "Track", "TrackState",
]
