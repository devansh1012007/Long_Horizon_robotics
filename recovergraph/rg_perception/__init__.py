"""rg_perception: camera and visual perception (platform spec §5).

The camera is a first-class subsystem (§5.1): it supplies observations for
detection, pose estimation, tracking and task verification. Frames carry
camera id, frame id, capture timestamp, dimensions, calibration version,
health and a quality indicator — a frame that is stale, incomplete or
associated with an invalid calibration must never drive an autonomous
decision (§5.2).
"""
from .cameras.camera_source import CameraFrame, CameraSource, FrameHealth
from .detection.detector import Detection, Detector
from .tracking.object_tracker import ObjectTracker, Track, TrackState

__all__ = [
    "CameraFrame", "CameraSource", "Detection", "Detector", "FrameHealth",
    "ObjectTracker", "Track", "TrackState",
]
