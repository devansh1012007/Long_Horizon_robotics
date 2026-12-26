"""Freshness- and calibration-gated physical perception pipeline.

The service joins the existing camera, detector, tracker and pose-estimation
interfaces. Only current frames with the active approved calibration may
advance object tracks or produce a scene for motion safety review.
"""
from __future__ import annotations

import math
import time
from copy import deepcopy
from dataclasses import dataclass, field

import numpy as np
from rg_core.types import ObjectEst

from .calibration.workflow import CalibrationArtifact
from .cameras.camera_source import CameraFrame, CameraSource, FrameHealth
from .detection.detector import Detection, Detector
from .estimation.pose_estimator import PoseEstimator
from .observations import CameraObservationStore, ObservationRecord
from .tracking.object_tracker import ObjectTracker, Track


@dataclass
class PerceptionResult:
    camera_available: bool
    accepted_frame: bool
    reason: str | None = None
    frame: dict | None = None
    detections: list[Detection] = field(default_factory=list)
    tracks: list[Track] = field(default_factory=list)
    estimates: dict[str, ObjectEst] = field(default_factory=dict)
    observation_record_id: str | None = None
    persistence_error: str | None = None
    camera_health: dict = field(default_factory=dict)

    @property
    def usable_for_motion_review(self) -> bool:
        return (self.camera_available and self.accepted_frame
                and self.reason is None and self.persistence_error is None
                and self.observation_record_id is not None)

    def to_dict(self) -> dict:
        return {
            "camera_available": self.camera_available,
            "accepted_frame": self.accepted_frame,
            "usable_for_motion_review": self.usable_for_motion_review,
            "reason": self.reason,
            "frame": self.frame,
            "detection_count": len(self.detections),
            "tracks": [track.to_dict() for track in self.tracks],
            "estimates": {
                key: estimate.to_dict()
                for key, estimate in self.estimates.items()
            },
            "observation_record_id": self.observation_record_id,
            "persistence_error": self.persistence_error,
            "camera_health": self.camera_health,
        }

    def to_safety_scene(
        self, *, now: float | None = None, max_scene_age_s: float = 0.5
    ) -> dict:
        """Return only visible estimates while this observation is still fresh."""
        if not self.usable_for_motion_review or self.frame is None:
            raise RuntimeError(
                "no accepted, persisted current frame is available for safety review")
        instant = time.time() if now is None else float(now)
        if (not math.isfinite(instant) or not math.isfinite(max_scene_age_s)
                or max_scene_age_s <= 0):
            raise ValueError("scene clock and maximum age must be finite and positive")
        frame_time = float(self.frame["timestamp"])
        if frame_time > instant + 0.25 or instant - frame_time > max_scene_age_s:
            raise RuntimeError("perception scene is stale and cannot authorize motion")
        objects = {
            name: estimate.to_dict()
            for name, estimate in self.estimates.items()
            if estimate.visible
        }
        return {
            "camera_id": self.frame["camera_id"],
            "frame_id": self.frame["frame_id"],
            "timestamp": self.frame["timestamp"],
            "calibration_version": self.frame["calibration_version"],
            "objects": objects,
        }


class PerceptionService:
    """Capture -> gate -> detect -> track -> estimate -> persist."""

    def __init__(
        self,
        camera: CameraSource,
        detector: Detector,
        *,
        calibration: CalibrationArtifact | None,
        tracker: ObjectTracker | None = None,
        pose_estimator: PoseEstimator | None = None,
        observation_store: CameraObservationStore | None = None,
        require_approved_calibration: bool = True,
        max_frame_age_s: float = 0.5,
        min_frame_quality: float = 0.2,
    ):
        if not math.isfinite(max_frame_age_s) or max_frame_age_s <= 0:
            raise ValueError("max_frame_age_s must be finite and positive")
        if (not math.isfinite(min_frame_quality)
                or not 0.0 <= min_frame_quality <= 1.0):
            raise ValueError("min_frame_quality must be in [0, 1]")
        self.camera = camera
        self.detector = detector
        self.calibration = calibration
        self.tracker = tracker or ObjectTracker()
        self.pose_estimator = pose_estimator or PoseEstimator()
        self.observation_store = observation_store
        self.require_approved_calibration = require_approved_calibration
        self.max_frame_age_s = float(max_frame_age_s)
        self.min_frame_quality = float(min_frame_quality)
        self._started = False
        self._last_error: str | None = None

    def start(self) -> dict:
        if not self.camera.is_open():
            self.camera.open()
        self._started = self.camera.is_open()
        if not self._started:
            raise RuntimeError("camera source did not open")
        return self.health()

    def stop(self) -> None:
        self.camera.close()
        self._started = False

    def health(self) -> dict:
        camera_health = self.camera.health()
        calibration = None
        if self.calibration is not None:
            calibration = {
                "camera_id": self.calibration.camera_id,
                "version": self.calibration.version,
                "approved": self.calibration.approved,
                "usable_for_planar_perception":
                    self.calibration.usable_for_planar_perception,
                "usable_for_3d_perception":
                    self.calibration.usable_for_3d_perception,
                "homography_rms_m": (
                    self.calibration.homography.rms_m
                    if self.calibration.homography is not None else None),
            }
        return {
            "started": self._started,
            "camera": camera_health,
            "calibration": calibration,
            "last_error": self._last_error,
        }

    def preview(
        self, *, now: float | None = None
    ) -> tuple[CameraFrame | None, str | None, dict]:
        """Capture a display-only frame without detection, tracking or archiving.

        Robot Studio polls this path for its live camera panel. Motion review
        must continue to call observe(), which performs the full calibrated
        perception pipeline and persists a complete observation record.
        """
        instant = time.time() if now is None else float(now)
        if not math.isfinite(instant):
            raise ValueError("now must be finite")

        camera_health = self.camera.health()
        if not self.camera.is_open():
            return None, "camera_not_open", camera_health

        expected_version = None
        if self.require_approved_calibration:
            if self.calibration is None:
                return None, "camera_calibration_required", camera_health
            if not (
                self.calibration.usable_for_planar_perception
                or self.calibration.usable_for_3d_perception
            ):
                return None, "camera_calibration_not_approved", camera_health
            expected_version = self.calibration.version

        try:
            frame = self.camera.capture(
                calibration_version=expected_version or 0
            )
        except Exception as exc:
            self._last_error = f"preview_capture_failed:{type(exc).__name__}"
            return None, "camera_capture_failed", self.camera.health()

        if frame is None:
            self._last_error = "preview_capture_returned_no_frame"
            return None, "camera_capture_failed", self.camera.health()

        reason = _frame_rejection_reason(
            frame,
            now=instant,
            max_age_s=self.max_frame_age_s,
            min_quality=self.min_frame_quality,
            required_calibration_version=expected_version,
            expected_camera_id=(
                self.calibration.camera_id if self.calibration is not None else None
            ),
            expected_image_size=(
                (self.calibration.image_width, self.calibration.image_height)
                if self.calibration is not None else None
            ),
        )
        if reason is not None:
            return None, reason, self.camera.health()
        return frame, None, self.camera.health()

    def observe(self, *, now: float | None = None) -> PerceptionResult:
        instant = time.time() if now is None else float(now)
        if not math.isfinite(instant):
            raise ValueError("now must be finite")

        camera_health = self.camera.health()
        if not self.camera.is_open():
            return self._rejected(
                False, "camera_not_open", camera_health=camera_health)

        expected_version = None
        if self.require_approved_calibration:
            if self.calibration is None:
                return self._rejected(
                    True, "camera_calibration_required",
                    camera_health=camera_health)
            if not (self.calibration.usable_for_planar_perception
                    or self.calibration.usable_for_3d_perception):
                return self._rejected(
                    True, "camera_calibration_not_approved",
                    camera_health=camera_health)
            expected_version = self.calibration.version
            detector_version = _detector_calibration_version(self.detector)
            if (detector_version is not None
                    and detector_version != expected_version):
                return self._rejected(
                    True, "detector_calibration_version_mismatch",
                    camera_health=camera_health)

        try:
            frame = self.camera.capture(
                calibration_version=expected_version or 0)
        except Exception as exc:
            self._last_error = f"capture_failed:{type(exc).__name__}"
            return self._rejected(
                True, "camera_capture_failed", camera_health=self.camera.health())
        if frame is None:
            self._last_error = "camera_capture_returned_no_frame"
            return self._rejected(
                True, "camera_capture_failed", camera_health=self.camera.health())

        reason = _frame_rejection_reason(
            frame,
            now=instant,
            max_age_s=self.max_frame_age_s,
            min_quality=self.min_frame_quality,
            required_calibration_version=expected_version,
            expected_camera_id=(
                self.calibration.camera_id if self.calibration is not None else None),
            expected_image_size=(
                (self.calibration.image_width, self.calibration.image_height)
                if self.calibration is not None else None),
        )
        if reason is not None:
            return self._rejected(
                True, reason, frame=frame.to_dict(),
                camera_health=self.camera.health())

        stage = "detection"
        record: ObservationRecord | None = None
        try:
            detections = self.detector.detect(frame)
            if detections is None:
                raise ValueError("detector returned None instead of a detection list")
            detections = list(detections)
            for detection in detections:
                _validate_detection(detection)

            # Stage updates against a private tracker snapshot. A detector,
            # estimator or persistence failure must not partially mutate the
            # live belief state.
            stage = "tracking"
            staged_tracker = deepcopy(self.tracker)
            tracks = staged_tracker.update(detections, frame.timestamp)
            estimates = self.pose_estimator.estimate_all(tracks, now=instant)
            if self.observation_store is not None:
                stage = "persistence"
                record = self.observation_store.save(
                    frame,
                    detections=detections,
                    tracks=tracks,
                    estimates=estimates,
                )
        except Exception as exc:
            self._last_error = f"perception_pipeline_failed:{type(exc).__name__}"
            reason = ("observation_persistence_failed"
                      if stage == "persistence" else "perception_pipeline_failed")
            return self._rejected(
                True, reason, frame=frame.to_dict(),
                persistence_error=type(exc).__name__
                if reason == "observation_persistence_failed" else None,
                camera_health=self.camera.health())

        self.tracker.__dict__.clear()
        self.tracker.__dict__.update(staged_tracker.__dict__)
        self._last_error = None
        return PerceptionResult(
            camera_available=True,
            accepted_frame=True,
            frame=frame.to_dict(),
            detections=detections,
            tracks=tracks,
            estimates=estimates,
            observation_record_id=record.record_id if record else None,
            camera_health=self.camera.health(),
        )

    @staticmethod
    def _rejected(
        camera_available: bool,
        reason: str,
        *,
        frame: dict | None = None,
        camera_health: dict | None = None,
        persistence_error: str | None = None,
    ) -> PerceptionResult:
        return PerceptionResult(
            camera_available=camera_available,
            accepted_frame=False,
            reason=reason,
            frame=frame,
            persistence_error=persistence_error,
            camera_health=camera_health or {},
        )


def _frame_rejection_reason(
    frame: CameraFrame,
    *,
    now: float,
    max_age_s: float,
    min_quality: float,
    required_calibration_version: int | None,
    expected_camera_id: str | None,
    expected_image_size: tuple[int, int] | None,
) -> str | None:
    if expected_camera_id is not None and frame.camera_id != expected_camera_id:
        return "camera_identity_mismatch"
    if (expected_image_size is not None
            and (frame.width, frame.height) != expected_image_size):
        return "camera_resolution_mismatch"
    if frame.health is not FrameHealth.OK:
        return f"camera_frame_{frame.health.value}"
    if not math.isfinite(float(frame.timestamp)) or frame.timestamp > now + 0.25:
        return "camera_timestamp_invalid"
    if frame.age(now) > max_age_s:
        return "camera_frame_stale"
    if (not math.isfinite(float(frame.quality))
            or frame.quality < min_quality or frame.quality > 1.0):
        return "camera_frame_quality_low"
    if (required_calibration_version is not None
            and frame.calibration_version != required_calibration_version):
        return "camera_calibration_version_mismatch"
    if frame.image is None or frame.width <= 0 or frame.height <= 0:
        return "camera_frame_incomplete"
    if (getattr(frame.image, "ndim", 0) != 3
            or frame.image.shape[:2] != (frame.height, frame.width)
            or frame.image.shape[2] != 3):
        return "camera_frame_incomplete"
    return None


def _validate_detection(detection: Detection) -> None:
    if not isinstance(detection, Detection):
        raise TypeError("detector results must be Detection instances")
    if (not isinstance(detection.object_id, str) or not detection.object_id
            or not isinstance(detection.class_name, str) or not detection.class_name):
        raise ValueError("detection id and class are required")
    for name, values, length in (
        ("position", detection.position, 3),
        ("orientation", detection.orientation, 3),
        ("dimensions", detection.dimensions, 3),
        ("covariance", detection.covariance, 4),
    ):
        array = np.asarray(values, dtype=float)
        if array.shape != (length,) or not np.all(np.isfinite(array)):
            raise ValueError(f"detection {name} must contain {length} finite values")
    if np.any(np.asarray(detection.dimensions, float) < 0):
        raise ValueError("detection dimensions must be non-negative")
    if np.any(np.asarray(detection.covariance, float) <= 0):
        raise ValueError("detection covariance must be strictly positive")
    if (not math.isfinite(float(detection.confidence))
            or not 0.0 <= detection.confidence <= 1.0):
        raise ValueError("detection confidence must be in [0, 1]")
    if not math.isfinite(float(detection.last_seen)):
        raise ValueError("detection last_seen must be finite")



def _detector_calibration_version(detector) -> int | None:
    """Read an optional calibration binding from a calibrated detector."""
    direct = getattr(detector, "calibration_version", None)
    if direct is not None:
        return int(direct)
    extrinsics = getattr(detector, "extrinsics", None)
    if extrinsics is None:
        return None
    version = getattr(extrinsics, "calibration_version", None)
    if version is None:
        homography = getattr(extrinsics, "homography", None)
        version = getattr(homography, "calibration_version", None)
    return None if version is None else int(version)
