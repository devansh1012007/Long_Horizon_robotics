"""Robot Studio preview must not run or persist perception observations."""

import time

import numpy as np

from rg_perception.cameras.camera_source import CameraFrame, CameraSource
from rg_perception.detection.detector import Detector
from rg_perception.pipeline import PerceptionService


class PreviewCamera(CameraSource):
    def __init__(self, *, timestamp_offset_s=0.0, opened=True):
        self.opened = opened
        self.timestamp_offset_s = timestamp_offset_s
        self.capture_calls = 0

    def open(self):
        self.opened = True

    def close(self):
        self.opened = False

    def is_open(self):
        return self.opened

    def capture(self, calibration_version=0):
        self.capture_calls += 1
        if not self.opened:
            return None
        return CameraFrame.capture(
            "preview-camera",
            np.zeros((12, 16, 3), dtype=np.uint8),
            time.time() + self.timestamp_offset_s,
            calibration_version=calibration_version,
            quality=0.95,
        )

    def health(self):
        return {"open": self.opened, "source": "preview-test"}


class CountingDetector(Detector):
    def __init__(self):
        self.calls = 0

    def detect(self, frame):
        self.calls += 1
        return []


def make_service(camera, *, require_approved_calibration=False):
    detector = CountingDetector()
    service = PerceptionService(
        camera,
        detector,
        calibration=None,
        require_approved_calibration=require_approved_calibration,
    )
    return service, detector


def test_preview_captures_frame_without_detection_or_observation_archive():
    camera = PreviewCamera()
    service, detector = make_service(camera)

    class FailIfArchived:
        def save(self, *_args, **_kwargs):
            raise AssertionError("display preview must not persist observations")

    service.observation_store = FailIfArchived()

    frame, reason, health = service.preview()

    assert reason is None
    assert frame is not None
    assert frame.camera_id == "preview-camera"
    assert frame.image.shape == (12, 16, 3)
    assert health["open"] is True
    assert camera.capture_calls == 1
    assert detector.calls == 0
    assert service.tracker.tracks == []


def test_preview_rejects_stale_or_future_frames():
    stale_camera = PreviewCamera(timestamp_offset_s=-2.0)
    stale_service, stale_detector = make_service(stale_camera)
    stale_frame, stale_reason, _ = stale_service.preview()
    assert stale_frame is None
    assert stale_reason == "camera_frame_stale"
    assert stale_detector.calls == 0

    future_camera = PreviewCamera(timestamp_offset_s=2.0)
    future_service, _ = make_service(future_camera)
    future_frame, future_reason, _ = future_service.preview()
    assert future_frame is None
    assert future_reason == "camera_timestamp_invalid"


def test_display_preview_is_available_before_initial_calibration():
    camera = PreviewCamera()
    service, detector = make_service(camera, require_approved_calibration=True)

    frame, reason, _ = service.preview(camera_id="preview-camera")

    assert frame is not None
    assert reason is None
    assert frame.camera_id == "preview-camera"
    assert camera.capture_calls == 1
    assert detector.calls == 0


def test_preview_rejects_a_frame_from_a_different_camera_identity():
    camera = PreviewCamera()
    service, detector = make_service(camera)

    frame, reason, _ = service.preview(camera_id="registered-camera")

    assert frame is None
    assert reason == "camera_identity_mismatch"
    assert camera.capture_calls == 1
    assert detector.calls == 0


def test_preview_requires_camera_to_be_open():
    camera = PreviewCamera(opened=False)
    service, _ = make_service(camera)

    frame, reason, _ = service.preview()

    assert frame is None
    assert reason == "camera_not_open"
    assert camera.capture_calls == 0
