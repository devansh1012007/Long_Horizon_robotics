"""USB / laptop camera source (platform spec §5.1).

OpenCV is optional: research environments without camera hardware must
still import this module (§5.1 — the pipeline must not depend on one
camera vendor or stack). ``open()`` raises a clear error when cv2 is
missing.
"""
from __future__ import annotations

import time

from .camera_source import CameraFrame, CameraSource


class UsbCameraSource(CameraSource):
    """USB webcam or laptop camera via OpenCV VideoCapture."""

    def __init__(self, device_index: int = 0, width: int = 640,
                 height: int = 480):
        self.device_index = int(device_index)
        self.width = int(width)
        self.height = int(height)
        self._capture = None
        self._last_frame_time = 0.0
        self._frames = 0

    def open(self) -> None:
        try:
            import cv2
        except ImportError as exc:
            raise RuntimeError(
                "OpenCV is required for USB camera capture "
                "(pip install opencv-python-headless)") from exc
        self._capture = cv2.VideoCapture(self.device_index)
        self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        if not self._capture.isOpened():
            self._capture = None
            raise RuntimeError(
                f"cannot open camera device {self.device_index}")

    def close(self) -> None:
        if self._capture is not None:
            self._capture.release()
            self._capture = None

    def is_open(self) -> bool:
        return self._capture is not None and self._capture.isOpened()

    def capture(self, calibration_version: int = 0) -> CameraFrame | None:
        if not self.is_open():
            return None
        ok, bgr = self._capture.read()
        if not ok or bgr is None:
            return None
        import cv2
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        now = time.time()
        self._frames += 1
        frame = CameraFrame.capture(self.__class__.__name__, rgb, now,
                                    calibration_version)
        # Frame health: mark degraded if the loop is slower than 2 fps.
        if self._last_frame_time and now - self._last_frame_time > 0.5:
            frame.health = type(frame.health).DEGRADED
        self._last_frame_time = now
        return frame

    def health(self) -> dict:
        return {"source": "usb_camera", "device": self.device_index,
                "open": self.is_open(), "frames": self._frames,
                "last_frame_time": self._last_frame_time}
