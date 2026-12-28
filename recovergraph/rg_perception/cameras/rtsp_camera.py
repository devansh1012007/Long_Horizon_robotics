"""RTSP/IP camera source (platform spec §5.1, Milestone 3).

The source uses OpenCV's FFmpeg backend when available. Failed reads return
None and update health counters; stale image data is never replayed as a new
frame. Credentials are deliberately excluded from health/status output.
"""
from __future__ import annotations

import math
import time
from urllib.parse import urlsplit

from .camera_source import CameraFrame, CameraSource


class RtspCameraSource(CameraSource):
    """RTSP-over-TLS or RTSP frame source through OpenCV VideoCapture."""

    def __init__(
        self,
        url: str,
        *,
        camera_id: str = "rtsp-camera",
        width: int | None = None,
        height: int | None = None,
        open_timeout_s: float = 5.0,
        read_timeout_s: float = 1.0,
    ):
        parsed = urlsplit(url)
        if parsed.scheme not in {"rtsp", "rtsps"} or not parsed.hostname:
            raise ValueError("url must be an rtsp:// or rtsps:// URL with a host")
        if not isinstance(camera_id, str) or not camera_id.strip():
            raise ValueError("camera_id must be a non-empty string")
        if width is not None and width <= 0:
            raise ValueError("width must be positive")
        if height is not None and height <= 0:
            raise ValueError("height must be positive")
        for value, name in ((open_timeout_s, "open_timeout_s"),
                            (read_timeout_s, "read_timeout_s")):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")

        self.url = url
        self.camera_id = camera_id.strip()
        self.width = width
        self.height = height
        self.open_timeout_s = float(open_timeout_s)
        self.read_timeout_s = float(read_timeout_s)
        self._capture = None
        self._frames = 0
        self._failures = 0
        self._last_frame_time = 0.0
        self._last_error: str | None = None

    def open(self) -> None:
        if self.is_open():
            return
        try:
            import cv2
        except ImportError as exc:
            raise RuntimeError(
                "RTSP capture requires OpenCV with FFmpeg support "
                "(pip install recovergraph[camera])") from exc

        backend = getattr(cv2, "CAP_FFMPEG", 0)
        params = []
        open_timeout_prop = getattr(cv2, "CAP_PROP_OPEN_TIMEOUT_MSEC", None)
        read_timeout_prop = getattr(cv2, "CAP_PROP_READ_TIMEOUT_MSEC", None)
        if open_timeout_prop is not None:
            params.extend([
                open_timeout_prop, int(self.open_timeout_s * 1000)])
        if read_timeout_prop is not None:
            params.extend([
                read_timeout_prop, int(self.read_timeout_s * 1000)])

        # FFmpeg's timeout properties must be supplied during open; setting
        # them after VideoCapture.open() does not bound an already-blocked
        # connection/read operation.
        capture = cv2.VideoCapture()
        try:
            opened = (capture.open(self.url, backend, params)
                      if params else capture.open(self.url, backend))
        except TypeError:
            # Older OpenCV Python bindings may not expose the params overload.
            opened = capture.open(self.url, backend)
        if not opened or not capture.isOpened():
            capture.release()
            self._capture = None
            self._last_error = "rtsp_open_failed"
            raise RuntimeError("could not open the RTSP camera stream")

        buffer_prop = getattr(cv2, "CAP_PROP_BUFFERSIZE", None)
        if buffer_prop is not None:
            capture.set(buffer_prop, 1)
        if self.width is not None:
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        if self.height is not None:
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)

        self._capture = capture
        self._last_error = None

    def close(self) -> None:
        capture, self._capture = self._capture, None
        if capture is not None:
            capture.release()

    def is_open(self) -> bool:
        return self._capture is not None and bool(self._capture.isOpened())

    def capture(self, calibration_version: int = 0) -> CameraFrame | None:
        if not self.is_open():
            return None
        try:
            ok, bgr = self._capture.read()
        except Exception as exc:  # backend-specific exceptions
            self._failures += 1
            self._last_error = type(exc).__name__
            return None
        if not ok or bgr is None:
            self._failures += 1
            self._last_error = "rtsp_frame_read_failed"
            return None

        try:
            import cv2
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        except Exception as exc:
            self._failures += 1
            self._last_error = f"frame_conversion_failed:{type(exc).__name__}"
            return None
        if getattr(rgb, "ndim", 0) != 3 or rgb.shape[2] != 3:
            self._failures += 1
            self._last_error = "invalid_rgb_frame_shape"
            return None

        timestamp = time.time()
        self._frames += 1
        self._last_frame_time = timestamp
        self._last_error = None
        return CameraFrame.capture(
            self.camera_id, rgb, timestamp,
            calibration_version=calibration_version)

    def health(self) -> dict:
        parsed = urlsplit(self.url)
        # Do not leak username/password, query strings or stream tokens.
        safe_host = parsed.hostname or "unknown"
        if parsed.port is not None:
            safe_host = f"{safe_host}:{parsed.port}"
        return {
            "source": "rtsp_camera",
            "camera_id": self.camera_id,
            "endpoint": f"{parsed.scheme}://{safe_host}{parsed.path}",
            "open": self.is_open(),
            "frames": self._frames,
            "failures": self._failures,
            "last_frame_time": self._last_frame_time,
            "last_error": self._last_error,
        }
