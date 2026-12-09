"""ESP32-CAM source (platform spec §5.1, §6.6).

The ESP32-CAM is treated as a camera source only (§5.1): it must not run
object detection or planning — the edge computer handles image
processing. The camera and actuator paths stay logically independent
(§6.6): a camera failure must not disable the actuator watchdog, and an
actuator failure must not fake camera observations.

v0.1 consumes single-shot JPEG stills over HTTP (``/capture``), the mode
the absorbed IRobots pipeline validated; MJPEG streaming is handled by
``extract_jpeg_frames`` for the /stream endpoint. JPEG decoding requires
OpenCV; fetching does not.
"""
from __future__ import annotations

import time
import urllib.error
import urllib.request

import numpy as np

from .camera_source import CameraFrame, CameraSource

_SOI = b"\xff\xd8"      # JPEG start-of-image
_EOI = b"\xff\xd9"      # JPEG end-of-image


def fetch_jpeg(url: str, timeout: float = 5.0,
               retries: int = 3) -> bytes | None:
    """Fetch one JPEG still; returns ``None`` on failure (never a stale
    frame). Camera unavailability is a first-class outcome (§5.2)."""
    for _ in range(max(1, retries)):
        try:
            with urllib.request.urlopen(url, timeout=timeout) as resp:
                data = resp.read()
            if data[:2] == _SOI:
                return data
        except (urllib.error.URLError, TimeoutError, OSError):
            time.sleep(0.1)
    return None


def extract_jpeg_frames(buffer: bytes) -> tuple:
    """Split an MJPEG byte stream into complete JPEG frames.

    Returns ``(frames, remainder)``; ``remainder`` carries incomplete tail
    bytes the caller must prepend to the next chunk. Pure stdlib — used by
    the /stream endpoint and by unit tests.
    """
    frames: list[bytes] = []
    start = 0
    while True:
        i = buffer.find(_SOI, start)
        if i < 0:
            break
        j = buffer.find(_EOI, i + 2)
        if j < 0:
            break
        frames.append(buffer[i:j + 2])
        start = j + 2
    return frames, buffer[start:]


class Esp32CamSource(CameraSource):
    """Single-shot HTTP stills from an ESP32-CAM (AI-Thinker /capture)."""

    def __init__(self, host: str, port: int = 80,
                 capture_path: str = "/capture", timeout: float = 5.0):
        self.url = f"http://{host}:{port}{capture_path}"
        self.timeout = timeout
        self._open = False
        self._frames = 0
        self._failures = 0
        self._last_frame_time = 0.0

    def open(self) -> None:
        # Connectivity is proven on first capture; nothing to allocate.
        self._open = True

    def close(self) -> None:
        self._open = False

    def is_open(self) -> bool:
        return self._open

    def capture(self, calibration_version: int = 0) -> CameraFrame | None:
        if not self._open:
            return None
        jpeg = fetch_jpeg(self.url, timeout=self.timeout, retries=1)
        if jpeg is None:
            self._failures += 1
            return None
        try:
            import cv2
            bgr = cv2.imdecode(np.frombuffer(jpeg, dtype="uint8"), 1)
            if bgr is None:
                self._failures += 1
                return None
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        except ImportError:
            self._failures += 1
            return None              # decoding needs OpenCV (§5.2 honesty)
        now = time.time()
        self._frames += 1
        self._last_frame_time = now
        return CameraFrame.capture("esp32_cam", rgb, now,
                                   calibration_version)

    def health(self) -> dict:
        return {"source": "esp32_cam", "url": self.url, "open": self._open,
                "frames": self._frames, "failures": self._failures,
                "last_frame_time": self._last_frame_time}
