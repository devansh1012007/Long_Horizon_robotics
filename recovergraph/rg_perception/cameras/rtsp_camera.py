"""RTSP/IP camera source (platform spec §5.1) — planned.

RTSP ingestion requires an OpenCV FFmpeg build and belongs to Milestone 3
bring-up on the reference hardware; the interface is pinned by
``CameraSource`` so enabling it later is purely additive.
"""
from __future__ import annotations

from .camera_source import CameraFrame, CameraSource


class RtspCameraSource(CameraSource):
    def __init__(self, url: str):
        self.url = url

    def open(self) -> None:
        raise NotImplementedError(
            "RTSP camera support is planned for Milestone 3 (§5.1); use "
            "UsbCameraSource or Esp32CamSource in the meantime")

    def close(self) -> None: ...

    def is_open(self) -> bool:
        return False

    def capture(self, calibration_version: int = 0) -> CameraFrame | None:
        return None
