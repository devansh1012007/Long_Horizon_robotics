"""Camera adapter contract (platform spec §5.1, §4.1).

A camera adapter is any object that can be opened, closed and asked for a
frame. ``rg_perception.cameras`` supplies the concrete sources (USB,
ESP32-CAM, RTSP, ROS 2); this structural protocol keeps ``rg_robot``
independent of the perception stack. The frame type is opaque here — see
``rg_perception.cameras.camera_source.CameraFrame`` for the canonical
frame with health, calibration version and freshness semantics (§5.2).
"""
from __future__ import annotations

from typing import Any, Protocol, runtime_checkable


@runtime_checkable
class CameraAdapter(Protocol):
    """Structural contract satisfied by every camera source (§5.1)."""

    def open(self) -> None: ...

    def close(self) -> None: ...

    def is_open(self) -> bool: ...

    def capture(self) -> Any:
        """Return the latest frame or ``None`` when no fresh frame is
        available. A failed capture must be reported as ``None`` (or a
        typed error), never as a stale frame (§5.2)."""
        ...


def ensure_open(camera: CameraAdapter) -> None:
    """Helper guarding capture pipelines (§5.2: a frame must not be used
    for autonomous decisions when the source is not open)."""
    if not camera.is_open():
        raise RuntimeError("camera adapter is not open")
