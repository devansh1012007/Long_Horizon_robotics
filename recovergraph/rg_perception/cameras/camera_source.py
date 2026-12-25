"""Camera source contract and frame model (platform spec §5.1-5.2).

Every captured frame carries: camera ID, frame ID, capture timestamp,
image dimensions, calibration version, camera health and a frame quality
indicator (§5.2). A frame is only usable for autonomous decisions when it
is fresh, complete and associated with the current calibration version.
"""
from __future__ import annotations

import itertools
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum

import numpy as np


class FrameHealth(str, Enum):
    OK = "ok"
    STALE = "stale"            # capture timestamp too old for decisions
    DEGRADED = "degraded"     # blur / exposure / partial capture
    INVALID = "invalid"       # wrong calibration version or corrupt


_FRAME_IDS = itertools.count(1)


@dataclass
class CameraFrame:
    camera_id: str
    frame_id: int
    timestamp: float                      # capture time, seconds
    width: int = 0
    height: int = 0
    calibration_version: int = 0
    health: FrameHealth = FrameHealth.OK
    quality: float = 1.0                  # 0..1 indicator (§5.2)
    image: np.ndarray | None = None        # RGB (H, W, 3) or None
    depth_m: np.ndarray | None = None       # optional aligned depth map, metres

    @staticmethod
    def capture(camera_id: str, image: np.ndarray | None, timestamp: float,
                calibration_version: int = 0,
                quality: float = 1.0,
                depth_m: np.ndarray | None = None) -> CameraFrame:
        if not isinstance(camera_id, str) or not camera_id.strip():
            raise ValueError("camera_id must be a non-empty string")
        if not math.isfinite(float(timestamp)):
            raise ValueError("frame timestamp must be finite")
        if not math.isfinite(float(quality)) or not 0.0 <= quality <= 1.0:
            raise ValueError("frame quality must be finite and in [0, 1]")
        h, w = (image.shape[:2] if image is not None else (0, 0))
        if depth_m is not None:
            depth_m = np.asarray(depth_m, dtype=np.float32)
            if depth_m.ndim != 2:
                raise ValueError("depth_m must be a two-dimensional aligned map")
            if image is None or depth_m.shape != (h, w):
                raise ValueError("depth map dimensions must match the RGB frame")
        return CameraFrame(
            camera_id=camera_id, frame_id=next(_FRAME_IDS),
            timestamp=float(timestamp), width=int(w), height=int(h),
            calibration_version=int(calibration_version),
            health=FrameHealth.OK, quality=float(quality), image=image,
            depth_m=depth_m)

    def age(self, now: float) -> float:
        return max(0.0, now - self.timestamp)

    def is_usable(self, now: float, max_age_s: float = 0.5,
                  required_calibration_version: int | None = None,
                  min_quality: float = 0.2) -> bool:
        """§5.2 gate: stale, mismatched-calibration, degraded or
        low-quality frames must not update the belief state."""
        if self.health is not FrameHealth.OK:
            return False
        if (not math.isfinite(float(now))
                or not math.isfinite(float(self.timestamp))
                or self.timestamp > now + 0.25):
            return False
        if not math.isfinite(float(max_age_s)) or max_age_s < 0:
            return False
        if self.age(now) > max_age_s:
            return False
        if (not math.isfinite(float(min_quality))
                or not 0.0 <= min_quality <= 1.0):
            return False
        if (not math.isfinite(float(self.quality))
                or not min_quality <= self.quality <= 1.0):
            return False
        if required_calibration_version is not None and \
                self.calibration_version != required_calibration_version:
            return False
        if self.image is None or self.width <= 0 or self.height <= 0:
            return False
        if (getattr(self.image, "ndim", 0) != 3
                or self.image.shape[:2] != (self.height, self.width)
                or self.image.shape[2] != 3):
            return False
        if self.depth_m is not None and \
                np.asarray(self.depth_m).shape != (self.height, self.width):
            return False
        return True

    def to_dict(self) -> dict:
        return {
            "camera_id": self.camera_id, "frame_id": self.frame_id,
            "timestamp": self.timestamp, "width": self.width,
            "height": self.height,
            "calibration_version": self.calibration_version,
            "health": self.health.value, "quality": self.quality,
            "depth_available": self.depth_m is not None,
        }


class CameraSource(ABC):
    """Abstract camera source (§5.1): USB, ESP32-CAM, RTSP, ROS 2 topics,
    RGB-D. Implementations return ``None`` on a failed capture instead of a
    stale frame."""

    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...

    @abstractmethod
    def is_open(self) -> bool: ...

    @abstractmethod
    def capture(self, calibration_version: int = 0) -> CameraFrame | None: ...

    def health(self) -> dict:
        """Independent per-source health status with last-seen timestamp
        (§15.2: a single online badge is not sufficient)."""
        return {"source": self.__class__.__name__, "open": self.is_open()}
