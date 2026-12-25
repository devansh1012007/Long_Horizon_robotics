"""Camera intrinsics (platform spec §5.3 step 2).

Stores focal parameters, principal point, distortion coefficients, image
dimensions and calibration error. Chessboard calibration requires OpenCV;
loading a stored intrinsics file does not.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import CalibrationError


@dataclass
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    dist: tuple = ()
    rms: float | None = None
    calibration_version: int = 0

    def to_dict(self) -> dict:
        return {"width": self.width, "height": self.height,
                "fx": self.fx, "fy": self.fy, "cx": self.cx, "cy": self.cy,
                "dist": list(self.dist), "rms": self.rms,
                "calibration_version": self.calibration_version}

    @staticmethod
    def from_dict(d: dict) -> CameraIntrinsics:
        return CameraIntrinsics(
            width=int(d["width"]), height=int(d["height"]),
            fx=float(d["fx"]), fy=float(d["fy"]),
            cx=float(d["cx"]), cy=float(d["cy"]),
            dist=tuple(d.get("dist", ())), rms=d.get("rms"),
            calibration_version=int(d.get("calibration_version", 0)))

    @property
    def matrix(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx],
                         [0.0, self.fy, self.cy],
                         [0.0, 0.0, 1.0]])


def calibrate_chessboard(image_corners: list, world_corners: list,
                         width: int, height: int,
                         max_rms: float | None = None) -> CameraIntrinsics:
    """Run OpenCV camera calibration from collected corner observations.

    ``image_corners`` / ``world_corners`` are lists of per-view point
    arrays (already detected, e.g. via ``marker_calibration`` helpers or
    cv2.findChessboardCorners). Raises ``CalibrationError`` when OpenCV
    is unavailable, the observation set is insufficient or the RMS gate
    (§5.3) is exceeded.
    """
    try:
        import cv2
    except ImportError as exc:  # pragma: no cover - environment dependent
        raise CalibrationError(
            "chessboard intrinsics calibration requires OpenCV") from exc
    if len(image_corners) < 3:
        raise CalibrationError(
            "need at least 3 board views for intrinsics calibration")
    flags = cv2.CALIB_FIX_ASPECT_RATIO
    rms, K, dist, _, _ = cv2.calibrateCamera(
        [np.asarray(p, np.float32).reshape(-1, 1, 2)
         for p in image_corners],
        [np.asarray(p, np.float32).reshape(-1, 1, 3)
         for p in world_corners],
        (width, height), np.eye(3), None, flags=flags)
    intrinsics = CameraIntrinsics(
        width=int(width), height=int(height),
        fx=float(K[0, 0]), fy=float(K[1, 1]),
        cx=float(K[0, 2]), cy=float(K[1, 2]),
        dist=tuple(float(x) for x in np.ravel(dist)), rms=float(rms),
        calibration_version=_version_stamp())
    if max_rms is not None and intrinsics.rms > max_rms:
        raise CalibrationError(
            f"intrinsics RMS {intrinsics.rms:.4f} px exceeds gate "
            f"{max_rms:.4f} px")
    return intrinsics


def _version_stamp() -> int:
    import time
    return int(time.time() * 1000) % 10_000_000
