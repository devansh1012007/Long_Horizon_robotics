"""Calibration workflow (platform spec §5.3).

Layered per the spec: intrinsics where required, workspace markers
(AprilTag/ArUco), camera-to-robot transform, validation with a
reprojection-error gate, explicit operator approval and versioned
calibration artifacts. A calibration failure must block autonomous task
execution (§16 Milestone 3 acceptance).
"""
from __future__ import annotations

import time


class CalibrationError(ValueError):
    """Invalid or below-tolerance calibration."""


def calibration_version_stamp() -> int:
    """Monotonic-ish version stamp; the persisted registry assigns the
    authoritative increasing versions (§5.3)."""
    return int(time.time() * 1000) % 10_000_000


from .extrinsics import PlanarExtrinsics, kabsch, solve_camera_to_robot
from .homography import (
    DEFAULT_MAX_RMS_M,
    HomographyCalibration,
    apply_homography,
    fit_homography,
    pixel_to_world,
    reprojection_rms,
)
from .intrinsics import CameraIntrinsics, calibrate_chessboard
from .marker_calibration import MarkerObservation, correspondences, detect_aruco
from .workflow import CalibrationArtifact, CalibrationStore, CalibrationWizard

__all__ = [
    "DEFAULT_MAX_RMS_M",
    "CalibrationArtifact",
    "CalibrationStore",
    "CalibrationWizard",
    "CalibrationError",
    "CameraIntrinsics",
    "HomographyCalibration",
    "MarkerObservation",
    "PlanarExtrinsics",
    "apply_homography",
    "calibrate_chessboard",
    "calibration_version_stamp",
    "correspondences",
    "detect_aruco",
    "fit_homography",
    "kabsch",
    "pixel_to_world",
    "reprojection_rms",
    "solve_camera_to_robot",
]
