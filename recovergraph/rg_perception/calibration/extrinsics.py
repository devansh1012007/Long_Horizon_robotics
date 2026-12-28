"""Camera-to-robot extrinsics (platform spec §5.3 step 4).

Establishes the transformation between the camera frame and the robot
base frame, plus the workspace frame. Two validated paths:

* planar tabletop: the homography is the calibration — the table plane
  IS the robot XY plane (§5.3). ``PlanarExtrinsics`` wraps a validated
  homography with a table height.
* general 3D: rigid camera->robot transform from 3D-3D correspondences
  (Kabsch). A single RGB image and a planar homography are NOT
  sufficient for arbitrary 3D poses (§5.3) — 3D estimation needs depth
  or multi-view input.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import CalibrationError
from .homography import HomographyCalibration, pixel_to_world


@dataclass
class PlanarExtrinsics:
    homography: HomographyCalibration
    table_z: float = 0.0                    # world Z of the table plane
    calibration_version: int = 0

    def pixel_to_world(self, u: float, v: float, height: float = 0.0) -> tuple:
        """Pixel -> robot-frame XYZ. ``height`` lifts the point off the
        table plane when the caller knows the object height (§7.3)."""
        x, y = pixel_to_world(self.homography.H, u, v)
        return x, y, self.table_z + height


def _point_cloud(values, label: str) -> np.ndarray:
    points = np.asarray(values, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or points.shape[0] < 3:
        raise CalibrationError(
            f"{label} must contain at least three 3D correspondences")
    if not np.all(np.isfinite(points)):
        raise CalibrationError(f"{label} must contain only finite values")
    centered = points - points.mean(axis=0)
    if np.linalg.matrix_rank(centered, tol=1e-9) < 2:
        raise CalibrationError(
            f"{label} must include at least three non-collinear 3D points")
    return points


def kabsch(src_points, dst_points) -> tuple:
    """Best-fit proper rigid transform R, t minimizing |R@src + t - dst|."""
    source = _point_cloud(src_points, "camera_points")
    destination = _point_cloud(dst_points, "robot_points")
    if source.shape != destination.shape:
        raise CalibrationError(
            "camera_points and robot_points must have identical shapes")
    source_center = source.mean(axis=0)
    destination_center = destination.mean(axis=0)
    covariance = (source - source_center).T @ (destination - destination_center)
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1.0
        rotation = vt.T @ u.T
    translation = destination_center - rotation @ source_center
    if (not np.all(np.isfinite(rotation))
            or not np.all(np.isfinite(translation))
            or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6)
            or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-6)):
        raise CalibrationError("Kabsch fit did not produce a proper rigid transform")
    return rotation, translation


def solve_camera_to_robot(camera_points, robot_points,
                          max_rms_m: float = 0.005) -> tuple:
    """Rigid camera->robot transform from measured 3D-3D correspondences.

    The RMS threshold is in metres. Three or more non-collinear correspondences
    are required; non-finite or reflected transforms are rejected.
    """
    if (isinstance(max_rms_m, bool)
            or not np.isfinite(max_rms_m) or max_rms_m <= 0):
        raise CalibrationError("max_rms_m must be finite and positive")
    source = _point_cloud(camera_points, "camera_points")
    destination = _point_cloud(robot_points, "robot_points")
    if source.shape != destination.shape:
        raise CalibrationError(
            "camera_points and robot_points must have identical shapes")
    rotation, translation = kabsch(source, destination)
    fitted = (rotation @ source.T).T + translation
    rms = float(np.sqrt(np.mean(np.sum((fitted - destination) ** 2, axis=1))))
    if not np.isfinite(rms) or rms > float(max_rms_m):
        raise CalibrationError(
            f"camera->robot RMS {rms * 1000:.2f} mm exceeds gate "
            f"{float(max_rms_m) * 1000:.2f} mm")
    return rotation, translation, rms
