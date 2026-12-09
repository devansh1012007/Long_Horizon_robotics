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


def kabsch(src_points, dst_points) -> tuple:
    """Best-fit rigid transform R, t minimizing |R@src + t - dst|."""
    S = np.asarray(src_points, float)
    D = np.asarray(dst_points, float)
    if S.shape != D.shape or len(S) < 3:
        raise CalibrationError("need at least three 3D correspondences")
    sc, dc = S.mean(axis=0), D.mean(axis=0)
    H = (S - sc).T @ (D - dc)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:                 # reflection guard
        Vt[-1] *= -1
        R = Vt.T @ U.T
    return R, dc - R @ sc


def solve_camera_to_robot(camera_points, robot_points,
                          max_rms_m: float = 0.005) -> tuple:
    """Rigid camera->robot transform from 3D-3D correspondences with an
    RMS gate in metres (§5.3 validation)."""
    R, t = kabsch(camera_points, robot_points)
    S = np.asarray(camera_points, float)
    D = np.asarray(robot_points, float)
    fit = (R @ S.T).T + t
    rms = float(np.sqrt(((fit - D) ** 2).sum(axis=1).mean()))
    if rms > max_rms_m:
        raise CalibrationError(
            f"camera->robot RMS {rms * 1000:.2f} mm exceeds gate "
            f"{max_rms_m * 1000:.2f} mm")
    return R, t, rms
