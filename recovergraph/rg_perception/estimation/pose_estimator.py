"""Physical-state pose estimator (platform spec §5.5, §5.6, Milestone 3).

Converts confirmed tracks into ``rg_core.ObjectEst`` entries — the
extended belief state's object estimates — using observed information
only. The physical evaluator must never use privileged simulator
ground-truth positions (§5.6, §9.5).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from rg_core.types import ObjectEst

from ..calibration.intrinsics import CameraIntrinsics

from ..estimation.uncertainty import inflate_covariance
from ..tracking.object_tracker import Track


class PoseEstimator:
    """Latest-observation estimator with age-aware covariance."""

    def __init__(self, now: float = 0.0):
        self.now = now

    def estimate(self, track: Track, now: float | None = None) -> ObjectEst:
        t = self.now if now is None else now
        cov = np.asarray(
            getattr(track, "covariance", (1e-4, 1e-4, 2e-4, 1e-2)),
            dtype=float).copy()
        age = max(0.0, t - track.last_seen)
        cov = inflate_covariance(cov, age)
        yaw = float(track.orientation[2]) if len(track.orientation) >= 3 else 0.0
        return ObjectEst(
            name=track.track_id,
            pose=np.array([track.position[0], track.position[1],
                           track.position[2], yaw]),
            cov_diag=cov,
            identity_conf=min(1.0, 0.5 + 0.1 * track.hits),
            visible=(track.state.value == "confirmed" and track.misses == 0))

    def estimate_all(self, tracks: list, now: float | None = None) -> dict:
        return {t.track_id: self.estimate(t, now) for t in tracks}



@dataclass(frozen=True)
class DepthPointEstimate:
    """Camera-pixel back-projection with a propagated diagonal covariance."""

    position: tuple[float, float, float]
    cov_diag: tuple[float, float, float, float]
    yaw_rad: float = 0.0

    def to_pose(self) -> np.ndarray:
        return np.asarray(
            [self.position[0], self.position[1], self.position[2], self.yaw_rad],
            dtype=float)


class DepthPoseEstimator:
    """Project RGB-D pixels into the robot frame using calibrated intrinsics.

    The 3D mapping is only valid when depth is available and a camera-to-robot
    rigid transform has been independently calibrated. It never substitutes
    a tabletop homography for missing depth.
    """

    def __init__(
        self,
        intrinsics: CameraIntrinsics,
        *,
        rotation_camera_to_robot,
        translation_camera_to_robot,
        yaw_variance: float = math.pi ** 2,
    ):
        if intrinsics.fx <= 0 or intrinsics.fy <= 0:
            raise ValueError("camera focal lengths must be positive")
        if intrinsics.width <= 0 or intrinsics.height <= 0:
            raise ValueError("intrinsics image dimensions must be positive")
        if not all(math.isfinite(float(x)) for x in (
                intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy)):
            raise ValueError("camera intrinsics must be finite")
        if rotation_camera_to_robot is None or translation_camera_to_robot is None:
            raise ValueError(
                "a calibrated camera-to-robot rotation and translation are required")
        rotation = np.asarray(rotation_camera_to_robot, dtype=float)
        translation = np.asarray(translation_camera_to_robot, dtype=float)
        if rotation.shape != (3, 3) or translation.shape != (3,):
            raise ValueError("camera-to-robot transform must be 3x3 and 3D")
        if not np.all(np.isfinite(rotation)) or not np.all(np.isfinite(translation)):
            raise ValueError("camera-to-robot transform must be finite")
        if not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-3):
            raise ValueError("camera-to-robot rotation must be orthonormal")
        if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-3):
            raise ValueError("camera-to-robot rotation must have determinant +1")
        if not math.isfinite(yaw_variance) or yaw_variance <= 0:
            raise ValueError("yaw_variance must be finite and positive")
        distortion = np.asarray(intrinsics.dist, dtype=float).reshape(-1)
        if distortion.size not in (0, 4, 5, 8, 12, 14):
            raise ValueError("camera distortion must contain 4, 5, 8, 12 or 14 coefficients")
        if not np.all(np.isfinite(distortion)):
            raise ValueError("camera distortion coefficients must be finite")
        self.intrinsics = intrinsics
        self.rotation = rotation
        self.translation = translation
        self.distortion = distortion
        self.yaw_variance = float(yaw_variance)

    def project_pixel(
        self,
        u: float,
        v: float,
        depth_m: float,
        *,
        pixel_sigma_px: float = 1.0,
        depth_sigma_m: float = 0.005,
        yaw_rad: float = 0.0,
    ) -> DepthPointEstimate:
        values = (u, v, depth_m, pixel_sigma_px, depth_sigma_m, yaw_rad)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError("pixel, depth and uncertainty inputs must be finite")
        if not (0 <= u < self.intrinsics.width
                and 0 <= v < self.intrinsics.height):
            raise ValueError("pixel lies outside the calibrated image")
        if depth_m <= 0:
            raise ValueError("depth must be positive")
        if pixel_sigma_px <= 0 or depth_sigma_m <= 0:
            raise ValueError("measurement uncertainties must be positive")

        x_norm, y_norm = self._normalized_ray(u, v)
        point_camera = np.asarray([
            x_norm * depth_m,
            y_norm * depth_m,
            depth_m,
        ], dtype=float)
        point_robot = self.rotation @ point_camera + self.translation

        if self.distortion.size and np.any(np.abs(self.distortion) > 1e-12):
            # Numerically differentiate the undistortion map so pixel
            # uncertainty is propagated through lens correction as well.
            epsilon = 1e-3
            x_du, y_du = self._normalized_ray(u + epsilon, v)
            x_dv, y_dv = self._normalized_ray(u, v + epsilon)
            dx_du, dy_du = (x_du - x_norm) / epsilon, (y_du - y_norm) / epsilon
            dx_dv, dy_dv = (x_dv - x_norm) / epsilon, (y_dv - y_norm) / epsilon
            jacobian = np.asarray([
                [depth_m * dx_du, depth_m * dx_dv, x_norm],
                [depth_m * dy_du, depth_m * dy_dv, y_norm],
                [0.0, 0.0, 1.0],
            ], dtype=float)
        else:
            fx, fy = self.intrinsics.fx, self.intrinsics.fy
            jacobian = np.asarray([
                [depth_m / fx, 0.0, (u - self.intrinsics.cx) / fx],
                [0.0, depth_m / fy, (v - self.intrinsics.cy) / fy],
                [0.0, 0.0, 1.0],
            ], dtype=float)
        measurement_cov = np.diag([
            pixel_sigma_px ** 2,
            pixel_sigma_px ** 2,
            depth_sigma_m ** 2,
        ])
        covariance_camera = jacobian @ measurement_cov @ jacobian.T
        covariance_robot = self.rotation @ covariance_camera @ self.rotation.T
        covariance_diag = (
            float(covariance_robot[0, 0]),
            float(covariance_robot[1, 1]),
            float(covariance_robot[2, 2]),
            self.yaw_variance,
        )
        return DepthPointEstimate(
            position=tuple(float(x) for x in point_robot),
            cov_diag=covariance_diag,
            yaw_rad=float(yaw_rad),
        )

    def _normalized_ray(self, u: float, v: float) -> tuple[float, float]:
        """Return normalized camera coordinates after lens distortion removal."""
        if self.distortion.size and np.any(np.abs(self.distortion) > 1e-12):
            try:
                import cv2
            except ImportError as exc:
                raise RuntimeError(
                    "distortion-aware RGB-D projection requires OpenCV; "
                    "install recovergraph[camera]") from exc
            pixel = np.asarray([[[float(u), float(v)]]], dtype=np.float64)
            normalized = cv2.undistortPoints(
                pixel, self.intrinsics.matrix, self.distortion)
            return (float(normalized[0, 0, 0]),
                    float(normalized[0, 0, 1]))
        return (
            (float(u) - self.intrinsics.cx) / self.intrinsics.fx,
            (float(v) - self.intrinsics.cy) / self.intrinsics.fy,
        )

    def project_frame_pixel(
        self,
        frame,
        u: int,
        v: int,
        *,
        depth_sigma_m: float = 0.005,
        neighbourhood_radius: int = 1,
    ) -> DepthPointEstimate:
        depth = getattr(frame, "depth_m", None)
        if depth is None:
            raise ValueError("frame does not contain an aligned depth map")
        if (frame.width != self.intrinsics.width
                or frame.height != self.intrinsics.height
                or np.asarray(depth).shape != (frame.height, frame.width)):
            raise ValueError("depth frame resolution does not match camera intrinsics")
        if (isinstance(u, bool) or not isinstance(u, (int, np.integer))
                or isinstance(v, bool) or not isinstance(v, (int, np.integer))):
            raise ValueError("pixel coordinates must be integers")
        if (isinstance(neighbourhood_radius, bool)
                or not isinstance(neighbourhood_radius, (int, np.integer))
                or neighbourhood_radius < 0):
            raise ValueError("neighbourhood_radius must be a non-negative integer")
        if not (0 <= u < frame.width and 0 <= v < frame.height):
            raise ValueError("pixel lies outside the depth frame")
        y0 = max(0, v - neighbourhood_radius)
        y1 = min(frame.height, v + neighbourhood_radius + 1)
        x0 = max(0, u - neighbourhood_radius)
        x1 = min(frame.width, u + neighbourhood_radius + 1)
        patch = np.asarray(depth[y0:y1, x0:x1], dtype=float)
        valid = patch[np.isfinite(patch) & (patch > 0)]
        if valid.size == 0:
            raise ValueError("depth neighbourhood contains no valid measurements")
        median_depth = float(np.median(valid))
        return self.project_pixel(
            float(u), float(v), median_depth,
            depth_sigma_m=depth_sigma_m)
