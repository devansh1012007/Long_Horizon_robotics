"""Planar homography calibration (platform spec §5.3 step 3).

Direct linear transform (DLT) homography from image/table-plane
correspondences with a reprojection RMS gate in metres. For the initial
tabletop setup a homography maps image points to the calibrated table
plane (§5.3); arbitrary 3D poses require depth or multi-view methods —
this module never pretends otherwise.

Absorbed from IRobots' validated ``MarkerCalibration`` (DLT via SVD
null-space, 5 mm RMS gate, refusal to fall back), generalized to any
correspondence source.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import CalibrationError

DEFAULT_MAX_RMS_M = 0.005       # §5.3: pilot tabletop targets <= 5 mm
MIN_CORRESPONDENCES = 4


@dataclass
class HomographyCalibration:
    """Image -> table-plane mapping with its validation metrics."""

    H: np.ndarray                          # 3x3, pixel -> world metres
    rms_m: float
    n_points: int
    max_rms_m: float = DEFAULT_MAX_RMS_M
    calibration_version: int = 0
    approved: bool = False                  # §5.3: explicit operator approval

    def to_dict(self) -> dict:
        return {"H": [[float(x) for x in row] for row in self.H],
                "rms_m": self.rms_m, "n_points": self.n_points,
                "max_rms_m": self.max_rms_m,
                "calibration_version": self.calibration_version,
                "approved": self.approved}

    @staticmethod
    def from_dict(d: dict) -> HomographyCalibration:
        return HomographyCalibration(
            H=np.asarray(d["H"], float), rms_m=float(d["rms_m"]),
            n_points=int(d["n_points"]), max_rms_m=float(d["max_rms_m"]),
            calibration_version=int(d["calibration_version"]),
            approved=bool(d["approved"]))


def fit_homography(image_points, world_points,
                   max_rms_m: float = DEFAULT_MAX_RMS_M) -> HomographyCalibration:
    """Fit a DLT homography and validate it against the RMS gate.

    ``world_points`` are 2D table-plane coordinates in metres. Raises
    ``CalibrationError`` on insufficient correspondences, degenerate
    configurations or an RMS above the gate (refuse-don't-fallback).
    """
    P = np.asarray(image_points, float)
    W = np.asarray(world_points, float)
    if P.ndim != 2 or P.shape[1] != 2 or W.shape != P.shape:
        raise CalibrationError(
            "need matching (N, 2) image and world point sets")
    if len(P) < MIN_CORRESPONDENCES:
        raise CalibrationError(
            f"need >= {MIN_CORRESPONDENCES} correspondences, got {len(P)}")

    # Hartley normalization for numerical stability.
    def _normalize(pts):
        c = pts.mean(axis=0)
        d = np.sqrt(((pts - c) ** 2).sum(axis=1)).mean() or 1.0
        s = np.sqrt(2.0) / d
        T = np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1]])
        return (T[:2, :2] @ (pts - c).T).T, T

    Pn, Tp = _normalize(P)
    Wn, Tw = _normalize(W)
    A = []
    for (u, v), (x, y) in zip(Pn, Wn):
        A.append([-u, -v, -1, 0, 0, 0, u * x, v * x, x])
        A.append([0, 0, 0, -u, -v, -1, u * y, v * y, y])
    _, _, Vt = np.linalg.svd(np.asarray(A))
    Hn = Vt[-1].reshape(3, 3)
    H = np.linalg.inv(Tw) @ Hn @ Tp

    rms, n = reprojection_rms(H, P, W)
    if not np.isfinite(rms):
        raise CalibrationError("homography fitting produced non-finite RMS")
    if rms > max_rms_m:
        raise CalibrationError(
            f"reprojection RMS {rms * 1000:.2f} mm exceeds the configured "
            f"gate {max_rms_m * 1000:.2f} mm (§5.3)")
    import time
    return HomographyCalibration(H=H, rms_m=float(rms), n_points=int(n),
                                 max_rms_m=max_rms_m,
                                 calibration_version=int(time.time() * 1000)
                                 % 10_000_000)


def apply_homography(H: np.ndarray, points) -> np.ndarray:
    """Map (N, 2) pixel points to table-plane metres."""
    P = np.asarray(points, float)
    ones = np.hstack([P, np.ones((len(P), 1))])
    mapped = (H @ ones.T).T
    return mapped[:, :2] / mapped[:, 2:3]


def reprojection_rms(H: np.ndarray, image_points, world_points) -> tuple:
    """World-plane RMS (metres) of the homography over correspondences."""
    P = np.asarray(image_points, float)
    W = np.asarray(world_points, float)
    mapped = apply_homography(H, P)
    err = np.linalg.norm(mapped - W, axis=1)
    return float(np.sqrt((err ** 2).mean())), len(P)


def pixel_to_world(H: np.ndarray, u: float, v: float) -> tuple:
    w = apply_homography(H, [[u, v]])[0]
    return float(w[0]), float(w[1])
