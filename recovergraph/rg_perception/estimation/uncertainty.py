"""Uncertainty helpers for pose estimates (platform spec §5.4-5.6).

Detections carry diagonal covariances (x, y, z, yaw). Uncertainty grows
with observation age (a stale estimate must not keep its fresh-measurement
covariance) and with distance propagated through the calibration.
"""
from __future__ import annotations

import numpy as np


def default_covariance(sigma_xy: float = 0.01, sigma_z: float = 0.015,
                       sigma_yaw: float = 0.1) -> np.ndarray:
    """Default (4,) diag covariance for a table-plane object estimate."""
    return np.array([sigma_xy ** 2, sigma_xy ** 2,
                     sigma_z ** 2, sigma_yaw ** 2])


def inflate_covariance(cov_diag: np.ndarray, age_s: float,
                       drift_m_per_s: float = 0.01) -> np.ndarray:
    """Grow positional variance with the time since the observation."""
    c = np.asarray(cov_diag, float).copy()
    if len(c) >= 3 and age_s > 0:
        c[0] += (drift_m_per_s * age_s) ** 2
        c[1] += (drift_m_per_s * age_s) ** 2
    return c


def mahalanobis(expected, observed, cov_diag: np.ndarray) -> float:
    """Weighted distance between expected and observed 4-vectors — the
    same measure rg_core's divergence detection uses, so camera
    verification and research divergence share one scale (§5.6, §9.3)."""
    e = np.asarray(expected, float)
    o = np.asarray(observed, float)
    d = e - o
    return float(np.sqrt((d * d / np.asarray(cov_diag, float)).sum()))
