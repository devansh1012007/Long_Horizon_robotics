"""Physical-state pose estimator (platform spec §5.5, §5.6, Milestone 3).

Converts confirmed tracks into ``rg_core.ObjectEst`` entries — the
extended belief state's object estimates — using observed information
only. The physical evaluator must never use privileged simulator
ground-truth positions (§5.6, §9.5).
"""
from __future__ import annotations

import numpy as np
from rg_core.types import ObjectEst

from ..estimation.uncertainty import inflate_covariance
from ..tracking.object_tracker import Track


class PoseEstimator:
    """Latest-observation estimator with age-aware covariance."""

    def __init__(self, now: float = 0.0):
        self.now = now

    def estimate(self, track: Track, now: float | None = None) -> ObjectEst:
        t = self.now if now is None else now
        cov = np.array([1e-4, 1e-4, 2e-4, 1e-2])
        age = max(0.0, t - track.last_seen)
        cov = inflate_covariance(cov, age)
        yaw = float(track.orientation[2]) if len(track.orientation) >= 3 else 0.0
        return ObjectEst(
            name=track.track_id,
            pose=np.array([track.position[0], track.position[1],
                           track.position[2], yaw]),
            cov_diag=cov,
            identity_conf=min(1.0, 0.5 + 0.1 * track.hits),
            visible=track.state.value == "confirmed")

    def estimate_all(self, tracks: list, now: float | None = None) -> dict:
        return {t.track_id: self.estimate(t, now) for t in tracks}
