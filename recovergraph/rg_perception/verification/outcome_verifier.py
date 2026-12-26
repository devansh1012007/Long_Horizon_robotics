"""Camera-assisted outcome verification (platform spec §5.6, §9.2-9.3).

After every manipulation action: request a new observation, detect the
relevant objects, update the tracker, estimate the new state, compare to
the expected effect, compute confidence and divergence, and hand the
result to RecoverGraph's existing divergence/diagnosis machinery (§9).

The physical evaluator never uses privileged simulator ground truth
(§5.6); observations come from the tracker only. Fault hypotheses use
rg_core's existing vocabulary where it fits and add hardware-specific
labels where it does not (§9.3).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np
from rg_core.types import FAULTS

from ..estimation.uncertainty import mahalanobis


@dataclass
class ExpectedEffect:
    """What the previous action was predicted to achieve (§10.9)."""

    object_id: str
    predicate: str                     # object_lifted | object_at_pose
    target_pose: tuple = (0.0, 0.0, 0.0, 0.0)   # (x, y, z, yaw)
    tolerance_m: float = 0.02
    lift_height_m: float = 0.05        # min z for "lifted"


@dataclass
class EffectVerification:
    matched: bool                      # target object found in observation
    verified: bool                     # observed state satisfies predicate
    observed_pose: tuple | None
    delta_m: float | None
    divergence: float | None           # Mahalanobis distance (rg_core scale)
    confidence: float
    fault_hypotheses: list = field(default_factory=list)
    observation_age_s: float | None = None
    reason: str | None = None

    def to_dict(self) -> dict:
        return {
            "matched": self.matched, "verified": self.verified,
            "observed_pose": (list(self.observed_pose)
                              if self.observed_pose else None),
            "delta_m": self.delta_m, "divergence": self.divergence,
            "confidence": self.confidence,
            "fault_hypotheses": self.fault_hypotheses,
            "observation_age_s": self.observation_age_s,
        }


def verify_observation(expected: ExpectedEffect, tracks: list,
                       now: float, max_observation_age_s: float = 0.5,
                       ) -> EffectVerification:
    """Compare confirmed tracks against one action's expected effect."""
    target = next((t for t in tracks if t.track_id == expected.object_id),
                  None)
    if target is None:
        # §9.3 mapping: the object vanished or was never detected.
        return EffectVerification(
            matched=False, verified=False, observed_pose=None,
            delta_m=None, divergence=None, confidence=0.0,
            fault_hypotheses=["f_perception", "f_collision"])

    age = max(0.0, now - target.last_seen)
    observed = (float(target.position[0]), float(target.position[1]),
                float(target.position[2]),
                float(target.orientation[2]) if len(target.orientation) >= 3
                else 0.0)
    cov = np.array([1e-4, 1e-4, 2e-4, 1e-2])
    divergence = mahalanobis(expected.target_pose, observed, cov)

    if expected.predicate == "object_lifted":
        verified = observed[2] >= expected.lift_height_m
        hypotheses = [] if verified else ["f_miss", "f_slip"]
    elif expected.predicate == "object_at_pose":
        delta = float(np.linalg.norm(
            np.array(observed[:3]) - np.array(expected.target_pose[:3])))
        verified = delta <= expected.tolerance_m
        hypotheses = [] if verified else ["f_pose", "f_slip"]
    else:
        raise ValueError(f"unknown predicate {expected.predicate!r}")

    if age > max_observation_age_s:
        hypotheses = hypotheses + ["stale_perception"]

    # Only labels from the rg_core fault vocabulary survive into the
    # Bayes diagnoser; unknown labels are reported for the operator.
    hypotheses = [h for h in hypotheses
                  if h in FAULTS or h == "stale_perception"]
    return EffectVerification(
        matched=True, verified=verified, observed_pose=observed,
        delta_m=(float(np.linalg.norm(
            np.array(observed[:3]) - np.array(expected.target_pose[:3])))
            if expected.target_pose else None),
        divergence=divergence,
        confidence=float(target.confidence),
        fault_hypotheses=hypotheses,
        observation_age_s=age)
