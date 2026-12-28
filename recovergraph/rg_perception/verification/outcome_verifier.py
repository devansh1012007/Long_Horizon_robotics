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
    class_name: str | None = None      # detector class must match expected object
    require_gripper_holding: bool = False  # pick effect also needs gripper evidence
    required_gripper_state: str | None = None  # optional explicit open/holding state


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
            "reason": self.reason,
        }


def verify_observation(
    expected: ExpectedEffect,
    tracks: list,
    now: float,
    max_observation_age_s: float = 0.5,
    *,
    min_confidence: float = 0.90,
    future_tolerance_s: float = 0.10,
    gripper_state: str | None = None,
) -> EffectVerification:
    """Verify an expected effect using a fresh, confidently tracked object.

    A visually matching pose is insufficient by itself: the independent
    observation must also be within its age bound and meet the confidence
    threshold. Future-dated tracker updates are rejected rather than clamped.
    """
    for name, value in (
        ("now", now),
        ("max_observation_age_s", max_observation_age_s),
        ("min_confidence", min_confidence),
        ("future_tolerance_s", future_tolerance_s),
    ):
        if not math.isfinite(float(value)):
            raise ValueError(f"{name} must be finite")
    if max_observation_age_s <= 0 or future_tolerance_s < 0:
        raise ValueError("observation age limits must be positive")
    if expected.required_gripper_state not in {None, "open", "closed", "holding", "empty"}:
        raise ValueError("required_gripper_state is not supported")
    if not 0.5 <= min_confidence <= 1.0:
        raise ValueError("min_confidence must be in [0.5, 1]")

    target = next((t for t in tracks if t.track_id == expected.object_id), None)
    if target is None:
        return EffectVerification(
            matched=False, verified=False, observed_pose=None,
            delta_m=None, divergence=None, confidence=0.0,
            fault_hypotheses=["f_perception"],
            reason="target_track_not_found",
        )

    if expected.class_name and getattr(target, "class_name", None) != expected.class_name:
        return EffectVerification(
            matched=False, verified=False, observed_pose=None,
            delta_m=None, divergence=None, confidence=0.0,
            fault_hypotheses=["f_perception"],
            reason="target_class_mismatch",
        )
    if (int(getattr(target, "misses", 0)) != 0
            or bool(getattr(target, "occluded_by_robot", False))):
        return EffectVerification(
            matched=True, verified=False, observed_pose=None,
            delta_m=None, divergence=None,
            confidence=float(target.confidence),
            fault_hypotheses=["f_perception", "stale_perception"],
            reason="target_not_observed_in_current_frame",
        )

    confidence = float(target.confidence)
    last_seen = float(target.last_seen)
    if not math.isfinite(confidence) or not 0.0 <= confidence <= 1.0:
        return EffectVerification(
            matched=True, verified=False, observed_pose=None,
            delta_m=None, divergence=None, confidence=0.0,
            fault_hypotheses=["f_perception"],
            reason="invalid_track_confidence",
        )
    if not math.isfinite(last_seen):
        return EffectVerification(
            matched=True, verified=False, observed_pose=None,
            delta_m=None, divergence=None, confidence=confidence,
            fault_hypotheses=["f_perception", "stale_perception"],
            reason="invalid_track_timestamp",
        )

    raw_age = float(now) - last_seen
    if raw_age < -future_tolerance_s:
        return EffectVerification(
            matched=True, verified=False, observed_pose=None,
            delta_m=None, divergence=None, confidence=confidence,
            fault_hypotheses=["f_perception", "stale_perception"],
            observation_age_s=raw_age,
            reason="future_dated_track",
        )
    age = max(0.0, raw_age)

    position = np.asarray(target.position, dtype=float)
    orientation = np.asarray(target.orientation, dtype=float)
    if position.shape != (3,) or not np.all(np.isfinite(position)):
        return EffectVerification(
            matched=True, verified=False, observed_pose=None,
            delta_m=None, divergence=None, confidence=confidence,
            fault_hypotheses=["f_perception"],
            observation_age_s=age,
            reason="invalid_track_position",
        )
    yaw = float(orientation[2]) if orientation.size >= 3 else 0.0
    if not math.isfinite(yaw):
        return EffectVerification(
            matched=True, verified=False, observed_pose=None,
            delta_m=None, divergence=None, confidence=confidence,
            fault_hypotheses=["f_perception"],
            observation_age_s=age,
            reason="invalid_track_orientation",
        )
    observed = tuple(float(v) for v in (*position, yaw))
    cov = np.array([1e-4, 1e-4, 2e-4, 1e-2])
    divergence = mahalanobis(expected.target_pose, observed, cov)

    if expected.predicate == "object_lifted":
        predicate_match = observed[2] >= expected.lift_height_m
        delta = float(np.linalg.norm(
            np.asarray(observed[:3]) - np.asarray(expected.target_pose[:3])))
        hypotheses = [] if predicate_match else ["f_miss", "f_slip"]
    elif expected.predicate == "object_at_pose":
        delta = float(np.linalg.norm(
            np.asarray(observed[:3]) - np.asarray(expected.target_pose[:3])))
        predicate_match = delta <= expected.tolerance_m
        hypotheses = [] if predicate_match else ["f_pose", "f_slip"]
    else:
        raise ValueError(f"unknown predicate {expected.predicate!r}")

    normalized_gripper_state = (
        gripper_state.lower() if isinstance(gripper_state, str) else None
    )
    gripper_ok = True
    if expected.require_gripper_holding:
        # A closed gripper is an honest state emitted by several adapters;
        # camera evidence independently confirms the object is lifted.
        gripper_ok = normalized_gripper_state in {"holding", "closed"}
    if expected.required_gripper_state is not None:
        gripper_ok = gripper_ok and (
            normalized_gripper_state == expected.required_gripper_state.lower()
        )
    reason = None
    if age > max_observation_age_s:
        reason = "stale_observation"
        hypotheses.append("stale_perception")
    elif confidence < min_confidence:
        reason = "track_confidence_below_threshold"
        hypotheses.append("f_perception")
    elif not predicate_match:
        reason = "expected_predicate_not_satisfied"
    elif not gripper_ok:
        reason = (
            "gripper_state_does_not_match_expected"
            if expected.required_gripper_state is not None
            else "gripper_does_not_report_holding"
        )
        hypotheses.append("f_miss")

    hypotheses = [h for h in hypotheses if h in FAULTS or h == "stale_perception"]
    verified = bool(predicate_match and confidence >= min_confidence
                    and age <= max_observation_age_s and gripper_ok)
    return EffectVerification(
        matched=True,
        verified=verified,
        observed_pose=observed,
        delta_m=delta,
        divergence=float(divergence),
        confidence=confidence,
        fault_hypotheses=hypotheses,
        observation_age_s=age,
        reason=reason,
    )
