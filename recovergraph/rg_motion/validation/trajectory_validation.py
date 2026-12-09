"""Motion-level trajectory validation (platform spec §7.4, §8.2).

Structural and limit checks over the complete sampled path — not only
its endpoint (§8.2). The independent runtime supervisor
(``rg_runtime.safety``) composes these checks with scene freshness,
calibration-version and hardware-fault checks before any motion reaches
an adapter (§8.3).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from rg_robot.kinematics.kinematics import Kinematics
from rg_robot.profiles.robot_profile import RobotProfile
from rg_robot.trajectory.joint_trajectory import JointTrajectory


@dataclass
class Violation:
    check: str                 # e.g. joint_limit_violation
    detail: str
    joint: str | None = None
    sample_t: float | None = None

    def to_dict(self) -> dict:
        return {"check": self.check, "detail": self.detail,
                "joint": self.joint, "sample_t": self.sample_t}


def validate_trajectory(profile: RobotProfile, trajectory: JointTrajectory,
                        kinematics: Kinematics | None = None) -> list:
    """Validate a planned trajectory against the profile.

    Checks (§8.2 subset owned by the motion layer):
      * joint ordering matches the profile;
      * finite samples (guaranteed by construction, re-asserted);
      * joint position limits at every sample;
      * velocity limits;
      * tool-centre-point workspace bounds across the path (needs
        kinematics — when the profile has no model the check reports a
        ``model_unavailable`` violation instead of silently passing).
    """
    violations: list[Violation] = []
    if trajectory.joint_names != profile.joint_order:
        violations.append(Violation(
            "joint_order_mismatch",
            f"trajectory order {trajectory.joint_names} != profile order "
            f"{profile.joint_order}"))
        return violations

    for k, t in enumerate(trajectory.times):
        q = trajectory.positions[k]
        if not np.all(np.isfinite(q)):
            violations.append(Violation(
                "non_finite_value", f"sample at t={t:.3f}", sample_t=float(t)))
            return violations
        for i, joint in enumerate(profile.joint_order):
            spec = profile.actuator(joint)
            if spec is None:
                continue
            if not spec.contains(float(q[i])):
                violations.append(Violation(
                    "joint_limit_violation",
                    f"target {q[i]:.3f} outside "
                    f"[{spec.min_position:.3f}, {spec.max_position:.3f}]",
                    joint=joint, sample_t=float(t)))
                return violations

    v_max = trajectory.max_velocity()
    for i, joint in enumerate(profile.joint_order):
        spec = profile.actuator(joint)
        limit = spec.max_velocity if spec and spec.max_velocity is not None \
            else profile.safety.max_joint_velocity
        if limit is not None and float(v_max[i]) > float(limit) * 1.001:
            violations.append(Violation(
                "velocity_limit_violation",
                f"{v_max[i]:.3f} rad/s > {limit:.3f} rad/s",
                joint=joint))
    if violations:
        return violations

    if kinematics is None:
        violations.append(Violation(
            "model_unavailable",
            "no kinematic model provided; TCP workspace check not "
            "evaluated (§8.2)"))
        return violations

    for t, q in trajectory.waypoints():
        tcp = kinematics.ee_position(q)
        if not profile.workspace.contains(tcp):
            violations.append(Violation(
                "workspace_bounds",
                f"TCP at ({tcp[0]:.3f}, {tcp[1]:.3f}, {tcp[2]:.3f}) leaves "
                "workspace bounds", sample_t=float(t)))
            break
    return violations
