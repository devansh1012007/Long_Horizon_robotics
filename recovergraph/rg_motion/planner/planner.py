"""Motion planner (platform spec §7.1, §7.4).

Bridges task-level actions to validated joint trajectories:

    select capability -> resolve target -> convert to robot coordinates ->
    IK -> joint trajectory generation -> validation (done by the runtime's
    independent safety supervisor, §8.3).

Cartesian commands are converted to joint trajectories before physical
execution (§7.4); a Cartesian target that cannot be reached is a
first-class planning failure, not an exception swallowed by the caller.
"""
from __future__ import annotations

import numpy as np
from rg_robot.kinematics.kinematics import IKResult, Kinematics
from rg_robot.profiles.robot_profile import RobotProfile
from rg_robot.trajectory.joint_trajectory import (
    JointLimits,
    JointTrajectory,
    plan_joint_trajectory,
)

DEFAULT_AMAX = 2.0        # rad/s^2 fallback until profiles carry per-joint amax
DEFAULT_VMAX = 0.5        # rad/s fallback when an actuator has no limit


class MotionPlanningError(RuntimeError):
    """Planning failed; ``ik`` carries the underlying IKResult when the
    failure came from inverse kinematics."""

    def __init__(self, message: str, ik: IKResult | None = None):
        super().__init__(message)
        self.ik = ik


class MotionPlanner:
    """Robot-specific planner built from a profile and optional kinematics."""

    def __init__(self, profile: RobotProfile,
                 kinematics: Kinematics | None = None):
        self.profile = profile
        self.kinematics = kinematics
        self.limits = self._limits_from_profile(profile)

    @staticmethod
    def _limits_from_profile(profile: RobotProfile) -> JointLimits:
        joints = profile.joint_order
        lower, upper, vmax, amax = [], [], [], []
        for j in joints:
            spec = profile.actuator(j)
            lower.append(spec.min_position if spec else -np.pi)
            upper.append(spec.max_position if spec else np.pi)
            v = (spec.max_velocity if spec and spec.max_velocity is not None
                 else (profile.safety.max_joint_velocity or DEFAULT_VMAX))
            vmax.append(v)
            amax.append(DEFAULT_AMAX)
        return JointLimits.from_lists(lower, upper, vmax, amax)

    # -- joint-space moves -------------------------------------------------------- #
    def plan_joint_move(self, q0, q1, dt: float = 0.02) -> JointTrajectory:
        """Synchronized bounded joint move (§7.4 trapezoidal profiles)."""
        names = self.profile.joint_order
        q0 = self._as_ordered_vector(q0, names)
        q1 = self._as_ordered_vector(q1, names)
        return plan_joint_trajectory(q0, q1, self.limits, names, dt=dt)

    # -- Cartesian moves ----------------------------------------------------------- #
    def plan_cartesian_move(self, q_current, target_position,
                            target_yaw: float | None = None,
                            dt: float = 0.02) -> JointTrajectory:
        """Cartesian target -> IK -> joint trajectory (§7.4).

        With ``target_yaw`` the full pose is pursued; without it the
        planner optimizes position only (planar arms). Unreachable or
        joint-limit-violating targets raise ``MotionPlanningError``.
        """
        if self.kinematics is None:
            raise MotionPlanningError(
                "profile carries no kinematic model; Cartesian moves need "
                "URDF kinematics (§4.4)")
        names = self.profile.joint_order
        q0 = self._as_ordered_vector(q_current, names)
        if target_yaw is None:
            result = self.kinematics.ik_position(target_position, q0=q0)
        else:
            from rg_robot.kinematics.kinematics import homogeneous
            target = homogeneous(target_position, (0.0, 0.0, target_yaw))
            result = self.kinematics.ik(target, q0=q0)
        if not result.success:
            raise MotionPlanningError(
                f"IK failed for target {np.asarray(target_position).tolist()}: "
                f"{result.status}", ik=result)
        return plan_joint_trajectory(q0, result.q, self.limits, names, dt=dt)

    # -- reachability ------------------------------------------------------------------ #
    def check_reachability(self, target_position) -> tuple[bool, IKResult | None]:
        if self.kinematics is None:
            return False, None
        result = self.kinematics.ik_position(target_position)
        return result.success, result

    # -- helpers --------------------------------------------------------------------------- #
    @staticmethod
    def _as_ordered_vector(q, joint_names: list) -> np.ndarray:
        if isinstance(q, dict):
            missing = [j for j in joint_names if j not in q]
            if missing:
                raise MotionPlanningError(
                    f"joint targets missing for {missing}")
            return np.array([float(q[j]) for j in joint_names])
        arr = np.asarray(q, float)
        if arr.shape != (len(joint_names),):
            raise MotionPlanningError(
                f"expected {len(joint_names)} joint values, got {arr.shape}")
        return arr
