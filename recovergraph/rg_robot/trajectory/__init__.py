"""Trajectory generation (§7.4)."""
from .joint_trajectory import (
    JointLimits,
    JointTrajectory,
    TrajectoryError,
    TrajectoryPoint,
    plan_joint_trajectory,
)
from .trapezoid import ProfileError, TrapezoidProfile

__all__ = [
    "JointLimits", "JointTrajectory", "ProfileError", "TrajectoryError",
    "TrajectoryPoint", "TrapezoidProfile", "plan_joint_trajectory",
]
