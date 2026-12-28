"""Joint trajectories (platform spec §7.4).

A ``JointTrajectory`` is the only artifact allowed to reach the motion
executor (§7.1): it is time-parameterized, joint-space, sampled for
safety inspection across the complete path (§8.2) and executed as
bounded segments (§7.5).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from numbers import Real

import numpy as np

from .trapezoid import TrapezoidProfile


class TrajectoryError(ValueError):
    """Malformed or non-executable trajectory."""


@dataclass
class TrajectoryPoint:
    t: float
    positions: np.ndarray
    velocities: np.ndarray | None = None


@dataclass
class JointLimits:
    """Per-joint motion limits in radians / rad/s (§4.3)."""

    lower: np.ndarray
    upper: np.ndarray
    vmax: np.ndarray
    amax: np.ndarray

    @staticmethod
    def from_lists(lower, upper, vmax, amax) -> JointLimits:
        return JointLimits(lower=np.asarray(lower, float),
                           upper=np.asarray(upper, float),
                           vmax=np.asarray(vmax, float),
                           amax=np.asarray(amax, float))


class JointTrajectory:
    """Sampled joint-space trajectory with a fixed joint order."""

    def __init__(self, joint_names: list, times, positions,
                 velocities=None):
        def numeric_array(values, label: str) -> np.ndarray:
            try:
                raw = np.asarray(values, dtype=object)
            except (TypeError, ValueError) as exc:
                raise TrajectoryError(f"{label} must be a rectangular numeric array") from exc
            if any(
                isinstance(value, (bool, np.bool_)) or not isinstance(value, Real)
                for value in raw.flat
            ):
                raise TrajectoryError(
                    f"{label} must contain only real numeric values (booleans and strings are invalid)"
                )
            try:
                result = np.asarray(raw, dtype=float)
            except (TypeError, ValueError, OverflowError) as exc:
                raise TrajectoryError(f"{label} must contain real numeric values") from exc
            if not np.all(np.isfinite(result)):
                raise TrajectoryError(f"{label} must contain only finite values")
            return result

        if (
            not isinstance(joint_names, (list, tuple))
            or not joint_names
            or any(not isinstance(name, str) or not name.strip() for name in joint_names)
            or len(set(joint_names)) != len(joint_names)
        ):
            raise TrajectoryError("joint_names must be unique, non-empty strings")
        times = numeric_array(times, "times")
        positions = numeric_array(positions, "positions")
        if times.ndim != 1:
            raise TrajectoryError("times must be a one-dimensional array")
        if positions.ndim != 2 or positions.shape[0] != len(times):
            raise TrajectoryError(
                "positions must be (T, n) matching times length")
        if len(times) == 0:
            raise TrajectoryError("trajectory is empty")
        if positions.shape[1] != len(joint_names):
            raise TrajectoryError(
                f"expected {len(joint_names)} joints, got "
                f"{positions.shape[1]}")
        if np.any(times < 0):
            raise TrajectoryError("times must be non-negative")
        if len(times) > 1 and np.any(np.diff(times) <= 0):
            raise TrajectoryError("times must be strictly increasing")
        if velocities is None:
            velocity_array = None
        else:
            velocity_array = numeric_array(velocities, "velocities")
            if velocity_array.shape != positions.shape:
                raise TrajectoryError("velocities must match the positions shape")
        self.joint_names = list(joint_names)
        self.times = times
        self.positions = positions
        self.velocities = velocity_array

    # -- queries -------------------------------------------------------------- #
    @property
    def duration(self) -> float:
        return float(self.times[-1] - self.times[0])

    def sample(self, t: float) -> np.ndarray:
        """Linear interpolation; clamps outside the time range."""
        if t <= self.times[0]:
            return self.positions[0].copy()
        if t >= self.times[-1]:
            return self.positions[-1].copy()
        i = int(np.searchsorted(self.times, t))
        t0, t1 = self.times[i - 1], self.times[i]
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return (1 - a) * self.positions[i - 1] + a * self.positions[i]

    def waypoints(self) -> list:
        """(t, positions) pairs — the sampling consumed by the rg_core
        safety supervisor's ``check_trajectory`` and the articulated
        supervisor (§8.2)."""
        return [(float(t), self.positions[k])
                for k, t in enumerate(self.times)]

    def max_velocity(self) -> np.ndarray:
        if self.velocities is not None:
            return np.max(np.abs(self.velocities), axis=0)
        steps = np.diff(self.positions, axis=0)
        dts = np.diff(self.times)
        dts[dts == 0] = 1e-9
        v = np.abs(steps) / dts[:, None]
        return v.max(axis=0) if len(v) else np.zeros(self.positions.shape[1])

    def to_dict(self) -> dict:
        return {
            "joint_names": list(self.joint_names),
            "times": [float(t) for t in self.times],
            "positions": [[float(x) for x in row]
                          for row in self.positions],
        }


def plan_joint_trajectory(q0, q1, limits: JointLimits,
                          joint_names: list | None = None,
                          dt: float = 0.02,
                          ) -> JointTrajectory:
    """Synchronized point-to-point trajectory (§7.4).

    Each joint plans an independent trapezoid; the slowest joint sets the
    duration and every other profile is stretched so all joints finish
    together. The returned trajectory respects position, velocity and
    acceleration limits by construction.
    """
    q0 = np.asarray(q0, float)
    q1 = np.asarray(q1, float)
    if q0.shape != q1.shape:
        raise TrajectoryError("q0 and q1 must have the same shape")
    if q0.ndim != 1:
        raise TrajectoryError("q0/q1 must be vectors")
    if not (np.all(np.isfinite(q0)) and np.all(np.isfinite(q1))):
        raise TrajectoryError("q0/q1 must be finite")
    if np.any(q0 < limits.lower) or np.any(q0 > limits.upper):
        raise TrajectoryError("q0 violates joint limits")
    if np.any(q1 < limits.lower) or np.any(q1 > limits.upper):
        raise TrajectoryError("q1 violates joint limits")
    profiles = [TrapezoidProfile.plan(float(q0[i]), float(q1[i]),
                                      float(limits.vmax[i]),
                                      float(limits.amax[i]))
                for i in range(len(q0))]
    t_total = max((p.duration for p in profiles), default=0.0)
    if t_total <= 0:
        return JointTrajectory(joint_names or [f"j{i}" for i in range(len(q0))],
                               [0.0], [q0.tolist()])
    profiles = [p if p.duration == 0 else p.stretch(t_total / p.duration)
                for p in profiles]
    steps = max(2, math.ceil(t_total / max(dt, 1e-3)) + 1)
    times = np.linspace(0.0, t_total, steps)
    positions = np.array([[p.position(float(t)) for p in profiles]
                          for t in times])
    velocities = np.array([[p.velocity(float(t)) for p in profiles]
                            for t in times])
    names = joint_names or [f"j{i}" for i in range(len(q0))]
    return JointTrajectory(names, times, positions, velocities)
