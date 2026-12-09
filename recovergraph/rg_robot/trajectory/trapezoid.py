"""Single-axis trapezoidal / triangular velocity profiles (§7.4)."""
from __future__ import annotations

import math
from dataclasses import dataclass


class ProfileError(ValueError):
    """Invalid profile parameters (non-positive limits, unreachable)."""


@dataclass
class TrapezoidProfile:
    """Point-to-point single-joint profile.

    Produces a trapezoidal velocity profile when the distance allows
    reaching ``vmax``, and a triangular profile for short movements
    (§7.4). Acceleration is piecewise constant; jerk limits are a
    documented future extension.
    """

    q0: float
    q1: float
    vmax: float
    amax: float
    t_accel: float = 0.0
    t_flat: float = 0.0
    t_total: float = 0.0
    v_peak: float = 0.0

    @staticmethod
    def plan(q0: float, q1: float, vmax: float, amax: float,
             ) -> TrapezoidProfile:
        if vmax <= 0 or amax <= 0:
            raise ProfileError(
                f"vmax={vmax} and amax={amax} must be positive")
        if not all(math.isfinite(x) for x in (q0, q1, vmax, amax)):
            raise ProfileError("profile parameters must be finite")
        d = abs(q1 - q0)
        p = TrapezoidProfile(q0=q0, q1=q1, vmax=vmax, amax=amax)
        if d == 0.0:
            return p
        # Distance needed to accelerate vmax->0: vmax^2 / amax.
        if d >= vmax * vmax / amax:               # trapezoid
            p.v_peak = vmax
            p.t_accel = vmax / amax
            p.t_flat = d / vmax - p.t_accel
        else:                                     # triangular
            p.t_accel = math.sqrt(d / amax)
            p.v_peak = amax * p.t_accel
            p.t_flat = 0.0
        p.t_total = 2 * p.t_accel + p.t_flat
        return p

    def stretch(self, ratio: float) -> TrapezoidProfile:
        """Scale time by ``ratio`` (>= 1), reducing speed/acceleration
        accordingly — used to synchronize multi-joint motion so every
        joint finishes together (§7.4)."""
        if ratio < 1.0 or not math.isfinite(ratio):
            raise ProfileError(f"stretch ratio must be >= 1, got {ratio}")
        if self.t_total == 0.0:
            return self
        return TrapezoidProfile.plan(
            self.q0, self.q1, self.vmax / ratio, self.amax / (ratio * ratio))

    def position(self, t: float) -> float:
        if self.t_total == 0.0:
            return self.q1
        t = max(0.0, min(t, self.t_total))
        d = math.copysign(1.0, self.q1 - self.q0)
        ta, v = self.t_accel, self.v_peak
        if t <= ta:
            s = 0.5 * self.amax * t * t
        elif t <= ta + self.t_flat:
            s = 0.5 * self.amax * ta * ta + v * (t - ta)
        else:
            tb = t - ta - self.t_flat
            s = (0.5 * self.amax * ta * ta + v * self.t_flat
                 + v * tb - 0.5 * self.amax * tb * tb)
        return self.q0 + d * s

    def velocity(self, t: float) -> float:
        if self.t_total == 0.0:
            return 0.0
        t = max(0.0, min(t, self.t_total))
        d = math.copysign(1.0, self.q1 - self.q0)
        ta = self.t_accel
        if t <= ta:
            return d * self.amax * t
        if t <= ta + self.t_flat:
            return d * self.v_peak
        return d * max(0.0, self.v_peak - self.amax * (t - ta - self.t_flat))

    @property
    def duration(self) -> float:
        return self.t_total
