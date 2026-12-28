"""Forward and inverse kinematics for generic serial chains (§4.4).

Provides FK over the URDF chain, a numerical (damped least-squares) IK
behind a common interface so ROS-compatible arms can swap in MoveIt 2
analytic solvers (§4.4), a finite-difference Jacobian and a conditioning
measure for singularity detection. Units are SI: metres and radians.

IK never returns NaN and always reports why it failed, so callers (the
motion planner and the safety supervisor) can treat unreachability as a
first-class outcome instead of an exception.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .urdf import UrdfChain, UrdfJoint


# --------------------------------------------------------------------------- #
# SE(3) helpers (pure numpy)
# --------------------------------------------------------------------------- #
def rpy_to_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis RPY -> rotation matrix R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def homogeneous(xyz=(0, 0, 0), rpy=(0, 0, 0)) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rpy_to_rotation(*rpy)
    T[:3, 3] = xyz
    return T


def _axis_rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    a = axis / max(np.linalg.norm(axis), 1e-12)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * (K @ K)


def rotation_log(R: np.ndarray) -> np.ndarray:
    """Rotation matrix -> axis-angle vector (rotation within pi radians)."""
    cos_t = (np.trace(R) - 1.0) / 2.0
    cos_t = max(-1.0, min(1.0, cos_t))
    theta = math.acos(cos_t)
    if theta < 1e-9:
        return np.zeros(3)
    if math.pi - theta < 1e-6:                      # near pi: use the symmetric part
        A = (R + np.eye(3)) / 2.0
        axis = np.sqrt(np.maximum(np.diag(A), 0.0))
        k = int(np.argmax(axis))
        if axis[k] > 1e-9:
            axis = A[:, k] / axis[k]
        axis = axis / max(np.linalg.norm(axis), 1e-12)
        return axis * theta
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return w * (theta / (2.0 * math.sin(theta)))


def joint_transform(joint: UrdfJoint, q: float) -> np.ndarray:
    """Origin transform composed with the joint motion for value ``q``."""
    T = homogeneous(joint.origin_xyz, joint.origin_rpy)
    if joint.type == "revolute" or joint.type == "continuous":
        R = _axis_rotation(np.asarray(joint.axis, float), q)
        M = np.eye(4)
        M[:3, :3] = R
        return T @ M
    if joint.type == "prismatic":
        a = np.asarray(joint.axis, float)
        a = a / max(np.linalg.norm(a), 1e-12)
        M = np.eye(4)
        M[:3, 3] = a * q
        return T @ M
    return T                                       # fixed


@dataclass
class IKResult:
    status: str                    # ok | unreachable | max_iterations | invalid_target
    q: np.ndarray
    position_error: float
    rotation_error: float
    iterations: int = 0

    @property
    def success(self) -> bool:
        return self.status == "ok"


class Kinematics:
    """Chain kinematics (§4.4). ``q`` orders follow the chain's movable
    joints, which must equal the profile's ``joint_order`` (§4.3)."""

    def __init__(self, chain: UrdfChain):
        self.chain = chain
        self.movable = chain.movable_joints

    # -- forward -------------------------------------------------------------- #
    def fk(self, q) -> np.ndarray:
        q = np.asarray(q, float)
        if q.shape != (len(self.movable),):
            raise ValueError(
                f"q must have {len(self.movable)} entries (chain joints: "
                f"{[j.name for j in self.movable]})")
        T = np.eye(4)
        i = 0
        for joint in self.chain.joints:
            if joint.movable:
                T = T @ joint_transform(joint, float(q[i]))
                i += 1
            else:
                T = T @ joint_transform(joint, 0.0)
        return T

    def link_transforms(self, q) -> dict[str, np.ndarray]:
        """World transforms for the base and each child link in the chain."""
        q = np.asarray(q, float)
        if q.shape != (len(self.movable),):
            raise ValueError(
                f"q must have {len(self.movable)} entries (chain joints: "
                f"{[j.name for j in self.movable]})")
        out: dict[str, np.ndarray] = {self.chain.base_link: np.eye(4)}
        T = np.eye(4)
        i = 0
        for joint in self.chain.joints:
            if joint.movable:
                T = T @ joint_transform(joint, float(q[i]))
                i += 1
            else:
                T = T @ joint_transform(joint, 0.0)
            out[joint.child] = T.copy()
        return out

    def link_positions(self, q) -> dict:
        """World position of every joint frame (for clearance checks, §8.2)."""
        transforms = self.link_transforms(q)
        return {
            joint.name: transforms[joint.child][:3, 3].copy()
            for joint in self.chain.joints
        }

    def ee_position(self, q) -> np.ndarray:
        return self.fk(q)[:3, 3]

    # -- jacobian ---------------------------------------------------------------- #
    def jacobian(self, q, eps: float = 1e-6) -> np.ndarray:
        """Geometric Jacobian (6, n) via central finite differences."""
        q = np.asarray(q, float)
        n = len(q)
        J = np.zeros((6, n))
        for i in range(n):
            dq = np.zeros(n)
            dq[i] = eps
            plus = self.fk(q + dq)
            minus = self.fk(q - dq)
            J[:3, i] = (plus[:3, 3] - minus[:3, 3]) / (2 * eps)
            J[3:, i] = (rotation_log(plus[:3, :3] @ minus[:3, :3].T)
                        ) / (2 * eps)
        return J

    def condition_number(self, q) -> float:
        """Singular-value conditioning of the Jacobian; large values flag
        proximity to singularities (§4.4)."""
        J = self.jacobian(q)
        s = np.linalg.svd(J, compute_uv=False)
        return float(s[0] / max(s[-1], 1e-12))

    # -- inverse --------------------------------------------------------------------- #
    def ik(self, target: np.ndarray, q0=None, damping: float = 0.02,
           max_iterations: int = 200, tol_pos: float = 1e-4,
           tol_rot: float = 1e-3, with_orientation: bool = True) -> IKResult:
        """Damped least-squares IK toward a 4x4 target pose.

        Joint limits from the URDF are enforced during iteration; the
        returned configuration is always finite. Unreachable targets
        return ``status="unreachable"`` with the closest attempt.
        ``with_orientation=False`` pursues position only (planar arms,
        yaw-free targets): the orientation error is removed from the
        least-squares system, not merely from the convergence test.
        """
        target = np.asarray(target, float)
        if target.shape != (4, 4):
            return IKResult("invalid_target",
                            np.zeros(len(self.movable)), math.inf, math.inf)
        lo = np.array([j.lower if j.lower is not None else -math.inf
                       for j in self.movable])
        hi = np.array([j.upper if j.upper is not None else math.inf
                       for j in self.movable])
        q = (np.clip(np.asarray(q0, float), lo, hi) if q0 is not None
             else np.clip(np.zeros(len(self.movable)), lo, hi))
        if not np.all(np.isfinite(q)):
            q = np.zeros(len(self.movable))
        lam2 = damping * damping
        for it in range(1, max_iterations + 1):
            T = self.fk(q)
            pos_err = target[:3, 3] - T[:3, 3]
            rot_err = rotation_log(target[:3, :3] @ T[:3, :3].T)
            if np.linalg.norm(pos_err) < tol_pos and (
                    not with_orientation or
                    np.linalg.norm(rot_err) < tol_rot):
                return IKResult("ok", q, float(np.linalg.norm(pos_err)),
                                float(np.linalg.norm(rot_err)), it - 1)
            if with_orientation:
                e = np.hstack([pos_err, rot_err])
                J = self.jacobian(q)
            else:
                e = pos_err
                J = self.jacobian(q)[:3, :]
            JT = J.T
            dq = JT @ np.linalg.solve(J @ JT + lam2 * np.eye(J.shape[0]), e)
            step = float(np.linalg.norm(dq))
            if step > 0.2:                        # trust region
                dq *= 0.2 / step
            q = np.clip(q + dq, lo, hi)
        T = self.fk(q)
        return IKResult(
            "unreachable" if (np.linalg.norm(target[:3, 3] - T[:3, 3])
                              < 10 * tol_pos) else "max_iterations",
            q, float(np.linalg.norm(target[:3, 3] - T[:3, 3])),
            float(np.linalg.norm(rotation_log(
                target[:3, :3] @ T[:3, :3].T))), max_iterations)

    def ik_position(self, target_position, q0=None, **kwargs) -> IKResult:
        """IK on position only (yaw-free targets; useful for planar arms)."""
        target = np.eye(4)
        target[:3, 3] = np.asarray(target_position, float)
        kwargs["with_orientation"] = False
        return self.ik(target, q0=q0, **kwargs)
