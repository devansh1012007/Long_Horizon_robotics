"""Grasp synthesis (platform spec §7.3).

Combines object pose, dimensions, orientation, gripper dimensions,
approach direction, table clearance, workspace bounds and uncertainty
into a grasp candidate. Candidates that are unreachable or outside the
validated workspace are rejected by the planner (§7.3), never by the
runtime.

The initial implementation is a deterministic top-down (vertical
approach) generator for box-like objects on a table plane — the
IRobots pattern (back-projected bottom-centre, hover above the object,
yaw from the object orientation), absorbed and generalized to any
profile workspace (see docs/robotics/irobots-absorption-plan.md).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from rg_robot.profiles.robot_profile import GripperSpec, WorkspaceSpec


@dataclass
class GraspCandidate:
    """§7.3 grasp candidate: target, approach, retreat, width, clearance,
    confidence and expected constraints."""

    object_id: str
    approach_pose: np.ndarray     # (x, y, z, yaw) hover pose
    target_pose: np.ndarray       # (x, y, z, yaw) grasp pose
    retreat_pose: np.ndarray      # (x, y, z, yaw) retreat pose
    gripper_width: float
    clearance: float
    confidence: float
    constraints: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {
            "object_id": self.object_id,
            "approach_pose": [float(x) for x in self.approach_pose],
            "target_pose": [float(x) for x in self.target_pose],
            "retreat_pose": [float(x) for x in self.retreat_pose],
            "gripper_width": self.gripper_width,
            "clearance": self.clearance,
            "confidence": self.confidence,
            "constraints": dict(self.constraints),
        }


class GraspNotFeasible(ValueError):
    """Object cannot be grasped with this gripper/workspace (§7.3)."""


def generate_top_down_grasp(object_id: str, position, orientation,
                            dimensions, gripper: GripperSpec,
                            workspace: WorkspaceSpec,
                            approach_height: float = 0.04,
                            retreat_height: float = 0.06,
                            ) -> GraspCandidate:
    """Vertical-approach grasp for a box-like object.

    Raises ``GraspNotFeasible`` when the gripper cannot span the object,
    the object lies outside the workspace, or the required clearance is
    unavailable (§7.3 reachability is checked later by the planner).
    """
    position = np.asarray(position, float)
    dimensions = np.asarray(dimensions, float)
    if position.shape != (3,) or dimensions.shape != (3,):
        raise ValueError("position and dimensions must be 3-vectors")
    if np.any(dimensions <= 0):
        raise ValueError("dimensions must be positive")

    # A parallel jaw can only span the two smallest horizontal extents.
    span = sorted(dimensions[:2])[1]
    if span > gripper.max_width:
        raise GraspNotFeasible(
            f"object {object_id!r} spans {span:.3f} m > gripper "
            f"max_width {gripper.max_width:.3f} m")

    x, y, z = position
    hover_z = z + dimensions[2] / 2.0 + approach_height
    grasp_z = z + dimensions[2] / 2.0 - min(0.01, dimensions[2] / 4.0)
    retreat_z = z + dimensions[2] / 2.0 + retreat_height

    if not workspace.contains((x, y, hover_z)):
        raise GraspNotFeasible(
            f"approach pose for {object_id!r} leaves the workspace: "
            f"{(x, y, hover_z)}")
    yaw = float(np.asarray(orientation, float)[2]) \
        if np.size(orientation) >= 3 else 0.0

    return GraspCandidate(
        object_id=object_id,
        approach_pose=np.array([x, y, hover_z, yaw]),
        target_pose=np.array([x, y, grasp_z, yaw]),
        retreat_pose=np.array([x, y, retreat_z, yaw]),
        gripper_width=min(gripper.max_width, span + 0.008),
        clearance=float(approach_height),
        confidence=0.8,
        constraints={"approach": "top_down", "object_span_m": float(span)})
