"""Kinematics layer (§4.4): URDF ingestion, FK and a common IK interface."""
from .collision import (
    SelfCollisionPair,
    SelfCollisionResult,
    inspect_self_collision,
    sampled_trajectory_waypoints,
)
from .kinematics import IKResult, Kinematics, homogeneous, rotation_log, rpy_to_rotation
from .urdf import (
    UrdfChain, UrdfCollision, UrdfError, UrdfJoint, build_chain, load_chain,
    parse_urdf,
)

__all__ = [
    "IKResult", "Kinematics", "SelfCollisionPair", "SelfCollisionResult",
    "UrdfChain", "UrdfCollision", "UrdfError", "UrdfJoint",
    "build_chain", "homogeneous", "inspect_self_collision", "load_chain",
    "parse_urdf", "sampled_trajectory_waypoints",
    "rotation_log", "rpy_to_rotation",
]
