"""Versioned robot profiles (§4.3)."""
from .robot_profile import (
    ActuatorSpec,
    CommunicationSpec,
    GripperSpec,
    KinematicsSpec,
    RobotIdentity,
    RobotProfile,
    RobotProfileError,
    SafetySpec,
    WorkspaceSpec,
)

__all__ = [
    "ActuatorSpec", "CommunicationSpec", "GripperSpec", "KinematicsSpec",
    "RobotIdentity", "RobotProfile", "RobotProfileError", "SafetySpec",
    "WorkspaceSpec",
]
