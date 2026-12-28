"""Versioned robot profiles (§4.3)."""
from .robot_profile import (
    ActuatorSpec,
    CommunicationSpec,
    CoordinateConventionSpec,
    GripperSpec,
    KinematicsSpec,
    RobotIdentity,
    RobotProfile,
    RobotProfileError,
    SafetySpec,
    WorkspaceSpec,
)

__all__ = [
    "ActuatorSpec", "CommunicationSpec", "CoordinateConventionSpec", "GripperSpec", "KinematicsSpec",
    "RobotIdentity", "RobotProfile", "RobotProfileError", "SafetySpec",
    "WorkspaceSpec",
]
