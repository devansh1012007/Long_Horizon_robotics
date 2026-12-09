"""Adapter contracts for the robotics platform (spec §4.1)."""
from .camera_adapter import CameraAdapter
from .controller_adapter import ControllerLink, LinkListener
from .gripper_adapter import GripperAdapter
from .robot_adapter import (
    AdapterError,
    CommandAck,
    CommandRejectedError,
    GripperCommand,
    JointReading,
    NotConnectedError,
    RobotAdapter,
    RobotCapabilities,
    RobotState,
    StopMode,
    TelemetrySample,
    UnsupportedCapabilityError,
)

__all__ = [
    "AdapterError", "CameraAdapter", "CommandAck", "CommandRejectedError",
    "ControllerLink", "GripperAdapter", "GripperCommand", "JointReading",
    "LinkListener", "NotConnectedError", "RobotAdapter", "RobotCapabilities",
    "RobotState", "StopMode", "TelemetrySample", "UnsupportedCapabilityError",
]
