"""rg_robot: hardware-agnostic robot abstraction layer (platform spec §4).

A new arm is integrated by implementing an adapter and supplying a robot
profile — never by modifying the task planner, perception pipeline or
recovery algorithms.

Subpackages:
  interfaces  Adapter contracts (robot, camera, gripper, controller links)
  registry    Adapter and robot registries
  profiles    Versioned robot profiles (§4.3)
  kinematics  URDF ingestion, forward/inverse kinematics (§4.4)
  trajectory  Trapezoidal profiles and joint trajectories (§7.4)
  gripper     Gripper models
  adapters    Simulation, ESP32, ROS 2 and vendor backends
"""
from .compatibility import (
    CompatibilityIssue,
    RobotCompatibilityReport,
    build_compatibility_report,
)
from .interfaces.robot_adapter import (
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
    positions_match_profile,
)

__all__ = [
    "CompatibilityIssue", "RobotCompatibilityReport", "build_compatibility_report",
    "AdapterError", "CommandAck", "CommandRejectedError", "GripperCommand",
    "JointReading", "NotConnectedError", "RobotAdapter", "RobotCapabilities",
    "RobotState", "StopMode", "TelemetrySample", "UnsupportedCapabilityError",
    "positions_match_profile",
]
