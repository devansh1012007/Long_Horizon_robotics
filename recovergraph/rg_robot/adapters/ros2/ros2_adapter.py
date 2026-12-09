"""ROS 2 adapter stub (platform spec §4.1, Milestone 6).

A ROS 2 / ros2_control adapter is the second compatibility target after
the reference ESP32 arm (§22: "A ROS 2-compatible arm should be the next
compatibility target"). The contract below pins the integration surface:
the adapter must bridge ``rg_msgs`` topics/services to the standard
``RobotAdapter`` interface so the RecoverGraph task and recovery pipeline
stays robot-agnostic.

The implementation is intentionally deferred: it belongs to Milestone 6
(generalized robot compatibility) and must be built against a real
ROS 2 / ros2_control arm. This stub fails loudly rather than pretending
to work (§4.1: adapters must explicitly declare unsupported operations).
"""
from __future__ import annotations

from ...interfaces.robot_adapter import (
    NotConnectedError,
    RobotAdapter,
    RobotCapabilities,
    RobotState,
)
from ...profiles.robot_profile import RobotProfile


class Ros2Adapter(RobotAdapter):
    """Placeholder for the ros2_control adapter (Milestone 6)."""

    adapter_name = "ros2"
    environment = "hardware"

    def connect(self, profile: RobotProfile) -> None:
        raise NotImplementedError(
            "the ROS 2 / ros2_control adapter is planned for Milestone 6; "
            "see docs/robotics/irobots-absorption-plan.md and ADR-007")

    def disconnect(self) -> None:
        raise NotImplementedError("ROS 2 adapter is not implemented yet")

    def get_capabilities(self) -> RobotCapabilities:
        raise NotConnectedError("ROS 2 adapter is not implemented yet")

    def get_robot_state(self) -> RobotState:
        raise NotConnectedError("ROS 2 adapter is not implemented yet")
