"""Vendor SDK driver contract.

Vendor packages implement this narrow interface. The RecoverGraph wrapper
validates profiles, capability manifests, measured state, limits and stop
semantics before proprietary commands can reach the SDK.
"""
from __future__ import annotations

from abc import ABC, abstractmethod

from ...interfaces.robot_adapter import (
    CommandAck,
    GripperCommand,
    RobotCapabilities,
    RobotState,
    StopMode,
    TelemetrySample,
)


class VendorSdkDriver(ABC):
    """Minimal vendor implementation contract; no task logic belongs here."""

    @abstractmethod
    def connect(self, profile) -> None: ...

    @abstractmethod
    def disconnect(self) -> None: ...

    @abstractmethod
    def get_capabilities(self) -> RobotCapabilities: ...

    @abstractmethod
    def get_robot_state(self) -> RobotState: ...

    @abstractmethod
    def move_to_joint_positions(self, positions: dict, duration_s: float) -> CommandAck: ...

    @abstractmethod
    def stop(self, mode: StopMode = StopMode.HOLD) -> None: ...

    def command_gripper(self, command: GripperCommand) -> CommandAck:
        raise NotImplementedError("vendor driver does not implement gripper control")

    def get_telemetry(self) -> TelemetrySample | None:
        return None
