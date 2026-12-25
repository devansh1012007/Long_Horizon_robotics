"""Gripper adapter contract (platform spec §4.1).

The gripper adapter is the device side of §7.2's ``open_gripper`` /
``close_gripper`` skills. Implementations must respect the gripper model
limits from the robot profile and must not report measurements the
hardware cannot provide (§10.5).
"""
from __future__ import annotations

from abc import ABC, abstractmethod

from .robot_adapter import GripperCommand, GripperReading


class GripperAdapter(ABC):
    """Device-level gripper control."""

    @abstractmethod
    def command(self, command: GripperCommand) -> None:
        """Send a gripper command. Implementations validate the target
        width against the profile's ``max_width`` before transmission."""

    @abstractmethod
    def get_state(self) -> GripperReading:
        """Last known gripper state; ``measured_*`` fields stay ``None``
        when the hardware provides no feedback."""
