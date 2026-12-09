"""Gripper model (platform spec §4.3, §10.5).

The gripper model validates commanded widths and normalizes them for
transmission. It never invents measurements: force and width feedback are
only reported when the hardware provides them (§10.5).
"""
from __future__ import annotations

from dataclasses import dataclass

from ..interfaces.robot_adapter import GripperCommand
from ..profiles.robot_profile import GripperSpec


class GripperLimitError(ValueError):
    """Commanded width outside the validated gripper range."""


@dataclass
class GripperModel:
    spec: GripperSpec

    def validate_command(self, command: GripperCommand) -> None:
        if command.width is not None:
            w = command.width
            if not (self.spec.min_width <= w <= self.spec.max_width):
                raise GripperLimitError(
                    f"gripper width {w:.4f} m outside validated range "
                    f"[{self.spec.min_width:.4f}, {self.spec.max_width:.4f}] m")

    def normalized_width(self, width: float) -> float:
        """Map a width in metres to [0, 1] (0 closed, 1 fully open)."""
        span = self.spec.max_width - self.spec.min_width
        return max(0.0, min(1.0, (width - self.spec.min_width) / span)) \
            if span > 0 else 0.0

    def open_command(self) -> GripperCommand:
        return GripperCommand(width=self.spec.max_width)

    def close_command(self) -> GripperCommand:
        return GripperCommand(width=self.spec.min_width)
