"""Robot registry (platform spec §12.1 device registry, §10.4).

Tracks registered robots and their profiles. A registered robot is a known
device with a versioned profile; a connected robot additionally holds a
live adapter session. The two states are deliberately distinct in the UI
and in this registry (§10.4).
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from enum import Enum

from ..interfaces.robot_adapter import AdapterError, RobotAdapter
from ..profiles.robot_profile import RobotProfile


class ConnectionStates(str, Enum):
    REGISTERED = "registered"    # known profile, no live session
    CONNECTED = "connected"      # live adapter session
    FAULTED = "faulted"          # session ended in a fault


@dataclass
class RobotRegistration:
    profile: RobotProfile
    state: ConnectionStates = ConnectionStates.REGISTERED
    last_connected_at: float | None = None
    last_fault: str | None = None
    adapter: RobotAdapter | None = None    # live session, not serialized

    def to_dict(self) -> dict:
        return {
            "robot_id": self.profile.robot.id,
            "name": self.profile.robot.name,
            "adapter": self.profile.robot.adapter,
            "state": self.state.value,
            "version": self.profile.version,
            "calibration_version": self.profile.calibration_version,
            "last_connected_at": self.last_connected_at,
            "last_fault": self.last_fault,
        }


class RobotRegistry:
    """In-process registry; the persistent mirror lives in the device
    registry service (§12.1) backed by the Prisma models (§13)."""

    def __init__(self) -> None:
        self._robots: dict[str, RobotRegistration] = {}

    # -- registration ---------------------------------------------------------- #
    def register(self, profile: RobotProfile) -> RobotRegistration:
        rid = profile.robot.id
        if rid in self._robots:
            raise ValueError(f"robot {rid!r} already registered")
        reg = RobotRegistration(profile=profile)
        self._robots[rid] = reg
        return reg

    def unregister(self, robot_id: str) -> None:
        reg = self._robots.pop(robot_id, None)
        if reg is not None and reg.adapter is not None:
            reg.adapter.disconnect()

    def get(self, robot_id: str) -> RobotRegistration:
        try:
            return self._robots[robot_id]
        except KeyError:
            raise KeyError(f"robot {robot_id!r} is not registered") from None

    def list(self) -> list[RobotRegistration]:
        return list(self._robots.values())

    # -- connection lifecycle ------------------------------------------------------ #
    def connect(self, robot_id: str, adapter: RobotAdapter) -> None:
        reg = self.get(robot_id)
        if reg.state == ConnectionStates.CONNECTED:
            raise AdapterError(f"robot {robot_id!r} is already connected")
        adapter.connect(reg.profile)
        reg.adapter = adapter
        reg.state = ConnectionStates.CONNECTED
        reg.last_connected_at = time.time()

    def disconnect(self, robot_id: str, fault: str | None = None) -> None:
        reg = self.get(robot_id)
        if reg.adapter is not None:
            reg.adapter.disconnect()
            reg.adapter = None
        reg.state = ConnectionStates.FAULTED if fault else \
            ConnectionStates.REGISTERED
        reg.last_fault = fault

    def connected(self) -> list[RobotRegistration]:
        return [r for r in self._robots.values()
                if r.state == ConnectionStates.CONNECTED]
