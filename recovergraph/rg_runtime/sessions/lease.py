"""Operator control lease (platform spec §11.2).

Only one active operator holds the control lease for a robot (§11.2).
If the lease expires, the local runtime stops accepting new manual motion
requests. Other users may observe the robot, camera and event feed
without acquiring control.
"""
from __future__ import annotations

import time
import uuid
from dataclasses import dataclass


class LeaseError(RuntimeError):
    """Lease acquisition or renewal failed."""


@dataclass
class ControlLease:
    user_id: str
    robot_id: str
    session_id: str
    mode: str = "manual"                  # manual | autonomous (§11.2)
    granted_at: float = 0.0
    expires_at: float = 0.0
    last_heartbeat: float = 0.0

    def to_dict(self) -> dict:
        return {"user_id": self.user_id, "robot_id": self.robot_id,
                "session_id": self.session_id, "mode": self.mode,
                "granted_at": self.granted_at, "expires_at": self.expires_at,
                "last_heartbeat": self.last_heartbeat}


class LeaseManager:
    """Single-holder control leases per robot (§11.2)."""

    def __init__(self, default_ttl_s: float = 15.0):
        self.default_ttl_s = default_ttl_s
        self._leases: dict[str, ControlLease] = {}   # robot_id -> lease

    def acquire(self, robot_id: str, user_id: str, session_id: str = "",
                mode: str = "manual", ttl_s: float | None = None) -> ControlLease:
        existing = self.active(robot_id)
        if existing is not None:
            raise LeaseError(
                f"robot {robot_id!r} is controlled by "
                f"{existing.user_id!r} until {existing.expires_at:.1f} "
                "(§11.2 single-operator lease)")
        lease = ControlLease(
            user_id=user_id, robot_id=robot_id,
            session_id=session_id or f"sess-{uuid.uuid4().hex[:8]}",
            mode=mode, granted_at=time.time())
        lease.expires_at = lease.granted_at + (ttl_s or self.default_ttl_s)
        lease.last_heartbeat = lease.granted_at
        self._leases[robot_id] = lease
        return lease

    def renew(self, lease: ControlLease, ttl_s: float | None = None) -> None:
        current = self._leases.get(lease.robot_id)
        if current is None or current is not lease:
            raise LeaseError("lease is no longer the active one")
        if not self.is_valid(lease):
            raise LeaseError("lease expired; re-acquire control")
        now = time.time()
        lease.last_heartbeat = now
        lease.expires_at = now + (ttl_s or self.default_ttl_s)

    def release(self, lease: ControlLease) -> None:
        if self._leases.get(lease.robot_id) is lease:
            del self._leases[lease.robot_id]

    def active(self, robot_id: str) -> ControlLease | None:
        lease = self._leases.get(robot_id)
        if lease is None:
            return None
        if not self.is_valid(lease):            # lazy expiry
            del self._leases[robot_id]
            return None
        return lease

    @staticmethod
    def is_valid(lease: ControlLease, now: float | None = None) -> bool:
        return (now or time.time()) <= lease.expires_at
