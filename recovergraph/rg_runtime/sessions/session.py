"""Device sessions (platform spec §12.1 robot session manager).

Tracks connection sessions between the application gateway and local
runtimes, with last-heartbeat expiry — the persistence mirror of the
session manager lives in the Prisma ``DeviceSession`` model (§13).
"""
from __future__ import annotations

import time
import uuid
from dataclasses import dataclass
from enum import Enum


class SessionState(str, Enum):
    PENDING = "pending"
    ONLINE = "online"
    EXPIRED = "expired"
    CLOSED = "closed"


@dataclass
class DeviceSession:
    session_id: str
    robot_id: str
    runtime_id: str
    state: SessionState = SessionState.PENDING
    last_heartbeat: float = 0.0
    created_at: float = 0.0

    def to_dict(self) -> dict:
        return {"session_id": self.session_id, "robot_id": self.robot_id,
                "runtime_id": self.runtime_id,
                "state": self.state.value,
                "last_heartbeat": self.last_heartbeat,
                "created_at": self.created_at}


class SessionManager:
    """Tracks device sessions and expires silent runtimes (§15.2)."""

    def __init__(self, heartbeat_timeout_s: float = 10.0):
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self._sessions: dict[str, DeviceSession] = {}

    def open(self, robot_id: str, runtime_id: str) -> DeviceSession:
        session = DeviceSession(
            session_id=f"rt-{uuid.uuid4().hex[:10]}", robot_id=robot_id,
            runtime_id=runtime_id, state=SessionState.ONLINE,
            last_heartbeat=time.time(), created_at=time.time())
        self._sessions[session.session_id] = session
        return session

    def heartbeat(self, session_id: str) -> None:
        session = self._sessions.get(session_id)
        if session is None:
            raise KeyError(f"unknown session {session_id!r}")
        session.last_heartbeat = time.time()
        session.state = SessionState.ONLINE

    def close(self, session_id: str) -> None:
        session = self._sessions.pop(session_id, None)
        if session is not None:
            session.state = SessionState.CLOSED

    def sweep(self) -> list:
        """Expire sessions whose runtime went silent (§15.2 independent
        health signals)."""
        now = time.time()
        expired = []
        for session_id, session in list(self._sessions.items()):
            if now - session.last_heartbeat > self.heartbeat_timeout_s:
                session.state = SessionState.EXPIRED
                expired.append(session)
                del self._sessions[session_id]
        return expired

    def get(self, session_id: str) -> DeviceSession | None:
        return self._sessions.get(session_id)

    def for_robot(self, robot_id: str) -> list:
        return [s for s in self._sessions.values() if s.robot_id == robot_id]
