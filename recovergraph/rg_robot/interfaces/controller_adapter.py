"""Controller-link contract for low-level device communication (§4.1, §6.3).

A ``LinkListener`` receives every inbound message from a controller link.
The ESP32 transport (``rg_robot.adapters.esp32.transport``) implements
this contract over USB serial and TCP; vendor adapters reuse it for their
own transports. Links are transport-only: they never interpret robot
semantics, they only carry framed, versioned messages.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable


class LinkListener(ABC):
    """Receiver of controller messages (telemetry, acks, faults)."""

    @abstractmethod
    def on_message(self, message: dict) -> None:
        """Called for every well-formed inbound message."""

    def on_link_lost(self, reason: str) -> None:
        """Called when the link fails; the default implementation ignores
        the event — real runtimes escalate to their fault handling (§6.4)."""


class ControllerLink(ABC):
    """Abstract framed link to a robot controller (§6.3).

    Implementations deliver newline-framed JSON messages (JSON Lines).
    They must be safe to close from any thread and must never block the
    safety supervisor.
    """

    @abstractmethod
    def connect(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...

    @abstractmethod
    def send(self, message: dict) -> None:
        """Serialize and transmit one message; raises on transport failure."""

    def subscribe(self, listener: Callable[[dict], None]) -> None:
        """Register an inbound-message callback (optional for links that
        support it)."""
        raise NotImplementedError("link does not support subscriptions")
