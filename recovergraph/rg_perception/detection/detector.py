"""Detection contract and schema (platform spec §5.4).

Each detected object carries the spec's §5.4 schema: id, class, position,
orientation, dimensions, confidence, covariance, visibility and
last-seen time. This is the bridge into ``rg_core``'s ``ObjectEst`` and
the ROS 2 ``ObjectEstimate`` message (§5.4), extended where necessary.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass
class Detection:
    object_id: str
    class_name: str
    position: tuple              # (x, y, z) metres, robot frame
    orientation: tuple = (0.0, 0.0, 0.0)   # (roll, pitch, yaw) rad
    dimensions: tuple = (0.0, 0.0, 0.0)     # metres
    confidence: float = 1.0
    covariance: tuple = (1e-4, 1e-4, 2e-4, 1e-2)   # x, y, z, yaw diag
    visible: bool = True
    last_seen: float = 0.0                  # seconds

    def to_dict(self) -> dict:
        return {
            "object_id": self.object_id, "class": self.class_name,
            "position": list(self.position),
            "orientation": list(self.orientation),
            "dimensions": list(self.dimensions),
            "confidence": self.confidence,
            "covariance": list(self.covariance),
            "visible": self.visible, "last_seen": self.last_seen,
        }

    @staticmethod
    def from_dict(d: dict) -> Detection:
        return Detection(
            object_id=d["object_id"], class_name=d["class"],
            position=tuple(d["position"]),
            orientation=tuple(d.get("orientation", (0, 0, 0))),
            dimensions=tuple(d.get("dimensions", (0, 0, 0))),
            confidence=float(d.get("confidence", 1.0)),
            covariance=tuple(d.get("covariance", (1e-4, 1e-4, 2e-4, 1e-2))),
            visible=bool(d.get("visible", True)),
            last_seen=float(d.get("last_seen", 0.0)))


class Detector(ABC):
    """Baseline detector interface (§5.4).

    Implementations may use any technique but must NOT fabricate
    confidence or positions: a detection the pipeline cannot see is
    absent, not guessed.
    """

    @abstractmethod
    def detect(self, frame) -> list:
        """Return the detections for one captured frame (§5.4)."""
