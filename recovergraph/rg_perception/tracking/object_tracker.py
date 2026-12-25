"""Object tracking (platform spec §5.5).

Object IDs must remain stable across frames where possible. Tracks carry
identity, position, orientation, visibility, velocity estimate,
confidence, last observation and occlusion status; the tracker exposes
tentative, confirmed and lost states (§5.5). An object occluded by the
arm must not be declared gone immediately.

Association uses global optimal assignment (§5.5) with a distance gate;
the identity manager keeps IDs stable across occlusion windows.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from ..detection.detector import Detection
from .assignment import solve_assignment
from .identity_manager import IdentityManager


class TrackState(str, Enum):
    TENTATIVE = "tentative"
    CONFIRMED = "confirmed"
    LOST = "lost"


@dataclass
class Track:
    track_id: str
    class_name: str
    state: TrackState = TrackState.TENTATIVE
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    orientation: np.ndarray = field(default_factory=lambda: np.zeros(3))
    dimensions: tuple = (0.0, 0.0, 0.0)
    covariance: np.ndarray = field(
        default_factory=lambda: np.array([1e-4, 1e-4, 2e-4, 1e-2]))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    confidence: float = 1.0
    hits: int = 0
    misses: int = 0
    last_seen: float = 0.0
    occluded_by_robot: bool = False

    def to_dict(self) -> dict:
        return {
            "track_id": self.track_id, "class": self.class_name,
            "state": self.state.value,
            "position": [float(x) for x in self.position],
            "orientation": [float(x) for x in self.orientation],
            "dimensions": list(self.dimensions),
            "covariance": [float(x) for x in self.covariance],
            "velocity": [float(x) for x in self.velocity],
            "confidence": self.confidence, "hits": self.hits,
            "misses": self.misses, "last_seen": self.last_seen,
        }


class ObjectTracker:
    """Multi-object tracker with tentative/confirmed/lost lifecycle.

    Parameters mirror the absorbed IRobots defaults: confirm after 2
    hits, lose after 5 missed frames, 3 cm association gate.
    """

    def __init__(self, confirm_hits: int = 2, max_misses: int = 5,
                 max_assoc_distance_m: float = 0.03):
        self.confirm_hits = confirm_hits
        self.max_misses = max_misses
        self.gate_m = max_assoc_distance_m
        self.tracks: list[Track] = []
        self._ids = IdentityManager()
        self._retired: dict[str, Track] = {}     # reuse IDs on reappearance

    # -- core API --------------------------------------------------------------- #
    def update(self, detections: list, timestamp: float) -> list:
        """Associate one frame's detections; returns all live tracks.

        Association costs are measured from the velocity-PREDICTED track
        position, so genuinely crossing objects keep their identities
        (§5.5) instead of swapping on whichever pair is momentarily
        closer. Distances are compared in the table plane.
        """
        live = [t for t in self.tracks if t.state != TrackState.LOST]
        if not detections:
            for t in live:
                self._miss(t, timestamp)
            self._promote_and_expire()
            return self.confirmed()
        if not live:
            for det in detections:
                self._start(det, timestamp)
            self._promote_and_expire()
            return self.confirmed()
        cost = np.full((len(live), len(detections)), np.inf)
        for i, track in enumerate(live):
            dt = max(0.0, timestamp - track.last_seen)
            predicted = track.position[:2] + track.velocity[:2] * dt
            for j, det in enumerate(detections):
                if track.class_name != det.class_name:
                    continue
                d = float(np.linalg.norm(
                    np.asarray(det.position[:2], float) - predicted))
                if d <= self.gate_m + float(np.linalg.norm(
                        track.velocity[:2])) * dt:
                    cost[i, j] = d
        matched_tracks = set()
        matched_dets = set()
        for i, j in solve_assignment(cost):
            self._update(live[i], detections[j], timestamp)
            matched_tracks.add(i)
            matched_dets.add(j)
        for i, track in enumerate(live):
            if i not in matched_tracks:
                self._miss(track, timestamp)
        for j, det in enumerate(detections):
            if j not in matched_dets:
                self._start(det, timestamp)
        self._promote_and_expire()
        return self.confirmed()

    def confirmed(self) -> list:
        return [t for t in self.tracks if t.state == TrackState.CONFIRMED]

    def find(self, track_id: str) -> Track | None:
        for t in self.tracks:
            if t.track_id == track_id:
                return t
        return None

    # -- internals ----------------------------------------------------------------- #
    def _start(self, det: Detection, timestamp: float) -> None:
        reused = self._retired.pop(det.object_id, None)
        if reused is not None:                    # reappeared after occlusion
            reused.state = TrackState.TENTATIVE
            reused.misses = 0
            reused.hits = 0                        # fresh evidence required
            track = reused
        else:
            track = Track(track_id=det.object_id, class_name=det.class_name)
            self.tracks.append(track)
        self._update(track, det, timestamp)

    def _update(self, track: Track, det: Detection, timestamp: float) -> None:
        pos = np.asarray(det.position, float)
        if track.last_seen > 0 and timestamp > track.last_seen:
            dt = timestamp - track.last_seen
            raw_v = (pos - track.position) / dt
            track.velocity = 0.5 * track.velocity + 0.5 * raw_v
        track.position = pos
        track.orientation = np.asarray(det.orientation, float)
        track.dimensions = tuple(det.dimensions)
        track.covariance = np.asarray(det.covariance, float).copy()
        track.confidence = float(det.confidence)
        track.hits += 1
        track.misses = 0
        track.last_seen = timestamp
        track.occluded_by_robot = False

    def _miss(self, track: Track, timestamp: float) -> None:
        track.misses += 1
        # Occlusion heuristics live in the perception service (§5.5); a
        # missed frame alone never marks an object gone.
        track.confidence = max(0.0, track.confidence - 0.1)

    def _promote_and_expire(self) -> None:
        for t in self.tracks:
            if t.state == TrackState.TENTATIVE and t.hits >= self.confirm_hits:
                t.state = TrackState.CONFIRMED
            elif t.misses > self.max_misses and t.state != TrackState.LOST:
                t.state = TrackState.LOST
                self._retired[t.track_id] = t
