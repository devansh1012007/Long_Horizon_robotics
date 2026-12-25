"""Lightweight ML detector placeholder (platform spec §5.4).

A small object-detection model (or an Ultralytics/YOLO-World wrapper)
plugs in here behind the same ``Detector`` interface. Deliberately not
bundled in v0.1: the deterministic baseline must remain sufficient
(§20 non-goals — no large ML model when a deterministic baseline
suffices), and AGPL-licensed model runtimes must stay off the critical
path (see the IRobots precedent in
docs/robotics/irobots-absorption-plan.md).
"""
from __future__ import annotations

from .detector import Detector


class ModelDetector(Detector):
    """Optional ML-backed detector — intentionally unimplemented in v0.1."""

    def __init__(self, model_path: str | None = None):
        self.model_path = model_path

    def detect(self, frame) -> list:
        raise NotImplementedError(
            "ML detector support is intentionally deferred (§20); use "
            "GeometricDetector as the baseline (§5.4)")
