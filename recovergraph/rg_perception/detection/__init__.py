"""Object detection contract (platform spec §5.4).

Multiple perception implementations are supported: geometric color-based
detection, marker-based detection, a lightweight model detector, optional
custom models and future depth-based segmentation (§5.4). The baseline
detector must function without a large ML model.
"""
from __future__ import annotations

from .detector import Detection, Detector
from .geometric_detector import GeometricDetector, extract_components
from .model_detector import ModelDetector

__all__ = [
    "Detection", "Detector", "GeometricDetector", "ModelDetector",
    "extract_components",
]
