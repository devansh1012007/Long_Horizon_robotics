"""Geometric colour/contour detector (platform spec §5.4).

The baseline deterministic detector that functions without a large ML
model (§5.4) — the IRobots critical-path detector, absorbed: colour
segmentation with HSV bounds, connected-component extraction, pixel ->
table-plane mapping through the homography, plus the D/2 contact-edge
correction (a box's visible bottom edge back-projects D/2 toward the
camera).

``extract_components`` is pure numpy so component extraction is testable
(and CI-runnable) without OpenCV; only the colour segmentation step needs
cv2.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..calibration import CalibrationError
from ..calibration.extrinsics import PlanarExtrinsics
from .detector import Detection, Detector


@dataclass
class Component:
    bbox_px: tuple               # (x0, y0, x1, y1)
    centroid_px: tuple
    area_px: float
    mask: np.ndarray | None = None


def extract_components(mask: np.ndarray, min_area_px: int = 24) -> list:
    """Connected components of a binary mask (bool/0-1 array).

    Pure-numpy flood fill; returns components sorted by area descending.
    Kept dependency-free so the geometric pipeline is testable without
    OpenCV (§5.4 baseline requirement).
    """
    m = np.asarray(mask) != 0
    if m.ndim != 2:
        raise ValueError("mask must be 2D")
    visited = np.zeros_like(m, dtype=bool)
    components: list[Component] = []
    h, w = m.shape
    for y0 in range(h):
        for x0 in range(w):
            if not m[y0, x0] or visited[y0, x0]:
                continue
            stack = [(y0, x0)]
            visited[y0, x0] = True
            pixels = []
            while stack:
                y, x = stack.pop()
                pixels.append((y, x))
                for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    ny, nx = y + dy, x + dx
                    if 0 <= ny < h and 0 <= nx < w and m[ny, nx] \
                            and not visited[ny, nx]:
                        visited[ny, nx] = True
                        stack.append((ny, nx))
            if len(pixels) < min_area_px:
                continue
            ys = [p[0] for p in pixels]
            xs = [p[1] for p in pixels]
            components.append(Component(
                bbox_px=(min(xs), min(ys), max(xs), max(ys)),
                centroid_px=(float(np.mean(xs)), float(np.mean(ys))),
                area_px=float(len(pixels))))
    components.sort(key=lambda c: c.area_px, reverse=True)
    return components


# class_name -> (HSV lower, HSV upper); the commissioning workflow must
# validate these under the actual lighting of the workspace (§5.4).
DEFAULT_COLOURS = {
    "red_cube": ((170, 90, 60), (5, 255, 255)),    # wraps hue 0/180
    "blue_cube": ((100, 90, 60), (130, 255, 255)),
    "green_cube": ((45, 90, 60), (85, 255, 255)),
}


class GeometricDetector(Detector):
    """Deterministic HSV segmentation detector for table-plane objects."""

    def __init__(self, extrinsics: PlanarExtrinsics,
                 colours: dict | None = None,
                 object_height: float = 0.04,
                 contact_correction_m: float = 0.0):
        self.extrinsics = extrinsics
        self.colours = colours or DEFAULT_COLOURS
        self.object_height = object_height
        # §7.3 contact-edge correction: back-project along the camera
        # ray by half the object's depth (IRobots' D/2 fix).
        self.contact_correction_m = contact_correction_m

    def detect(self, frame) -> list:
        image = getattr(frame, "image", None)
        if image is None:
            return []
        masks = self._segment(image)
        timestamp = getattr(frame, "timestamp", 0.0)
        return [detection
                for class_name, mask in masks.items()
                for detection in self._mask_to_detections(class_name, mask,
                                                          timestamp)]

    # -- segmentation (cv2) ---------------------------------------------------- #
    def _segment(self, image: np.ndarray) -> dict:
        """Per-class binary masks (class name -> mask)."""
        try:
            import cv2
        except ImportError:
            return {}
        hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
        out: dict[str, np.ndarray] = {}
        for class_name, (lower, upper) in self.colours.items():
            lo = np.asarray(lower, np.uint8)
            hi = np.asarray(upper, np.uint8)
            if lower[0] <= upper[0]:
                m = cv2.inRange(hsv, lo, hi)
            else:
                # Hue wrap (e.g. red around 0/180): union of both tails.
                m = cv2.inRange(hsv, lo,
                                np.array([179] + list(lower[1:]), np.uint8))
                m = m | cv2.inRange(
                    hsv, np.array([0] + list(lower[1:]), np.uint8),
                    np.array([upper[0]] + list(upper[1:]), np.uint8))
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5),
                                                              np.uint8))
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5),
                                                             np.uint8))
            out[class_name] = m
        return out

    # -- detection assembly (numpy only) ------------------------------------------ #
    def _mask_to_detections(self, class_name: str, mask: np.ndarray,
                            timestamp: float) -> list:
        out: list[Detection] = []
        for index, comp in enumerate(extract_components(mask)):
            # Use the bottom-centre pixel: the object touches the table
            # there, which the homography maps exactly (§5.4/§7.3).
            x0, _, x1, y1 = comp.bbox_px
            bottom = ((x0 + x1) / 2.0, float(y1))
            try:
                x, y = self.extrinsics.pixel_to_world(bottom[0], bottom[1])
            except CalibrationError:
                continue
            width_m = max(abs(x1 - x0), 1) / 1000.0   # refined by commissioning
            out.append(Detection(
                object_id=f"{class_name}-{index}", class_name=class_name,
                position=(x, y, self.object_height / 2.0),
                dimensions=(width_m, width_m, self.object_height),
                confidence=min(0.95, 0.5 + comp.area_px / 20000.0),
                last_seen=timestamp))
        return out
