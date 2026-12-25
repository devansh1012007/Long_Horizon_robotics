"""Marker-based workspace calibration (platform spec §5.3 step 3).

AprilTag/ArUco detection supplies the image/table-plane correspondences
consumed by the homography and extrinsics solvers. Detection requires
OpenCV's ArUco module (optional); the user must see detected markers
highlighted in the live feed during calibration (§5.3) — Robot Studio's
concern, not this module's.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import CalibrationError


@dataclass
class MarkerObservation:
    marker_id: int
    corners_px: np.ndarray       # (4, 2) image corners
    center_px: tuple
    world_xy: tuple | None = None  # known table-plane position, metres

    def to_dict(self) -> dict:
        return {"marker_id": self.marker_id,
                "corners_px": [[float(x) for x in c]
                               for c in self.corners_px],
                "center_px": list(self.center_px),
                "world_xy": (list(self.world_xy)
                             if self.world_xy else None)}


def detect_aruco(image: np.ndarray, dictionary: str = "DICT_4X4_50",
                 ) -> list:
    """Detect ArUco markers; returns ``MarkerObservation`` list (OpenCV
    optional at import time, required at call time)."""
    try:
        import cv2
        from cv2 import aruco
    except ImportError as exc:  # pragma: no cover - environment
        raise CalibrationError(
            "marker detection requires OpenCV with the ArUco module") \
            from exc
    dict_map = {name: getattr(aruco, name, None)
                for name in (dictionary,)}
    marker_dict = dict_map.get(dictionary)
    if marker_dict is None:
        raise CalibrationError(f"unknown ArUco dictionary {dictionary!r}")
    detector = aruco.ArucoDetector(marker_dict,
                                   aruco.DetectorParameters_create()
                                   if hasattr(aruco, "DetectorParameters_create")
                                   else None) \
        if hasattr(aruco, "ArucoDetector") else None
    gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
    if detector is not None:                  # OpenCV >= 4.7
        corners, ids, _ = detector.detectMarkers(gray)
    else:                                     # legacy API
        corners, ids, _ = aruco.detectMarkers(gray, marker_dict)
    out: list[MarkerObservation] = []
    if ids is None:
        return out
    for marker_id, quad in zip(np.ravel(ids), corners):
        quad = quad.reshape(-1, 2)
        out.append(MarkerObservation(
            marker_id=int(marker_id), corners_px=quad,
            center_px=(float(quad[:, 0].mean()), float(quad[:, 1].mean()))))
    return out


def correspondences(observations: list) -> tuple:
    """Split observations with known world positions into matched
    image/world point sets for the homography solver (§5.3 step 3)."""
    image_pts, world_pts = [], []
    for obs in observations:
        if obs.world_xy is None:
            continue
        image_pts.append(obs.center_px)
        world_pts.append(obs.world_xy)
    if len(image_pts) < 4:
        raise CalibrationError(
            f"only {len(image_pts)} markers with known positions; need >= 4")
    return np.asarray(image_pts), np.asarray(world_pts)
