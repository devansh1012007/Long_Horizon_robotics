"""Durable camera-observation persistence (platform spec §5.6, Milestone 3).

Frames and their derived detections/tracks/estimates are saved together.
Each record is written to a temporary directory and atomically published so
a partial capture cannot masquerade as a complete physical observation.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import tempfile
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .cameras.camera_source import CameraFrame, FrameHealth


class ObservationStoreError(ValueError):
    """An observation record is invalid, incomplete or corrupt."""


@dataclass(frozen=True)
class ObservationRecord:
    record_id: str
    camera_id: str
    saved_at: float
    directory: Path
    metadata: dict


class CameraObservationStore:
    """Filesystem-backed append-only observation archive for offline robots."""

    def __init__(self, root: str | Path):
        self.root = Path(root).expanduser()

    @staticmethod
    def _camera_key(camera_id: str) -> str:
        if not isinstance(camera_id, str) or not re.fullmatch(
                r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}", camera_id):
            raise ObservationStoreError(
                "camera_id must be 1-64 safe filename characters")
        return camera_id

    @staticmethod
    def _record_key(record_id: str) -> str:
        if not isinstance(record_id, str) or not re.fullmatch(
                r"[0-9]{13,20}-[0-9]{1,12}-[a-f0-9]{12}", record_id):
            raise ObservationStoreError("invalid observation record_id")
        return record_id

    def save(
        self,
        frame: CameraFrame,
        *,
        detections: list,
        tracks: list,
        estimates: dict,
    ) -> ObservationRecord:
        camera_id = self._camera_key(frame.camera_id)
        if frame.image is None:
            raise ObservationStoreError("cannot persist an observation without an RGB image")
        image = np.asarray(frame.image)
        if image.ndim != 3 or image.shape[2] != 3:
            raise ObservationStoreError("RGB image must have shape (height, width, 3)")
        if image.shape[:2] != (frame.height, frame.width):
            raise ObservationStoreError("RGB image dimensions do not match frame metadata")
        if (not np.isfinite(frame.timestamp) or frame.timestamp < 0):
            raise ObservationStoreError(
                "frame timestamp must be finite and non-negative")
        if frame.health is not FrameHealth.OK:
            raise ObservationStoreError("only healthy camera frames can be archived")
        if (not np.isfinite(frame.quality) or not 0.0 <= frame.quality <= 1.0):
            raise ObservationStoreError("frame quality must be finite and in [0, 1]")
        if (isinstance(frame.calibration_version, bool)
                or not isinstance(frame.calibration_version, int)
                or frame.calibration_version < 0):
            raise ObservationStoreError("calibration_version must be a non-negative integer")
        if (isinstance(frame.frame_id, bool)
                or not isinstance(frame.frame_id, int) or frame.frame_id <= 0):
            raise ObservationStoreError("frame_id must be a positive integer")

        saved_at = time.time()
        record_id = (
            f"{int(frame.timestamp * 1_000_000):016d}-"
            f"{int(frame.frame_id):08d}-{uuid.uuid4().hex[:12]}")
        folder = self.root / camera_id
        folder.mkdir(parents=True, exist_ok=True)
        target = folder / record_id
        if target.exists():
            raise ObservationStoreError("observation record already exists")

        rgb = np.ascontiguousarray(image)
        depth = (None if frame.depth_m is None
                 else np.ascontiguousarray(frame.depth_m, dtype=np.float32))
        if depth is not None and depth.shape != image.shape[:2]:
            raise ObservationStoreError("depth map must align with RGB image")

        payload = {
            "schema_version": 1,
            "record_id": record_id,
            "camera_id": camera_id,
            "saved_at": saved_at,
            "frame": frame.to_dict(),
            "detections": [_to_dict(value) for value in detections],
            "tracks": [_to_dict(value) for value in tracks],
            "estimates": {
                str(key): _to_dict(value) for key, value in estimates.items()
            },
            "image_sha256": hashlib.sha256(rgb.tobytes()).hexdigest(),
            "depth_sha256": (
                hashlib.sha256(depth.tobytes()).hexdigest()
                if depth is not None else None),
        }

        temp_dir = Path(tempfile.mkdtemp(prefix=".observation-", dir=folder))
        try:
            arrays = {"rgb": rgb}
            if depth is not None:
                arrays["depth_m"] = depth
            np.savez_compressed(temp_dir / "frame.npz", **arrays)
            with (temp_dir / "metadata.json").open("w", encoding="utf-8") as stream:
                json.dump(payload, stream, indent=2, sort_keys=True, allow_nan=False)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_dir, target)
        except Exception:
            _remove_tree(temp_dir)
            raise

        return ObservationRecord(
            record_id=record_id, camera_id=camera_id,
            saved_at=saved_at, directory=target, metadata=payload)

    def load(self, camera_id: str, record_id: str) -> dict:
        camera_id = self._camera_key(camera_id)
        record_id = self._record_key(record_id)
        directory = self.root / camera_id / record_id
        metadata_path = directory / "metadata.json"
        frame_path = directory / "frame.npz"
        if not metadata_path.is_file() or not frame_path.is_file():
            raise ObservationStoreError("observation record is incomplete or missing")
        try:
            with metadata_path.open("r", encoding="utf-8") as stream:
                metadata = json.load(stream)
            with np.load(frame_path, allow_pickle=False) as arrays:
                rgb = np.array(arrays["rgb"], copy=True)
                depth = (np.array(arrays["depth_m"], copy=True)
                         if "depth_m" in arrays else None)
        except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
            raise ObservationStoreError(f"cannot read observation record: {exc}") from exc

        if metadata.get("schema_version") != 1:
            raise ObservationStoreError("unsupported observation schema")
        if metadata.get("record_id") != record_id or metadata.get("camera_id") != camera_id:
            raise ObservationStoreError("observation record identity does not match its path")
        frame_meta = metadata.get("frame", {})
        if (not isinstance(frame_meta, dict)
                or frame_meta.get("camera_id") != camera_id
                or isinstance(frame_meta.get("frame_id"), bool)
                or not isinstance(frame_meta.get("frame_id"), int)
                or isinstance(frame_meta.get("calibration_version"), bool)
                or not isinstance(frame_meta.get("calibration_version"), int)
                or frame_meta.get("calibration_version") < 0
                or not isinstance(frame_meta.get("timestamp"), (int, float))
                or not np.isfinite(frame_meta.get("timestamp"))
                or frame_meta.get("timestamp") < 0
                or frame_meta.get("health") != FrameHealth.OK.value):
            raise ObservationStoreError("stored frame identity or metadata is invalid")
        if rgb.ndim != 3 or rgb.shape[2] != 3:
            raise ObservationStoreError("stored RGB frame is corrupt")
        if rgb.shape[:2] != (frame_meta.get("height"), frame_meta.get("width")):
            raise ObservationStoreError("stored RGB frame dimensions do not match metadata")
        if hashlib.sha256(rgb.tobytes()).hexdigest() != metadata.get("image_sha256"):
            raise ObservationStoreError("stored RGB frame failed its integrity check")
        if depth is not None:
            if depth.shape != rgb.shape[:2]:
                raise ObservationStoreError("stored depth map dimensions do not match RGB")
            expected = metadata.get("depth_sha256")
            if hashlib.sha256(depth.tobytes()).hexdigest() != expected:
                raise ObservationStoreError("stored depth map failed its integrity check")
        elif metadata.get("depth_sha256") is not None:
            raise ObservationStoreError("depth metadata exists but depth array is missing")

        return {"metadata": metadata, "image": rgb, "depth_m": depth}

    def list_recent(self, camera_id: str, *, limit: int = 50) -> list[dict]:
        camera_id = self._camera_key(camera_id)
        if isinstance(limit, bool) or not isinstance(limit, int) or limit < 1:
            raise ValueError("limit must be a positive integer")
        folder = self.root / camera_id
        records = []
        if not folder.is_dir():
            return records
        for directory in folder.iterdir():
            metadata_path = directory / "metadata.json"
            if not directory.is_dir() or not metadata_path.is_file():
                continue
            try:
                with metadata_path.open("r", encoding="utf-8") as stream:
                    metadata = json.load(stream)
                if metadata.get("camera_id") == camera_id:
                    records.append(metadata)
            except (OSError, json.JSONDecodeError):
                # A broken record is skipped by the index but still visible
                # to an operator through direct inspection.
                continue
        records.sort(key=lambda item: float(item.get("saved_at", 0.0)), reverse=True)
        return records[:limit]


def _to_dict(value):
    if hasattr(value, "to_dict"):
        return value.to_dict()
    if isinstance(value, dict):
        return value
    raise ObservationStoreError(
        f"observation item {type(value).__name__} is not serializable")


def _remove_tree(path: Path) -> None:
    if not path.exists():
        return
    for child in path.iterdir():
        if child.is_dir():
            _remove_tree(child)
        else:
            child.unlink(missing_ok=True)
    path.rmdir()
