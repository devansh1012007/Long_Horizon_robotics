"""Versioned camera calibration workflow (platform spec §5.3, Milestone 3).

This module supplies the persistence and capture logic behind the later
Robot Studio wizard. It does not silently approve calibration: an operator
identity and explicit approval flag are required. Failed gates leave an
unapproved artifact and therefore cannot authorize physical perception.
"""
from __future__ import annotations

import json
import math
import os
import re
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..cameras.camera_source import CameraFrame
from . import CalibrationError
from .extrinsics import PlanarExtrinsics, solve_camera_to_robot
from .homography import HomographyCalibration, fit_homography
from .intrinsics import CameraIntrinsics, calibrate_chessboard
from .marker_calibration import detect_aruco


@dataclass(frozen=True)
class CalibrationArtifact:
    """Immutable snapshot tying a camera model to a workspace calibration."""

    camera_id: str
    version: int
    created_at: float
    image_width: int
    image_height: int
    approved: bool
    approved_by: str | None
    table_z: float = 0.0
    max_reprojection_rms_m: float = 0.005
    intrinsics: CameraIntrinsics | None = None
    homography: HomographyCalibration | None = None
    rotation_camera_to_robot: np.ndarray | None = None
    translation_camera_to_robot: np.ndarray | None = None
    extrinsics_rms_m: float | None = None
    max_extrinsics_rms_m: float = 0.005
    extrinsics_calibration_version: int = 0
    camera_frame: str | None = None
    robot_base_frame: str | None = None
    tool_frame: str | None = None
    workspace_frame: str | None = None

    @property
    def has_planar_workspace(self) -> bool:
        return self.homography is not None

    @property
    def has_3d_extrinsics(self) -> bool:
        return (self.rotation_camera_to_robot is not None
                and self.translation_camera_to_robot is not None
                and self.extrinsics_rms_m is not None)

    @property
    def usable_for_3d_perception(self) -> bool:
        try:
            _validate_artifact(self)
        except (CalibrationError, TypeError, ValueError):
            return False
        return bool(
            self.approved
            and self.intrinsics is not None
            and self.has_3d_extrinsics
            and self.extrinsics_calibration_version == self.version
            and self.extrinsics_rms_m <= self.max_extrinsics_rms_m
            and self.camera_frame
            and self.robot_base_frame
        )

    @property
    def usable_for_planar_perception(self) -> bool:
        try:
            _validate_artifact(self)
        except (CalibrationError, TypeError, ValueError):
            return False
        return bool(
            self.approved
            and self.homography is not None
            and self.homography.approved
            and self.homography.calibration_version == self.version
            and self.homography.rms_m <= self.max_reprojection_rms_m
            and self.homography.max_rms_m <= self.max_reprojection_rms_m
        )

    def planar_extrinsics(self, *, require_approved: bool = True) -> PlanarExtrinsics:
        if self.homography is None:
            raise CalibrationError("calibration has no tabletop homography")
        if require_approved and not self.usable_for_planar_perception:
            raise CalibrationError(
                "tabletop calibration is not approved or failed its RMS gate")
        return PlanarExtrinsics(
            homography=self.homography,
            table_z=self.table_z,
            calibration_version=self.version,
        )

    def depth_pose_estimator(self):
        """Build the RGB-D projector only from approved, version-matched 3D data."""
        if not self.usable_for_3d_perception:
            raise CalibrationError(
                "approved intrinsics and calibrated camera-to-robot extrinsics are required")
        from ..estimation.pose_estimator import DepthPoseEstimator
        return DepthPoseEstimator(
            self.intrinsics,
            rotation_camera_to_robot=self.rotation_camera_to_robot,
            translation_camera_to_robot=self.translation_camera_to_robot,
        )

    def to_dict(self) -> dict:
        return {
            "schema_version": 1,
            "camera_id": self.camera_id,
            "version": self.version,
            "created_at": self.created_at,
            "image_width": self.image_width,
            "image_height": self.image_height,
            "approved": self.approved,
            "approved_by": self.approved_by,
            "table_z": self.table_z,
            "max_reprojection_rms_m": self.max_reprojection_rms_m,
            "intrinsics": self.intrinsics.to_dict() if self.intrinsics else None,
            "homography": self.homography.to_dict() if self.homography else None,
            "rotation_camera_to_robot": (
                self.rotation_camera_to_robot.tolist()
                if self.rotation_camera_to_robot is not None else None),
            "translation_camera_to_robot": (
                self.translation_camera_to_robot.tolist()
                if self.translation_camera_to_robot is not None else None),
            "extrinsics_rms_m": self.extrinsics_rms_m,
            "max_extrinsics_rms_m": self.max_extrinsics_rms_m,
            "extrinsics_calibration_version": self.extrinsics_calibration_version,
            "camera_frame": self.camera_frame,
            "robot_base_frame": self.robot_base_frame,
            "tool_frame": self.tool_frame,
            "workspace_frame": self.workspace_frame,
        }

    @staticmethod
    def from_dict(data: dict) -> "CalibrationArtifact":
        if not isinstance(data, dict) or data.get("schema_version") != 1:
            raise CalibrationError("unsupported calibration artifact schema")
        if not isinstance(data.get("approved"), bool):
            raise CalibrationError("calibration approval flag must be boolean")
        if not isinstance(data.get("camera_id"), str):
            raise CalibrationError("camera_id must be a string")
        if (isinstance(data.get("version"), bool)
                or not isinstance(data.get("version"), int)):
            raise CalibrationError("calibration version must be an integer")
        if (not isinstance(data.get("image_width"), int)
                or isinstance(data.get("image_width"), bool)
                or not isinstance(data.get("image_height"), int)
                or isinstance(data.get("image_height"), bool)):
            raise CalibrationError("image dimensions must be integers")
        if data.get("approved_by") is not None and not isinstance(
                data.get("approved_by"), str):
            raise CalibrationError("approved_by must be a string or null")
        extrinsics_version = data.get("extrinsics_calibration_version", 0)
        if (isinstance(extrinsics_version, bool)
                or not isinstance(extrinsics_version, int)):
            raise CalibrationError("extrinsics_calibration_version must be an integer")
        for frame_name in (
                "camera_frame", "robot_base_frame", "tool_frame", "workspace_frame"):
            value = data.get(frame_name)
            if value is not None and not isinstance(value, str):
                raise CalibrationError(f"{frame_name} must be a string or null")
        intrinsics_data = data.get("intrinsics")
        homography_data = data.get("homography")
        artifact = CalibrationArtifact(
            camera_id=str(data["camera_id"]),
            version=int(data["version"]),
            created_at=float(data["created_at"]),
            image_width=int(data["image_width"]),
            image_height=int(data["image_height"]),
            approved=bool(data["approved"]),
            approved_by=data.get("approved_by"),
            table_z=float(data.get("table_z", 0.0)),
            max_reprojection_rms_m=float(
                data.get("max_reprojection_rms_m", 0.005)),
            intrinsics=(CameraIntrinsics.from_dict(intrinsics_data)
                        if intrinsics_data else None),
            homography=(HomographyCalibration.from_dict(homography_data)
                        if homography_data else None),
            rotation_camera_to_robot=(
                np.asarray(data["rotation_camera_to_robot"], dtype=float)
                if data.get("rotation_camera_to_robot") is not None else None),
            translation_camera_to_robot=(
                np.asarray(data["translation_camera_to_robot"], dtype=float)
                if data.get("translation_camera_to_robot") is not None else None),
            extrinsics_rms_m=(
                float(data["extrinsics_rms_m"])
                if data.get("extrinsics_rms_m") is not None else None),
            max_extrinsics_rms_m=float(data.get("max_extrinsics_rms_m", 0.005)),
            extrinsics_calibration_version=extrinsics_version,
            camera_frame=data.get("camera_frame"),
            robot_base_frame=data.get("robot_base_frame"),
            tool_frame=data.get("tool_frame"),
            workspace_frame=data.get("workspace_frame"),
        )
        _validate_artifact(artifact)
        return artifact


def _validate_artifact(artifact: CalibrationArtifact) -> None:
    if (not isinstance(artifact.camera_id, str) or not artifact.camera_id
            or isinstance(artifact.version, bool)
            or not isinstance(artifact.version, int) or artifact.version <= 0):
        raise CalibrationError("calibration camera_id and positive version are required")
    if not isinstance(artifact.approved, bool):
        raise CalibrationError("calibration approval flag must be boolean")
    if (isinstance(artifact.image_width, bool)
            or not isinstance(artifact.image_width, int)
            or isinstance(artifact.image_height, bool)
            or not isinstance(artifact.image_height, int)):
        raise CalibrationError("calibration image dimensions must be integers")
    numeric = (artifact.created_at, artifact.table_z,
               artifact.max_reprojection_rms_m, artifact.max_extrinsics_rms_m)
    if not all(math.isfinite(float(value)) for value in numeric):
        raise CalibrationError("calibration metadata must be finite")
    if artifact.image_width <= 0 or artifact.image_height <= 0:
        raise CalibrationError("calibration image dimensions must be positive")
    if artifact.max_reprojection_rms_m <= 0:
        raise CalibrationError("maximum reprojection RMS must be positive")
    if artifact.max_extrinsics_rms_m <= 0:
        raise CalibrationError("maximum extrinsics RMS must be positive")
    if artifact.approved and not (
            isinstance(artifact.approved_by, str) and artifact.approved_by.strip()):
        raise CalibrationError("approved calibration requires approved_by")
    if artifact.homography is not None:
        h = artifact.homography
        if h.H.shape != (3, 3) or not np.all(np.isfinite(h.H)):
            raise CalibrationError("homography must be a finite 3x3 matrix")
        if (isinstance(h.n_points, bool) or not isinstance(h.n_points, int)
                or h.n_points < 4):
            raise CalibrationError("homography requires at least four correspondences")
        if (not math.isfinite(h.rms_m) or h.rms_m < 0
                or not math.isfinite(h.max_rms_m) or h.max_rms_m <= 0):
            raise CalibrationError("homography RMS gates must be finite and positive")
        if h.rms_m > artifact.max_reprojection_rms_m:
            raise CalibrationError("homography exceeds the artifact RMS gate")
        if h.calibration_version not in (0, artifact.version):
            raise CalibrationError("homography version does not match its artifact")
        if h.approved != artifact.approved:
            raise CalibrationError("homography approval must match the artifact")
    if artifact.intrinsics is not None:
        intrinsics = artifact.intrinsics
        if (intrinsics.width != artifact.image_width
                or intrinsics.height != artifact.image_height
                or intrinsics.width <= 0 or intrinsics.height <= 0):
            raise CalibrationError("intrinsics resolution does not match the artifact")
        if not all(math.isfinite(float(value)) for value in (
                intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy)):
            raise CalibrationError("camera intrinsics must be finite")
        if intrinsics.fx <= 0 or intrinsics.fy <= 0:
            raise CalibrationError("camera focal lengths must be positive")
        if not all(math.isfinite(float(value)) for value in intrinsics.dist):
            raise CalibrationError("distortion coefficients must be finite")
        if (intrinsics.rms is not None
                and (not math.isfinite(float(intrinsics.rms))
                     or intrinsics.rms < 0)):
            raise CalibrationError("intrinsics RMS must be finite and non-negative")
        if intrinsics.calibration_version not in (0, artifact.version):
            raise CalibrationError("intrinsics version does not match its artifact")

    transform_parts = (
        artifact.rotation_camera_to_robot,
        artifact.translation_camera_to_robot,
        artifact.extrinsics_rms_m,
    )
    if any(value is not None for value in transform_parts):
        if not all(value is not None for value in transform_parts):
            raise CalibrationError(
                "camera-to-robot rotation, translation and RMS must be stored together")
        rotation = np.asarray(artifact.rotation_camera_to_robot, dtype=float)
        translation = np.asarray(artifact.translation_camera_to_robot, dtype=float)
        if rotation.shape != (3, 3) or translation.shape != (3,):
            raise CalibrationError("camera-to-robot transform must be 3x3 and 3D")
        if not np.all(np.isfinite(rotation)) or not np.all(np.isfinite(translation)):
            raise CalibrationError("camera-to-robot transform must be finite")
        if (not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-3)
                or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-3)):
            raise CalibrationError("camera-to-robot rotation must be a proper rigid rotation")
        if (not math.isfinite(float(artifact.extrinsics_rms_m))
                or artifact.extrinsics_rms_m < 0
                or artifact.extrinsics_rms_m > artifact.max_extrinsics_rms_m):
            raise CalibrationError("camera-to-robot transform exceeds its RMS gate")
        if (isinstance(artifact.extrinsics_calibration_version, bool)
                or not isinstance(artifact.extrinsics_calibration_version, int)
                or artifact.extrinsics_calibration_version not in (0, artifact.version)):
            raise CalibrationError("3D extrinsics version does not match its artifact")
        if (not isinstance(artifact.camera_frame, str) or not artifact.camera_frame.strip()
                or not isinstance(artifact.robot_base_frame, str)
                or not artifact.robot_base_frame.strip()):
            raise CalibrationError(
                "camera_frame and robot_base_frame are required for 3D extrinsics")
        for name in (artifact.tool_frame, artifact.workspace_frame):
            if name is not None and (not isinstance(name, str) or not name.strip()):
                raise CalibrationError("optional coordinate frame names must be non-empty strings")
        if artifact.approved and artifact.intrinsics is None:
            raise CalibrationError(
                "approved 3D camera-to-robot extrinsics require camera intrinsics")
    elif artifact.extrinsics_calibration_version != 0:
        raise CalibrationError(
            "3D extrinsics version is set but no camera-to-robot transform exists")
    if artifact.approved and artifact.homography is None and not artifact.has_3d_extrinsics:
        raise CalibrationError(
            "approved calibration requires a workspace homography or 3D extrinsics")


class CalibrationStore:
    """Atomic, versioned JSON store for camera calibration artifacts."""

    def __init__(self, root: str | Path):
        self.root = Path(root).expanduser()

    @staticmethod
    def _camera_key(camera_id: str) -> str:
        if not isinstance(camera_id, str) or not re.fullmatch(
                r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}", camera_id):
            raise CalibrationError(
                "camera_id must be 1-64 safe filename characters")
        if camera_id in {".", ".."}:
            raise CalibrationError("invalid camera_id")
        return camera_id

    def _camera_dir(self, camera_id: str) -> Path:
        return self.root / self._camera_key(camera_id)

    def latest_version(self, camera_id: str) -> int:
        folder = self._camera_dir(camera_id)
        if not folder.exists():
            return 0
        versions = []
        for path in folder.glob("calibration-v*.json"):
            match = re.fullmatch(r"calibration-v(\d{6,})\.json", path.name)
            if match:
                versions.append(int(match.group(1)))
        return max(versions, default=0)

    def save(self, artifact: CalibrationArtifact) -> Path:
        _validate_artifact(artifact)
        folder = self._camera_dir(artifact.camera_id)
        folder.mkdir(parents=True, exist_ok=True)
        if artifact.version <= self.latest_version(artifact.camera_id):
            raise CalibrationError("calibration versions must increase monotonically")
        target = folder / f"calibration-v{artifact.version:06d}.json"
        _atomic_json_write(target, artifact.to_dict())
        # current.json is a pointer-like complete snapshot, also written atomically.
        _atomic_json_write(folder / "current.json", artifact.to_dict())
        return target

    def load_current(self, camera_id: str, *,
                     require_approved: bool = False) -> CalibrationArtifact:
        path = self._camera_dir(camera_id) / "current.json"
        if not path.is_file():
            raise CalibrationError(f"no calibration exists for camera {camera_id!r}")
        try:
            with path.open("r", encoding="utf-8") as stream:
                artifact = CalibrationArtifact.from_dict(json.load(stream))
        except (OSError, json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            if isinstance(exc, CalibrationError):
                raise
            raise CalibrationError(f"cannot read calibration artifact: {exc}") from exc
        if artifact.camera_id != camera_id:
            raise CalibrationError("calibration artifact camera identity does not match its path")
        if require_approved and not artifact.usable_for_planar_perception:
            raise CalibrationError("current calibration is not approved for planar perception")
        return artifact

    def load_version(self, camera_id: str, version: int) -> CalibrationArtifact:
        if isinstance(version, bool) or version <= 0:
            raise CalibrationError("version must be a positive integer")
        path = self._camera_dir(camera_id) / f"calibration-v{int(version):06d}.json"
        if not path.is_file():
            raise CalibrationError(f"calibration version {version} does not exist")
        try:
            with path.open("r", encoding="utf-8") as stream:
                artifact = CalibrationArtifact.from_dict(json.load(stream))
        except (OSError, json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            if isinstance(exc, CalibrationError):
                raise
            raise CalibrationError(f"cannot read calibration artifact: {exc}") from exc
        if artifact.camera_id != camera_id or artifact.version != version:
            raise CalibrationError("calibration artifact identity does not match its version path")
        return artifact

    def versions(self, camera_id: str) -> list[int]:
        folder = self._camera_dir(camera_id)
        versions = []
        if folder.exists():
            for path in folder.glob("calibration-v*.json"):
                match = re.fullmatch(r"calibration-v(\d{6,})\.json", path.name)
                if match:
                    versions.append(int(match.group(1)))
        return sorted(versions)


def _atomic_json_write(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temp_path = None
    try:
        with tempfile.NamedTemporaryFile(
                "w", encoding="utf-8", dir=path.parent,
                prefix=f".{path.name}.", suffix=".tmp", delete=False) as stream:
            temp_path = Path(stream.name)
            json.dump(data, stream, indent=2, sort_keys=True, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_path, path)
    except Exception:
        if temp_path is not None:
            temp_path.unlink(missing_ok=True)
        raise


class CalibrationWizard:
    """Capture chessboard/marker observations and produce explicit versions."""

    def __init__(
        self,
        camera_id: str,
        store: CalibrationStore,
        *,
        max_reprojection_rms_m: float = 0.005,
        max_intrinsics_rms_px: float | None = None,
        max_extrinsics_rms_m: float = 0.005,
        max_frame_age_s: float = 1.0,
    ):
        self.camera_id = CalibrationStore._camera_key(camera_id)
        if not math.isfinite(max_reprojection_rms_m) or max_reprojection_rms_m <= 0:
            raise ValueError("max_reprojection_rms_m must be finite and positive")
        if (not math.isfinite(max_extrinsics_rms_m)
                or max_extrinsics_rms_m <= 0):
            raise ValueError("max_extrinsics_rms_m must be finite and positive")
        if not math.isfinite(max_frame_age_s) or max_frame_age_s <= 0:
            raise ValueError("max_frame_age_s must be finite and positive")
        self.store = store
        self.max_reprojection_rms_m = float(max_reprojection_rms_m)
        self.max_intrinsics_rms_px = max_intrinsics_rms_px
        self.max_extrinsics_rms_m = float(max_extrinsics_rms_m)
        self.max_frame_age_s = float(max_frame_age_s)
        self._rotation_camera_to_robot: np.ndarray | None = None
        self._translation_camera_to_robot: np.ndarray | None = None
        self._extrinsics_rms_m: float | None = None
        self._camera_frame: str | None = None
        self._robot_base_frame: str | None = None
        self._tool_frame: str | None = None
        self._workspace_frame: str | None = None
        self._image_points: list[np.ndarray] = []
        self._world_points: list[np.ndarray] = []
        self._intrinsics_image_points: list[np.ndarray] = []
        self._intrinsics_world_points: list[np.ndarray] = []
        self._image_size: tuple[int, int] | None = None
        self._intrinsics: CameraIntrinsics | None = None
        self._homography: HomographyCalibration | None = None
        self._table_z = 0.0

        try:
            existing = self.store.load_current(self.camera_id)
        except CalibrationError:
            existing = None
        if existing is not None:
            self.max_reprojection_rms_m = existing.max_reprojection_rms_m
            self.max_extrinsics_rms_m = existing.max_extrinsics_rms_m
            self._image_size = (existing.image_width, existing.image_height)
            self._intrinsics = existing.intrinsics
            self._homography = existing.homography
            self._table_z = existing.table_z
            self._rotation_camera_to_robot = existing.rotation_camera_to_robot
            self._translation_camera_to_robot = existing.translation_camera_to_robot
            self._extrinsics_rms_m = existing.extrinsics_rms_m
            self._camera_frame = existing.camera_frame
            self._robot_base_frame = existing.robot_base_frame
            self._tool_frame = existing.tool_frame
            self._workspace_frame = existing.workspace_frame

    def reset_capture_state(self) -> None:
        """Start collecting for a new image resolution without deleting history.

        Existing approved artifacts remain available in CalibrationStore;
        this wizard session discards only in-memory corner observations and
        fit results.
        """
        self._image_size = None
        self._intrinsics = None
        self._homography = None
        self._table_z = 0.0
        self._rotation_camera_to_robot = None
        self._translation_camera_to_robot = None
        self._extrinsics_rms_m = None
        self._camera_frame = None
        self._robot_base_frame = None
        self._tool_frame = None
        self._workspace_frame = None
        self._image_points.clear()
        self._world_points.clear()
        self._intrinsics_image_points.clear()
        self._intrinsics_world_points.clear()

    def _check_frame(self, frame: CameraFrame, now: float) -> None:
        if frame.camera_id != self.camera_id:
            raise CalibrationError("frame camera_id does not match wizard camera")
        if not frame.is_usable(now, max_age_s=self.max_frame_age_s):
            raise CalibrationError("calibration frame is stale, incomplete or degraded")
        size = (frame.width, frame.height)
        if self._image_size is not None and size != self._image_size:
            raise CalibrationError(
                "camera resolution changed; start a new calibration version")
        self._image_size = size

    def capture(self, source, *, now: float | None = None) -> CameraFrame:
        """Capture one current frame for manual calibration or preview."""
        instant = time.time() if now is None else float(now)
        frame = source.capture(calibration_version=0)
        if frame is None:
            raise CalibrationError("camera capture failed; no new frame is available")
        self._check_frame(frame, instant)
        return frame

    def add_chessboard_view(
        self,
        frame: CameraFrame,
        *,
        pattern_size: tuple[int, int] = (9, 6),
        square_size_m: float = 0.025,
        now: float | None = None,
    ) -> bool:
        """Detect and retain a complete chessboard view for intrinsics fitting."""
        instant = time.time() if now is None else float(now)
        self._check_frame(frame, instant)
        columns, rows = pattern_size
        if columns < 2 or rows < 2:
            raise ValueError("pattern_size must be at least 2x2 inner corners")
        if not math.isfinite(square_size_m) or square_size_m <= 0:
            raise ValueError("square_size_m must be finite and positive")
        try:
            import cv2
        except ImportError as exc:
            raise CalibrationError(
                "chessboard capture requires OpenCV (install recovergraph[camera])") from exc

        gray = cv2.cvtColor(frame.image, cv2.COLOR_RGB2GRAY)
        found, corners = cv2.findChessboardCorners(
            gray, (columns, rows),
            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found or corners is None or len(corners) != columns * rows:
            return False
        refined = cv2.cornerSubPix(
            gray, corners, (11, 11), (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        object_points = np.zeros((rows * columns, 3), np.float32)
        object_points[:, :2] = np.mgrid[0:columns, 0:rows].T.reshape(-1, 2)
        object_points *= float(square_size_m)
        self._intrinsics_image_points.append(
            refined.reshape(-1, 2).astype(np.float32))
        self._intrinsics_world_points.append(object_points)
        return True

    def calibrate_intrinsics(self, *, approve: bool = False,
                             operator_id: str | None = None) -> CalibrationArtifact:
        if len(self._intrinsics_image_points) < 3:
            raise CalibrationError("capture at least three complete chessboard views")
        if self._image_size is None:
            raise CalibrationError("intrinsics image dimensions are unknown")
        width, height = self._image_size
        intrinsics = calibrate_chessboard(
            self._intrinsics_image_points,
            self._intrinsics_world_points,
            width,
            height,
            max_rms=self.max_intrinsics_rms_px,
        )
        self._intrinsics = intrinsics
        return self.commit(
            approve=approve, operator_id=operator_id,
            require_planar=False)

    def fit_camera_to_robot(
        self,
        camera_points,
        robot_points,
        *,
        image_width: int,
        image_height: int,
        camera_frame: str,
        robot_base_frame: str,
        tool_frame: str | None = None,
        workspace_frame: str | None = None,
        max_rms_m: float | None = None,
        approve: bool = False,
        operator_id: str | None = None,
    ) -> CalibrationArtifact:
        """Fit and persist a 3D camera->robot transform from measured points.

        The correspondences must be measured in both coordinate frames; no
        simulator truth or planar homography is used as a 3D substitute.
        Existing calibrated intrinsics are mandatory before an artifact can
        become 3D-perception usable.
        """
        if self._intrinsics is None:
            raise CalibrationError(
                "calibrate camera intrinsics before fitting 3D extrinsics")
        if (isinstance(image_width, bool) or not isinstance(image_width, int)
                or isinstance(image_height, bool)
                or not isinstance(image_height, int)
                or image_width <= 0 or image_height <= 0):
            raise ValueError("image_width and image_height must be positive integers")
        size = (image_width, image_height)
        if self._image_size is not None and self._image_size != size:
            raise CalibrationError(
                "3D extrinsics image resolution differs from camera intrinsics")
        if (image_width != self._intrinsics.width
                or image_height != self._intrinsics.height):
            raise CalibrationError(
                "3D extrinsics resolution must match calibrated camera intrinsics")
        for value, name in ((camera_frame, "camera_frame"),
                            (robot_base_frame, "robot_base_frame")):
            if not isinstance(value, str) or not value.strip():
                raise CalibrationError(f"{name} is required")
        for value, name in ((tool_frame, "tool_frame"),
                            (workspace_frame, "workspace_frame")):
            if value is not None and (
                    not isinstance(value, str) or not value.strip()):
                raise CalibrationError(f"{name} must be a non-empty string")
        rms_gate = self.max_extrinsics_rms_m if max_rms_m is None else max_rms_m
        rotation, translation, rms = solve_camera_to_robot(
            camera_points, robot_points, max_rms_m=rms_gate)
        self._image_size = size
        self._rotation_camera_to_robot = rotation
        self._translation_camera_to_robot = translation
        self._extrinsics_rms_m = rms
        self._camera_frame = camera_frame.strip()
        self._robot_base_frame = robot_base_frame.strip()
        self._tool_frame = tool_frame.strip() if tool_frame else None
        self._workspace_frame = workspace_frame.strip() if workspace_frame else None
        self.max_extrinsics_rms_m = float(rms_gate)
        return self.commit(
            approve=approve, operator_id=operator_id,
            require_planar=False)

    def fit_tabletop(
        self,
        image_points,
        world_points,
        *,
        image_width: int,
        image_height: int,
        table_z: float = 0.0,
        approve: bool = False,
        operator_id: str | None = None,
    ) -> CalibrationArtifact:
        """Fit the planar camera-to-table mapping using measured correspondences."""
        if isinstance(image_width, bool) or image_width <= 0:
            raise ValueError("image_width must be positive")
        if isinstance(image_height, bool) or image_height <= 0:
            raise ValueError("image_height must be positive")
        if not math.isfinite(table_z):
            raise ValueError("table_z must be finite")
        size = (int(image_width), int(image_height))
        if self._image_size is not None and self._image_size != size:
            raise CalibrationError("tabletop observations use a different image size")
        self._image_size = size
        self._table_z = float(table_z)
        self._homography = fit_homography(
            image_points, world_points,
            max_rms_m=self.max_reprojection_rms_m)
        return self.commit(
            approve=approve, operator_id=operator_id,
            require_planar=True)

    def fit_tabletop_from_markers(
        self,
        frame: CameraFrame,
        marker_world_positions: dict[int, tuple[float, float]],
        *,
        table_z: float = 0.0,
        dictionary: str = "DICT_4X4_50",
        approve: bool = False,
        operator_id: str | None = None,
        now: float | None = None,
    ) -> CalibrationArtifact:
        """Detect configured ArUco IDs and fit the tabletop homography."""
        instant = time.time() if now is None else float(now)
        self._check_frame(frame, instant)
        observations = detect_aruco(frame.image, dictionary=dictionary)
        image_points, world_points = [], []
        for observation in observations:
            world = marker_world_positions.get(observation.marker_id)
            if world is None:
                continue
            if len(world) != 2 or not all(math.isfinite(float(x)) for x in world):
                raise CalibrationError(
                    f"marker {observation.marker_id} has invalid world coordinates")
            image_points.append(observation.center_px)
            world_points.append(tuple(float(x) for x in world))
        if len(image_points) < 4:
            raise CalibrationError(
                f"only {len(image_points)} configured markers detected; need at least 4")
        return self.fit_tabletop(
            image_points, world_points,
            image_width=frame.width, image_height=frame.height,
            table_z=table_z, approve=approve, operator_id=operator_id)

    def commit(
        self,
        *,
        approve: bool = False,
        operator_id: str | None = None,
        require_planar: bool = False,
    ) -> CalibrationArtifact:
        if self._image_size is None:
            raise CalibrationError("calibration has no image dimensions")
        if (self._intrinsics is None and self._homography is None
                and self._rotation_camera_to_robot is None):
            raise CalibrationError("no calibration observations have been fitted")
        if require_planar and self._homography is None:
            raise CalibrationError("tabletop calibration is required")
        if approve and not (
                isinstance(operator_id, str) and operator_id.strip()):
            raise CalibrationError("explicit approval requires an operator_id")
        version = self.store.latest_version(self.camera_id) + 1
        if self._intrinsics is not None:
            self._intrinsics.calibration_version = version
        if self._homography is not None:
            self._homography.calibration_version = version
            self._homography.approved = bool(approve)
        artifact = CalibrationArtifact(
            camera_id=self.camera_id,
            version=version,
            created_at=time.time(),
            image_width=self._image_size[0],
            image_height=self._image_size[1],
            approved=bool(approve),
            approved_by=operator_id.strip() if approve else None,
            table_z=self._table_z,
            max_reprojection_rms_m=self.max_reprojection_rms_m,
            intrinsics=self._intrinsics,
            homography=self._homography,
            rotation_camera_to_robot=self._rotation_camera_to_robot,
            translation_camera_to_robot=self._translation_camera_to_robot,
            extrinsics_rms_m=self._extrinsics_rms_m,
            max_extrinsics_rms_m=self.max_extrinsics_rms_m,
            extrinsics_calibration_version=(
                version if self._rotation_camera_to_robot is not None else 0),
            camera_frame=self._camera_frame,
            robot_base_frame=self._robot_base_frame,
            tool_frame=self._tool_frame,
            workspace_frame=self._workspace_frame,
        )
        _validate_artifact(artifact)
        self.store.save(artifact)
        return artifact

    def approve_current(self, operator_id: str) -> CalibrationArtifact:
        """Create a new operator-approved version of the current calibration."""
        if not isinstance(operator_id, str) or not operator_id.strip():
            raise CalibrationError("operator_id is required for approval")
        current = self.store.load_current(self.camera_id)
        self.max_reprojection_rms_m = current.max_reprojection_rms_m
        self.max_extrinsics_rms_m = current.max_extrinsics_rms_m
        self._image_size = (current.image_width, current.image_height)
        self._intrinsics = current.intrinsics
        self._homography = current.homography
        self._table_z = current.table_z
        self._rotation_camera_to_robot = current.rotation_camera_to_robot
        self._translation_camera_to_robot = current.translation_camera_to_robot
        self._extrinsics_rms_m = current.extrinsics_rms_m
        self._camera_frame = current.camera_frame
        self._robot_base_frame = current.robot_base_frame
        self._tool_frame = current.tool_frame
        self._workspace_frame = current.workspace_frame
        if (self._homography is not None
                and self._homography.rms_m <= self.max_reprojection_rms_m
                and self._homography.max_rms_m <= self.max_reprojection_rms_m):
            return self.commit(
                approve=True, operator_id=operator_id, require_planar=True)
        if (self._rotation_camera_to_robot is not None
                and self._translation_camera_to_robot is not None
                and self._intrinsics is not None
                and self._extrinsics_rms_m is not None
                and self._extrinsics_rms_m <= self.max_extrinsics_rms_m):
            return self.commit(
                approve=True, operator_id=operator_id, require_planar=False)
        if self._homography is not None:
            raise CalibrationError(
                "current homography exceeds the configured RMS gate")
        raise CalibrationError(
            "cannot approve without a valid tabletop homography or 3D transform")
