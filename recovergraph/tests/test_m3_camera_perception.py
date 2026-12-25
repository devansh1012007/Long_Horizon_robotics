"""Milestone 3 camera, calibration, persistence and perception tests."""

import sys
from types import SimpleNamespace

import numpy as np
import pytest

from rg_core.types import ObjectEst
from rg_perception.calibration import (
    CalibrationError,
    CalibrationStore,
    CalibrationWizard,
    fit_homography,
)
from rg_perception.calibration.intrinsics import CameraIntrinsics
from rg_perception.calibration.extrinsics import solve_camera_to_robot
from rg_perception.calibration.workflow import CalibrationArtifact
from rg_perception.cameras.camera_source import (
    CameraFrame,
    CameraSource,
    FrameHealth,
)
from rg_perception.cameras.rtsp_camera import RtspCameraSource
from rg_perception.detection.detector import Detection, Detector
from rg_perception.detection.geometric_detector import GeometricDetector
from rg_perception.estimation import DepthPoseEstimator, PoseEstimator
from rg_perception.observations import (
    CameraObservationStore,
    ObservationStoreError,
)
from rg_perception.pipeline import PerceptionService
from rg_perception.tracking.object_tracker import ObjectTracker


def make_frame(timestamp=100.0, calibration_version=5, *, camera_id="cam",
               health=FrameHealth.OK, quality=0.9, depth=None):
    image = np.zeros((4, 4, 3), dtype=np.uint8)
    frame = CameraFrame.capture(
        camera_id, image, timestamp, calibration_version, quality, depth_m=depth)
    frame.health = health
    return frame


def make_calibration(camera_id="cam", version=5, width=4, height=4):
    image_points = np.asarray(
        [[0, 0], [100, 0], [0, 100], [100, 100]], dtype=float)
    world_points = np.asarray(
        [[0, 0], [0.1, 0], [0, 0.1], [0.1, 0.1]], dtype=float)
    homography = fit_homography(image_points, world_points)
    homography.calibration_version = version
    homography.approved = True
    return CalibrationArtifact(
        camera_id=camera_id,
        version=version,
        created_at=100.0,
        image_width=width,
        image_height=height,
        approved=True,
        approved_by="commissioning-operator",
        homography=homography,
    )


class QueueCamera(CameraSource):
    def __init__(self, frames):
        self.frames = list(frames)
        self.opened = False
        self.capture_calls = 0

    def open(self):
        self.opened = True

    def close(self):
        self.opened = False

    def is_open(self):
        return self.opened

    def capture(self, calibration_version=0):
        self.capture_calls += 1
        if not self.opened or not self.frames:
            return None
        # A real camera source tags the requested calibration version.
        # Preserve the queued value in tests so a stale/mismatched source can
        # deliberately exercise the service's fail-closed version gate.
        return self.frames.pop(0)

    def health(self):
        return {
            "source": "queue-test-camera",
            "open": self.opened,
            "remaining_frames": len(self.frames),
        }


class ConstantDetector(Detector):
    def __init__(self):
        self.calls = 0

    def detect(self, frame):
        self.calls += 1
        return [
            Detection(
                object_id="red-cube-1",
                class_name="red_cube",
                position=(0.1, 0.2, 0.02),
                dimensions=(0.04, 0.04, 0.04),
                confidence=0.92,
                covariance=(1e-4, 1e-4, 2e-4, 1e-2),
                last_seen=frame.timestamp,
            )
        ]


class TestFrameQuality:
    def test_rejects_future_timestamp_and_invalid_quality_threshold(self):
        frame = make_frame(timestamp=100.0)
        assert not frame.is_usable(now=99.0)
        assert not frame.is_usable(now=100.0, min_quality=float("nan"))
        assert not CameraFrame.capture(
            "cam", np.zeros((4, 4, 3), dtype=np.uint8),
            100.0, quality=0.0).is_usable(now=100.0, min_quality=0.2)

    def test_rejects_wrong_image_dimensions_and_depth_alignment(self):
        image = np.zeros((4, 4, 3), dtype=np.uint8)
        frame = CameraFrame(
            camera_id="cam", frame_id=1, timestamp=100.0,
            width=4, height=5, calibration_version=1, image=image)
        assert not frame.is_usable(now=100.1)

        with pytest.raises(ValueError, match="dimensions"):
            CameraFrame.capture(
                "cam", image, 100.0, depth_m=np.zeros((3, 4), dtype=np.float32))


class TestRtspCameraSource:
    def _fake_cv2(self, monkeypatch, *, succeeds=True):
        class FakeCapture:
            def __init__(self):
                self.opened = False
                self.read_ok = succeeds
                self.url = None
                self.released = False

            def open(self, url, backend, params=None):
                self.url = url
                self.backend = backend
                self.params = list(params or [])
                self.opened = True
                return True

            def isOpened(self):
                return self.opened

            def set(self, *_args):
                return True

            def read(self):
                if not self.read_ok:
                    return False, None
                return True, np.zeros((4, 6, 3), dtype=np.uint8)

            def release(self):
                self.released = True
                self.opened = False

        capture = FakeCapture()
        module = SimpleNamespace(
            VideoCapture=lambda: capture,
            CAP_FFMPEG=1900,
            CAP_PROP_BUFFERSIZE=38,
            CAP_PROP_OPEN_TIMEOUT_MSEC=53,
            CAP_PROP_READ_TIMEOUT_MSEC=54,
            CAP_PROP_FRAME_WIDTH=3,
            CAP_PROP_FRAME_HEIGHT=4,
            COLOR_BGR2RGB=4,
            cvtColor=lambda image, _code: image[:, :, ::-1],
        )
        monkeypatch.setitem(sys.modules, "cv2", module)
        return capture

    def test_open_capture_and_health_redacts_credentials(self, monkeypatch):
        capture = self._fake_cv2(monkeypatch)
        source = RtspCameraSource(
            "rtsp://operator:secret@camera.local:554/live?token=hide",
            camera_id="overhead-cam")
        source.open()
        assert capture.params == [53, 5000, 54, 1000]
        frame = source.capture(calibration_version=9)
        assert frame is not None
        assert frame.camera_id == "overhead-cam"
        assert frame.calibration_version == 9
        assert frame.width == 6 and frame.height == 4
        health = source.health()
        assert health["endpoint"] == "rtsp://camera.local:554/live"
        assert "secret" not in str(health)
        assert "token" not in str(health)
        source.close()
        assert not source.is_open()

    def test_failed_read_returns_none_not_the_previous_frame(self, monkeypatch):
        capture = self._fake_cv2(monkeypatch, succeeds=False)
        source = RtspCameraSource("rtsps://camera.local/live")
        source.open()
        assert source.capture() is None
        assert source.health()["frames"] == 0
        assert source.health()["failures"] == 1
        capture.release()
        source.close()

    def test_invalid_rtsp_url_is_rejected(self):
        with pytest.raises(ValueError, match="rtsp"):
            RtspCameraSource("http://camera.local/video")


class TestCalibrationWorkflow:
    def test_unapproved_calibration_cannot_authorize_perception(self, tmp_path):
        store = CalibrationStore(tmp_path / "calibration")
        wizard = CalibrationWizard("cam", store)
        image = [[0, 0], [100, 0], [0, 100], [100, 100]]
        world = [[0, 0], [0.1, 0], [0, 0.1], [0.1, 0.1]]

        pending = wizard.fit_tabletop(
            image, world, image_width=4, image_height=4)
        assert pending.version == 1
        assert not pending.approved
        assert not pending.usable_for_planar_perception
        assert store.versions("cam") == [1]
        with pytest.raises(CalibrationError, match="not approved"):
            store.load_current("cam", require_approved=True)

        approved = wizard.approve_current("operator-42")
        assert approved.version == 2
        assert approved.approved
        assert approved.approved_by == "operator-42"
        assert approved.usable_for_planar_perception
        loaded = store.load_current("cam", require_approved=True)
        assert loaded.version == 2
        assert loaded.planar_extrinsics().calibration_version == 2

    def test_explicit_approval_requires_operator_identity(self, tmp_path):
        wizard = CalibrationWizard("cam", CalibrationStore(tmp_path))
        with pytest.raises(CalibrationError, match="operator_id"):
            wizard.fit_tabletop(
                [[0, 0], [100, 0], [0, 100], [100, 100]],
                [[0, 0], [0.1, 0], [0, 0.1], [0.1, 0.1]],
                image_width=4, image_height=4, approve=True)

    def test_rms_gate_rejects_bad_mapping_and_path_traversal(self, tmp_path):
        wizard = CalibrationWizard(
            "cam", CalibrationStore(tmp_path), max_reprojection_rms_m=1e-7)
        with pytest.raises(CalibrationError, match="RMS"):
            wizard.fit_tabletop(
                [[0, 0], [100, 0], [0, 100], [100, 100], [50, 50]],
                [[0, 0], [0.1, 0], [0, 0.1], [0.1, 0.1], [0.08, 0.02]],
                image_width=4, image_height=4)
        with pytest.raises(CalibrationError, match="camera_id"):
            CalibrationWizard("../unsafe", CalibrationStore(tmp_path))


class TestCalibrated3DExtrinsics:
    @staticmethod
    def _correspondences():
        camera_points = np.asarray([
            [0.0, 0.0, 0.0],
            [0.1, 0.0, 0.0],
            [0.0, 0.1, 0.0],
            [0.0, 0.0, 0.1],
            [0.1, 0.1, 0.1],
            [0.2, -0.1, 0.05],
        ])
        rotation = np.asarray([
            [0.0, -1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
        ])
        translation = np.asarray([0.2, -0.1, 0.3])
        robot_points = (rotation @ camera_points.T).T + translation
        return camera_points, robot_points, rotation, translation

    def test_kabsch_rejects_degenerate_correspondences_and_rms_gate(self):
        with pytest.raises(CalibrationError, match="non-collinear"):
            solve_camera_to_robot(
                [[0, 0, 0], [1, 0, 0], [2, 0, 0]],
                [[0, 0, 0], [1, 0, 0], [2, 0, 0]])
        with pytest.raises(CalibrationError, match="finite"):
            solve_camera_to_robot(
                [[0, 0, 0], [1, 0, 0], [0, 1, np.nan]],
                [[0, 0, 0], [1, 0, 0], [0, 1, 0]])
        camera_points, robot_points, _, _ = self._correspondences()
        noisy = robot_points.copy()
        noisy[-1, 2] += 0.01
        with pytest.raises(CalibrationError, match="exceeds gate"):
            solve_camera_to_robot(
                camera_points, noisy, max_rms_m=1e-5)

    def test_versioned_calibration_persists_and_approves_3d_transform(self, tmp_path):
        store = CalibrationStore(tmp_path / "calibration")
        intrinsics = CameraIntrinsics(
            width=640, height=480,
            fx=500.0, fy=500.0, cx=320.0, cy=240.0,
            calibration_version=1)
        store.save(CalibrationArtifact(
            camera_id="cam", version=1, created_at=100.0,
            image_width=640, image_height=480,
            approved=False, approved_by=None,
            intrinsics=intrinsics,
        ))
        wizard = CalibrationWizard("cam", store)
        camera_points, robot_points, expected_rotation, expected_translation = (
            self._correspondences())

        pending = wizard.fit_camera_to_robot(
            camera_points,
            robot_points,
            image_width=640,
            image_height=480,
            camera_frame="overhead_camera_optical",
            robot_base_frame="arm_base",
            tool_frame="arm_tool0",
            workspace_frame="table_workspace",
        )
        assert pending.version == 2
        assert not pending.approved
        assert not pending.usable_for_3d_perception
        assert pending.extrinsics_rms_m == pytest.approx(0.0, abs=1e-10)
        assert np.allclose(
            pending.rotation_camera_to_robot, expected_rotation, atol=1e-8)
        assert np.allclose(
            pending.translation_camera_to_robot, expected_translation, atol=1e-8)
        with pytest.raises(CalibrationError, match="approved intrinsics"):
            pending.depth_pose_estimator()

        approved = wizard.approve_current("operator-42")
        assert approved.version == 3
        assert approved.usable_for_3d_perception
        assert approved.camera_frame == "overhead_camera_optical"
        assert approved.robot_base_frame == "arm_base"
        assert approved.tool_frame == "arm_tool0"
        assert approved.workspace_frame == "table_workspace"

        loaded = store.load_current("cam")
        assert loaded.version == 3
        assert loaded.usable_for_3d_perception
        assert np.allclose(
            loaded.rotation_camera_to_robot, expected_rotation, atol=1e-8)
        assert np.allclose(
            loaded.translation_camera_to_robot, expected_translation, atol=1e-8)
        estimate = loaded.depth_pose_estimator().project_pixel(
            320, 240, 1.0)
        assert estimate.position == pytest.approx((0.2, -0.1, 1.3))

    def test_3d_extrinsics_require_intrinsics_resolution_and_frame_names(self, tmp_path):
        store = CalibrationStore(tmp_path / "calibration")
        store.save(CalibrationArtifact(
            camera_id="cam", version=1, created_at=100.0,
            image_width=640, image_height=480,
            approved=False, approved_by=None,
            intrinsics=CameraIntrinsics(
                width=640, height=480,
                fx=500.0, fy=500.0, cx=320.0, cy=240.0,
                calibration_version=1),
        ))
        wizard = CalibrationWizard("cam", store)
        camera_points, robot_points, _, _ = self._correspondences()
        with pytest.raises(CalibrationError, match="resolution"):
            wizard.fit_camera_to_robot(
                camera_points, robot_points,
                image_width=320, image_height=240,
                camera_frame="camera", robot_base_frame="base")
        with pytest.raises(CalibrationError, match="camera_frame"):
            wizard.fit_camera_to_robot(
                camera_points, robot_points,
                image_width=640, image_height=480,
                camera_frame="", robot_base_frame="base")


class TestObservationPersistence:
    def test_round_trips_rgb_depth_detections_tracks_and_estimates(self, tmp_path):
        depth = np.full((4, 4), 0.75, dtype=np.float32)
        frame = make_frame(depth=depth)
        detection = Detection(
            object_id="box-1", class_name="box",
            position=(0.1, 0.2, 0.03), last_seen=frame.timestamp)
        track = SimpleNamespace(to_dict=lambda: {"track_id": "box-1"})
        estimate = ObjectEst(
            name="box-1",
            pose=np.asarray([0.1, 0.2, 0.03, 0.0]),
            cov_diag=np.asarray([1e-4, 1e-4, 2e-4, 1e-2]),
            identity_conf=0.95,
            visible=True,
        )
        store = CameraObservationStore(tmp_path / "observations")
        saved = store.save(
            frame, detections=[detection], tracks=[track],
            estimates={"box-1": estimate})
        loaded = store.load("cam", saved.record_id)
        assert loaded["image"].shape == (4, 4, 3)
        assert np.allclose(loaded["depth_m"], depth)
        assert loaded["metadata"]["detections"][0]["object_id"] == "box-1"
        assert loaded["metadata"]["estimates"]["box-1"]["visible"]
        assert store.list_recent("cam")[0]["record_id"] == saved.record_id

    def test_rejects_unsafe_camera_and_record_ids(self, tmp_path):
        store = CameraObservationStore(tmp_path)
        with pytest.raises(ObservationStoreError, match="camera_id"):
            store.load("../escape", "0000000000000001-00000001-0123456789ab")
        with pytest.raises(ObservationStoreError, match="record_id"):
            store.load("cam", "../escape")


class TestPerceptionService:
    def test_valid_frames_advance_tracks_and_persist_scene(self, tmp_path):
        camera = QueueCamera([make_frame(100.0), make_frame(100.1)])
        detector = ConstantDetector()
        store = CameraObservationStore(tmp_path / "observations")
        service = PerceptionService(
            camera, detector, calibration=make_calibration(),
            tracker=ObjectTracker(confirm_hits=1),
            observation_store=store)
        service.start()
        result = service.observe(now=100.1)
        assert result.accepted_frame
        assert result.usable_for_motion_review
        assert result.observation_record_id is not None
        assert len(result.detections) == 1
        scene = result.to_safety_scene(now=100.1)
        assert scene["calibration_version"] == 5
        assert "red-cube-1" in scene["objects"]
        assert store.load("cam", result.observation_record_id)["image"].shape == (4, 4, 3)
        service.stop()

    def test_approved_3d_calibration_can_gate_rgbd_perception(self, tmp_path):
        store = CalibrationStore(tmp_path / "calibration")
        store.save(CalibrationArtifact(
            camera_id="cam", version=1, created_at=100.0,
            image_width=4, image_height=4,
            approved=False, approved_by=None,
            intrinsics=CameraIntrinsics(
                width=4, height=4, fx=100.0, fy=100.0,
                cx=2.0, cy=2.0, calibration_version=1),
        ))
        wizard = CalibrationWizard("cam", store)
        camera_points = np.asarray([
            [0.0, 0.0, 0.0], [0.1, 0.0, 0.0],
            [0.0, 0.1, 0.0], [0.0, 0.0, 0.1],
        ])
        robot_points = camera_points + np.asarray([0.0, 0.0, 0.2])
        wizard.fit_camera_to_robot(
            camera_points, robot_points,
            image_width=4, image_height=4,
            camera_frame="camera_optical", robot_base_frame="arm_base")
        approved = wizard.approve_current("operator-3d")
        assert approved.usable_for_3d_perception
        camera = QueueCamera([make_frame(
            timestamp=100.0, calibration_version=approved.version)])
        service = PerceptionService(
            camera, ConstantDetector(), calibration=approved,
            tracker=ObjectTracker(confirm_hits=1),
            observation_store=CameraObservationStore(tmp_path / "observations"))
        service.start()
        result = service.observe(now=100.1)
        assert result.usable_for_motion_review
        assert result.frame["calibration_version"] == approved.version
        service.stop()

    def test_stale_and_mismatched_calibration_frames_never_update_tracks(self):
        stale = make_frame(timestamp=90.0)
        mismatched = make_frame(timestamp=100.0, calibration_version=2)
        camera = QueueCamera([stale, mismatched])
        detector = ConstantDetector()
        tracker = ObjectTracker(confirm_hits=1)
        service = PerceptionService(
            camera, detector, calibration=make_calibration(),
            tracker=tracker, max_frame_age_s=0.5)
        service.start()

        stale_result = service.observe(now=100.0)
        assert not stale_result.accepted_frame
        assert stale_result.reason == "camera_frame_stale"
        assert tracker.tracks == []
        assert detector.calls == 0

        mismatch_result = service.observe(now=100.1)
        assert not mismatch_result.accepted_frame
        assert mismatch_result.reason == "camera_calibration_version_mismatch"
        assert tracker.tracks == []
        assert detector.calls == 0
        service.stop()

    def test_missing_or_unapproved_calibration_blocks_detector(self):
        camera = QueueCamera([make_frame()])
        detector = ConstantDetector()
        service = PerceptionService(
            camera, detector, calibration=None,
            require_approved_calibration=True)
        service.start()
        result = service.observe(now=100.1)
        assert result.reason == "camera_calibration_required"
        assert detector.calls == 0
        service.stop()

    def test_detector_extrinsics_version_must_match_active_calibration(self):
        frame = make_frame()
        camera = QueueCamera([frame])
        detector = GeometricDetector(
            make_calibration(version=4).planar_extrinsics())
        service = PerceptionService(
            camera, detector, calibration=make_calibration(version=5))
        service.start()
        result = service.observe(now=100.1)
        assert result.reason == "detector_calibration_version_mismatch"
        service.stop()

    def test_camera_resolution_mismatch_blocks_detector(self):
        frame = CameraFrame.capture(
            "cam", np.zeros((5, 4, 3), dtype=np.uint8),
            timestamp=100.0, calibration_version=5)
        camera = QueueCamera([frame])
        detector = ConstantDetector()
        service = PerceptionService(
            camera, detector, calibration=make_calibration(width=4, height=4))
        service.start()
        result = service.observe(now=100.1)
        assert result.reason == "camera_resolution_mismatch"
        assert detector.calls == 0
        service.stop()

    def test_persistence_failure_does_not_mutate_live_tracker(self):
        class FailingStore:
            def save(self, *_args, **_kwargs):
                raise OSError("disk unavailable")

        camera = QueueCamera([make_frame()])
        tracker = ObjectTracker(confirm_hits=1)
        service = PerceptionService(
            camera, ConstantDetector(), calibration=make_calibration(),
            tracker=tracker, observation_store=FailingStore())
        service.start()
        result = service.observe(now=100.1)
        assert not result.accepted_frame
        assert result.reason == "observation_persistence_failed"
        assert result.persistence_error == "OSError"
        assert tracker.tracks == []
        service.stop()

    def test_unarchived_observation_is_preview_only(self):
        camera = QueueCamera([make_frame()])
        service = PerceptionService(
            camera, ConstantDetector(), calibration=make_calibration(),
            tracker=ObjectTracker(confirm_hits=1))
        service.start()
        result = service.observe(now=100.1)
        assert result.accepted_frame
        assert not result.usable_for_motion_review
        with pytest.raises(RuntimeError, match="persisted"):
            result.to_safety_scene(now=100.1)
        service.stop()

    def test_stored_scene_expires_before_later_motion_review(self, tmp_path):
        camera = QueueCamera([make_frame()])
        service = PerceptionService(
            camera, ConstantDetector(), calibration=make_calibration(),
            tracker=ObjectTracker(confirm_hits=1),
            observation_store=CameraObservationStore(
                tmp_path / "observations"))
        service.start()
        result = service.observe(now=100.1)
        with pytest.raises(RuntimeError, match="stale"):
            result.to_safety_scene(now=101.0, max_scene_age_s=0.5)
        service.stop()


class TestDepthPoseEstimator:
    def test_projects_rgbd_pixel_and_propagates_positive_uncertainty(self):
        intrinsics = CameraIntrinsics(
            width=640, height=480, fx=1000.0, fy=1000.0,
            cx=320.0, cy=240.0)
        estimator = DepthPoseEstimator(
            intrinsics,
            rotation_camera_to_robot=np.eye(3),
            translation_camera_to_robot=(0.5, 0.0, 0.2))
        estimate = estimator.project_pixel(420, 340, 1.0)
        assert estimate.position == pytest.approx((0.6, 0.1, 1.2))
        assert all(value > 0 for value in estimate.cov_diag)

    def test_uses_aligned_depth_map_and_rejects_missing_depth(self):
        intrinsics = CameraIntrinsics(
            width=4, height=4, fx=100.0, fy=100.0, cx=2.0, cy=2.0)
        estimator = DepthPoseEstimator(
            intrinsics,
            rotation_camera_to_robot=np.eye(3),
            translation_camera_to_robot=(0.0, 0.0, 0.0))
        frame = make_frame(depth=np.full((4, 4), 1.25, dtype=np.float32))
        estimate = estimator.project_frame_pixel(frame, 2, 2)
        assert estimate.position == pytest.approx((0.0, 0.0, 1.25))
        with pytest.raises(ValueError, match="does not contain an aligned depth map"):
            estimator.project_frame_pixel(make_frame(), 1, 1)

    def test_requires_explicit_camera_to_robot_extrinsics(self):
        intrinsics = CameraIntrinsics(
            width=20, height=20, fx=100.0, fy=100.0, cx=10.0, cy=10.0)
        with pytest.raises(TypeError, match="rotation_camera_to_robot"):
            DepthPoseEstimator(intrinsics)

    def test_distortion_is_applied_to_pixel_ray(self, monkeypatch):
        intrinsics = CameraIntrinsics(
            width=20, height=20, fx=100.0, fy=100.0,
            cx=10.0, cy=10.0, dist=(0.1, 0.0, 0.0, 0.0, 0.0))
        calls = []

        def undistort(points, _matrix, _dist):
            calls.append(points.copy())
            return np.asarray([[[0.02, -0.01]]], dtype=np.float64)

        monkeypatch.setitem(
            sys.modules, "cv2",
            SimpleNamespace(undistortPoints=undistort))
        estimator = DepthPoseEstimator(
            intrinsics,
            rotation_camera_to_robot=np.eye(3),
            translation_camera_to_robot=(0.0, 0.0, 0.0))
        estimate = estimator.project_pixel(10, 10, 2.0)
        assert estimate.position == pytest.approx((0.04, -0.02, 2.0))
        assert len(calls) == 3

    def test_rejects_invalid_depth_and_non_rigid_transform(self):
        intrinsics = CameraIntrinsics(
            width=20, height=20, fx=100.0, fy=100.0, cx=10.0, cy=10.0)
        estimator = DepthPoseEstimator(
            intrinsics,
            rotation_camera_to_robot=np.eye(3),
            translation_camera_to_robot=(0.0, 0.0, 0.0))
        with pytest.raises(ValueError, match="positive"):
            estimator.project_pixel(10, 10, 0.0)
        with pytest.raises(ValueError, match="orthonormal"):
            DepthPoseEstimator(
                intrinsics,
                rotation_camera_to_robot=np.diag([2.0, 1.0, 1.0]),
                translation_camera_to_robot=(0.0, 0.0, 0.0))


class TestPoseVisibility:
    def test_missed_tracks_are_not_marked_visible(self):
        tracker = ObjectTracker(confirm_hits=1)
        detection = Detection(
            object_id="box-1", class_name="box",
            position=(0.1, 0.1, 0.02), last_seen=100.0)
        tracker.update([detection], 100.0)
        assert tracker.confirmed()[0].misses == 0
        first = PoseEstimator().estimate(tracker.confirmed()[0], now=100.0)
        assert first.visible

        tracker.update([], 100.2)
        missed = PoseEstimator().estimate(tracker.confirmed()[0], now=100.2)
        assert not missed.visible
        assert missed.cov_diag[0] > first.cov_diag[0]
