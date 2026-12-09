"""Unit tests for rg_perception (platform spec §5, §17.1: calibration
computation, reprojection error, stale frames, object ID persistence,
occlusion, object crossing, detection loss, ambiguous association)."""

import numpy as np
import pytest
from rg_perception.calibration import (
    CalibrationError,
    PlanarExtrinsics,
    fit_homography,
)
from rg_perception.cameras.camera_source import CameraFrame, FrameHealth
from rg_perception.cameras.esp32_cam import extract_jpeg_frames, fetch_jpeg
from rg_perception.detection import extract_components
from rg_perception.detection.detector import Detection
from rg_perception.estimation import PoseEstimator, mahalanobis
from rg_perception.tracking import (
    ObjectTracker,
    TrackState,
    greedy_assignment,
    solve_assignment,
)
from rg_perception.verification import (
    ExpectedEffect,
    verify_observation,
)


# --------------------------------------------------------------------------- #
# Camera frames (§5.2, §17.1: stale frames)
# --------------------------------------------------------------------------- #
class TestCameraFrame:
    def _frame(self, **kw):
        image = np.zeros((4, 4, 3), dtype=np.uint8)
        frame = CameraFrame.capture("cam", image, timestamp=100.0,
                                    calibration_version=3)
        for key, value in kw.items():
            setattr(frame, key, value)
        return frame

    def test_fresh_frame_usable(self):
        frame = self._frame()
        assert frame.is_usable(now=100.2, required_calibration_version=3)

    def test_stale_frame_unusable(self):
        frame = self._frame()
        assert not frame.is_usable(now=102.0)          # age 2 s

    def test_calibration_mismatch_unusable(self):
        frame = self._frame()
        assert not frame.is_usable(now=100.1,
                                   required_calibration_version=4)

    def test_degraded_and_missing_image_unusable(self):
        assert not self._frame(health=FrameHealth.DEGRADED).is_usable(
            now=100.1)
        assert not self._frame(image=None).is_usable(now=100.1)


class TestMjpegParsing:
    def test_splits_complete_frames_and_keeps_remainder(self):
        stream = b"junk\xff\xd8A\xff\xd9mid\xff\xd8B\xff\xd9tail\xff\xd8"
        frames, rest = extract_jpeg_frames(stream)
        assert frames == [b"\xff\xd8A\xff\xd9", b"\xff\xd8B\xff\xd9"]
        assert rest == b"tail\xff\xd8"                # incomplete tail kept

    def test_no_frames(self):
        frames, rest = extract_jpeg_frames(b"\xff\xd8only-soi")
        assert frames == [] and rest == b"\xff\xd8only-soi"

    def test_failed_capture_is_none(self):
        assert fetch_jpeg("http://127.0.0.1:1/capture",
                          timeout=0.2, retries=1) is None


# --------------------------------------------------------------------------- #
# Homography calibration (§5.3, §17.1: reprojection error, invalid input)
# --------------------------------------------------------------------------- #
class TestHomography:
    def _correspondences(self, n=8, noise=0.0):
        rng = np.random.default_rng(7)
        world = rng.uniform(0.0, 0.2, (n, 2))
        image = 1000.0 * world + rng.normal(0, noise, (n, 2))
        return image, world

    def test_exact_mapping_zero_rms(self):
        image, world = self._correspondences()
        cal = fit_homography(image, world)
        assert cal.rms_m < 1e-9
        assert not cal.approved                 # §5.3: operator must approve

    def test_noisy_mapping_within_gate(self):
        image, world = self._correspondences(noise=0.05)
        cal = fit_homography(image, world)
        assert cal.rms_m <= cal.max_rms_m

    def test_rms_gate_refuses_calibration(self):
        image, world = self._correspondences(n=12, noise=0.6)
        with pytest.raises(CalibrationError):
            fit_homography(image, world, max_rms_m=1e-4)

    def test_too_few_correspondences(self):
        with pytest.raises(CalibrationError):
            fit_homography([[0, 0], [1, 1], [2, 2]],
                            [[0, 0], [1, 1], [2, 2]])

    def test_planar_extrinsics_pixel_to_world(self):
        image = np.array([[0, 0], [100, 0], [0, 100], [100, 100]], float)
        world = np.array([[0, 0], [0.1, 0], [0, 0.1], [0.1, 0.1]], float)
        cal = fit_homography(image, world)
        ex = PlanarExtrinsics(homography=cal, table_z=0.0)
        assert ex.pixel_to_world(100, 0)[:2] == pytest.approx((0.1, 0.0),
                                                              abs=1e-6)


# --------------------------------------------------------------------------- #
# Connected components (§5.4 baseline, dependency-free)
# --------------------------------------------------------------------------- #
class TestComponents:
    def test_extracts_two_blobs(self):
        mask = np.zeros((20, 20), dtype=bool)
        mask[2:6, 2:6] = True
        mask[10:15, 12:16] = True
        components = extract_components(mask, min_area_px=4)
        assert len(components) == 2
        assert components[0].area_px >= components[1].area_px

    def test_small_components_filtered(self):
        mask = np.zeros((10, 10), dtype=bool)
        mask[0, 0] = True                          # 1 px: filtered
        mask[5:8, 5:8] = True
        assert len(extract_components(mask, min_area_px=4)) == 1


# --------------------------------------------------------------------------- #
# Tracking (§5.5, §17.1: ID persistence, occlusion, crossing, loss,
# reappearance, ambiguous association)
# --------------------------------------------------------------------------- #
def det(obj_id, cls, pos, t):
    return Detection(object_id=obj_id, class_name=cls, position=pos,
                     last_seen=t)


class TestAssignment:
    def test_optimal_beats_greedy_on_crossing(self):
        cost = np.array([[0.1, 0.2],
                         [0.15, 5.0]])
        opt = solve_assignment(cost)
        assert sum(cost[i, j] for i, j in opt) < \
            sum(cost[i, j] for i, j in greedy_assignment(cost))

    def test_rectangular_and_empty(self):
        assert solve_assignment(np.zeros((0, 0))) == []
        pairs = solve_assignment(np.array([[1.0, 0.1], [0.2, 2.0]]))
        assert sorted(pairs) == [(0, 1), (1, 0)]

    def test_inf_entries_never_matched(self):
        pairs = solve_assignment(np.array([[np.inf, 1.0], [np.inf, 2.0]]))
        assert (0, 1) in pairs and not any(i == 1 for i, _ in pairs)


class TestTracker:
    def test_id_persistence_and_confirmation(self):
        tracker = ObjectTracker(confirm_hits=2)
        for t in range(3):
            tracker.update([det("red-0", "red_cube", (0.1 + 0.001 * t, 0, 0.02),
                                float(t))], float(t))
        confirmed = tracker.confirmed()
        assert len(confirmed) == 1
        assert confirmed[0].track_id == "red-0"
        assert confirmed[0].state is TrackState.CONFIRMED

    def test_tentative_until_confirm_hits(self):
        tracker = ObjectTracker(confirm_hits=2)
        tracker.update([det("red-0", "red_cube", (0.1, 0, 0.02), 0.0)], 0.0)
        assert tracker.confirmed() == []
        assert tracker.find("red-0").state is TrackState.TENTATIVE

    def test_occlusion_not_immediately_lost(self):
        tracker = ObjectTracker(confirm_hits=1, max_misses=5)
        tracker.update([det("red-0", "red_cube", (0.1, 0, 0.02), 0.0)], 0.0)
        assert tracker.confirmed()
        for t in range(1, 4):                       # brief occlusion
            tracker.update([], float(t))
        assert tracker.find("red-0").state is TrackState.CONFIRMED

    def test_lost_after_max_misses(self):
        tracker = ObjectTracker(confirm_hits=1, max_misses=5)
        tracker.update([det("red-0", "red_cube", (0.1, 0, 0.02), 0.0)], 0.0)
        for t in range(1, 8):
            tracker.update([], float(t))
        assert tracker.find("red-0").state is TrackState.LOST

    def test_reappearance_regains_track(self):
        tracker = ObjectTracker(confirm_hits=2, max_misses=2)
        tracker.update([det("red-0", "red_cube", (0.1, 0, 0.02), 0.0)], 0.0)
        tracker.update([det("red-0", "red_cube", (0.1, 0, 0.02), 1.0)], 1.0)
        assert tracker.find("red-0").state is TrackState.CONFIRMED
        for t in range(2, 6):
            tracker.update([], float(t))
        assert tracker.find("red-0").state is TrackState.LOST
        tracker.update([det("red-0", "red_cube", (0.1, 0, 0.02), 6.0)], 6.0)
        track = tracker.find("red-0")
        assert track.state is TrackState.TENTATIVE  # re-associated, fresh hits

    def test_crossing_objects_keep_ids(self):
        tracker = ObjectTracker(confirm_hits=1)
        # a sweeps +x, b sweeps -x: they cross between frames 3 and 4.
        # Association is velocity-predicted, so identities survive the
        # crossing (§5.5).
        for t in range(6):
            tracker.update([
                det("red-0", "red_cube", (0.10 + 0.008 * t, 0, 0.02), float(t)),
                det("blue-0", "blue_cube", (0.16 - 0.008 * t, 0, 0.02),
                    float(t))], float(t))
        red = tracker.find("red-0")
        blue = tracker.find("blue-0")
        assert red.position[0] > blue.position[0]   # they crossed over
        assert red.class_name == "red_cube"          # identities did not swap
        assert blue.class_name == "blue_cube"

    def test_velocity_estimated(self):
        tracker = ObjectTracker(confirm_hits=1)
        for t in range(4):
            tracker.update([det("red-0", "red_cube", (0.1 + 0.01 * t, 0,
                                                     0.02), float(t))],
                           float(t))
        assert tracker.find("red-0").velocity[0] > 0


# --------------------------------------------------------------------------- #
# Estimation + verification (§5.6, §9.3)
# --------------------------------------------------------------------------- #
class TestVerification:
    def _tracks(self, tracker):
        return tracker.confirmed()

    def test_lifted_object_verified(self):
        tracker = ObjectTracker(confirm_hits=1)
        tracker.update([det("red-0", "red_cube", (0.1, 0, 0.09), 5.0)], 5.0)
        ev = verify_observation(
            ExpectedEffect("red-0", "object_lifted",
                           target_pose=(0.1, 0, 0.02, 0.0)),
            self._tracks(tracker), now=5.1)
        assert ev.matched and ev.verified and ev.fault_hypotheses == []

    def test_failed_grasp_suggests_faults(self):
        tracker = ObjectTracker(confirm_hits=1)
        tracker.update([det("red-0", "red_cube", (0.1, 0, 0.02), 5.0)], 5.0)
        ev = verify_observation(
            ExpectedEffect("red-0", "object_lifted",
                           target_pose=(0.1, 0, 0.02, 0.0)),
            self._tracks(tracker), now=5.1)
        assert ev.matched and not ev.verified
        assert "f_miss" in ev.fault_hypotheses       # rg_core vocabulary
        assert "f_slip" in ev.fault_hypotheses

    def test_missing_object_is_perception_fault(self):
        ev = verify_observation(
            ExpectedEffect("ghost-0", "object_at_pose",
                           target_pose=(0.1, 0, 0.02, 0.0)),
            [], now=5.1)
        assert not ev.matched and not ev.verified
        assert "f_perception" in ev.fault_hypotheses

    def test_stale_observation_flagged(self):
        tracker = ObjectTracker(confirm_hits=1)
        tracker.update([det("red-0", "red_cube", (0.5, 0, 0.02), 1.0)], 1.0)
        ev = verify_observation(
            ExpectedEffect("red-0", "object_at_pose",
                           target_pose=(0.1, 0, 0.02, 0.0)),
            self._tracks(tracker), now=5.0)
        assert "stale_perception" in ev.fault_hypotheses

    def test_pose_estimator_feeds_belief(self):
        tracker = ObjectTracker(confirm_hits=1)
        tracker.update([det("red-0", "red_cube", (0.12, -0.05, 0.02, ),
                            5.0)], 5.0)
        track = tracker.find("red-0")
        est = PoseEstimator().estimate(track, now=5.1)
        assert est.name == "red-0"
        assert est.pose.shape == (4,)
        assert est.visible is True


def test_mahalanobis_scale():
    cov = np.array([1e-4, 1e-4, 2e-4, 1e-2])
    assert mahalanobis([0, 0, 0, 0], [0.01, 0, 0, 0], cov) == \
        pytest.approx(1.0)                            # 1 sigma = distance 1
