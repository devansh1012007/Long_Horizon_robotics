"""Robot Studio local gateway, authentication, lease and jog API tests."""
import json
import math
import threading

import pytest
import time
from types import SimpleNamespace

from fastapi.testclient import TestClient

from rg_robot.interfaces.robot_adapter import (
    CommandAck, GripperCommand, GripperReading, JointReading, RobotAdapter, RobotCapabilities,
    RobotState, StopMode, TelemetrySample,
)
from rg_robot.profiles.robot_profile import GripperSpec, RobotProfile
from rg_perception.calibration import CalibrationStore
from rg_runtime.local.runtime import LocalRobotRuntime
from rg_runtime.orchestration import ManipulationTaskManager
from rg_runtime.studio_api import RobotStudioRegistry, create_app
from rg_runtime.safety.articulated_supervisor import ArticulatedSafetyVerdict

GATEWAY_TOKEN = "robot-studio-test-gateway-secret-" + ("x" * 24)


class AcceptingSafetySupervisor:
    def review_trajectory(self, trajectory, scene=None, now=None, hardware_fault=False):
        return ArticulatedSafetyVerdict(
            accepted=not hardware_fault,
            reason="hardware_fault_state" if hardware_fault else "ok",
            checked_profile_version=1,
            checked_calibration_version=0,
            checked_at=now or time.time(),
        )


class FakeAdapter(RobotAdapter):
    adapter_name = "fake_adapter"

    def __init__(self, *, environment="kinematic_simulation", joint_feedback=True):
        self.environment = environment
        self.feedback = joint_feedback
        self.connected = False
        self.position = 0.0
        self.stop_count = 0
        self.commands = []
        self.gripper_commands = []
        self.gripper_supported = False
        self.gripper_state = "open"

    def connect(self, profile):
        self.connected = True
        self.position = 0.0

    def disconnect(self):
        self.connected = False

    def get_capabilities(self):
        return RobotCapabilities(
            device_id="studio-test-arm",
            adapter="fake_adapter",
            actuator_count=1,
            joint_control=True,
            joint_feedback=self.feedback,
            gripper=self.gripper_supported,
            velocity_control=True,
            emergency_stop_input=(self.environment == "hardware"),
        )

    def get_robot_state(self):
        return RobotState(
            connected=self.connected,
            joints=[
                JointReading(
                    name="joint_1",
                    commanded=self.position,
                    measured=self.position if self.feedback else None,
                    velocity=0.0 if self.feedback else None,
                )
            ] if self.connected else [],
            gripper=GripperReading(
                state=self.gripper_state,
                commanded_width=(0.08 if self.gripper_state == "open" else 0.0),
                measured_width=(0.08 if self.gripper_state == "open" else 0.0),
            ),
            timestamp=time.time(),
        )

    def get_telemetry(self):
        if not self.connected:
            return None
        return TelemetrySample(self.get_robot_state(), sequence=len(self.commands))

    def move_to_joint_positions(self, positions, duration_s, command_id=None):
        self.position = float(positions["joint_1"])
        self.commands.append((dict(positions), duration_s, command_id))
        return CommandAck(
            command_id=command_id or f"test-command-{len(self.commands)}",
            status="accepted",
        )

    def command_gripper(self, command: GripperCommand):
        if not self.gripper_supported:
            raise RuntimeError("fake gripper is not configured")
        width = command.width
        if width is None:
            width = 0.08 if command.open else 0.0
        self.gripper_state = "open" if width > 0.000001 else "closed"
        self.gripper_commands.append(command)
        return CommandAck(
            command_id=f"fake-gripper-{len(self.gripper_commands)}",
            status="accepted",
        )
    def stop(self, mode=StopMode.HOLD):
        self.stop_count += 1


def make_profile(*, require_camera=False):
    return RobotProfile.from_dict({
        "robot": {
            "id": "studio-test-arm",
            "name": "Studio Test Arm",
            "manufacturer": "test",
            "model": "one-joint-fixture",
            "adapter": "fake_adapter",
        },
        "version": 1,
        "calibration_version": 0,
        "kinematics": {"model_type": "none", "joint_order": ["joint_1"]},
        "actuators": [{
            "joint": "joint_1",
            "type": "custom",
            "min_position": -1.0,
            "max_position": 1.0,
            "max_velocity": 0.5,
        }],
        "workspace": {
            "min": [-1.0, -1.0, -1.0],
            "max": [1.0, 1.0, 1.0],
        },
        "safety": {
            "require_calibration": False,
            "require_camera": require_camera,
            "maximum_command_age_ms": 500,
        },
        "communication": {"transport": "none"},
    })


def make_client(*, environment="kinematic_simulation", joint_feedback=True):
    adapter = FakeAdapter(
        environment=environment, joint_feedback=joint_feedback)
    runtime = LocalRobotRuntime(
        make_profile(require_camera=(environment == "hardware")),
        adapter,
        safety_supervisor=AcceptingSafetySupervisor(),
    )
    registry = RobotStudioRegistry()
    registry.register(
        runtime,
        authorized_user_ids=["operator-a", "operator-b"],
    )
    return TestClient(create_app(registry, gateway_token=GATEWAY_TOKEN)), adapter, registry


def headers(operator="operator-a"):
    return {
        "X-RG-Gateway-Token": GATEWAY_TOKEN,
        "X-RG-Operator-ID": operator,
    }


class TestGatewayAuthentication:
    def test_gateway_secret_and_operator_identity_are_required(self):
        client, _, _ = make_client()
        assert client.get("/api/v1/robots").status_code == 401
        assert client.get(
            "/api/v1/robots",
            headers={"X-RG-Gateway-Token": GATEWAY_TOKEN},
        ).status_code == 401
        assert client.get("/health").json()["status"] == "ok"

    def test_gateway_requires_a_high_entropy_secret_at_startup(self):
        try:
            create_app(RobotStudioRegistry(), gateway_token="too-short")
        except ValueError as exc:
            assert "at least 32 characters" in str(exc)
        else:
            raise AssertionError("weak gateway secret was accepted")


class TestRobotRegistryAndLease:
    def test_registered_robot_is_disconnected_until_local_connect(self):
        client, _, _ = make_client()
        response = client.get("/api/v1/robots", headers=headers())
        assert response.status_code == 200
        robot = response.json()["robots"][0]
        assert robot["robot"]["id"] == "studio-test-arm"
        assert robot["diagnostics"]["connected"] is False
        assert robot["viewer"]["available"] is False
        assert client.get(
            "/api/v1/robots",
            headers=headers("operator-outsider"),
        ).json()["robots"] == []

        connected = client.post(
            "/api/v1/robots/studio-test-arm/connect", headers=headers())
        assert connected.status_code == 200
        assert connected.json()["diagnostics"]["connected"] is True

    def test_expired_armed_lease_is_disarmed_before_new_operator_acquires(self):
        client, _, registry = make_client()
        client.post("/api/v1/robots/studio-test-arm/connect", headers=headers())

        first = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers("operator-a"),
            json={"mode": "manual", "ttl_s": 10},
        )
        assert first.status_code == 200
        first_session = first.json()["lease"]["session_id"]
        assert len(first_session.removeprefix("sess-")) == 32

        armed = client.post(
            "/api/v1/robots/studio-test-arm/arm",
            headers=headers("operator-a"),
            json={"session_id": first_session, "explicit_confirmation": True},
        )
        assert armed.status_code == 200
        handle = registry.get("studio-test-arm", "operator-a")
        assert handle.armed_session_id == first_session
        assert handle.runtime.state_machine.state.value == "armed"

        expired = handle.lease_manager.active("studio-test-arm")
        assert expired is not None
        expired.expires_at = time.time() - 1.0

        second = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers("operator-b"),
            json={"mode": "manual", "ttl_s": 10},
        )
        assert second.status_code == 200
        assert second.json()["lease"]["user_id"] == "operator-b"
        assert handle.armed_session_id is None
        assert handle.runtime.state_machine.state.value == "idle"

    def test_one_operator_lease_blocks_a_second_operator(self):
        client, _, _ = make_client()
        client.post("/api/v1/robots/studio-test-arm/connect", headers=headers())
        first = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers("operator-a"),
            json={"mode": "manual", "ttl_s": 10},
        )
        assert first.status_code == 200
        session_id = first.json()["lease"]["session_id"]

        second = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers("operator-b"),
            json={"mode": "manual", "ttl_s": 10},
        )
        assert second.status_code == 423

        wrong_owner = client.post(
            "/api/v1/robots/studio-test-arm/control-lease/heartbeat",
            headers=headers("operator-b"),
            json={"session_id": session_id, "ttl_s": 10},
        )
        assert wrong_owner.status_code == 403

    def test_authorized_observer_can_request_software_stop_without_lease_ownership(self):
        client, adapter, registry = make_client()
        client.post(
            "/api/v1/robots/studio-test-arm/connect",
            headers=headers("operator-a"),
        )
        lease = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers("operator-a"),
            json={"mode": "manual"},
        ).json()["lease"]
        armed = client.post(
            "/api/v1/robots/studio-test-arm/arm",
            headers=headers("operator-a"),
            json={"session_id": lease["session_id"], "explicit_confirmation": True},
        )
        assert armed.status_code == 200

        stopped = client.post(
            "/api/v1/robots/studio-test-arm/stop",
            headers=headers("operator-b"),
            json={},
        )
        assert stopped.status_code == 200
        assert stopped.json()["stopped"] is True
        assert adapter.stop_count == 1
        handle = registry.get("studio-test-arm", "operator-a")
        # A software stop disarms, but it does not steal or release the
        # owning operator's lease.
        assert handle.armed_session_id is None
        active = handle.active_lease()
        assert active is not None
        assert active.user_id == "operator-a"
        assert active.session_id == lease["session_id"]


    def test_other_authorized_operator_cannot_disconnect_active_lease_owner(self):
        client, adapter, registry = make_client()
        client.post(
            "/api/v1/robots/studio-test-arm/connect",
            headers=headers("operator-a"),
        )
        lease = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers("operator-a"),
            json={"mode": "manual"},
        ).json()["lease"]

        denied = client.post(
            "/api/v1/robots/studio-test-arm/disconnect",
            headers=headers("operator-b"),
        )
        assert denied.status_code == 423
        assert adapter.connected is True
        assert adapter.stop_count == 0
        active = registry.get("studio-test-arm", "operator-a").active_lease()
        assert active is not None
        assert active.session_id == lease["session_id"]
        assert active.user_id == "operator-a"

        owner_disconnect = client.post(
            "/api/v1/robots/studio-test-arm/disconnect",
            headers=headers("operator-a"),
        )
        assert owner_disconnect.status_code == 200
        assert adapter.connected is False


    def test_manual_jog_requires_lease_and_explicit_arm(self):
        client, adapter, _ = make_client()
        client.post("/api/v1/robots/studio-test-arm/connect", headers=headers())
        no_lease = client.post(
            "/api/v1/robots/studio-test-arm/jog-step",
            headers=headers(),
            json={"session_id": "missing-session", "joint": "joint_1", "direction": 1},
        )
        assert no_lease.status_code == 423
        assert adapter.commands == []

        lease = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers(),
            json={"mode": "manual"},
        ).json()["lease"]
        session_id = lease["session_id"]

        not_armed = client.post(
            "/api/v1/robots/studio-test-arm/jog-step",
            headers=headers(),
            json={"session_id": session_id, "joint": "joint_1", "direction": 1},
        )
        assert not_armed.status_code == 423
        assert adapter.commands == []

        armed = client.post(
            "/api/v1/robots/studio-test-arm/arm",
            headers=headers(),
            json={"session_id": session_id, "explicit_confirmation": True},
        )
        assert armed.status_code == 200

        moved = client.post(
            "/api/v1/robots/studio-test-arm/jog-step",
            headers=headers(),
            json={
                "session_id": session_id,
                "joint": "joint_1",
                "direction": 1,
                "speed_rad_s": 0.1,
                "duration_s": 0.1,
            },
        )
        assert moved.status_code == 200
        assert moved.json()["accepted"] is True
        assert math.isclose(adapter.position, 0.01, rel_tol=0.0, abs_tol=1e-12)
        assert len(adapter.commands) == 1

    def test_jog_cannot_exceed_profile_joint_limit(self):
        client, adapter, _ = make_client()
        client.post("/api/v1/robots/studio-test-arm/connect", headers=headers())
        lease = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers(),
            json={"mode": "manual"},
        ).json()["lease"]
        session_id = lease["session_id"]
        client.post(
            "/api/v1/robots/studio-test-arm/arm",
            headers=headers(),
            json={"session_id": session_id, "explicit_confirmation": True},
        )
        adapter.position = 0.999
        response = client.post(
            "/api/v1/robots/studio-test-arm/jog-step",
            headers=headers(),
            json={
                "session_id": session_id,
                "joint": "joint_1",
                "direction": 1,
                "speed_rad_s": 0.25,
                "duration_s": 0.15,
            },
        )
        assert response.status_code == 409
        assert "position limit" in response.json()["detail"]
        assert adapter.position == 0.999

    def test_open_loop_hardware_jog_is_rejected_before_actuator_command(self):
        client, adapter, registry = make_client(
            environment="hardware", joint_feedback=False)
        client.post("/api/v1/robots/studio-test-arm/connect", headers=headers())
        # Simulate a runtime whose commissioning approval was completed by
        # the trusted local operator. This isolates the feedback-capability
        # interlock exercised by the following jog request.
        handle = registry.get("studio-test-arm", "operator-a")
        from rg_runtime.execution.state_machine import ExecutionState
        handle.runtime.state_machine.transition(
            ExecutionState.IDLE, "test fixture: commissioning approved")
        lease = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers(),
            json={"mode": "manual"},
        ).json()["lease"]
        session_id = lease["session_id"]
        handle.armed_session_id = session_id
        jog = client.post(
            "/api/v1/robots/studio-test-arm/jog-step",
            headers=headers(),
            json={
                "session_id": session_id,
                "joint": "joint_1",
                "direction": 1,
            },
        )
        assert jog.status_code == 409
        assert "measured joint feedback" in jog.json()["detail"]
        assert adapter.commands == []

    def test_release_lease_sends_stop_and_removes_control(self):
        client, adapter, _ = make_client()
        client.post("/api/v1/robots/studio-test-arm/connect", headers=headers())
        lease = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers(),
            json={"mode": "manual"},
        ).json()["lease"]
        response = client.request(
            "DELETE",
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers(),
            json={"session_id": lease["session_id"]},
        )
        assert response.status_code == 200
        assert adapter.stop_count == 1
        assert response.json()["released"] is True

    def test_browser_cannot_register_arbitrary_device_or_transport(self):
        client, adapter, registry = make_client()
        response = client.post(
            "/api/v1/robots/arbitrary/connect",
            headers=headers(),
            json={"port": "/dev/ttyUSB0", "adapter": "esp32_servo"},
        )
        assert response.status_code == 404
        assert adapter.connected is False
        assert len(registry) == 1


class FreshCalibrationFrame:
    camera_id = "camera-test"
    width = 640
    height = 480

    def is_usable(self, now, max_age_s=0.5):
        return True


class CalibrationCamera:
    def __init__(self, *, width=640, height=480, opened=True):
        self.width = width
        self.height = height
        self.opened = opened

    def is_open(self):
        return self.opened

    def capture(self, calibration_version=0):
        frame = FreshCalibrationFrame()
        frame.width = self.width
        frame.height = self.height
        return frame if self.opened else None


class TestCameraAndCalibration:
    def test_missing_camera_service_is_not_reported_as_live(self):
        client, _, _ = make_client()
        response = client.get(
            "/api/v1/robots/studio-test-arm/camera",
            headers=headers(),
        )
        assert response.status_code == 200
        body = response.json()
        assert body["available"] is False
        assert body["frozen"] is True
        assert body["image_data_url"] is None
        assert body["reason"] == "no_camera_perception_service_registered"

    def test_planar_calibration_is_pending_until_separate_approval(self, tmp_path):
        adapter = FakeAdapter()
        runtime = LocalRobotRuntime(
            make_profile(),
            adapter,
            safety_supervisor=AcceptingSafetySupervisor(),
        )
        store = CalibrationStore(tmp_path / "calibrations")
        registry = RobotStudioRegistry()
        registry.register(
            runtime,
            perception=SimpleNamespace(camera=CalibrationCamera(), calibration=None),
            calibration_store=store,
            camera_id="camera-test",
            authorized_user_ids=["operator-a"],
        )
        client = TestClient(create_app(registry, gateway_token=GATEWAY_TOKEN))

        fit = client.post(
            "/api/v1/robots/studio-test-arm/calibration/fit-planar",
            headers=headers(),
            json={
                "image_points": [[0, 0], [100, 0], [0, 100], [100, 100]],
                "world_points": [[0, 0], [0.1, 0], [0, 0.1], [0.1, 0.1]],
                "image_width": 640,
                "image_height": 480,
                "table_z": 0.0,
            },
        )
        assert fit.status_code == 200, fit.text
        assert fit.json()["approved"] is False
        assert fit.json()["version"] == 1
        assert fit.json()["rms_m"] <= 0.005

        status = client.get(
            "/api/v1/robots/studio-test-arm/calibration",
            headers=headers(),
        )
        assert status.status_code == 200
        assert status.json()["available"] is True
        assert status.json()["approved"] is False
        assert status.json()["active_for_runtime"] is False
        assert status.json()["versions"] == [1]

        approval = client.post(
            "/api/v1/robots/studio-test-arm/calibration/approve",
            headers=headers(),
            json={},
        )
        assert approval.status_code == 200, approval.text
        assert approval.json()["approved"] is True
        assert approval.json()["version"] == 2
        assert store.versions("camera-test") == [1, 2]

        # Approval is intentionally not the same as activation. A trusted
        # local host must load the new artifact into perception and advance
        # the profile calibration version.
        handle = registry.get("studio-test-arm", "operator-a")
        assert handle.runtime.profile.calibration_version == 0
        assert handle.perception.calibration is None
        handle.runtime.profile.calibration_version = 2
        handle.perception.calibration = store.load_current("camera-test")
        active_status = client.get(
            "/api/v1/robots/studio-test-arm/calibration",
            headers=headers(),
        )
        assert active_status.status_code == 200
        assert active_status.json()["active_for_runtime"] is True

    def test_calibration_access_is_tenant_scoped(self, tmp_path):
        adapter = FakeAdapter()
        runtime = LocalRobotRuntime(make_profile(), adapter)
        registry = RobotStudioRegistry()
        registry.register(
            runtime,
            perception=SimpleNamespace(camera=CalibrationCamera()),
            calibration_store=CalibrationStore(tmp_path / "calibrations"),
            camera_id="camera-test",
            authorized_user_ids=["operator-a"],
        )
        client = TestClient(create_app(registry, gateway_token=GATEWAY_TOKEN))
        response = client.get(
            "/api/v1/robots/studio-test-arm/calibration",
            headers=headers("operator-b"),
        )
        assert response.status_code == 404

    def test_calibration_rejects_dimensions_that_do_not_match_camera(self, tmp_path):
        runtime = LocalRobotRuntime(make_profile(), FakeAdapter())
        registry = RobotStudioRegistry()
        registry.register(
            runtime,
            perception=SimpleNamespace(camera=CalibrationCamera(width=320, height=240)),
            calibration_store=CalibrationStore(tmp_path / "calibrations"),
            camera_id="camera-test",
            authorized_user_ids=["operator-a"],
        )
        client = TestClient(create_app(registry, gateway_token=GATEWAY_TOKEN))
        response = client.post(
            "/api/v1/robots/studio-test-arm/calibration/fit-planar",
            headers=headers(),
            json={
                "image_points": [[0, 0], [100, 0], [0, 100], [100, 100]],
                "world_points": [[0, 0], [0.1, 0], [0, 0.1], [0.1, 0.1]],
                "image_width": 640,
                "image_height": 480,
                "table_z": 0.0,
            },
        )
        assert response.status_code == 422
        assert "does not match fresh camera frame" in response.json()["detail"]
        assert registry.get("studio-test-arm", "operator-a").calibration_store.versions("camera-test") == []



class FakeVerifiedTrack:
    def __init__(self, z, *, confidence=0.98, track_id="red-0"):
        self.track_id = track_id
        self.class_name = "red_cube"
        self.visible = True
        self.position = (0.10, 0.0, z)
        self.orientation = (0.0, 0.0, 0.0)
        self.confidence = confidence
        self.last_seen = time.time()


class FakePersistedObservation:
    def __init__(self, *, z, record_id, confidence=0.98):
        self.camera_available = True
        self.accepted_frame = True
        self.reason = None
        self.persistence_error = None
        self.observation_record_id = record_id
        self.tracks = [FakeVerifiedTrack(z, confidence=confidence)]
        self.detections = [
            SimpleNamespace(
                object_id="red-0",
                position=(0.10, 0.0, z),
                dimensions=(0.02, 0.02, 0.02),
            )
        ]
        self.usable_for_motion_review = True
        self._timestamp = time.time()

    def to_safety_scene(self, *, now=None, max_scene_age_s=0.5):
        return {
            "camera_id": "test-camera",
            "frame_id": 1,
            "timestamp": self._timestamp,
            "calibration_version": 0,
            "objects": {},
        }


class FakeTaskPerception:
    def __init__(self, observations, *, after_observation=None):
        self.observations = list(observations)
        self.last = self.observations[-1]
        self.calls = 0
        self.after_observation = after_observation

    def observe(self):
        if self.observations:
            self.last = self.observations.pop(0)
        self.calls += 1
        if self.after_observation is not None:
            self.after_observation(self.calls)
        return self.last


def make_manipulation_fixture(observations, tmp_path):
    client, adapter, registry = make_client()
    handle = registry.get("studio-test-arm", "operator-a")
    handle.runtime.ledger_path = tmp_path / "robot-studio-execution.jsonl"
    handle.runtime.profile.gripper = GripperSpec(
        type="parallel_jaw", max_width=0.08, min_width=0.0)
    adapter.gripper_supported = True

    perception = FakeTaskPerception(observations)
    handle.perception = perception
    handle.manipulation_manager = ManipulationTaskManager(
        handle.runtime,
        perception,
        perception_lock=handle.perception_lock,
        verification_confidence=0.90,
        observation_max_age_s=0.5,
    )
    connected = client.post(
        "/api/v1/robots/studio-test-arm/connect", headers=headers())
    assert connected.status_code == 200
    lease = client.post(
        "/api/v1/robots/studio-test-arm/control-lease",
        headers=headers(),
        json={"mode": "manual", "ttl_s": 15},
    )
    assert lease.status_code == 200
    return client, adapter, registry, lease.json()["lease"]["session_id"]


def make_pick_task_payload(*, recovery_trajectories=None):
    trajectory = {
        "joint_names": ["joint_1"],
        "times": [0.0, 1.0],
        "positions": [[0.0], [0.1]],
    }
    plan = {
        "skill": "pick",
        "trajectory": trajectory,
        "gripper_command": {"open": False},
        "expected_effect": {
            "object_id": "red-0",
            "predicate": "object_lifted",
            "target_pose": [0.10, 0.0, 0.02, 0.0],
            "lift_height_m": 0.05,
        },
    }
    if recovery_trajectories is not None:
        plan["recovery_trajectories"] = recovery_trajectories
    return {
        "task_graph": {
            "task_id": "pick-red-cube",
            "goal": "Pick the red cube",
            "subgoals": [{
                "id": "pick-red",
                "skill": "pick",
                "args": {"obj": "red_cube"},
                "pre": ["reachable(red_cube)", "gripper_empty"],
                "eff": ["holding(red_cube)"],
            }],
            "depends_on": [],
            "invariants": [],
        },
        "step_plans": {"pick-red": plan},
    }


class TestVerifiedManipulationTasks:
    def test_task_advances_only_after_fresh_persisted_effect_verification(self, tmp_path):
        client, adapter, registry, session_id = make_manipulation_fixture([
            FakePersistedObservation(z=0.02, record_id="obs-before"),
            FakePersistedObservation(z=0.09, record_id="obs-after"),
        ], tmp_path)
        created = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(),
            json=make_pick_task_payload(),
        )
        assert created.status_code == 200, created.text
        task_id = created.json()["task_id"]

        executed = client.post(
            f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/execute",
            headers=headers(),
            json={"session_id": session_id, "explicit_confirmation": True},
        )
        assert executed.status_code == 200, executed.text
        assert executed.json()["status"] == "completed"
        assert executed.json()["verified_steps"] == ["pick-red"]
        step = executed.json()["steps"][0]
        assert step["status"] == "verified"
        assert step["last_outcome"]["observation_record_id"] == "obs-after"
        assert adapter.commands and len(adapter.commands) == 1
        assert len(adapter.gripper_commands) == 1
        assert adapter.gripper_state == "closed"

        handle = registry.get("studio-test-arm", "operator-a")
        verified_entries = [
            entry for entry in handle.runtime.ledger.entries
            if entry.stage.value == "effect_verified"
        ]
        assert len(verified_entries) == 1
        assert verified_entries[0].observation_id == "obs-after"
        assert verified_entries[0].effect_verified is True

        assert len(client.get(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers("operator-b"),
        ).json()["tasks"]) == 0

    def test_failed_effect_creates_recovery_proposal_without_automatic_retry(self, tmp_path):
        recovery_trajectory = {
            "joint_names": ["joint_1"],
            "times": [0.0, 1.0],
            "positions": [[0.0], [0.05]],
        }
        client, adapter, _, session_id = make_manipulation_fixture([
            FakePersistedObservation(z=0.02, record_id="obs-before"),
            FakePersistedObservation(z=0.02, record_id="obs-failed"),
        ], tmp_path)
        payload = make_pick_task_payload(recovery_trajectories={
            "correction_move": recovery_trajectory,
            "regrasp_replace": recovery_trajectory,
        })
        created = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(),
            json=payload,
        )
        assert created.status_code == 200, created.text
        task_id = created.json()["task_id"]

        failed = client.post(
            f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/execute",
            headers=headers(),
            json={"session_id": session_id, "explicit_confirmation": True},
        )
        assert failed.status_code == 200, failed.text
        assert failed.json()["status"] == "recovery_required"
        step = failed.json()["steps"][0]
        assert step["status"] == "recovery_required"
        assert step["last_outcome"]["verified"] is False
        assert step["last_outcome"]["recovery_decision"]["chosen"]
        assert len(adapter.commands) == 1, "failed effects must not auto-retry"
        assert len(adapter.gripper_commands) == 1, "gripper action must not auto-retry"

        denied = client.post(
            f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/recover",
            headers=headers(),
            json={
                "session_id": session_id,
                "explicit_confirmation": True,
                "action": "rollback",
            },
        )
        assert denied.status_code == 409
        assert len(adapter.commands) == 1

    def test_stale_or_low_confidence_observation_never_verifies_effect(self):
        track = FakeVerifiedTrack(0.09, confidence=0.50)
        from rg_perception.verification import ExpectedEffect, verify_observation

        expected = ExpectedEffect(
            "red-0", "object_lifted", target_pose=(0.1, 0.0, 0.02, 0.0))
        low_confidence = verify_observation(
            expected, [track], now=time.time(), min_confidence=0.90)
        assert not low_confidence.verified
        assert low_confidence.reason == "track_confidence_below_threshold"

        track.confidence = 0.99
        track.last_seen = time.time() - 2.0
        stale = verify_observation(
            expected, [track], now=time.time(), max_observation_age_s=0.5)
        assert not stale.verified
        assert stale.reason == "stale_observation"

        track.last_seen = time.time()
        track.class_name = "blue_cube"
        class_mismatch = verify_observation(
            ExpectedEffect(
                "red-0", "object_lifted",
                target_pose=(0.1, 0.0, 0.02, 0.0),
                class_name="red_cube",
            ),
            [track],
            now=time.time(),
        )
        assert not class_mismatch.verified
        assert class_mismatch.reason == "target_class_mismatch"

        track.class_name = "red_cube"
        release_expected = ExpectedEffect(
            "red-0",
            "object_at_pose",
            target_pose=(0.1, 0.0, 0.09, 0.0),
            required_gripper_state="open",
        )
        not_released = verify_observation(
            release_expected, [track], now=time.time(), gripper_state="closed")
        assert not not_released.verified
        assert not_released.reason == "gripper_state_does_not_match_expected"
        released = verify_observation(
            release_expected, [track], now=time.time(), gripper_state="open")
        assert released.verified

    def test_task_step_requires_explicit_confirmation_and_lease(self, tmp_path):
        client, adapter, _, session_id = make_manipulation_fixture([
            FakePersistedObservation(z=0.02, record_id="obs-before"),
            FakePersistedObservation(z=0.09, record_id="obs-after"),
        ], tmp_path)
        created = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(),
            json=make_pick_task_payload(),
        )
        task_id = created.json()["task_id"]
        denied = client.post(
            f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/execute",
            headers=headers(),
            json={"session_id": session_id, "explicit_confirmation": False},
        )
        assert denied.status_code == 409
        assert adapter.commands == []

        client.request(
            "DELETE",
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers(),
            json={"session_id": session_id},
        )
        no_lease = client.post(
            f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/execute",
            headers=headers(),
            json={"session_id": session_id, "explicit_confirmation": True},
        )
        assert no_lease.status_code == 423
        assert adapter.commands == []


    def test_software_stop_interrupts_a_long_task_between_trajectory_segments(self, tmp_path):
        client, adapter, registry, session_id = make_manipulation_fixture([
            FakePersistedObservation(z=0.02, record_id="obs-before"),
            FakePersistedObservation(z=0.09, record_id="obs-after"),
        ], tmp_path)
        payload = make_pick_task_payload()
        payload["step_plans"]["pick-red"]["trajectory"] = {
            "joint_names": ["joint_1"],
            "times": [0.0, 0.5, 1.0],
            "positions": [[0.0], [0.05], [0.1]],
        }
        created = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(),
            json=payload,
        )
        assert created.status_code == 200, created.text
        task_id = created.json()["task_id"]

        command_started = threading.Event()
        release_command = threading.Event()
        original_move = adapter.move_to_joint_positions
        original_stop = adapter.stop

        def blocking_move(positions, duration_s, command_id=None):
            command_started.set()
            assert release_command.wait(3.0), "test adapter command was not released"
            return original_move(positions, duration_s, command_id)

        def stop_and_release(mode=StopMode.HOLD):
            original_stop(mode)
            release_command.set()

        adapter.move_to_joint_positions = blocking_move
        adapter.stop = stop_and_release
        execution_response = {}

        def execute():
            execution_response["response"] = client.post(
                f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/execute",
                headers=headers(),
                json={"session_id": session_id, "explicit_confirmation": True},
            )

        worker = threading.Thread(target=execute, daemon=True)
        worker.start()
        assert command_started.wait(2.0), "first trajectory segment never started"

        stopped = client.post(
            "/api/v1/robots/studio-test-arm/stop",
            headers=headers(),
            json={},
        )
        assert stopped.status_code == 200, stopped.text
        worker.join(timeout=3.0)
        assert not worker.is_alive(), "task request did not return after stop"
        assert execution_response["response"].status_code == 200
        assert execution_response["response"].json()["status"] == "blocked"
        assert len(adapter.commands) == 1, "later trajectory segments must not execute after stop"
        assert adapter.stop_count >= 1
        assert registry.get("studio-test-arm", "operator-a").runtime.state_machine.state.value == "paused"

    def test_pick_requires_durable_ledger_before_any_motion(self):
        client, adapter, registry = make_client()
        handle = registry.get("studio-test-arm", "operator-a")
        handle.runtime.profile.gripper = GripperSpec(
            type="parallel_jaw", max_width=0.08, min_width=0.0)
        adapter.gripper_supported = True
        perception = FakeTaskPerception([
            FakePersistedObservation(z=0.02, record_id="obs-before"),
        ])
        handle.perception = perception
        handle.manipulation_manager = ManipulationTaskManager(
            handle.runtime, perception, perception_lock=handle.perception_lock)
        client.post("/api/v1/robots/studio-test-arm/connect", headers=headers())
        lease = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers(), json={"mode": "manual", "ttl_s": 15},
        ).json()["lease"]
        created = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(), json=make_pick_task_payload(),
        )
        assert created.status_code == 200, created.text
        task_id = created.json()["task_id"]
        denied = client.post(
            f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/execute",
            headers=headers(),
            json={"session_id": lease["session_id"], "explicit_confirmation": True},
        )
        assert denied.status_code == 409
        assert "durable per-robot ledger_path" in denied.json()["detail"]
        assert adapter.commands == []
        assert adapter.gripper_commands == []

    def test_missing_gripper_capability_blocks_pick_before_arm_trajectory(self, tmp_path):
        client, adapter, registry = make_client()
        handle = registry.get("studio-test-arm", "operator-a")
        handle.runtime.ledger_path = tmp_path / "execution.jsonl"
        handle.runtime.profile.gripper = GripperSpec(
            type="parallel_jaw", max_width=0.08, min_width=0.0)
        adapter.gripper_supported = False
        perception = FakeTaskPerception([
            FakePersistedObservation(z=0.02, record_id="obs-before"),
        ])
        handle.perception = perception
        handle.manipulation_manager = ManipulationTaskManager(
            handle.runtime, perception, perception_lock=handle.perception_lock)
        client.post("/api/v1/robots/studio-test-arm/connect", headers=headers())
        lease = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers(), json={"mode": "manual", "ttl_s": 15},
        ).json()["lease"]
        created = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(), json=make_pick_task_payload(),
        )
        assert created.status_code == 200, created.text
        task_id = created.json()["task_id"]
        denied = client.post(
            f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/execute",
            headers=headers(),
            json={"session_id": lease["session_id"], "explicit_confirmation": True},
        )
        assert denied.status_code == 409
        assert "does not declare gripper capability" in denied.json()["detail"]
        assert adapter.commands == []
        assert adapter.gripper_commands == []

    @pytest.mark.parametrize(
        "mutation",
        [
            lambda payload: payload["step_plans"]["pick-red"]["trajectory"]["times"].__setitem__(1, True),
            lambda payload: payload["step_plans"]["pick-red"]["trajectory"]["times"].__setitem__(1, "1.0"),
            lambda payload: payload["step_plans"]["pick-red"]["trajectory"]["positions"][1].__setitem__(0, False),
            lambda payload: payload["step_plans"]["pick-red"]["trajectory"]["positions"][1].__setitem__(0, "0.1"),
            lambda payload: payload["step_plans"]["pick-red"]["expected_effect"]["target_pose"].__setitem__(0, True),
            lambda payload: payload["step_plans"]["pick-red"]["expected_effect"].update(tolerance_m=True),
            lambda payload: payload["step_plans"]["pick-red"]["expected_effect"].update(lift_height_m="0.05"),
        ],
        ids=[
            "boolean-time",
            "string-time",
            "boolean-joint-position",
            "string-joint-position",
            "boolean-target-pose",
            "boolean-tolerance",
            "string-lift-height",
        ],
    )
    def test_task_registration_rejects_coerced_numeric_fields_before_motion(
        self, tmp_path, mutation
    ):
        client, adapter, _registry, _session_id = make_manipulation_fixture(
            [FakePersistedObservation(z=0.02, record_id="obs-before")],
            tmp_path,
        )
        payload = make_pick_task_payload()
        mutation(payload)

        response = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(),
            json=payload,
        )

        assert response.status_code == 422, response.text
        assert adapter.commands == []
        assert adapter.gripper_commands == []

    def test_pick_plan_without_explicit_close_command_is_rejected(self, tmp_path):
        client, adapter, registry, _session_id = make_manipulation_fixture([
            FakePersistedObservation(z=0.02, record_id="obs-before"),
        ], tmp_path)
        payload = make_pick_task_payload()
        del payload["step_plans"]["pick-red"]["gripper_command"]
        response = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(), json=payload,
        )
        assert response.status_code == 422
        assert "explicit gripper close command" in response.json()["detail"]
        assert adapter.commands == []


    def test_owner_disconnect_cancels_active_task_without_lock_inversion(self, tmp_path):
        client, adapter, registry, session_id = make_manipulation_fixture([
            FakePersistedObservation(z=0.02, record_id="obs-before"),
            FakePersistedObservation(z=0.09, record_id="obs-after"),
        ], tmp_path)
        payload = make_pick_task_payload()
        payload["step_plans"]["pick-red"]["trajectory"] = {
            "joint_names": ["joint_1"],
            "times": [0.0, 0.5, 1.0],
            "positions": [[0.0], [0.05], [0.1]],
        }
        created = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(), json=payload,
        )
        assert created.status_code == 200, created.text
        task_id = created.json()["task_id"]
        command_started = threading.Event()
        release_command = threading.Event()
        disconnect_started = threading.Event()
        release_disconnect = threading.Event()
        original_move = adapter.move_to_joint_positions
        original_stop = adapter.stop
        original_disconnect = adapter.disconnect

        def blocking_move(positions, duration_s, command_id=None):
            command_started.set()
            assert release_command.wait(3.0)
            return original_move(positions, duration_s, command_id)

        def stop_and_release(mode=StopMode.HOLD):
            original_stop(mode)
            release_command.set()

        def blocking_disconnect():
            disconnect_started.set()
            assert release_disconnect.wait(3.0)
            original_disconnect()

        adapter.move_to_joint_positions = blocking_move
        adapter.stop = stop_and_release
        adapter.disconnect = blocking_disconnect
        execution_response = {}
        disconnect_response = {}

        def execute():
            execution_response["response"] = client.post(
                f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/execute",
                headers=headers(),
                json={"session_id": session_id, "explicit_confirmation": True},
            )

        def disconnect():
            disconnect_response["response"] = client.post(
                "/api/v1/robots/studio-test-arm/disconnect", headers=headers())

        worker = threading.Thread(target=execute, daemon=True)
        worker.start()
        assert command_started.wait(2.0)
        teardown = threading.Thread(target=disconnect, daemon=True)
        teardown.start()
        assert disconnect_started.wait(2.0), "adapter teardown did not begin after stop"

        reconnect = client.post(
            "/api/v1/robots/studio-test-arm/connect", headers=headers())
        assert reconnect.status_code == 409
        new_lease = client.post(
            "/api/v1/robots/studio-test-arm/control-lease",
            headers=headers(), json={"mode": "manual"},
        )
        assert new_lease.status_code == 409

        release_disconnect.set()
        worker.join(timeout=3.0)
        teardown.join(timeout=3.0)
        assert not worker.is_alive(), "task request deadlocked during owner disconnect"
        assert not teardown.is_alive(), "adapter teardown did not finish"
        assert execution_response["response"].status_code == 200
        assert execution_response["response"].json()["status"] == "blocked"
        assert disconnect_response["response"].status_code == 200
        assert len(adapter.commands) == 1
        assert adapter.connected is False
        handle = registry.get("studio-test-arm", "operator-a")
        assert handle.disconnecting is False
        assert handle.runtime.state_machine.state.value == "disconnected"


    def test_stop_between_gateway_acceptance_and_manager_entry_cancels_queued_task(self, tmp_path):
        client, adapter, registry, session_id = make_manipulation_fixture([
            FakePersistedObservation(z=0.02, record_id="obs-before"),
        ], tmp_path)
        created = client.post(
            "/api/v1/robots/studio-test-arm/tasks",
            headers=headers(), json=make_pick_task_payload(),
        )
        assert created.status_code == 200, created.text
        task_id = created.json()["task_id"]
        handle = registry.get("studio-test-arm", "operator-a")
        manager = handle.manipulation_manager
        original_execute = manager.execute_step

        def stop_before_manager_entry(*args, **kwargs):
            # The gateway has already captured cancel_generation when this
            # wrapper runs. A concurrent stop must invalidate that token.
            manager.request_stop()
            return original_execute(*args, **kwargs)

        manager.execute_step = stop_before_manager_entry
        response = client.post(
            f"/api/v1/robots/studio-test-arm/tasks/{task_id}/steps/pick-red/execute",
            headers=headers(),
            json={"session_id": session_id, "explicit_confirmation": True},
        )
        assert response.status_code == 200, response.text
        assert response.json()["status"] == "blocked"
        assert response.json()["steps"][0]["last_outcome"]["reason"] == "operator_stop_before_motion"
        assert adapter.commands == []
        assert adapter.gripper_commands == []



class TestRobotProfileInterchange:
    def test_registered_profile_exports_json_yaml_and_live_compatibility(self):
        client, _adapter, registry = make_client()
        before = registry.get("studio-test-arm", "operator-a").runtime.profile.to_dict()
        response = client.get(
            "/api/v1/robots/studio-test-arm/profile", headers=headers())
        assert response.status_code == 200, response.text
        body = response.json()
        assert body["read_only"] is True
        assert json.loads(body["json"]) == before
        assert "robot:" in body["yaml"]
        assert body["profile"] == before
        assert body["compatibility"]["robot_id"] == "studio-test-arm"
        assert body["compatibility"]["motion_ready"] is False
        assert registry.get("studio-test-arm", "operator-a").runtime.profile.to_dict() == before

    def test_json_and_yaml_profile_validation_is_dry_run_only(self):
        import yaml

        client, _adapter, registry = make_client()
        handle = registry.get("studio-test-arm", "operator-a")
        before = handle.runtime.profile.to_dict()
        profile = make_profile().to_dict()
        json_result = client.post(
            "/api/v1/profiles/validate",
            headers=headers(),
            json={"profile": profile},
        )
        assert json_result.status_code == 200, json_result.text
        assert json_result.json()["valid"] is True
        assert json_result.json()["activation"] == "host_configuration_required"

        yaml_result = client.post(
            "/api/v1/profiles/validate",
            headers=headers(),
            json={"profile_yaml": yaml.safe_dump(profile)},
        )
        assert yaml_result.status_code == 200, yaml_result.text
        assert yaml_result.json()["valid"] is True
        assert yaml_result.json()["profile"] == profile
        assert handle.runtime.profile.to_dict() == before

    def test_invalid_profile_and_ambiguous_document_are_rejected(self):
        client, _adapter, _registry = make_client()
        invalid = make_profile().to_dict()
        invalid["actuators"][0]["max_position"] = float("inf")
        response = client.post(
            "/api/v1/profiles/validate",
            headers={**headers(), "content-type": "application/json"},
            content=json.dumps({"profile": invalid}, allow_nan=True),
        )
        assert response.status_code == 422

        ambiguous = client.post(
            "/api/v1/profiles/validate",
            headers=headers(),
            json={
                "profile": make_profile().to_dict(),
                "profile_yaml": make_profile().to_yaml_string(),
            },
        )
        assert ambiguous.status_code == 422

    def test_profile_endpoints_preserve_operator_authorization(self):
        client, _, _ = make_client()
        assert client.get(
            "/api/v1/robots/studio-test-arm/profile",
            headers=headers("unknown-user"),
        ).status_code == 404
        assert client.post(
            "/api/v1/profiles/validate",
            headers=headers("unknown-user"),
            json={"profile": make_profile().to_dict()},
        ).status_code == 401
