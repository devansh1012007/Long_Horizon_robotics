"""Robot Studio local gateway, authentication, lease and jog API tests."""
import time

from fastapi.testclient import TestClient

from rg_robot.interfaces.robot_adapter import (
    CommandAck, GripperReading, JointReading, RobotAdapter, RobotCapabilities,
    RobotState, StopMode, TelemetrySample,
)
from rg_robot.profiles.robot_profile import RobotProfile
from rg_runtime.local.runtime import LocalRobotRuntime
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
            gripper=GripperReading(state="open"),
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
        assert adapter.position == 0.01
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
