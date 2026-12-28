"""Unit tests for the rg_robot hardware abstraction layer (platform
spec §4, §6.3, §17.1)."""

import pytest
from rg_robot import (
    AdapterError,
    CommandRejectedError,
    GripperCommand,
    RobotCapabilities,
    StopMode,
    UnsupportedCapabilityError,
    positions_match_profile,
)
from rg_robot.adapters.esp32 import (
    Esp32RobotAdapter,
    PipeTransport,
    SerialTransport,
    SimulatedEsp32Device,
)
from rg_robot.adapters.esp32 import protocol as P
from rg_robot.adapters.simulation import KinematicSimAdapter
from rg_robot.profiles.robot_profile import (
    RobotProfile,
    RobotProfileError,
)
from rg_robot.registry import (
    AdapterRegistry,
    ConnectionStates,
    RobotRegistry,
    default_registry,
)

EXAMPLE = "rg_robot/profiles/examples/desktop_arm_001.yaml"


def load_profile() -> RobotProfile:
    import os
    path = os.path.join(os.path.dirname(__file__), "..", "rg_robot",
                        "profiles", "examples", "desktop_arm_001.yaml")
    return RobotProfile.from_yaml(path)


# --------------------------------------------------------------------------- #
# Robot profiles (§4.3)
# --------------------------------------------------------------------------- #
class TestRobotProfile:
    def test_example_profile_loads_and_validates(self):
        profile = load_profile()
        assert profile.robot.id == "desktop-arm-001"
        assert len(profile.joint_order) == 6
        assert len(profile.actuators) == 6
        assert profile.gripper.max_width == pytest.approx(0.08)
        assert profile.safety.require_calibration is True

    def test_profile_round_trip(self, tmp_path):
        profile = load_profile()
        out = tmp_path / "copy.yaml"
        profile.to_yaml(out)
        again = RobotProfile.from_yaml(out)
        assert again.to_dict() == profile.to_dict()

    def test_duplicate_joints_rejected(self):
        profile = load_profile()
        d = profile.to_dict()
        d["kinematics"]["joint_order"] = ["a", "a", "b", "c", "d", "e"]
        d["actuators"] = [{"joint": "a", "min_position": -1,
                           "max_position": 1},
                          {"joint": "b", "min_position": -1,
                           "max_position": 1},
                          {"joint": "c", "min_position": -1,
                           "max_position": 1},
                          {"joint": "d", "min_position": -1,
                           "max_position": 1},
                          {"joint": "e", "min_position": -1,
                           "max_position": 1}]
        with pytest.raises(RobotProfileError):
            RobotProfile.from_dict(d)

    def test_actuator_outside_joint_order_rejected(self):
        profile = load_profile()
        d = profile.to_dict()
        d["actuators"][0]["joint"] = "mystery_joint"
        with pytest.raises(RobotProfileError):
            RobotProfile.from_dict(d)

    def test_inverted_limits_rejected(self):
        profile = load_profile()
        d = profile.to_dict()
        d["actuators"][0]["min_position"] = 1.0
        d["actuators"][0]["max_position"] = -1.0
        with pytest.raises(RobotProfileError):
            RobotProfile.from_dict(d)

    def test_missing_adapter_rejected(self):
        profile = load_profile()
        d = profile.to_dict()
        del d["robot"]["adapter"]
        with pytest.raises(RobotProfileError):
            RobotProfile.from_dict(d)

    def test_duplicate_profile_keeps_identity(self):
        profile = load_profile()
        copy = profile.duplicate("desktop-arm-002")
        assert copy.robot.id == "desktop-arm-002"
        assert copy.joint_order == profile.joint_order


# --------------------------------------------------------------------------- #
# Capability manifest (§4.2)
# --------------------------------------------------------------------------- #
class TestCapabilities:
    def test_require_rejects_undeclared(self):
        caps = RobotCapabilities(device_id="arm-001", adapter="esp32_servo")
        with pytest.raises(UnsupportedCapabilityError):
            caps.require("joint_control")

    def test_require_accepts_declared(self):
        caps = RobotCapabilities(device_id="arm-001", adapter="esp32_servo",
                                 joint_control=True)
        caps.require("joint_control")            # no raise

    def test_round_trip(self):
        caps = RobotCapabilities(device_id="arm-001", adapter="x",
                                 gripper=True, joint_feedback=False)
        assert RobotCapabilities.from_dict(
            caps.to_dict()).to_dict() == caps.to_dict()


# --------------------------------------------------------------------------- #
# Registries (§4.1, §12.1)
# --------------------------------------------------------------------------- #
class TestRegistries:
    def test_adapter_registry(self):
        reg = AdapterRegistry()
        reg.register("kinematic_sim", KinematicSimAdapter)
        assert "kinematic_sim" in reg
        assert isinstance(reg.create("kinematic_sim"), KinematicSimAdapter)
        with pytest.raises(ValueError):
            reg.register("kinematic_sim", KinematicSimAdapter)
        with pytest.raises(AdapterError):
            reg.create("missing")

    def test_default_registry_contains_builtins(self):
        reg = default_registry()
        assert reg.create("kinematic_sim").environment == \
            "kinematic_simulation"
        host_end, _ = PipeTransport.pair()
        assert reg.create("esp32_servo", host_end).environment == "hardware"

    def test_robot_registry_tracks_registered_vs_connected(self):
        profile = load_profile()
        robots = RobotRegistry()
        reg = robots.register(profile)
        assert reg.state is ConnectionStates.REGISTERED
        sim = KinematicSimAdapter()
        robots.connect(profile.robot.id, sim)
        assert robots.get(profile.robot.id).state is \
            ConnectionStates.CONNECTED
        assert robots.connected() == [reg]
        with pytest.raises(AdapterError):
            robots.connect(profile.robot.id, KinematicSimAdapter())
        robots.disconnect(profile.robot.id)
        assert robots.get(profile.robot.id).state is \
            ConnectionStates.REGISTERED
        robots.disconnect(profile.robot.id, fault="watchdog")
        assert robots.get(profile.robot.id).last_fault == "watchdog"


# --------------------------------------------------------------------------- #
# ESP32 protocol (§6.3) — §17.1 unit-test list
# --------------------------------------------------------------------------- #
class TestEsp32Protocol:
    def _state(self, **kw):
        return P.DeviceProtocolState(
            device_id="arm-001", joint_count=2,
            joint_lower=(-1.0, -1.0), joint_upper=(1.0, 1.0), **kw)

    def _segment(self, positions, sequence=1, **kw):
        host = P.HostProtocol("arm-001", valid_for_ms=1000)
        host._sequence = sequence - 1
        env = host.trajectory_segment(positions, 500)
        for key, value in kw.items():
            setattr(env, key, value)             # tests tweak fields directly
        return env

    def test_valid_command_passes(self):
        env = self._segment([0.1, -0.2])
        P.validate_command(env, self._state(), now=env.timestamp)
        # no raise

    def test_invalid_version_rejected(self):
        env = self._segment([0.0, 0.0])
        env.version = 99
        with pytest.raises(P.CommandValidationError) as e:
            P.validate_command(env, self._state(), now=env.timestamp)
        assert e.value.reason == P.RejectionReason.INVALID_VERSION

    def test_stale_sequence_rejected(self):
        state = self._state()
        state.last_sequence = 5
        env = self._segment([0.0, 0.0], sequence=5)
        with pytest.raises(P.CommandValidationError) as e:
            P.validate_command(env, state, now=env.timestamp)
        assert e.value.reason == P.RejectionReason.STALE_SEQUENCE

    def test_wrong_joint_count_rejected(self):
        env = self._segment([0.1, 0.2, 0.3])
        with pytest.raises(P.CommandValidationError) as e:
            P.validate_command(env, self._state(), now=env.timestamp)
        assert e.value.reason == P.RejectionReason.INVALID_JOINT_COUNT

    def test_non_finite_rejected(self):
        env = self._segment([float("nan"), 0.0])
        with pytest.raises(P.CommandValidationError) as e:
            P.validate_command(env, self._state(), now=env.timestamp)
        assert e.value.reason == P.RejectionReason.NON_FINITE_VALUE

    def test_out_of_range_rejected(self):
        env = self._segment([0.5, 2.5])
        with pytest.raises(P.CommandValidationError) as e:
            P.validate_command(env, self._state(), now=env.timestamp)
        assert e.value.reason == P.RejectionReason.OUT_OF_RANGE

    def test_expired_command_rejected(self):
        env = self._segment([0.0, 0.0])
        with pytest.raises(P.CommandValidationError) as e:
            P.validate_command(env, self._state(),
                               now=env.timestamp + 2.0)
        assert e.value.reason == P.RejectionReason.EXPIRED

    def test_fault_state_rejects_motion(self):
        state = self._state(fault_active=True)
        env = self._segment([0.0, 0.0], sequence=1)
        with pytest.raises(P.CommandValidationError) as e:
            P.validate_command(env, state, now=env.timestamp)
        assert e.value.reason == P.RejectionReason.FAULT_STATE

    def test_malformed_json_rejected(self):
        with pytest.raises(P.CommandValidationError) as e:
            P.Envelope.decode("{not json")
        assert e.value.reason == P.RejectionReason.MALFORMED_MESSAGE

    def test_envelope_round_trip(self):
        host = P.HostProtocol("arm-001")
        env = host.trajectory_segment([0.1, 0.2], 500)
        decoded = P.Envelope.decode(env.encode())
        assert decoded.type == P.TRAJECTORY_SEGMENT
        assert decoded.payload["positions"] == [0.1, 0.2]


# --------------------------------------------------------------------------- #
# Simulated device + host adapter end-to-end (§17.2 fake hardware adapter)
# --------------------------------------------------------------------------- #
class TestEsp32AdapterEndToEnd:
    def test_simulation_label_requires_in_memory_transport(self):
        with pytest.raises(ValueError, match="in-memory PipeTransport"):
            Esp32RobotAdapter(
                SerialTransport("/dev/ttyUSB0"),
                environment="esp32_protocol_simulation",
            )

    def test_esp32_environment_label_is_read_only(self):
        host_end, device_end = PipeTransport.pair()
        adapter = Esp32RobotAdapter(
            host_end,
            environment="esp32_protocol_simulation",
        )

        assert adapter.environment == "esp32_protocol_simulation"
        with pytest.raises(AttributeError):
            adapter.environment = "hardware"
        assert adapter.environment == "esp32_protocol_simulation"
        device_end.close()

    def _make(self):
        profile = load_profile()
        host_end, device_end = PipeTransport.pair()
        device = SimulatedEsp32Device(
            device_end, profile.robot.id, profile.joint_order,
            [a.min_position for a in profile.actuators],
            [a.max_position for a in profile.actuators])
        device.start()
        adapter = Esp32RobotAdapter(
            host_end, device_id=profile.robot.id,
            environment="esp32_protocol_simulation")
        adapter.connect(profile)
        return profile, device, adapter

    def test_handshake_and_capabilities(self):
        _, device, adapter = self._make()
        try:
            caps = adapter.get_capabilities()
            assert caps.device_id == "desktop-arm-001"
            assert caps.joint_control is True
            assert caps.joint_feedback is False        # hobby servos
            state = adapter.get_robot_state()
            assert state.connected is True
            # §3.1: hardware environment, never presented as simulation
            assert adapter.environment == "esp32_protocol_simulation"
        finally:
            adapter.disconnect()
            device.stop()

    def test_move_ack_and_telemetry(self):
        profile, device, adapter = self._make()
        try:
            targets = {j: 0.05 for j in profile.joint_order}
            ack = adapter.move_to_joint_positions(targets, 0.5)
            assert ack.accepted
            assert device.positions == pytest.approx(
                [0.05] * len(profile.joint_order), abs=1e-9)
            import time
            deadline = time.time() + 2.0
            while time.time() < deadline:
                telemetry = adapter.get_telemetry()
                if telemetry is not None and \
                        telemetry.state.joints[0].commanded is not None:
                    break
                time.sleep(0.02)
            assert telemetry is not None
            assert telemetry.state.joints[0].commanded == \
                pytest.approx(0.05)
            assert telemetry.state.joints[0].measured is None  # §4.1 honesty
        finally:
            adapter.disconnect()
            device.stop()

    def test_out_of_range_rejected_by_device(self):
        profile, device, adapter = self._make()
        try:
            # Host-side guard rejects before the wire (§4.3 limits).
            with pytest.raises(CommandRejectedError):
                adapter.move_to_joint_positions(
                    {**{j: 0.0 for j in profile.joint_order},
                     "elbow_joint": 9.9}, 0.5)
            # Raw protocol send bypasses the host guard: the DEVICE must
            # reject it (§6.3 defence in depth).
            env = adapter._protocol.trajectory_segment(
                [0.1] * (len(profile.joint_order) - 1) + [9.9], 500)
            with pytest.raises(CommandRejectedError):
                adapter._send_and_wait(env)
            assert P.RejectionReason.OUT_OF_RANGE in device.observed_rejections
        finally:
            adapter.disconnect()
            device.stop()

    def test_gripper_command(self):
        _, device, adapter = self._make()
        try:
            ack = adapter.command_gripper(GripperCommand(width=0.05))
            assert ack.accepted
            assert device.gripper_width == pytest.approx(0.05)
        finally:
            adapter.disconnect()
            device.stop()

    def test_joint_move_rejects_boolean_duration_before_wire_command(self):
        profile, device, adapter = self._make()
        try:
            targets = {joint: 0.0 for joint in profile.joint_order}
            with pytest.raises(CommandRejectedError, match="real numeric value"):
                adapter.move_to_joint_positions(targets, True)
            assert device.positions == pytest.approx([0.0] * len(profile.joint_order))
            assert device.command_log == []
        finally:
            adapter.disconnect()
            device.stop()

    def test_gripper_rejects_coercible_widths_and_unsupported_force(self):
        _, device, adapter = self._make()
        initial_gripper_width = device.gripper_width
        try:
            with pytest.raises(CommandRejectedError, match="numeric value"):
                adapter.command_gripper(GripperCommand(width=False))
            with pytest.raises(CommandRejectedError, match="boolean open value"):
                adapter.command_gripper(GripperCommand(open="false"))
            with pytest.raises(UnsupportedCapabilityError, match="force control"):
                adapter.command_gripper(GripperCommand(open=False, force=0.2))
            assert device.gripper_width == initial_gripper_width
        finally:
            adapter.disconnect()
            device.stop()

    def test_stop_and_disconnect(self):
        _, device, adapter = self._make()
        adapter.stop(StopMode.HOLD)
        adapter.disconnect()
        device.stop()                                 # idempotent


# --------------------------------------------------------------------------- #
# Simulation adapter (§3.1)
# --------------------------------------------------------------------------- #
class TestKinematicSimAdapter:
    def test_environment_label(self):
        adapter = KinematicSimAdapter()
        adapter.connect(load_profile())
        assert adapter.environment == "kinematic_simulation"

    def test_cartesian_unsupported_by_default(self):
        adapter = KinematicSimAdapter()
        adapter.connect(load_profile())
        with pytest.raises(UnsupportedCapabilityError):
            adapter.execute_cartesian_trajectory([])

    def test_positions_must_name_profile_joints(self):
        adapter = KinematicSimAdapter()
        adapter.connect(load_profile())
        with pytest.raises(ValueError):
            adapter.move_to_joint_positions({"base_joint": 0.1}, 1.0)


def test_positions_match_profile_guard():
    with pytest.raises(ValueError):
        positions_match_profile({"a": 1.0}, ["a", "b"])
    with pytest.raises(ValueError):
        positions_match_profile({"a": float("inf"), "b": 0.0}, ["a", "b"])
    with pytest.raises(ValueError, match="real numeric value"):
        positions_match_profile({"a": True, "b": 0.0}, ["a", "b"])
    with pytest.raises(ValueError, match="real numeric value"):
        positions_match_profile({"a": "0.1", "b": 0.0}, ["a", "b"])
    positions_match_profile({"a": 0.1, "b": -0.2}, ["a", "b"])   # no raise
