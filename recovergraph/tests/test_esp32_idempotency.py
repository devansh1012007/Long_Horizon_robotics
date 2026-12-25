"""Milestone 2 ESP32 protocol hardening and idempotency tests."""
import time

import pytest

from rg_robot.adapters.esp32 import (
    Esp32RobotAdapter,
    PipeTransport,
    SimulatedEsp32Device,
)
from rg_robot.adapters.esp32 import protocol as P
from rg_robot.profiles.robot_profile import RobotProfile


def _profile():
    return RobotProfile.from_dict({
        "robot": {"id": "arm-001", "name": "Test arm", "adapter": "esp32_servo"},
        "kinematics": {"model_type": "none", "joint_order": ["j1", "j2"]},
        "actuators": [
            {"joint": "j1", "min_position": -1.0, "max_position": 1.0,
             "max_velocity": 2.0},
            {"joint": "j2", "min_position": -1.0, "max_position": 1.0,
             "max_velocity": 2.0},
        ],
        "safety": {"require_camera": False, "require_calibration": False},
        "communication": {"heartbeat_ms": 50},
        "workspace": {"min": [-1, -1, -1], "max": [1, 1, 1]},
    })


def test_protocol_accepts_sequence_gaps_but_rejects_stale_sequence():
    state = P.DeviceProtocolState(
        device_id="arm-001",
        joint_count=2,
        joint_lower=(-1.0, -1.0),
        joint_upper=(1.0, 1.0),
    )
    host = P.HostProtocol("arm-001", valid_for_ms=1000)
    first = host.trajectory_segment([0.1, 0.2], 500)
    first.sequence = 1
    P.validate_command(first, state, now=first.timestamp)
    state.last_sequence = first.sequence

    later = host.trajectory_segment([0.2, 0.3], 500)
    later.sequence = 4
    P.validate_command(later, state, now=later.timestamp)
    state.last_sequence = later.sequence

    stale = host.trajectory_segment([0.2, 0.3], 500)
    stale.sequence = 4
    with pytest.raises(P.CommandValidationError) as error:
        P.validate_command(stale, state, now=stale.timestamp)
    assert error.value.reason == P.RejectionReason.STALE_SEQUENCE


def test_envelope_requires_boot_id_and_rejects_non_finite_timestamp():
    with pytest.raises(P.CommandValidationError):
        P.Envelope.decode(
            '{"version":1,"type":"hello","device_id":"arm-001",'
            '"sequence":1,"timestamp":1.0}'
        )
    with pytest.raises(P.CommandValidationError):
        P.Envelope.decode(
            '{"version":1,"type":"hello","device_id":"arm-001",'
            '"boot_id":"","sequence":1,"timestamp":NaN}'
        )


def test_device_rejects_boot_id_mismatch():
    state = P.DeviceProtocolState(
        device_id="arm-001",
        joint_count=2,
        boot_id="boot-current",
    )
    host = P.HostProtocol("arm-001")
    host.boot_id = "boot-old"
    env = host.heartbeat()
    with pytest.raises(P.CommandValidationError) as error:
        P.validate_command(env, state, now=env.timestamp)
    assert error.value.reason == P.RejectionReason.BOOT_ID_MISMATCH


def test_mutating_command_requires_idempotency_key():
    state = P.DeviceProtocolState(device_id="arm-001", joint_count=1)
    env = P.Envelope(
        version=1,
        type=P.TRAJECTORY_SEGMENT,
        device_id="arm-001",
        boot_id="",
        sequence=1,
        command_id=None,
        timestamp=time.time(),
        payload={"positions": [0.0], "duration_ms": 100, "valid_for_ms": 400},
    )
    with pytest.raises(P.CommandValidationError) as error:
        P.validate_command(env, state)
    assert error.value.reason == P.RejectionReason.MALFORMED_MESSAGE


def _connected_simulated_adapter():
    host_end, device_end = PipeTransport.pair()
    device = SimulatedEsp32Device(
        device_end,
        "arm-001",
        ["j1", "j2"],
        [-1.0, -1.0],
        [1.0, 1.0],
    )
    device.start()
    adapter = Esp32RobotAdapter(
        host_end,
        device_id="arm-001",
        environment="esp32_protocol_simulation",
    )
    adapter.connect(_profile())
    return device, adapter


def test_duplicate_command_id_is_replayed_without_repeating_motion():
    device, adapter = _connected_simulated_adapter()
    try:
        command = adapter._protocol.trajectory_segment(
            [0.15, -0.1], 500, command_id="cmd-idempotency-001")
        first = adapter._send_and_wait(command)
        second = adapter._send_and_wait(command)
        assert first.accepted and second.accepted
        assert second.command_id == first.command_id
        assert device.applied_command_count == 1
        assert len([
            item for item in device.command_log
            if item["command_id"] == "cmd-idempotency-001"
        ]) == 1
    finally:
        adapter.disconnect()
        device.stop()


def test_reusing_command_id_with_different_payload_is_rejected():
    device, adapter = _connected_simulated_adapter()
    try:
        first = adapter._protocol.trajectory_segment(
            [0.15, -0.1], 500, command_id="cmd-conflict-001")
        adapter._send_and_wait(first)
        second = adapter._protocol.trajectory_segment(
            [0.25, -0.1], 500, command_id="cmd-conflict-001")
        with pytest.raises(Exception, match="command_id_conflict"):
            adapter._send_and_wait(second)
        assert device.applied_command_count == 1
        assert device.positions == pytest.approx([0.15, -0.1])
        assert P.RejectionReason.COMMAND_ID_CONFLICT in device.observed_rejections
    finally:
        adapter.disconnect()
        device.stop()


def test_remote_reset_cannot_clear_a_physical_estop():
    device, adapter = _connected_simulated_adapter()
    try:
        device.trigger_emergency_stop()
        with pytest.raises(Exception):
            adapter.reset_fault()
        assert device.state.emergency_stop is True
        with pytest.raises(RuntimeError, match="release"):
            device.authorize_local_reset()
        device.state.emergency_stop = False  # test physical circuit release
        deadline = time.time() + 1.0
        while time.time() < deadline:
            telemetry = adapter.get_telemetry()
            if telemetry is not None and not telemetry.state.emergency_stop:
                break
            time.sleep(0.01)
        with pytest.raises(Exception, match="local_reset_required"):
            adapter.reset_fault()
        device.authorize_local_reset()
        adapter.reset_fault()
        deadline = time.time() + 1.0
        while time.time() < deadline and device.state.fault_active:
            time.sleep(0.01)
        assert device.state.fault_active is False
    finally:
        adapter.disconnect()
        device.stop()
