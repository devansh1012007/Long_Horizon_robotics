from __future__ import annotations

import json
import math
import os
import sys
from dataclasses import FrozenInstanceError
import threading
import time
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

from rg_robot.actuator_drivers import (
    ActuatorMappingError,
    ServoPwmMapper,
    SmartServoTickMapper,
    StepDirectionMapper,
    default_actuator_driver_registry,
)
from rg_robot.adapters.ros2 import Ros2Adapter
from rg_robot.adapters.vendor import VendorSdkAdapter, VendorSdkDriver
from rg_robot.compatibility import build_compatibility_report
from rg_robot.interfaces.robot_adapter import (
    AdapterError,
    CommandAck,
    CommandRejectedError,
    GripperCommand,
    GripperReading,
    JointReading,
    RobotCapabilities,
    RobotState,
    StopMode,
    TelemetrySample,
    UnsupportedCapabilityError,
)
from rg_robot.profiles.robot_profile import RobotProfile, RobotProfileError
from rg_robot.registry import default_registry
from rg_robot.trajectory.joint_trajectory import JointTrajectory, TrajectoryError
from rg_runtime.local import LocalRobotRuntime, RuntimeInterlockError, RuntimeStateError


RECOVERGRAPH = Path(__file__).resolve().parents[1]
PROFILE_DIR = RECOVERGRAPH / "rg_robot" / "profiles" / "examples"
DESKTOP_PROFILE = PROFILE_DIR / "desktop_arm_001.yaml"
ROS2_PROFILE = PROFILE_DIR / "ros2_industrial_reference.yaml"


class FakeRos2Transport:
    def __init__(self, *, complete_state=True, action_servers=None):
        self.complete_state = complete_state
        self.action_servers = action_servers
        self.callbacks = {}
        self.positions = {}
        self.action_calls = []
        self.cancelled = []
        self.closed = False
        self.started = False

    def start(
        self, *, node_name, joint_state_topic, trajectory_action,
        gripper_action, estop_topic, on_joint_state, on_estop,
    ):
        self.started = True
        self.callbacks = {
            "joint": on_joint_state,
            "estop": on_estop,
            "joint_state_topic": joint_state_topic,
            "trajectory_action": trajectory_action,
            "gripper_action": gripper_action,
            "estop_topic": estop_topic,
            "node_name": node_name,
        }
        profile = RobotProfile.from_yaml(ROS2_PROFILE)
        joints = list(profile.joint_order)
        if profile.communication.gripper_joint:
            joints.append(profile.communication.gripper_joint)
        if not self.complete_state:
            joints = joints[:2]
        self.positions = {name: 0.0 for name in joints}
        self._publish_joint_state()
        if estop_topic:
            on_estop(False)

    def _publish_joint_state(self):
        names = list(self.positions)
        self.callbacks["joint"](
            names,
            [self.positions[name] for name in names],
            [0.0 for _ in names],
        )

    def wait_for_joint_state(self, timeout_s):
        return True

    def wait_for_action_server(self, action_name, timeout_s):
        if self.action_servers is None:
            return True
        return action_name in self.action_servers

    def send_trajectory(self, action_name, joint_names, points, timeout_s):
        self.action_calls.append((action_name, list(joint_names), points, timeout_s))
        for name, value in zip(joint_names, points[-1][1]):
            self.positions[name] = value
        self._publish_joint_state()
        return True, None

    def cancel(self, action_name, timeout_s=2.0):
        self.cancelled.append(action_name)

    def close(self):
        self.closed = True


class FakeVendorDriver(VendorSdkDriver):
    def __init__(self, *, feedback=True, gripper=True):
        self.feedback = feedback
        self.gripper = gripper
        self.connected = False
        self.moves = []
        self.stop_modes = []
        self.gripper_commands = []

    def connect(self, profile):
        self.connected = True
        self.profile = profile

    def disconnect(self):
        self.connected = False

    def get_capabilities(self):
        return RobotCapabilities(
            device_id=self.profile.robot.id,
            adapter="vendor:mock-industrial",
            actuator_count=len(self.profile.joint_order),
            joint_control=True,
            joint_feedback=self.feedback,
            gripper=self.gripper,
            emergency_stop_input=True,
            trajectory_buffering=True,
        )

    def get_robot_state(self):
        return RobotState(
            connected=self.connected,
            joints=[
                JointReading(
                    name=name,
                    commanded=0.0,
                    measured=(0.0 if self.feedback else None),
                    velocity=(0.0 if self.feedback else None),
                )
                for name in reversed(self.profile.joint_order)
            ],
            gripper=GripperReading(
                state="open",
                commanded_width=0.08,
                measured_width=(0.08 if self.gripper else None),
            ) if self.gripper else None,
            timestamp=time.time(),
        )

    def move_to_joint_positions(self, positions, duration_s):
        self.moves.append((positions, duration_s))
        return CommandAck(command_id=f"vendor-move-{len(self.moves)}", status="accepted")

    def stop(self, mode=StopMode.HOLD):
        self.stop_modes.append(mode)

    def command_gripper(self, command):
        self.gripper_commands.append(command)
        return CommandAck(
            command_id=f"vendor-gripper-{len(self.gripper_commands)}",
            status="accepted",
        )

    def get_telemetry(self):
        return TelemetrySample(state=self.get_robot_state())


def load_profile(path=DESKTOP_PROFILE):
    return RobotProfile.from_yaml(path)


def vendor_profile():
    data = load_profile().to_dict()
    data["robot"]["id"] = "vendor-arm-001"
    data["robot"]["adapter"] = "vendor_sdk"
    data["communication"]["transport"] = "none"
    data["communication"]["gripper_action"] = None
    data["communication"]["gripper_joint"] = None
    return RobotProfile.from_dict(data)


class TestProfileInterchangeAndValidation:
    def test_yaml_and_json_round_trip(self, tmp_path):
        profile = load_profile()
        as_json = profile.to_json()
        assert RobotProfile.from_json(as_json).to_dict() == profile.to_dict()
        json_path = tmp_path / "robot.json"
        yaml_path = tmp_path / "robot.yaml"
        profile.export_file(json_path)
        profile.export_file(yaml_path)
        assert RobotProfile.from_file(json_path).to_dict() == profile.to_dict()
        assert RobotProfile.from_file(yaml_path).to_dict() == profile.to_dict()

    def test_json_non_finite_number_is_rejected(self):
        with pytest.raises(RobotProfileError):
            RobotProfile.from_json('{"value": NaN}')

    @pytest.mark.parametrize(
        "mutate",
        [
            lambda data: data["actuators"][0].update(max_position=float("inf")),
            lambda data: data["actuators"][0].update(max_velocity=float("nan")),
            lambda data: data["gripper"].update(min_width=-0.01),
            lambda data: data["gripper"].update(max_width=float("inf")),
            lambda data: data["workspace"]["max"].__setitem__(0, float("inf")),
            lambda data: data["coordinate_convention"].update(handedness="left_handed"),
            lambda data: data["coordinate_convention"].update(up_axis="-z"),
        ],
    )
    def test_profile_rejects_invalid_limits_or_coordinate_convention(self, mutate):
        data = load_profile().to_dict()
        mutate(data)
        with pytest.raises(RobotProfileError):
            RobotProfile.from_dict(data)

    @pytest.mark.parametrize(
        ("field", "value"),
        [
            ("require_calibration", "false"),
            ("require_calibration", "true"),
            ("require_calibration", 0),
            ("require_calibration", 1),
            ("require_camera", "false"),
            ("require_camera", "true"),
            ("require_camera", 0),
            ("require_camera", 1),
            ("require_camera", None),
        ],
    )
    def test_profile_safety_flags_reject_truthy_non_boolean_values(self, field, value):
        data = load_profile().to_dict()
        data["safety"][field] = value

        with pytest.raises(RobotProfileError, match="safety requirements must be booleans"):
            RobotProfile.from_dict(data)

    def test_profile_safety_flags_preserve_real_boolean_values(self):
        data = load_profile().to_dict()
        data["safety"]["require_calibration"] = False
        data["safety"]["require_camera"] = True

        restored = RobotProfile.from_dict(data)

        assert restored.safety.require_calibration is False
        assert restored.safety.require_camera is True

    def test_yaml_profile_safety_flags_do_not_coerce_quoted_false(self):
        profile = load_profile()
        yaml_source = profile.to_yaml_string().replace(
            "require_camera: true",
            'require_camera: "false"',
        )

        with pytest.raises(RobotProfileError, match="safety requirements must be booleans"):
            RobotProfile.from_yaml_string(yaml_source)

    @pytest.mark.parametrize(
        ("field", "value"),
        [
            ("version", True),
            ("version", "1"),
            ("calibration_version", False),
            ("calibration_version", "0"),
            ("safety.maximum_command_age_ms", True),
            ("safety.maximum_command_age_ms", "500"),
            ("safety.maximum_command_age_ms", 500.5),
            ("actuators.0.min_position", True),
            ("actuators.0.max_position", "1.2"),
            ("actuators.0.max_velocity", False),
            ("gripper.min_width", True),
            ("gripper.max_width", "0.08"),
            ("workspace.min.0", False),
        ],
    )
    def test_profile_import_rejects_coerced_numeric_fields(self, field, value):
        data = load_profile().to_dict()
        parts = field.split(".")
        target = data
        for part in parts[:-1]:
            target = target[int(part)] if isinstance(target, list) else target[part]
        key = parts[-1]
        if isinstance(target, list):
            target[int(key)] = value
        else:
            target[key] = value

        with pytest.raises(RobotProfileError):
            RobotProfile.from_dict(data)

    def test_profile_integer_fields_accept_only_real_integers(self):
        profile = load_profile()
        data = profile.to_dict()
        data["version"] = 2
        data["calibration_version"] = 3
        data["safety"]["maximum_command_age_ms"] = 750

        restored = RobotProfile.from_dict(data)

        assert restored.version == 2
        assert restored.calibration_version == 3
        assert restored.safety.maximum_command_age_ms == 750

    def test_ros2_profile_requires_absolute_graph_names(self):
        data = load_profile(ROS2_PROFILE).to_dict()
        data["communication"]["joint_state_topic"] = "joint_states"
        with pytest.raises(RobotProfileError):
            RobotProfile.from_dict(data)


class TestJointTrajectoryInputValidation:
    @pytest.mark.parametrize(
        ("times", "positions"),
        [
            ([False, 1.0], [[0.0], [0.1]]),
            (["0.0", "1.0"], [[0.0], [0.1]]),
            ([0.0, 1.0], [[0.0], [True]]),
            ([0.0, 1.0], [[0.0], ["0.1"]]),
        ],
    )
    def test_trajectory_rejects_boolean_and_string_time_or_position_values(
        self, times, positions
    ):
        with pytest.raises(TrajectoryError, match="real numeric values"):
            JointTrajectory(["joint_1"], times, positions)

    def test_trajectory_rejects_boolean_or_misshaped_velocity_arrays(self):
        with pytest.raises(TrajectoryError, match="real numeric values"):
            JointTrajectory(
                ["joint_1"],
                [0.0, 1.0],
                [[0.0], [0.1]],
                velocities=[[0.0], [True]],
            )
        with pytest.raises(TrajectoryError, match="match the positions shape"):
            JointTrajectory(
                ["joint_1"],
                [0.0, 1.0],
                [[0.0], [0.1]],
                velocities=[[0.0]],
            )

    @pytest.mark.parametrize(
        ("times", "message"),
        [
            ([-0.1, 1.0], "non-negative"),
            ([0.0, 0.0], "strictly increasing"),
            ([0.0, -1.0], "non-negative"),
        ],
    )
    def test_trajectory_rejects_negative_or_non_increasing_times(self, times, message):
        with pytest.raises(TrajectoryError, match=message):
            JointTrajectory(["joint_1"], times, [[0.0], [0.1]])

    def test_trajectory_rejects_duplicate_or_empty_joint_names(self):
        with pytest.raises(TrajectoryError, match="unique, non-empty strings"):
            JointTrajectory(["joint_1", "joint_1"], [0.0], [[0.0, 0.0]])
        with pytest.raises(TrajectoryError, match="unique, non-empty strings"):
            JointTrajectory([""], [0.0], [[0.0]])


class TestCapabilityManifestValidation:
    @pytest.mark.parametrize(
        "field",
        [
            "joint_control",
            "joint_feedback",
            "cartesian_control",
            "gripper",
            "velocity_control",
            "trajectory_buffering",
            "emergency_stop_input",
            "camera",
        ],
    )
    @pytest.mark.parametrize("wire_value", ["false", "true", 0, 1, None])
    def test_capability_deserialization_does_not_coerce_non_boolean_values(
        self, field, wire_value
    ):
        payload = RobotCapabilities(
            device_id="controller",
            adapter="ros2",
            actuator_count=6,
        ).to_dict()
        payload[field] = wire_value

        with pytest.raises(ValueError, match=f"{field} must be a boolean"):
            RobotCapabilities.from_dict(payload)

    @pytest.mark.parametrize("count", [True, False, -1, 1.0, "6", None])
    def test_capability_manifest_rejects_non_integer_actuator_counts(self, count):
        payload = RobotCapabilities(
            device_id="controller",
            adapter="ros2",
            actuator_count=6,
        ).to_dict()
        payload["actuator_count"] = count

        with pytest.raises(ValueError, match="actuator_count must be a non-negative integer"):
            RobotCapabilities.from_dict(payload)

    def test_capability_constructor_rejects_truthy_non_boolean_feedback(self):
        with pytest.raises(ValueError, match="joint_feedback must be a boolean"):
            RobotCapabilities(
                device_id="controller",
                adapter="ros2",
                actuator_count=6,
                joint_feedback=1,
            )

    def test_validated_capability_manifest_is_immutable(self):
        capabilities = RobotCapabilities(
            device_id="controller",
            adapter="ros2",
            actuator_count=6,
            emergency_stop_input=True,
        )

        with pytest.raises(FrozenInstanceError):
            capabilities.emergency_stop_input = False

    @pytest.mark.parametrize("value", [False, True, "0.04", "false"])
    def test_task_plan_gripper_width_parser_rejects_non_numeric_json_values(self, value):
        from rg_runtime.orchestration.manipulation import (
            ManipulationTaskError,
            _profile_gripper_width,
        )

        with pytest.raises(ManipulationTaskError, match="numeric width"):
            _profile_gripper_width(
                value,
                load_profile().gripper,
                label="test gripper width",
            )

    def test_task_plan_gripper_width_parser_accepts_profile_bounded_number(self):
        from rg_runtime.orchestration.manipulation import _profile_gripper_width

        spec = load_profile().gripper
        assert _profile_gripper_width(0.04, spec, label="test width") == pytest.approx(0.04)

    def test_capability_manifest_valid_round_trip_preserves_false_values(self):
        original = RobotCapabilities(
            device_id="controller",
            adapter="ros2",
            actuator_count=6,
            joint_control=True,
            joint_feedback=False,
            emergency_stop_input=False,
        )
        restored = RobotCapabilities.from_dict(original.to_dict())

        assert restored.to_dict() == original.to_dict()
        assert restored.joint_feedback is False
        assert restored.emergency_stop_input is False


class TestRos2ControlAdapter:
    def test_connect_move_gripper_feedback_stop_and_disconnect(self):
        profile = load_profile(ROS2_PROFILE)
        transport = FakeRos2Transport()
        adapter = Ros2Adapter(transport, joint_state_timeout_s=0.05)
        adapter.connect(profile)
        caps = adapter.get_capabilities()
        assert caps.joint_control is True
        assert caps.joint_feedback is True
        assert caps.emergency_stop_input is True
        assert caps.gripper is True

        target = {name: 0.02 for name in profile.joint_order}
        ack = adapter.move_to_joint_positions(target, 0.5)
        assert ack.accepted
        assert transport.action_calls[-1][1] == profile.joint_order

        gripper_ack = adapter.command_gripper(GripperCommand(open=False))
        assert gripper_ack.accepted
        state = adapter.get_robot_state()
        assert state.gripper.state == "closed"
        assert state.gripper.measured_width == pytest.approx(0.0)

        adapter.stop()
        assert profile.communication.trajectory_action in transport.cancelled
        assert profile.communication.gripper_action in transport.cancelled
        adapter.disconnect()
        assert transport.closed is True

    def test_joint_order_and_limits_are_enforced(self):
        profile = load_profile(ROS2_PROFILE)
        transport = FakeRos2Transport()
        adapter = Ros2Adapter(transport, joint_state_timeout_s=0.05)
        adapter.connect(profile)
        reverse_insertion_order = {
            name: 0.0 for name in reversed(profile.joint_order)
        }
        ack = adapter.move_to_joint_positions(reverse_insertion_order, 0.5)
        assert ack.accepted
        assert transport.action_calls[-1][1] == profile.joint_order

        incomplete = {name: 0.0 for name in profile.joint_order}
        incomplete.pop(profile.joint_order[-1])
        with pytest.raises((ValueError, CommandRejectedError)):
            adapter.move_to_joint_positions(incomplete, 0.5)

        out_of_range = {name: 0.0 for name in profile.joint_order}
        out_of_range[profile.joint_order[0]] = 9.0
        with pytest.raises(CommandRejectedError):
            adapter.move_to_joint_positions(out_of_range, 0.5)
        adapter.disconnect()

    def test_trajectory_rejects_mismatched_time_and_position_arrays(self):
        profile = load_profile(ROS2_PROFILE)
        transport = FakeRos2Transport()
        adapter = Ros2Adapter(transport, joint_state_timeout_s=0.05)
        adapter.connect(profile)
        try:
            class MalformedTrajectory:
                pass

            trajectory = MalformedTrajectory()
            trajectory.joint_names = list(profile.joint_order)
            trajectory.times = [0.0, 0.5, 1.0]
            trajectory.positions = [
                [0.0] * len(profile.joint_order),
                [0.1] * len(profile.joint_order),
            ]

            with pytest.raises(CommandRejectedError, match="same number"):
                adapter.execute_joint_trajectory(trajectory)
            assert transport.action_calls == []
        finally:
            adapter.disconnect()

    def test_trajectory_rejects_negative_time_from_start(self):
        profile = load_profile(ROS2_PROFILE)
        transport = FakeRos2Transport()
        adapter = Ros2Adapter(transport, joint_state_timeout_s=0.05)
        adapter.connect(profile)
        try:
            class NegativeStartTrajectory:
                pass

            trajectory = NegativeStartTrajectory()
            trajectory.joint_names = list(profile.joint_order)
            trajectory.times = [-0.1, 1.0]
            trajectory.positions = [
                [0.0] * len(profile.joint_order),
                [0.1] * len(profile.joint_order),
            ]

            with pytest.raises(CommandRejectedError, match="non-negative"):
                adapter.execute_joint_trajectory(trajectory)
            assert transport.action_calls == []
        finally:
            adapter.disconnect()

    def test_ros2_joint_move_rejects_boolean_duration_before_transport(self):
        profile = load_profile(ROS2_PROFILE)
        transport = FakeRos2Transport()
        adapter = Ros2Adapter(transport, joint_state_timeout_s=0.05)
        adapter.connect(profile)
        try:
            targets = {joint: 0.0 for joint in profile.joint_order}
            with pytest.raises(CommandRejectedError, match="real numeric value"):
                adapter.move_to_joint_positions(targets, True)
            assert transport.action_calls == []
        finally:
            adapter.disconnect()

    def test_ros2_gripper_rejects_boolean_and_string_widths(self):
        profile = load_profile(ROS2_PROFILE)
        transport = FakeRos2Transport()
        adapter = Ros2Adapter(transport, joint_state_timeout_s=0.05)
        adapter.connect(profile)
        try:
            with pytest.raises(CommandRejectedError, match="numeric value"):
                adapter.command_gripper(GripperCommand(width=False))
            with pytest.raises(CommandRejectedError, match="numeric value"):
                adapter.command_gripper(GripperCommand(width="0.04"))
            assert transport.action_calls == []
        finally:
            adapter.disconnect()

    def test_incomplete_joint_feedback_blocks_connect(self):
        profile = load_profile(ROS2_PROFILE)
        adapter = Ros2Adapter(
            FakeRos2Transport(complete_state=False),
            joint_state_timeout_s=0.01,
        )
        with pytest.raises(RuntimeError, match="complete feedback"):
            adapter.connect(profile)

    def test_out_of_profile_gripper_feedback_faults_until_a_valid_sample_arrives(self):
        profile = load_profile(ROS2_PROFILE)
        transport = FakeRos2Transport()
        adapter = Ros2Adapter(transport, joint_state_timeout_s=0.05)
        adapter.connect(profile)
        try:
            names = list(transport.positions)
            positions = [transport.positions[name] for name in names]
            velocities = [0.0] * len(names)
            gripper_index = names.index(profile.communication.gripper_joint)
            positions[gripper_index] = profile.gripper.max_width + 0.01

            transport.callbacks["joint"](names, positions, velocities)
            invalid_state = adapter.get_robot_state()
            assert invalid_state.fault_active is True
            assert "gripper joint feedback is outside profile width limits" in invalid_state.fault_reason

            positions[gripper_index] = (
                profile.gripper.min_width + profile.gripper.max_width
            ) / 2.0
            transport.callbacks["joint"](names, positions, velocities)
            recovered_state = adapter.get_robot_state()

            assert recovered_state.fault_active is False
            assert recovered_state.gripper.measured_width == pytest.approx(
                (profile.gripper.min_width + profile.gripper.max_width) / 2.0
            )
        finally:
            adapter.disconnect()

    def test_missing_e_stop_monitor_does_not_claim_physical_estop_capability(self):
        data = load_profile(ROS2_PROFILE).to_dict()
        data["communication"]["estop_topic"] = None
        profile = RobotProfile.from_dict(data)
        adapter = Ros2Adapter(FakeRos2Transport(), joint_state_timeout_s=0.05)
        adapter.connect(profile)
        assert adapter.get_capabilities().emergency_stop_input is False
        adapter.disconnect()

    @pytest.mark.parametrize("timestamp_offset_s", [1.0, -1.0])
    def test_stale_or_future_estop_sample_sets_a_runtime_fault(self, timestamp_offset_s):
        profile = load_profile(ROS2_PROFILE)
        adapter = Ros2Adapter(FakeRos2Transport(), joint_state_timeout_s=0.05)
        adapter.connect(profile)
        try:
            # The fake transport initially publishes a healthy deasserted
            # input. Simulate a monitor that stops updating or jumps ahead.
            adapter._estop_timestamp = time.time() - timestamp_offset_s
            state = adapter.get_robot_state()

            assert state.emergency_stop is False
            assert state.fault_active is True
            assert "emergency-stop monitor" in state.fault_reason
            assert adapter.get_capabilities().emergency_stop_input is False
        finally:
            adapter.disconnect()

    def test_fresh_asserted_estop_remains_distinct_from_monitor_loss(self):
        profile = load_profile(ROS2_PROFILE)
        adapter = Ros2Adapter(FakeRos2Transport(), joint_state_timeout_s=0.05)
        adapter.connect(profile)
        try:
            adapter._on_estop(True)
            state = adapter.get_robot_state()

            assert state.emergency_stop is True
            assert state.fault_active is False
            assert adapter.get_capabilities().emergency_stop_input is True
        finally:
            adapter.disconnect()

    def test_ros2_gripper_capability_requires_live_gripper_joint_feedback(self):
        profile = load_profile(ROS2_PROFILE)
        transport = FakeRos2Transport()
        adapter = Ros2Adapter(transport, joint_state_timeout_s=0.05)
        adapter.connect(profile)
        try:
            gripper_joint = profile.communication.gripper_joint
            adapter._joint_positions.pop(gripper_joint, None)

            capabilities = adapter.get_capabilities()
            state = adapter.get_robot_state()

            assert capabilities.gripper is False
            assert state.gripper.state == "unknown"
            with pytest.raises(UnsupportedCapabilityError):
                adapter.command_gripper(GripperCommand(open=False))
            assert transport.action_calls == []
        finally:
            adapter.disconnect()

    def test_missing_gripper_action_is_a_disabled_feature_not_fake_support(self):
        data = load_profile(ROS2_PROFILE).to_dict()
        data["communication"]["gripper_action"] = None
        data["communication"]["gripper_joint"] = None
        profile = RobotProfile.from_dict(data)
        adapter = Ros2Adapter(FakeRos2Transport(), joint_state_timeout_s=0.05)
        adapter.connect(profile)
        assert adapter.get_capabilities().gripper is False
        with pytest.raises(Exception):
            adapter.command_gripper(GripperCommand(open=False))
        adapter.disconnect()


class TestRos2TransportStopRace:
    def test_stop_during_goal_acceptance_cancels_goal_as_soon_as_accepted(self, monkeypatch):
        from rg_robot.adapters.ros2.rclpy_transport import RclpyRos2Transport

        class PendingFuture:
            def __init__(self):
                self._done = False
                self._result = None
                self._callbacks = []
                self._lock = threading.Lock()

            def add_done_callback(self, callback):
                with self._lock:
                    if self._done:
                        call_now = True
                    else:
                        self._callbacks.append(callback)
                        call_now = False
                if call_now:
                    callback(self)

            def set_result(self, value):
                with self._lock:
                    self._done = True
                    self._result = value
                    callbacks = list(self._callbacks)
                    self._callbacks.clear()
                for callback in callbacks:
                    callback(self)

            def result(self):
                return self._result

        class GoalHandle:
            accepted = True

            def __init__(self):
                self.cancel_calls = 0

            def cancel_goal_async(self):
                self.cancel_calls += 1
                future = PendingFuture()
                future.set_result(SimpleNamespace(goals_canceling=[object()]))
                return future

            def get_result_async(self):
                future = PendingFuture()
                future.set_result(SimpleNamespace(
                    status=4,
                    result=SimpleNamespace(error_code=0, error_string=""),
                ))
                return future

        class Goal:
            def __init__(self):
                self.trajectory = SimpleNamespace(
                    header=SimpleNamespace(stamp=None),
                    joint_names=[],
                    points=[],
                )

        class Duration:
            def __init__(self, *, sec, nanosec):
                self.sec = sec
                self.nanosec = nanosec

        action_msgs = ModuleType("action_msgs")
        action_msgs_msg = ModuleType("action_msgs.msg")
        action_msgs_msg.GoalStatus = SimpleNamespace(STATUS_SUCCEEDED=4)
        action_msgs.msg = action_msgs_msg
        builtin_interfaces = ModuleType("builtin_interfaces")
        builtin_interfaces_msg = ModuleType("builtin_interfaces.msg")
        builtin_interfaces_msg.Duration = Duration
        builtin_interfaces.msg = builtin_interfaces_msg
        monkeypatch.setitem(sys.modules, "action_msgs", action_msgs)
        monkeypatch.setitem(sys.modules, "action_msgs.msg", action_msgs_msg)
        monkeypatch.setitem(sys.modules, "builtin_interfaces", builtin_interfaces)
        monkeypatch.setitem(sys.modules, "builtin_interfaces.msg", builtin_interfaces_msg)

        class Client:
            def __init__(self):
                self.goal_future = PendingFuture()
                self.submitted = threading.Event()

            def send_goal_async(self, goal):
                assert goal.trajectory.joint_names == ["joint_1"]
                self.submitted.set()
                return self.goal_future

        transport = RclpyRos2Transport()
        client = Client()
        handle = GoalHandle()
        transport._action_type = SimpleNamespace(Goal=Goal)
        transport._joint_trajectory_point_type = lambda: SimpleNamespace()
        transport._node = SimpleNamespace(
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(to_msg=lambda: "ros-time")
            )
        )
        transport._action_clients["/arm/follow_joint_trajectory"] = client

        result = {}
        worker = threading.Thread(
            target=lambda: result.setdefault(
                "value",
                transport.send_trajectory(
                    "/arm/follow_joint_trajectory",
                    ["joint_1"],
                    [(0.5, [0.2])],
                    1.0,
                ),
            ),
            daemon=True,
        )
        worker.start()
        assert client.submitted.wait(1.0), "trajectory was not submitted"

        # At this point send_goal_async has been called but the controller
        # has not returned a goal handle, which used to make cancel a no-op.
        transport.cancel("/arm/follow_joint_trajectory")
        client.goal_future.set_result(handle)
        worker.join(1.0)

        assert not worker.is_alive(), "trajectory sender did not finish"
        assert handle.cancel_calls == 1
        assert result["value"][0] is False
        assert "stopped while awaiting goal acceptance" in result["value"][1]


    def test_ros2_stop_requires_controller_confirmed_goal_cancellation(self):
        from rg_robot.adapters.ros2.rclpy_transport import (
            RclpyRos2Transport,
            Ros2UnavailableError,
        )

        class ResolvedFuture:
            def __init__(self, value):
                self.value = value

            def add_done_callback(self, callback):
                callback(self)

            def result(self):
                return self.value

        class GoalHandle:
            def cancel_goal_async(self):
                # The action server replied, but did not list the goal as
                # cancelled. A completed service response is not proof of stop.
                return ResolvedFuture(SimpleNamespace(goals_canceling=[]))

        transport = RclpyRos2Transport()
        transport._active_goals["/arm/follow_joint_trajectory"] = GoalHandle()

        with pytest.raises(Ros2UnavailableError, match="did not confirm trajectory cancellation"):
            transport.cancel("/arm/follow_joint_trajectory")

class TestVendorSdkAdapter:
    def test_vendor_driver_is_normalized_to_profile_joint_order(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        adapter = VendorSdkAdapter(driver)
        adapter.connect(profile)
        state = adapter.get_robot_state()
        assert [joint.name for joint in state.joints] == profile.joint_order
        assert adapter.get_capabilities().joint_feedback is True
        ack = adapter.move_to_joint_positions(
            {name: 0.1 for name in profile.joint_order}, 0.5)
        assert ack.accepted
        assert driver.moves[0][0].keys() == set(profile.joint_order)
        gripper_ack = adapter.command_gripper(GripperCommand(open=False))
        assert gripper_ack.accepted
        adapter.stop(StopMode.HOLD)
        assert driver.stop_modes == [StopMode.HOLD]
        adapter.disconnect()

    def test_vendor_joint_fault_is_promoted_to_robot_level_fault(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        original = driver.get_robot_state

        def state_with_joint_alarm():
            state = original()
            state.joints[0].fault = True
            state.fault_active = False
            state.fault_reason = None
            return state

        driver.get_robot_state = state_with_joint_alarm
        adapter = VendorSdkAdapter(driver)
        adapter.connect(profile)
        try:
            state = adapter.get_robot_state()
            assert state.fault_active is True
            assert state.fault_reason == "vendor joint fault active: " + state.joints[-1].name
        finally:
            adapter.disconnect()

    def test_vendor_namespace_is_accepted_by_local_runtime(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        adapter = VendorSdkAdapter(driver)
        runtime = LocalRobotRuntime(profile, adapter)

        diagnostics = runtime.connect()
        try:
            assert diagnostics["robot_id"] == profile.robot.id
            assert diagnostics["capabilities"]["adapter"] == "vendor:mock-industrial"
            assert runtime.environment == "hardware"
        finally:
            runtime.disconnect()

        assert driver.connected is False

    def test_local_runtime_rejects_future_dated_vendor_telemetry(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        original_state = driver.get_robot_state

        def future_state():
            state = original_state()
            state.timestamp = time.time() + 5.0
            return state

        driver.get_robot_state = future_state
        runtime = LocalRobotRuntime(profile, VendorSdkAdapter(driver))
        runtime.connect()
        try:
            with pytest.raises(RuntimeInterlockError, match="from the future"):
                runtime._require_fresh_telemetry()
        finally:
            runtime.disconnect()

    def test_vendor_gripper_rejects_boolean_and_string_widths_before_driver_call(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        adapter = VendorSdkAdapter(driver)
        adapter.connect(profile)
        try:
            with pytest.raises(CommandRejectedError, match="numeric value"):
                adapter.command_gripper(GripperCommand(width=False))
            with pytest.raises(CommandRejectedError, match="numeric value"):
                adapter.command_gripper(GripperCommand(width="0.04"))
            assert driver.gripper_commands == []
        finally:
            adapter.disconnect()

    def test_vendor_connect_failure_stops_and_disconnects_partial_session(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()

        def partially_connect_then_fail(_profile):
            driver.connected = True
            raise RuntimeError("vendor handshake failed after opening transport")

        driver.connect = partially_connect_then_fail
        adapter = VendorSdkAdapter(driver)

        with pytest.raises(RuntimeError, match="vendor handshake failed"):
            adapter.connect(profile)

        assert driver.connected is False
        assert driver.stop_modes == [StopMode.HOLD]

    def test_vendor_driver_rejects_unscoped_adapter_identity(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        driver.get_capabilities = lambda: RobotCapabilities(
            device_id=profile.robot.id,
            adapter="vendorish-controller",
            actuator_count=len(profile.joint_order),
            joint_control=True,
            joint_feedback=True,
        )
        adapter = VendorSdkAdapter(driver)

        with pytest.raises(AdapterError, match="vendor_sdk.*vendor"):
            adapter.connect(profile)

        assert driver.connected is False

    def test_vendor_actuation_capability_can_report_missing_gripper_feedback(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        driver.get_robot_state = lambda: RobotState(
            connected=True,
            joints=[
                JointReading(
                    name=name,
                    commanded=0.0,
                    measured=0.0,
                    velocity=0.0,
                )
                for name in reversed(profile.joint_order)
            ],
            gripper=None,
            timestamp=time.time(),
        )
        adapter = VendorSdkAdapter(driver)
        adapter.connect(profile)
        try:
            assert adapter.get_capabilities().gripper is True
            assert adapter.get_robot_state().gripper is None
        finally:
            adapter.disconnect()

    @pytest.mark.parametrize(
        ("gripper", "message"),
        [
            (
                GripperReading(state="open", measured_width=float("nan")),
                "measured_width must be finite",
            ),
            (
                GripperReading(state="open", measured_width=True),
                "real numeric value",
            ),
            (
                GripperReading(state="open", measured_width=0.09),
                "outside profile width limits",
            ),
            (
                GripperReading(state="open", commanded_width=-0.01),
                "outside profile width limits",
            ),
            (
                GripperReading(state="holding", measured_force=float("inf")),
                "measured_force must be finite",
            ),
            (
                GripperReading(state="holding", measured_force=-0.1),
                "measured_force must be finite",
            ),
        ],
    )
    def test_vendor_gripper_capability_rejects_invalid_gripper_telemetry(
        self, gripper, message
    ):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        driver.get_robot_state = lambda: RobotState(
            connected=True,
            joints=[
                JointReading(
                    name=name,
                    commanded=0.0,
                    measured=0.0,
                    velocity=0.0,
                )
                for name in reversed(profile.joint_order)
            ],
            gripper=gripper,
            timestamp=time.time(),
        )
        adapter = VendorSdkAdapter(driver)

        with pytest.raises(AdapterError, match=message):
            adapter.connect(profile)

        assert driver.connected is False

    @pytest.mark.parametrize(
        ("mutate", "message"),
        [
            (lambda state: setattr(state.joints[0], "measured", True), "real numeric value"),
            (lambda state: setattr(state.joints[0], "commanded", "0.2"), "real numeric value"),
            (lambda state: setattr(state.joints[0], "velocity", False), "real numeric value"),
            (lambda state: setattr(state.joints[0], "fault", "false"), "fault flag.*boolean"),
            (lambda state: setattr(state, "fault_active", "false"), "fault.*flags must be booleans"),
            (lambda state: setattr(state, "emergency_stop", 1), "fault.*flags must be booleans"),
            (lambda state: setattr(state, "timestamp", True), "timestamp must be a real numeric value"),
        ],
    )
    def test_vendor_adapter_rejects_coerced_joint_state_values(self, mutate, message):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        original = driver.get_robot_state

        def malformed_state():
            state = original()
            mutate(state)
            return state

        driver.get_robot_state = malformed_state
        adapter = VendorSdkAdapter(driver)

        with pytest.raises(AdapterError, match=message):
            adapter.connect(profile)

        assert driver.connected is False

    def test_vendor_move_rejects_boolean_duration_before_driver_call(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        adapter = VendorSdkAdapter(driver)
        adapter.connect(profile)
        try:
            with pytest.raises(CommandRejectedError, match="real numeric value"):
                adapter.move_to_joint_positions(
                    {name: 0.0 for name in profile.joint_order},
                    True,
                )
            assert driver.moves == []
        finally:
            adapter.disconnect()

    @pytest.mark.parametrize(
        ("mutate_state", "sequence", "extras", "message"),
        [
            (
                lambda state: setattr(state.joints[0], "measured", True),
                1,
                {},
                "real numeric value",
            ),
            (
                lambda state: setattr(state.joints[0], "fault", "false"),
                1,
                {},
                "fault flag.*boolean",
            ),
            (lambda state: None, True, {}, "sequence.*non-negative integer"),
            (lambda state: None, -1, {}, "sequence.*non-negative integer"),
            (lambda state: None, 1, [], "extras must be an object"),
        ],
    )
    def test_vendor_streaming_telemetry_uses_full_state_validation(
        self, mutate_state, sequence, extras, message
    ):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        adapter = VendorSdkAdapter(driver)
        adapter.connect(profile)
        try:
            sample_state = driver.get_robot_state()
            mutate_state(sample_state)
            driver.get_telemetry = lambda: TelemetrySample(
                state=sample_state,
                sequence=sequence,
                extras=extras,
            )

            with pytest.raises(AdapterError, match=message):
                adapter.get_telemetry()
        finally:
            adapter.disconnect()

    @pytest.mark.parametrize(
        ("field", "value", "message"),
        [
            ("measured", 100.0, "measured joint.*outside profile limits"),
            ("commanded", -100.0, "commanded joint.*outside profile limits"),
            ("velocity", 100.0, "velocity.*exceeds profile limits"),
        ],
    )
    def test_vendor_joint_state_must_respect_profile_actuator_limits(
        self, field, value, message
    ):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        original = driver.get_robot_state

        def invalid_state():
            state = original()
            setattr(state.joints[0], field, value)
            return state

        driver.get_robot_state = invalid_state
        adapter = VendorSdkAdapter(driver)

        with pytest.raises(AdapterError, match=message):
            adapter.connect(profile)

        assert driver.connected is False

    def test_vendor_capability_cannot_claim_feedback_without_measurements(self):
        profile = vendor_profile()
        adapter = VendorSdkAdapter(FakeVendorDriver(feedback=True))
        adapter.connect(profile)
        # A second malformed state is rejected rather than silently fabricated.
        adapter._driver.get_robot_state = lambda: RobotState(
            connected=True,
            joints=[
                JointReading(name=name, measured=None)
                for name in profile.joint_order
            ],
            timestamp=time.time(),
        )
        with pytest.raises(AdapterError, match="declares joint feedback"):
            adapter.get_robot_state()
        adapter.disconnect()

    def test_vendor_actuator_count_mismatch_blocks_connect(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        original = driver.get_capabilities
        driver.get_capabilities = lambda: RobotCapabilities(
            device_id="bad-vendor",
            adapter="vendor:mock",
            actuator_count=1,
            joint_control=True,
        )
        adapter = VendorSdkAdapter(driver)
        with pytest.raises(AdapterError, match="actuator_count"):
            adapter.connect(profile)
        assert driver.connected is False


class TestCompatibilityReports:
    def test_desktop_and_ros2_profiles_are_reported_ready_with_matching_caps(self):
        desktop = load_profile()
        desktop_caps = RobotCapabilities(
            device_id="desktop-controller",
            adapter="esp32_servo",
            actuator_count=len(desktop.joint_order),
            joint_control=True,
            joint_feedback=True,
            gripper=True,
            emergency_stop_input=True,
        )
        desktop_report = build_compatibility_report(
            desktop, desktop_caps, environment="hardware",
            model_path_base=PROFILE_DIR,
        )
        assert desktop_report.status == "ready"
        assert desktop_report.motion_ready is True
        assert desktop_report.gripper_ready is True

        ros2 = load_profile(ROS2_PROFILE)
        ros2_caps = RobotCapabilities(
            device_id="ros2-controller",
            adapter="ros2",
            actuator_count=len(ros2.joint_order),
            joint_control=True,
            joint_feedback=True,
            gripper=True,
            emergency_stop_input=True,
            trajectory_buffering=True,
        )
        ros2_report = build_compatibility_report(
            ros2, ros2_caps, environment="hardware",
            model_path_base=PROFILE_DIR,
        )
        assert ros2_report.status == "ready"
        assert ros2_report.motion_ready is True
        assert ros2_report.gripper_ready is True

    def test_vendor_compatibility_rejects_unscoped_adapter_prefix(self):
        profile = vendor_profile()
        report = build_compatibility_report(
            profile,
            RobotCapabilities(
                device_id=profile.robot.id,
                adapter="vendorish-controller",
                actuator_count=len(profile.joint_order),
                joint_control=True,
                joint_feedback=True,
                emergency_stop_input=True,
            ),
            environment="hardware",
            model_path_base=PROFILE_DIR,
        )
        assert report.status == "blocked"
        assert report.motion_ready is False
        assert any(issue.code == "adapter_key_mismatch" for issue in report.checks)

    def test_compatibility_report_returns_blocked_for_unhashable_profile_adapter(self):
        profile = load_profile()
        profile.robot.adapter = ["invalid", "adapter"]

        report = build_compatibility_report(
            profile,
            environment="hardware",
            model_path_base=PROFILE_DIR,
        )

        assert report.status == "blocked"
        assert report.motion_ready is False
        assert any(issue.code == "profile_invalid" for issue in report.blockers)
        assert any(issue.code == "environment_mismatch" for issue in report.blockers)

    def test_hardware_adapter_cannot_be_relabelled_as_simulation(self):
        profile = load_profile()
        capabilities = RobotCapabilities(
            device_id="desktop-controller",
            adapter="esp32_servo",
            actuator_count=len(profile.joint_order),
            joint_control=True,
            joint_feedback=False,
            emergency_stop_input=False,
        )

        report = build_compatibility_report(
            profile,
            capabilities,
            environment="kinematic_simulation",
            model_path_base=PROFILE_DIR,
        )

        assert report.status == "blocked"
        assert report.motion_ready is False
        assert any(issue.code == "environment_mismatch" for issue in report.blockers)

    def test_unknown_environment_is_blocked_for_compatibility(self):
        profile = load_profile(ROS2_PROFILE)
        capabilities = RobotCapabilities(
            device_id="ros2-controller",
            adapter="ros2",
            actuator_count=len(profile.joint_order),
            joint_control=True,
            joint_feedback=False,
            emergency_stop_input=False,
        )

        report = build_compatibility_report(
            profile,
            capabilities,
            environment="mujoco_simulation",
            model_path_base=PROFILE_DIR,
        )

        assert report.status == "blocked"
        assert report.motion_ready is False
        assert any(issue.code == "environment_mismatch" for issue in report.blockers)

    def test_unconnected_adapter_is_unverified_not_ready(self):
        profile = load_profile()
        report = build_compatibility_report(
            profile, environment="hardware", model_path_base=PROFILE_DIR)
        assert report.status == "unverified"
        assert report.motion_ready is False

    def test_model_joint_order_mismatch_blocks_motion(self):
        profile = load_profile()
        profile.kinematics.joint_order[0] = "wrong_joint"
        report = build_compatibility_report(
            profile,
            RobotCapabilities(
                device_id="controller",
                adapter="esp32_servo",
                actuator_count=6,
                joint_control=True,
                joint_feedback=True,
                emergency_stop_input=True,
            ),
            environment="hardware",
            model_path_base=PROFILE_DIR,
        )
        assert report.status == "blocked"
        assert report.motion_ready is False
        assert any(issue.code in {
            "profile_invalid", "urdf_joint_order_mismatch", "urdf_unavailable_or_invalid"
        } for issue in report.checks)

    def test_same_symbolic_benchmark_graph_has_profile_specific_joint_plans(self):
        benchmark = json.loads(
            (RECOVERGRAPH / "benchmarks" / "m6_pick_red_cube.task.json").read_text())
        graph = benchmark["task_graph"]
        for profile_id, plans in benchmark["step_plans_by_profile"].items():
            profile = load_profile(
                DESKTOP_PROFILE if profile_id == "desktop-arm-001" else ROS2_PROFILE)
            raw = plans["pick-red"]["trajectory"]
            assert raw["joint_names"] == profile.joint_order
            assert len(raw["positions"]) == 2
            assert all(len(point) == len(profile.joint_order) for point in raw["positions"])
            assert graph["subgoals"][0]["skill"] == "pick"
            assert graph["subgoals"][0]["args"]["obj"] == "red_cube"


class TestAdapterEnvironmentProvenance:
    def test_ros2_vendor_and_simulation_environment_labels_are_read_only(self):
        ros2 = Ros2Adapter(FakeRos2Transport())
        vendor = VendorSdkAdapter(FakeVendorDriver())
        simulation = default_registry().create("kinematic_sim")

        for adapter, expected in (
            (ros2, "hardware"),
            (vendor, "hardware"),
            (simulation, "kinematic_simulation"),
        ):
            assert adapter.environment == expected
            with pytest.raises(AttributeError):
                adapter.environment = "kinematic_simulation"
            assert adapter.environment == expected


class TestAdapterRegistryM6:
    def test_ros2_and_vendor_factories_are_registered_lazily(self):
        registry = default_registry()
        ros2 = registry.create("ros2", FakeRos2Transport())
        assert isinstance(ros2, Ros2Adapter)
        vendor = registry.create("vendor_sdk", FakeVendorDriver())
        assert isinstance(vendor, VendorSdkAdapter)



class TestActuatorOutputMappers:
    @pytest.mark.parametrize(
        ("minimum", "maximum"),
        [
            (True, 2500),
            (500, False),
            ("500", 2500),
            (500, "2500"),
        ],
    )
    def test_pwm_calibration_rejects_boolean_and_string_values(self, minimum, maximum):
        with pytest.raises(ActuatorMappingError):
            ServoPwmMapper(minimum, maximum)

    def test_actuator_mapper_rejects_boolean_or_string_joint_targets(self):
        profile = load_profile()
        registry = default_actuator_driver_registry(pwm_calibration={0: (500, 2500)})

        with pytest.raises(ActuatorMappingError, match="finite numeric"):
            registry.encode(profile, "base_joint", True)
        with pytest.raises(ActuatorMappingError, match="finite numeric"):
            registry.encode(profile, "base_joint", "0.2")
        with pytest.raises(ActuatorMappingError, match="finite numeric"):
            registry.encode(profile, "base_joint", 0.2, True)

    def test_pwm_calibration_supports_reversed_servo_direction(self):
        profile = load_profile()
        registry = default_actuator_driver_registry(
            pwm_calibration={0: (500, 2500, -1)}
        )

        low = registry.encode(profile, "base_joint", -1.2)
        centre = registry.encode(profile, "base_joint", 0.0)
        high = registry.encode(profile, "base_joint", 1.2)

        assert low.position_value == pytest.approx(2500.0)
        assert centre.position_value == pytest.approx(1500.0)
        assert high.position_value == pytest.approx(500.0)

    @pytest.mark.parametrize("direction", [True, False, 0, 2, "reverse"])
    def test_pwm_calibration_rejects_invalid_direction_values(self, direction):
        with pytest.raises(ActuatorMappingError, match="PWM direction"):
            ServoPwmMapper(500, 2500, direction=direction)

    def test_default_registry_uses_each_pwm_channels_own_calibration(self):
        profile = load_profile()
        registry = default_actuator_driver_registry(
            pwm_calibration={
                0: (500, 2500),
                1: (600, 2400),
                2: (700, 2300),
            }
        )

        base = registry.encode(profile, "base_joint", 0.6)
        shoulder = registry.encode(profile, "shoulder_joint", 0.5)
        elbow = registry.encode(profile, "elbow_joint", 0.75)

        assert registry.registered() == ["servo_pwm"]
        assert base.channel == 0
        assert base.position_value == pytest.approx(2000.0)
        assert shoulder.channel == 1
        assert shoulder.position_value == pytest.approx(1950.0)
        assert elbow.channel == 2
        assert elbow.position_value == pytest.approx(1900.0)

    def test_smart_servo_calibration_is_resolved_per_channel(self):
        data = load_profile().to_dict()
        for actuator in data["actuators"]:
            actuator["type"] = "smart_servo"
        profile = RobotProfile.from_dict(data)
        registry = default_actuator_driver_registry(
            smart_servo_calibration={
                0: (4096, 2048, 1),
                1: (2048, 1024, 1),
            }
        )

        base = registry.encode(profile, "base_joint", 0.6)
        shoulder = registry.encode(profile, "shoulder_joint", 0.5)

        assert base.channel == 0
        assert base.position_value == round(2048 + 0.6 * 4096 / (2 * math.pi))
        assert shoulder.channel == 1
        assert shoulder.position_value == round(1024 + 0.5 * 2048 / (2 * math.pi))

    def test_step_direction_calibration_is_resolved_per_channel(self):
        data = load_profile().to_dict()
        for actuator in data["actuators"]:
            actuator["type"] = "step_dir"
        profile = RobotProfile.from_dict(data)
        registry = default_actuator_driver_registry(
            step_dir_calibration={
                0: (200, 16, 1000, 1),
                1: (400, 8, 2000, -1),
            }
        )

        base = registry.encode(profile, "base_joint", 0.6, 0.1)
        shoulder = registry.encode(profile, "shoulder_joint", 0.5, 0.1)

        base_steps_per_rad = 200 * 16 / (2 * math.pi)
        shoulder_steps_per_rad = 400 * 8 / (2 * math.pi)
        assert base.channel == 0
        assert base.position_value == round(1000 + 0.6 * base_steps_per_rad)
        assert base.velocity_value == pytest.approx(0.1 * base_steps_per_rad)
        assert shoulder.channel == 1
        assert shoulder.position_value == round(2000 - 0.5 * shoulder_steps_per_rad)
        assert shoulder.velocity_value == pytest.approx(0.1 * shoulder_steps_per_rad)

    def test_missing_channel_calibration_does_not_reuse_another_channels_mapper(self):
        profile = load_profile()
        registry = default_actuator_driver_registry(
            pwm_calibration={0: (500, 2500)}
        )

        with pytest.raises(ActuatorMappingError, match="channel 1"):
            registry.encode(profile, "shoulder_joint", 0.0)

    def test_channel_specific_mapper_registration_rejects_invalid_or_duplicate_channels(self):
        from rg_robot.actuator_drivers import ActuatorDriverRegistry, ServoPwmMapper

        registry = ActuatorDriverRegistry()
        with pytest.raises(ValueError, match="non-negative integer"):
            registry.register(ServoPwmMapper(500, 2500), channel=True)
        with pytest.raises(ValueError, match="non-negative integer"):
            registry.register(ServoPwmMapper(500, 2500), channel=-1)

        registry.register(ServoPwmMapper(500, 2500), channel=0)
        with pytest.raises(ValueError, match="channel 0"):
            registry.register(ServoPwmMapper(600, 2400), channel=0)

    @pytest.mark.parametrize(
        "factory",
        [
            lambda: SmartServoTickMapper(4096.5, 2048),
            lambda: SmartServoTickMapper(4096, 2048.5),
            lambda: SmartServoTickMapper(4096, 2048, True),
            lambda: StepDirectionMapper(200.5),
            lambda: StepDirectionMapper(200, 16.5),
            lambda: StepDirectionMapper(200, 16, 0.5),
            lambda: StepDirectionMapper(200, 16, 0, True),
        ],
    )
    def test_encoder_and_stepper_calibration_integer_fields_are_strict(self, factory):
        with pytest.raises(ActuatorMappingError):
            factory()



class TestExclusiveHardwareRuntimeOwnership:
    def test_second_runtime_is_rejected_before_its_adapter_connects(self, tmp_path):
        profile = vendor_profile()
        lock_path = tmp_path / "arm-runtime.lock"
        first_driver = FakeVendorDriver()
        second_driver = FakeVendorDriver()
        first_runtime = LocalRobotRuntime(
            profile,
            VendorSdkAdapter(first_driver),
            instance_lock_path=lock_path,
        )
        second_runtime = LocalRobotRuntime(
            profile,
            VendorSdkAdapter(second_driver),
            instance_lock_path=lock_path,
        )

        first = first_runtime.connect()
        assert first["runtime_instance_lock"]["held"] is True
        assert first["runtime_instance_lock"]["owner"]["pid"] == os.getpid()

        with pytest.raises(
            RuntimeInterlockError,
            match="already has an active local runtime",
        ):
            second_runtime.connect()
        assert second_driver.connected is False

        first_runtime.disconnect()
        second = second_runtime.connect()
        assert second["runtime_instance_lock"]["held"] is True
        second_runtime.disconnect()
        assert first_driver.connected is False
        assert second_driver.connected is False

    def test_handshake_failure_releases_lock_after_adapter_cleanup(self, tmp_path):
        profile = vendor_profile()
        lock_path = tmp_path / "arm-runtime.lock"
        bad_driver = FakeVendorDriver()

        def wrong_device_capabilities():
            return RobotCapabilities(
                device_id="wrong-device",
                adapter="vendor:mock-industrial",
                actuator_count=len(profile.joint_order),
                joint_control=True,
                joint_feedback=True,
            )

        bad_driver.get_capabilities = wrong_device_capabilities
        failed_runtime = LocalRobotRuntime(
            profile,
            VendorSdkAdapter(bad_driver),
            instance_lock_path=lock_path,
        )
        with pytest.raises(RuntimeInterlockError, match="device ID"):
            failed_runtime.connect()
        assert bad_driver.connected is False

        good_driver = FakeVendorDriver()
        good_runtime = LocalRobotRuntime(
            profile,
            VendorSdkAdapter(good_driver),
            instance_lock_path=lock_path,
        )
        good_runtime.connect()
        try:
            assert good_driver.connected is True
        finally:
            good_runtime.disconnect()




    def test_disconnect_failure_retains_lock_until_teardown_is_confirmed(self, tmp_path):
        profile = vendor_profile()
        path = tmp_path / "teardown-runtime.lock"
        driver = FakeVendorDriver()
        runtime = LocalRobotRuntime(
            profile,
            VendorSdkAdapter(driver),
            instance_lock_path=path,
        )
        runtime.connect()
        original_disconnect = driver.disconnect

        def failed_disconnect():
            raise RuntimeError("transport teardown cannot be confirmed")

        driver.disconnect = failed_disconnect
        with pytest.raises(RuntimeError, match="teardown cannot be confirmed"):
            runtime.disconnect()
        assert runtime.instance_lock.held is True

        competing_driver = FakeVendorDriver()
        competing = LocalRobotRuntime(
            profile,
            VendorSdkAdapter(competing_driver),
            instance_lock_path=path,
        )
        with pytest.raises(RuntimeInterlockError, match="already has an active local runtime"):
            competing.connect()
        assert competing_driver.connected is False

        driver.disconnect = original_disconnect
        runtime.disconnect()
        assert runtime.instance_lock.held is False

        competing.connect()
        competing.disconnect()

    def test_vendor_partial_connect_teardown_failure_is_retryable(self):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        original_disconnect = driver.disconnect
        calls = {"disconnect": 0}

        def fail_first_disconnect():
            calls["disconnect"] += 1
            if calls["disconnect"] == 1:
                raise RuntimeError("transient vendor disconnect failure")
            original_disconnect()

        driver.disconnect = fail_first_disconnect
        driver.get_capabilities = lambda: (_ for _ in ()).throw(
            RuntimeError("vendor handshake response failed")
        )
        adapter = VendorSdkAdapter(driver)

        with pytest.raises(AdapterError, match="teardown remains pending"):
            adapter.connect(profile)
        assert driver.connected is True

        adapter.disconnect()
        assert calls["disconnect"] == 2
        assert driver.connected is False

    def test_failed_handshake_with_unconfirmed_teardown_keeps_lock(self, tmp_path):
        profile = vendor_profile()
        path = tmp_path / "failed-connect-runtime.lock"
        driver = FakeVendorDriver()
        original_disconnect = driver.disconnect

        def failed_disconnect():
            raise RuntimeError("cannot confirm partial session teardown")

        def bad_capabilities():
            return RobotCapabilities(
                device_id="wrong-device",
                adapter="vendor:mock-industrial",
                actuator_count=len(profile.joint_order),
                joint_control=True,
                joint_feedback=True,
            )

        driver.get_capabilities = bad_capabilities
        driver.disconnect = failed_disconnect
        runtime = LocalRobotRuntime(
            profile,
            VendorSdkAdapter(driver),
            instance_lock_path=path,
        )
        with pytest.raises(RuntimeInterlockError, match="device ID"):
            runtime.connect()
        assert runtime.instance_lock.held is True

        driver.get_capabilities = lambda: RobotCapabilities(
            device_id=profile.robot.id,
            adapter="vendor:mock-industrial",
            actuator_count=len(profile.joint_order),
            joint_control=True,
            joint_feedback=True,
            emergency_stop_input=True,
        )
        competing_driver = FakeVendorDriver()
        competing = LocalRobotRuntime(
            profile,
            VendorSdkAdapter(competing_driver),
            instance_lock_path=path,
        )
        with pytest.raises(RuntimeInterlockError, match="already has an active local runtime"):
            competing.connect()
        assert competing_driver.connected is False

        driver.disconnect = original_disconnect
        runtime.disconnect()
        assert runtime.instance_lock.held is False




    def test_same_runtime_concurrent_connect_is_serialized(self, tmp_path):
        profile = vendor_profile()
        driver = FakeVendorDriver()
        original_connect = driver.connect
        entered = threading.Event()
        release = threading.Event()
        calls = {"connect": 0}

        def blocked_connect(selected_profile):
            calls["connect"] += 1
            entered.set()
            if not release.wait(timeout=5):
                raise RuntimeError("test did not release the blocked adapter connect")
            original_connect(selected_profile)

        driver.connect = blocked_connect
        runtime = LocalRobotRuntime(
            profile,
            VendorSdkAdapter(driver),
            instance_lock_path=tmp_path / "same-runtime.lock",
        )
        results = []

        def connect_worker():
            try:
                results.append(runtime.connect())
            except Exception as exc:
                results.append(exc)

        first = threading.Thread(target=connect_worker)
        second = threading.Thread(target=connect_worker)
        first.start()
        assert entered.wait(timeout=5)
        second.start()
        # The second call must wait on the runtime lifecycle mutex rather than
        # entering the adapter concurrently with the first connect.
        time.sleep(0.05)
        assert calls["connect"] == 1
        release.set()
        first.join(timeout=5)
        second.join(timeout=5)
        assert not first.is_alive()
        assert not second.is_alive()
        assert calls["connect"] == 1
        assert sum(isinstance(value, dict) for value in results) == 1
        assert sum(isinstance(value, RuntimeStateError) for value in results) == 1
        runtime.disconnect()

