"""ROS 2 / ros2_control adapter for the standard RecoverGraph robot contract.

Commands use FollowJointTrajectory actions and feedback comes from the
joint_state_broadcaster sensor_msgs/JointState stream. rclpy is imported only
when no test/custom transport is injected. Controller cancellation is a
software stop only; physical e-stop support is reported only when a configured
input monitor has supplied a fresh sample.
"""
from __future__ import annotations

import math
import re
import threading
import time
import uuid
from numbers import Real
from typing import Protocol

from ...interfaces.robot_adapter import (
    CommandAck,
    CommandRejectedError,
    GripperCommand,
    GripperReading,
    JointReading,
    NotConnectedError,
    RobotAdapter,
    RobotCapabilities,
    RobotState,
    StopMode,
    TelemetrySample,
    UnsupportedCapabilityError,
    positions_match_profile,
)
from ...profiles.robot_profile import RobotProfile
from .rclpy_transport import RclpyRos2Transport


class Ros2Transport(Protocol):
    def start(
        self, *, node_name: str, joint_state_topic: str,
        trajectory_action: str, gripper_action: str | None,
        estop_topic: str | None, on_joint_state, on_estop,
    ) -> None: ...
    def wait_for_joint_state(self, timeout_s: float) -> bool: ...
    def wait_for_action_server(self, action_name: str, timeout_s: float) -> bool: ...
    def send_trajectory(
        self, action_name: str, joint_names: list[str],
        points: list[tuple[float, list[float]]], timeout_s: float,
    ) -> tuple[bool, str | None]: ...
    def cancel(self, action_name: str, timeout_s: float = 2.0) -> None: ...
    def close(self) -> None: ...


class Ros2Adapter(RobotAdapter):
    """ros2_control adapter with strict capability and telemetry reporting."""

    adapter_name = "ros2"
    def __init__(
        self,
        transport: Ros2Transport | None = None,
        *,
        action_server_timeout_s: float = 5.0,
        joint_state_timeout_s: float = 3.0,
        action_timeout_s: float = 30.0,
        estop_max_age_s: float = 0.5,
    ):
        for name, value in (
            ("action_server_timeout_s", action_server_timeout_s),
            ("joint_state_timeout_s", joint_state_timeout_s),
            ("action_timeout_s", action_timeout_s),
            ("estop_max_age_s", estop_max_age_s),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        self._injected_transport = transport
        self._transport: Ros2Transport | None = None
        self._profile: RobotProfile | None = None
        self._connected = False
        self._joint_action_ready = False
        self._gripper_action_ready = False
        self._action_server_timeout_s = action_server_timeout_s
        self._joint_state_timeout_s = joint_state_timeout_s
        self._action_timeout_s = action_timeout_s
        self._estop_max_age_s = estop_max_age_s
        self._joint_positions: dict[str, float] = {}
        self._joint_velocities: dict[str, float] = {}
        self._last_state_timestamp = 0.0
        self._sequence = 0
        self._gripper_commanded_width: float | None = None
        self._telemetry_fault: str | None = None
        self._estop_state: bool | None = None
        self._estop_timestamp = 0.0
        self._lock = threading.RLock()
        self._joint_state_event = threading.Event()

    @property
    def environment(self) -> str:
        return "hardware"

    def connect(self, profile: RobotProfile) -> None:
        if self._connected:
            raise RuntimeError("ROS 2 adapter is already connected")
        profile.validate()
        if profile.robot.adapter != self.adapter_name:
            raise ValueError(
                f"profile adapter must be {self.adapter_name!r}, got {profile.robot.adapter!r}")
        if profile.communication.transport != "ros2":
            raise ValueError("ROS 2 adapter requires communication.transport='ros2'")
        self._profile = profile
        transport = self._injected_transport or RclpyRos2Transport()
        self._transport = transport
        cfg = profile.communication
        suffix = re.sub(r"[^a-zA-Z0-9_]", "_", profile.robot.id).strip("_") or "robot"
        try:
            transport.start(
                node_name=f"recovergraph_{suffix}"[:60],
                joint_state_topic=cfg.joint_state_topic,
                trajectory_action=cfg.trajectory_action,
                gripper_action=cfg.gripper_action,
                estop_topic=cfg.estop_topic,
                on_joint_state=self._on_joint_state,
                on_estop=self._on_estop,
            )
            if not transport.wait_for_action_server(
                cfg.trajectory_action, self._action_server_timeout_s
            ):
                raise RuntimeError(
                    f"ros2_control action server unavailable: {cfg.trajectory_action}")
            self._joint_action_ready = True
            if not transport.wait_for_joint_state(self._joint_state_timeout_s):
                raise RuntimeError(f"no joint state received on {cfg.joint_state_topic}")
            if not self._joint_state_event.wait(self._joint_state_timeout_s):
                raise RuntimeError("ROS 2 joint state callback did not produce complete feedback")
            missing = [
                joint for joint in profile.joint_order
                if joint not in self._joint_positions
            ]
            if missing:
                raise RuntimeError(f"joint state is missing profile joints: {sorted(missing)}")
            if cfg.gripper_action and cfg.gripper_joint:
                self._gripper_action_ready = transport.wait_for_action_server(
                    cfg.gripper_action, self._action_server_timeout_s)
            self._connected = True
        except Exception:
            try:
                transport.close()
            except Exception:
                pass
            self._transport = None
            self._profile = None
            self._joint_action_ready = False
            self._gripper_action_ready = False
            self._joint_state_event.clear()
            raise

    def disconnect(self) -> None:
        transport = self._transport
        if transport is None:
            self._connected = False
            return
        try:
            self.stop(StopMode.HOLD)
        except Exception:
            pass
        try:
            transport.close()
        finally:
            with self._lock:
                self._connected = False
                self._joint_action_ready = False
                self._gripper_action_ready = False
                self._profile = None
                self._transport = None
                self._joint_positions.clear()
                self._joint_velocities.clear()
                self._last_state_timestamp = 0.0
                self._estop_state = None
                self._estop_timestamp = 0.0
                self._gripper_commanded_width = None
                self._telemetry_fault = None
                self._joint_state_event.clear()

    def _require_connected(self) -> tuple[RobotProfile, Ros2Transport]:
        if not self._connected or self._profile is None or self._transport is None:
            raise NotConnectedError("ROS 2 adapter is not connected")
        return self._profile, self._transport

    def _on_joint_state(self, names, positions, velocities) -> None:
        if len(names) != len(positions) or len(set(names)) != len(names):
            return
        if velocities and len(velocities) != len(names):
            velocities = []
        try:
            measured = {str(name): float(value) for name, value in zip(names, positions)}
            if any(not math.isfinite(value) for value in measured.values()):
                return
            velocity_map = {
                str(name): float(value) for name, value in zip(names, velocities)
            } if velocities else {}
            if any(not math.isfinite(value) for value in velocity_map.values()):
                return
        except (TypeError, ValueError):
            return
        with self._lock:
            profile = self._profile
            gripper_joint = (
                profile.communication.gripper_joint if profile is not None else None
            )
            if (
                profile is not None
                and profile.gripper is not None
                and gripper_joint is not None
                and gripper_joint in measured
            ):
                gripper_width = measured[gripper_joint]
                if not (
                    profile.gripper.min_width
                    <= gripper_width
                    <= profile.gripper.max_width
                ):
                    self._telemetry_fault = (
                        "ROS 2 gripper joint feedback is outside profile width limits"
                    )
                    return
                # Only a valid sample for the configured gripper joint clears
                # a previous gripper telemetry fault.
                self._telemetry_fault = None
            self._joint_positions = measured
            self._joint_velocities = velocity_map
            self._last_state_timestamp = time.time()
            self._sequence += 1
            if self._profile is not None and all(
                joint in measured for joint in self._profile.joint_order
            ):
                self._joint_state_event.set()

    def _on_estop(self, asserted: bool) -> None:
        with self._lock:
            self._estop_state = bool(asserted)
            self._estop_timestamp = time.time()

    def _fresh_joint_feedback(self) -> bool:
        profile, _transport = self._require_connected()
        with self._lock:
            age = time.time() - self._last_state_timestamp
            return bool(
                self._last_state_timestamp > 0
                and 0 <= age <= profile.safety.maximum_command_age_ms / 1000.0
                and all(joint in self._joint_positions for joint in profile.joint_order)
            )

    def get_capabilities(self) -> RobotCapabilities:
        profile, _transport = self._require_connected()
        with self._lock:
            estop_fresh = bool(
                profile.communication.estop_topic
                and self._estop_state is not None
                and 0 <= time.time() - self._estop_timestamp <= self._estop_max_age_s
            )
            return RobotCapabilities(
                device_id=profile.robot.id,
                adapter=self.adapter_name,
                protocol_version="ros2_control",
                actuator_count=len(profile.actuators),
                joint_control=self._joint_action_ready,
                joint_feedback=self._fresh_joint_feedback(),
                cartesian_control=False,
                gripper=bool(
                    profile.gripper is not None
                    and profile.communication.gripper_action
                    and profile.communication.gripper_joint
                    and profile.communication.gripper_joint in self._joint_positions
                    and self._gripper_action_ready
                ),
                velocity_control=False,
                trajectory_buffering=True,
                emergency_stop_input=estop_fresh,
                camera=False,
            )

    def get_robot_state(self) -> RobotState:
        profile, _transport = self._require_connected()
        with self._lock:
            joints = [
                JointReading(
                    name=joint,
                    measured=self._joint_positions.get(joint),
                    velocity=self._joint_velocities.get(joint),
                )
                for joint in profile.joint_order
            ]
            gripper = None
            gripper_joint = profile.communication.gripper_joint
            if gripper_joint:
                measured_width = self._joint_positions.get(gripper_joint)
                state = "unknown"
                if measured_width is not None and profile.gripper is not None:
                    midpoint = (profile.gripper.min_width + profile.gripper.max_width) / 2.0
                    state = "open" if measured_width >= midpoint else "closed"
                gripper = GripperReading(
                    state=state,
                    commanded_width=self._gripper_commanded_width,
                    measured_width=measured_width,
                )
            estop_fresh = bool(
                self._estop_state is not None
                and 0 <= time.time() - self._estop_timestamp <= self._estop_max_age_s
            )
            estop_monitor_lost = bool(profile.communication.estop_topic) and not estop_fresh
            telemetry_fault = self._telemetry_fault
            return RobotState(
                connected=True,
                fault_active=estop_monitor_lost or telemetry_fault is not None,
                fault_reason=(
                    "configured ROS 2 emergency-stop monitor is missing or stale"
                    if estop_monitor_lost else telemetry_fault
                ),
                emergency_stop=bool(self._estop_state) if estop_fresh else False,
                joints=joints,
                gripper=gripper,
                timestamp=self._last_state_timestamp,
            )

    def get_telemetry(self) -> TelemetrySample | None:
        if not self._connected:
            return None
        return TelemetrySample(state=self.get_robot_state(), sequence=self._sequence)

    def move_to_joint_positions(self, positions: dict, duration_s: float) -> CommandAck:
        profile, transport = self._require_connected()
        self.get_capabilities().require("joint_control")
        positions_match_profile(positions, profile.joint_order)
        if isinstance(duration_s, bool) or not isinstance(duration_s, Real):
            raise CommandRejectedError("duration_s must be a real numeric value")
        duration = float(duration_s)
        if not math.isfinite(duration) or duration <= 0:
            raise CommandRejectedError("trajectory segment duration must be finite and positive")
        ordered = []
        for joint in profile.joint_order:
            target = float(positions[joint])
            if not math.isfinite(target):
                raise CommandRejectedError(f"non-finite target for {joint}")
            spec = profile.actuator(joint)
            if spec is not None and not spec.contains(target):
                raise CommandRejectedError(f"target for {joint} is outside profile limits")
            ordered.append(target)
        command_id = f"ros2-{uuid.uuid4().hex}"
        accepted, reason = transport.send_trajectory(
            profile.communication.trajectory_action,
            profile.joint_order,
            [(duration, ordered)],
            max(self._action_timeout_s, duration + 5.0),
        )
        if not accepted:
            raise CommandRejectedError(reason or "ros2_control rejected joint trajectory")
        return CommandAck(command_id=command_id, status="accepted")

    def execute_joint_trajectory(self, trajectory) -> CommandAck:
        profile, transport = self._require_connected()
        self.get_capabilities().require("joint_control")
        if list(trajectory.joint_names) != profile.joint_order:
            raise CommandRejectedError("trajectory joint order differs from profile")
        times = list(trajectory.times)
        samples = list(trajectory.positions)
        if len(times) != len(samples):
            raise CommandRejectedError(
                "trajectory must contain the same number of timestamps and joint samples"
            )
        points = []
        previous = -math.inf
        for timestamp, positions in zip(times, samples):
            value = float(timestamp)
            vector = [float(item) for item in positions]
            if not math.isfinite(value) or value < 0 or value <= previous:
                raise CommandRejectedError(
                    "trajectory times must be finite, non-negative and strictly increasing"
                )
            if len(vector) != len(profile.joint_order) or any(
                not math.isfinite(item) for item in vector
            ):
                raise CommandRejectedError("trajectory positions must be finite and profile-sized")
            for joint, target in zip(profile.joint_order, vector):
                spec = profile.actuator(joint)
                if spec is not None and not spec.contains(target):
                    raise CommandRejectedError(f"trajectory target for {joint} is outside profile limits")
            points.append((value, vector))
            previous = value
        if len(points) < 2 or previous <= 0:
            raise CommandRejectedError("trajectory requires at least two points and positive duration")
        command_id = f"ros2-{uuid.uuid4().hex}"
        accepted, reason = transport.send_trajectory(
            profile.communication.trajectory_action,
            profile.joint_order,
            points,
            max(self._action_timeout_s, previous + 5.0),
        )
        if not accepted:
            raise CommandRejectedError(reason or "ros2_control rejected joint trajectory")
        return CommandAck(command_id=command_id, status="accepted")

    def command_gripper(self, command: GripperCommand) -> CommandAck:
        profile, transport = self._require_connected()
        self.get_capabilities().require("gripper")
        spec = profile.gripper
        if spec is None:
            raise UnsupportedCapabilityError("robot profile has no gripper model")
        if command.force is not None:
            raise UnsupportedCapabilityError("ROS 2 force control is not configured")
        if command.width is not None and command.open is not None:
            raise CommandRejectedError("gripper command must specify open or width, not both")
        if command.width is None:
            if not isinstance(command.open, bool):
                raise CommandRejectedError("gripper command must specify open or width")
            width = spec.max_width if command.open else spec.min_width
        else:
            if isinstance(command.width, bool) or not isinstance(command.width, Real):
                raise CommandRejectedError("gripper width must be a numeric value")
            width = float(command.width)
        if not math.isfinite(width) or not spec.min_width <= width <= spec.max_width:
            raise CommandRejectedError("gripper width is outside profile limits")
        command_id = f"ros2-gripper-{uuid.uuid4().hex}"
        accepted, reason = transport.send_trajectory(
            profile.communication.gripper_action,
            [profile.communication.gripper_joint],
            [(0.5, [width])],
            self._action_timeout_s,
        )
        if not accepted:
            raise CommandRejectedError(reason or "ros2_control rejected gripper trajectory")
        with self._lock:
            self._gripper_commanded_width = width
        return CommandAck(command_id=command_id, status="accepted")

    def stop(self, mode: StopMode = StopMode.HOLD) -> None:
        profile, transport = self._require_connected()
        if mode is not StopMode.HOLD:
            raise UnsupportedCapabilityError(
                "ROS 2 adapter only supports action cancellation with HOLD semantics")
        transport.cancel(profile.communication.trajectory_action)
        if profile.communication.gripper_action:
            transport.cancel(profile.communication.gripper_action)
