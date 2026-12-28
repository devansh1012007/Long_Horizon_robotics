"""Guarded wrapper for proprietary vendor SDK implementations."""
from __future__ import annotations

import math
from numbers import Real

from ...interfaces.robot_adapter import (
    AdapterError,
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
from .driver import VendorSdkDriver


def _finite_real(value, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise AdapterError(f"{label} must be a real numeric value")
    number = float(value)
    if not math.isfinite(number):
        raise AdapterError(f"{label} must be finite")
    return number


class VendorSdkAdapter(RobotAdapter):
    """Enforce the same RecoverGraph contract around a vendor SDK driver."""

    adapter_name = "vendor_sdk"
    def __init__(self, driver: VendorSdkDriver):
        if not isinstance(driver, VendorSdkDriver):
            raise TypeError("driver must implement VendorSdkDriver")
        self._driver = driver
        self._profile: RobotProfile | None = None
        self._capabilities: RobotCapabilities | None = None
        self._cleanup_pending = False

    @property
    def environment(self) -> str:
        return "hardware"

    def connect(self, profile: RobotProfile) -> None:
        if self._profile is not None:
            raise AdapterError("vendor adapter is already connected")
        profile.validate()
        if profile.robot.adapter != self.adapter_name:
            raise ValueError("vendor SDK adapter requires robot.adapter='vendor_sdk'")
        try:
            self._driver.connect(profile)
            capabilities = self._driver.get_capabilities()
            if not isinstance(capabilities, RobotCapabilities):
                raise AdapterError("vendor driver returned an invalid capability manifest")
            if capabilities.actuator_count != len(profile.joint_order):
                raise AdapterError(
                    "vendor actuator_count must equal the profile joint count")
            if capabilities.gripper and profile.gripper is None:
                raise AdapterError(
                    "vendor reports gripper capability but the profile has no gripper limits")
            if not capabilities.device_id.strip() or not capabilities.adapter.strip():
                raise AdapterError("vendor capability manifest requires device and adapter identity")
            if not (
                capabilities.adapter == self.adapter_name
                or capabilities.adapter.startswith("vendor:")
            ):
                raise AdapterError(
                    "vendor driver adapter identity must be 'vendor_sdk' or use the 'vendor:<provider>' namespace"
                )
            self._profile = profile
            self._capabilities = capabilities
            self.get_robot_state()  # validate joint ordering and declared feedback
        except Exception as connect_error:
            try:
                self._driver.stop(StopMode.HOLD)
            except Exception:
                pass
            try:
                self._driver.disconnect()
            except Exception as cleanup_error:
                # Keep enough state for LocalRobotRuntime.disconnect() to retry
                # teardown. Hiding this failure would release the process-level
                # ownership lock while a partially opened device may remain live.
                self._profile = profile
                self._capabilities = None
                self._cleanup_pending = True
                raise AdapterError(
                    "vendor connect failed and transport teardown remains pending: "
                    f"{cleanup_error}"
                ) from cleanup_error
            self._profile = None
            self._capabilities = None
            self._cleanup_pending = False
            raise connect_error

    def disconnect(self) -> None:
        if self._cleanup_pending:
            self._driver.disconnect()
            self._cleanup_pending = False
            self._profile = None
            self._capabilities = None
            return
        if self._profile is None:
            return

        stop_error = None
        try:
            self.stop(StopMode.HOLD)
        except Exception as exc:
            stop_error = exc
        try:
            self._driver.disconnect()
        except Exception:
            self._cleanup_pending = True
            raise
        else:
            self._profile = None
            self._capabilities = None
            self._cleanup_pending = False
        if stop_error is not None:
            raise stop_error

    def _require_connected(self) -> tuple[RobotProfile, RobotCapabilities]:
        if self._profile is None or self._capabilities is None:
            raise NotConnectedError("vendor SDK adapter is not connected")
        return self._profile, self._capabilities

    def get_capabilities(self) -> RobotCapabilities:
        _profile, capabilities = self._require_connected()
        return capabilities

    def _validate_state(
        self,
        state: RobotState,
        profile: RobotProfile,
        capabilities: RobotCapabilities,
    ) -> RobotState:
        if not isinstance(state, RobotState) or type(state.connected) is not bool or not state.connected:
            raise AdapterError("vendor driver did not report a connected RobotState")
        if type(state.fault_active) is not bool or type(state.emergency_stop) is not bool:
            raise AdapterError("vendor robot fault and emergency-stop flags must be booleans")
        if state.fault_reason is not None and not isinstance(state.fault_reason, str):
            raise AdapterError("vendor fault_reason must be a string or None")
        state_timestamp = _finite_real(state.timestamp, "vendor RobotState timestamp")
        if state_timestamp <= 0:
            raise AdapterError("vendor RobotState timestamp must be positive")
        if not isinstance(state.joints, (list, tuple)):
            raise AdapterError("vendor RobotState joints must be a list")
        by_name: dict[str, JointReading] = {}
        for reading in state.joints:
            if not isinstance(reading, JointReading) or not isinstance(reading.name, str):
                raise AdapterError("vendor joint telemetry must contain named JointReading values")
            if reading.name in by_name:
                raise AdapterError(f"vendor driver reported duplicate joint {reading.name!r}")
            by_name[reading.name] = reading
        missing = [name for name in profile.joint_order if name not in by_name]
        if missing:
            raise AdapterError(f"vendor state omitted profile joints: {missing}")
        ordered = [by_name[name] for name in profile.joint_order]
        gripper = state.gripper
        if gripper is not None and not isinstance(gripper, GripperReading):
            raise AdapterError("vendor gripper telemetry must be a GripperReading or None")
        if gripper is not None:
            if not isinstance(gripper.state, str) or not gripper.state.strip():
                raise AdapterError("vendor gripper state must be a non-empty string")
            for field_name in ("commanded_width", "measured_width"):
                raw_value = getattr(gripper, field_name)
                if raw_value is None:
                    continue
                width = _finite_real(
                    raw_value, f"vendor gripper {field_name}"
                )
                if profile.gripper is not None and not (
                    profile.gripper.min_width <= width <= profile.gripper.max_width
                ):
                    raise AdapterError(
                        f"vendor gripper {field_name} is outside profile width limits"
                    )
            if gripper.measured_force is not None:
                force = _finite_real(
                    gripper.measured_force, "vendor gripper measured_force"
                )
                if force < 0:
                    raise AdapterError(
                        "vendor gripper measured_force must be finite and non-negative"
                    )
        for reading in ordered:
            if type(reading.fault) is not bool:
                raise AdapterError(
                    f"vendor joint fault flag for {reading.name!r} must be a boolean"
                )
            if capabilities.joint_feedback:
                if reading.measured is None:
                    raise AdapterError(
                        f"vendor declares joint feedback but {reading.name!r} has no measurement"
                    )
                measured = _finite_real(
                    reading.measured, f"vendor measured joint {reading.name!r}"
                )
                actuator = profile.actuator(reading.name)
                if actuator is not None and not actuator.contains(measured):
                    raise AdapterError(
                        f"vendor measured joint {reading.name!r} is outside profile limits"
                    )
            elif reading.measured is not None:
                raise AdapterError(
                    f"vendor exposed measured {reading.name!r} without declaring joint_feedback")
            if reading.commanded is not None:
                commanded = _finite_real(
                    reading.commanded, f"vendor commanded joint {reading.name!r}"
                )
                actuator = profile.actuator(reading.name)
                if actuator is not None and not actuator.contains(commanded):
                    raise AdapterError(
                        f"vendor commanded joint {reading.name!r} is outside profile limits"
                    )
            if reading.velocity is not None:
                velocity = _finite_real(
                    reading.velocity, f"vendor joint velocity {reading.name!r}"
                )
                actuator = profile.actuator(reading.name)
                if actuator is not None and actuator.max_velocity is not None:
                    if abs(velocity) > actuator.max_velocity + 1e-9:
                        raise AdapterError(
                            f"vendor joint velocity for {reading.name!r} exceeds profile limits"
                        )
        joint_faults = [reading.name for reading in ordered if reading.fault]
        fault_active = state.fault_active or bool(joint_faults)
        fault_reason = state.fault_reason
        if joint_faults and not fault_reason:
            fault_reason = "vendor joint fault active: " + ", ".join(joint_faults)
        return RobotState(
            connected=True,
            fault_active=fault_active,
            fault_reason=fault_reason,
            emergency_stop=state.emergency_stop,
            joints=ordered,
            gripper=gripper,
            timestamp=state_timestamp,
        )

    def get_robot_state(self) -> RobotState:
        profile, capabilities = self._require_connected()
        return self._validate_state(
            self._driver.get_robot_state(), profile, capabilities
        )

    def move_to_joint_positions(self, positions: dict, duration_s: float) -> CommandAck:
        profile, capabilities = self._require_connected()
        capabilities.require("joint_control")
        positions_match_profile(positions, profile.joint_order)
        if isinstance(duration_s, bool) or not isinstance(duration_s, Real):
            raise CommandRejectedError("duration_s must be a real numeric value")
        duration = float(duration_s)
        if not math.isfinite(duration) or duration <= 0:
            raise CommandRejectedError("duration_s must be finite and positive")
        for joint, value in positions.items():
            target = float(value)
            if not math.isfinite(target):
                raise CommandRejectedError(f"non-finite target for {joint!r}")
            actuator = profile.actuator(joint)
            if actuator is not None and not actuator.contains(target):
                raise CommandRejectedError(f"target for {joint!r} is outside profile limits")
        ack = self._driver.move_to_joint_positions(
            {name: float(positions[name]) for name in profile.joint_order}, duration)
        if not isinstance(ack, CommandAck) or not ack.accepted or not ack.command_id:
            reason = getattr(ack, "reason", None) or "vendor driver did not accept the joint command"
            raise CommandRejectedError(reason)
        return ack

    def command_gripper(self, command: GripperCommand) -> CommandAck:
        profile, capabilities = self._require_connected()
        capabilities.require("gripper")
        if profile.gripper is None:
            raise UnsupportedCapabilityError("profile has no gripper limits")
        if command.force is not None:
            raise UnsupportedCapabilityError("vendor force control is not configured")
        if command.width is not None and command.open is not None:
            raise CommandRejectedError("gripper command must specify open or width, not both")
        if command.width is None:
            if not isinstance(command.open, bool):
                raise CommandRejectedError("gripper command must specify open or width")
            width = profile.gripper.max_width if command.open else profile.gripper.min_width
        else:
            if isinstance(command.width, bool) or not isinstance(command.width, Real):
                raise CommandRejectedError("gripper width must be a numeric value")
            width = float(command.width)
        if not math.isfinite(width) or not (
            profile.gripper.min_width <= width <= profile.gripper.max_width
        ):
            raise CommandRejectedError("gripper width is outside profile limits")
        try:
            ack = self._driver.command_gripper(GripperCommand(width=width))
        except NotImplementedError as exc:
            raise UnsupportedCapabilityError(
                "vendor driver declares gripper support but has no command implementation") from exc
        if not isinstance(ack, CommandAck) or not ack.accepted or not ack.command_id:
            reason = getattr(ack, "reason", None) or "vendor driver rejected the gripper command"
            raise CommandRejectedError(reason)
        return ack

    def stop(self, mode: StopMode = StopMode.HOLD) -> None:
        self._require_connected()
        self._driver.stop(mode)

    def get_telemetry(self) -> TelemetrySample | None:
        profile, capabilities = self._require_connected()
        sample = self._driver.get_telemetry()
        if sample is None:
            return None
        if not isinstance(sample, TelemetrySample):
            raise AdapterError("vendor telemetry must be a TelemetrySample or None")
        if (
            sample.sequence is not None
            and (
                isinstance(sample.sequence, bool)
                or not isinstance(sample.sequence, int)
                or sample.sequence < 0
            )
        ):
            raise AdapterError("vendor telemetry sequence must be a non-negative integer")
        if not isinstance(sample.extras, dict):
            raise AdapterError("vendor telemetry extras must be an object")
        state = self._validate_state(sample.state, profile, capabilities)
        return TelemetrySample(
            state=state,
            sequence=sample.sequence,
            extras=dict(sample.extras),
        )
