"""Kinematic simulation adapter (platform spec §3.1, §4.1).

Runs the same adapter contract as physical backends against a pure
joint-state kinematic model derived from the robot profile. The simulator
must implement the same robot and execution interfaces as the physical
backends (§3.1) so a task pipeline is backend-agnostic.

Environment is always ``kinematic_simulation``; the runtime must label it
as such everywhere and never present simulated data as physical
measurements (§3.1). The existing rgsim worlds (end-effector abstraction)
remain available as research backends (§2, ADR-001); this adapter is the
articulated counterpart used by the robotics runtime.
"""
from __future__ import annotations

import time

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
    positions_match_profile,
)
from ...profiles.robot_profile import RobotProfile


class KinematicSimAdapter(RobotAdapter):
    """Joint-state simulator honoring the profile limits."""

    adapter_name = "kinematic_sim"
    def __init__(self):
        self._profile: RobotProfile | None = None
        self._positions: dict[str, float] = {}
        self._state: RobotState | None = None
        self._telemetry: TelemetrySample | None = None
        self._sequence = 0
        self._capabilities: RobotCapabilities | None = None

    # -- lifecycle ------------------------------------------------------------- #
    @property
    def environment(self) -> str:
        return "kinematic_simulation"

    def connect(self, profile: RobotProfile) -> None:
        self._profile = profile
        self._positions = {j: 0.0 for j in profile.joint_order}
        self._capabilities = RobotCapabilities(
            device_id=profile.robot.id, adapter=self.adapter_name,
            protocol_version="1.0",
            actuator_count=len(profile.actuators),
            joint_control=True, joint_feedback=True,   # sim measures truth
            cartesian_control=False, gripper=profile.gripper is not None,
            velocity_control=True, trajectory_buffering=True,
            emergency_stop_input=False, camera=False)
        self._state = RobotState(connected=True, timestamp=time.time())
        self._refresh_state()

    def disconnect(self) -> None:
        if self._state is not None:
            self._state.connected = False
        self._capabilities = None

    # -- introspection ------------------------------------------------------------ #
    def get_capabilities(self) -> RobotCapabilities:
        if self._capabilities is None:
            raise NotConnectedError("adapter is not connected")
        return self._capabilities

    def get_robot_state(self) -> RobotState:
        if self._state is None:
            raise NotConnectedError("adapter is not connected")
        return self._state

    def get_telemetry(self) -> TelemetrySample | None:
        return self._telemetry

    # -- motion ---------------------------------------------------------------------- #
    def move_to_joint_positions(self, positions: dict,
                                duration_s: float) -> CommandAck:
        self.get_capabilities().require("joint_control")
        assert self._profile is not None
        positions_match_profile(positions, self._profile.joint_order)
        for joint, target in positions.items():
            spec = self._profile.actuator(joint)
            if spec is not None and not spec.contains(target):
                raise CommandRejectedError(
                    f"target {target:.3f} rad outside limits for {joint!r}")
        self._positions.update({k: float(v) for k, v in positions.items()})
        self._sequence += 1
        self._refresh_state()
        return CommandAck(command_id=f"sim-{self._sequence}",
                          status="accepted", sequence=self._sequence)

    def execute_joint_trajectory(self, trajectory) -> CommandAck:
        final = dict(zip(trajectory.joint_names,
                         (float(q) for q in trajectory.positions[-1])))
        return self.move_to_joint_positions(final, trajectory.duration)

    def command_gripper(self, command: GripperCommand) -> CommandAck:
        self.get_capabilities().require("gripper")
        assert self._state is not None and self._profile is not None
        assert self._profile.gripper is not None
        width = command.width
        if width is None:
            width = (self._profile.gripper.max_width if command.open
                     else self._profile.gripper.min_width)
        if not (self._profile.gripper.min_width <= width
                <= self._profile.gripper.max_width):
            raise CommandRejectedError(
                f"gripper width {width:.4f} outside model limits")
        self._state.gripper = GripperReading(
            state="open" if width > (self._profile.gripper.min_width + 1e-6)
            else "closed",
            commanded_width=width, measured_width=width)
        self._sequence += 1
        return CommandAck(command_id=f"sim-{self._sequence}",
                          status="accepted", sequence=self._sequence)

    def stop(self, mode: StopMode = StopMode.HOLD) -> None:
        self._sequence += 1               # simulator holds by construction

    def reset_fault(self) -> None:
        if self._state is not None:
            self._state.fault_active = False
            self._state.fault_reason = None

    # -- helpers -------------------------------------------------------------------------- #
    def _refresh_state(self) -> None:
        assert self._state is not None and self._profile is not None
        self._state.joints = [
            JointReading(name=j, commanded=self._positions[j],
                         measured=self._positions[j])
            for j in self._profile.joint_order]
        self._state.timestamp = time.time()
        self._telemetry = TelemetrySample(state=self._state,
                                          sequence=self._sequence)
