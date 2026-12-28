"""ESP32 robot adapter (platform spec §6).

The ESP32 is a supported hardware backend for low-level actuator
communication (§6.1): joint commands, watchdog heartbeats, acknowledgements
and telemetry. Task planning, Bayesian diagnosis and camera perception
stay on the edge computer — never on the microcontroller.

This adapter runs host-side and is transport agnostic (serial or TCP,
§6.3). It sends heartbeats at the profile's ``communication.heartbeat_ms``
cadence and stops the heartbeat thread on disconnect, which trips the
firmware watchdog (§6.4).
"""
from __future__ import annotations

import math
import threading
import time
from numbers import Real

from ...interfaces.robot_adapter import (
    CommandAck,
    CommandRejectedError,
    GripperCommand,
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
from . import protocol as P
from .transport import PipeTransport, Transport, TransportError

_LINK_ERRORS = (OSError, TransportError)

STOP_MODES = {StopMode.HOLD: "hold", StopMode.BRAKE: "brake",
              StopMode.TORQUE_OFF: "torque_off"}


class Esp32RobotAdapter(RobotAdapter):
    adapter_name = "esp32_servo"
    # Environment is a read-only provenance label; a caller cannot
    # downgrade a physical link after constructing the adapter.

    def __init__(
        self,
        transport: Transport,
        device_id: str = "",
        environment: str = "hardware",
    ):
        if environment not in {"hardware", "esp32_protocol_simulation"}:
            raise ValueError(
                "environment must be 'hardware' or 'esp32_protocol_simulation'")
        if environment == "esp32_protocol_simulation" and type(transport) is not PipeTransport:
            raise ValueError(
                "esp32_protocol_simulation requires the in-memory PipeTransport; "
                "serial and TCP transports must remain labelled hardware"
            )
        self.transport = transport
        self._environment = environment
        self._expected_device_id = device_id
        self._profile: RobotProfile | None = None
        self._protocol: P.HostProtocol | None = None
        self._capabilities: RobotCapabilities | None = None
        self._state: RobotState | None = None
        self._telemetry: TelemetrySample | None = None
        self._pending: dict[str, threading.Event] = {}
        self._acks: dict[str, CommandAck] = {}
        self._lock = threading.Lock()
        self._reader: threading.Thread | None = None
        self._heartbeat: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._joint_positions: dict[str, float] = {}

    @property
    def environment(self) -> str:
        return self._environment

    # -- lifecycle ---------------------------------------------------------------- #
    def connect(self, profile: RobotProfile) -> None:
        self._profile = profile
        self.transport.open()
        self._protocol = P.HostProtocol(
            device_id=profile.robot.id,
            valid_for_ms=profile.safety.maximum_command_age_ms)
        self._stop_event.clear()
        capabilities, boot_id = self._handshake()
        self._capabilities = capabilities
        self._protocol.boot_id = boot_id
        self._state = RobotState(
            connected=True,
            # No initial pose is fabricated: commanded/measured values appear
            # only after the device supplies a telemetry frame.
            joints=[],
            timestamp=time.time())
        # Reader/heartbeat threads start only after the handshake so they
        # cannot steal handshake replies from the connecting thread.
        self._reader = threading.Thread(target=self._read_loop, daemon=True,
                                        name="esp32-reader")
        self._reader.start()
        self._heartbeat = threading.Thread(target=self._heartbeat_loop,
                                          daemon=True, name="esp32-heartbeat")
        self._heartbeat.start()

    def disconnect(self) -> None:
        self._stop_event.set()
        self.transport.close()
        for thread in (self._reader, self._heartbeat):
            if thread is not None:
                thread.join(timeout=2.0)
        self._reader = self._heartbeat = None
        if self._state is not None:
            self._state.connected = False
        self._capabilities = None

    def _handshake(self) -> tuple[RobotCapabilities, str]:
        hello = self._protocol.hello()
        self.transport.send_line(hello.encode())
        deadline = time.time() + 5.0
        while time.time() < deadline:
            line = self.transport.read_line(timeout=deadline - time.time())
            if line is None:
                continue
            env = P.Envelope.decode(line)
            if env.type != P.HELLO:
                continue
            manifest = env.payload.get("capabilities", {})
            capabilities = RobotCapabilities.from_dict(manifest)
            boot_id = env.payload.get("boot_id", env.boot_id)
            if self._expected_device_id and \
                    capabilities.device_id != self._expected_device_id:
                raise NotConnectedError(
                    f"device answered as {capabilities.device_id!r}, "
                    f"expected {self._expected_device_id!r}")
            return capabilities, boot_id
        raise NotConnectedError("device did not answer the hello handshake")

    # -- background loops ------------------------------------------------------------ #
    def _read_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                line = self.transport.read_line(timeout=0.05)
            except _LINK_ERRORS:
                self._mark_disconnected("transport failed")
                return
            if line is None:
                continue
            try:
                env = P.Envelope.decode(line)
            except P.CommandValidationError:
                continue
            self._on_message(env)

    def _heartbeat_loop(self) -> None:
        assert self._protocol is not None and self._profile is not None
        period = max(0.05, self._profile.communication.heartbeat_ms / 1000.0)
        while not self._stop_event.is_set():
            try:
                self.transport.send_line(self._protocol.heartbeat().encode())
            except _LINK_ERRORS:
                self._mark_disconnected("heartbeat send failed")
                return
            self._stop_event.wait(period)

    def _mark_disconnected(self, reason: str) -> None:
        if self._state is not None:
            self._state.connected = False
            self._state.fault_active = True
            self._state.fault_reason = f"link lost: {reason}"
        with self._lock:
            for event in self._pending.values():
                event.set()                     # unblock waiters

    def _on_message(self, env: P.Envelope) -> None:
        if env.type in (P.ACK, P.NACK):
            status = "accepted" if env.type == P.ACK else "rejected"
            ack = CommandAck(command_id=env.command_id or "", status=status,
                             reason=env.payload.get("reason"),
                             sequence=env.sequence)
            with self._lock:
                self._acks[ack.command_id] = ack
                event = self._pending.get(ack.command_id)
                if event is not None:
                    event.set()
            return
        if env.type == P.TELEMETRY:
            self._on_telemetry(env)
        elif env.type == P.FAULT and self._state is not None:
            self._state.fault_active = True
            self._state.fault_reason = str(
                env.payload.get("reason", "device fault"))

    def _on_telemetry(self, env: P.Envelope) -> None:
        assert self._profile is not None and self._state is not None
        positions = env.payload.get("positions", [])
        commanded = bool(env.payload.get("commanded", True))
        if len(positions) != len(self._profile.joint_order):
            return                        # stale/mismatched joint count §5.2
        joints = []
        for name, value in zip(self._profile.joint_order, positions):
            self._joint_positions[name] = float(value)
            joints.append(JointReading(
                name=name,
                commanded=float(value) if commanded else None,
                measured=float(value) if not commanded else None))
        self._state.joints = joints
        self._state.fault_active = bool(env.payload.get("fault_active",
                                                         self._state.fault_active))
        self._state.emergency_stop = bool(
            env.payload.get("emergency_stop", self._state.emergency_stop))
        self._state.timestamp = time.time()
        self._telemetry = TelemetrySample(
            state=self._state, sequence=env.sequence,
            extras=dict(env.payload))

    # -- introspection ---------------------------------------------------------------- #
    def get_capabilities(self) -> RobotCapabilities:
        if self._capabilities is None:
            raise NotConnectedError("adapter is not connected")
        return self._capabilities

    def get_robot_state(self) -> RobotState:
        if self._state is None:
            raise NotConnectedError("adapter is not connected")
        return self._state

    # -- motion ---------------------------------------------------------------------------- #
    def move_to_joint_positions(self, positions: dict,
                                duration_s: float,
                                command_id: str | None = None) -> CommandAck:
        assert self._protocol is not None and self._profile is not None
        self.get_capabilities().require("joint_control")
        positions_match_profile(positions, self._profile.joint_order)
        if isinstance(duration_s, bool) or not isinstance(duration_s, Real):
            raise CommandRejectedError("duration_s must be a real numeric value")
        duration = float(duration_s)
        if not math.isfinite(duration) or duration <= 0:
            raise CommandRejectedError("duration_s must be finite and positive")
        for joint, target in positions.items():
            spec = self._profile.actuator(joint)
            if spec is not None and not spec.contains(target):
                raise CommandRejectedError(
                    f"target {target:.3f} rad for {joint!r} outside profile "
                    f"limits [{spec.min_position:.3f}, "
                    f"{spec.max_position:.3f}]")
        ordered = [positions[j] for j in self._profile.joint_order]
        env = self._protocol.trajectory_segment(
            ordered, int(duration * 1000.0),
            command_id=command_id)
        return self._send_and_wait(env)

    def execute_joint_trajectory(self, trajectory) -> CommandAck:
        """Execute the final bounded segment of a trajectory (§7.5): the
        host supervises the sampled path; the device receives bounded
        segments with explicit duration."""
        assert self._protocol is not None and self._profile is not None
        self.get_capabilities().require("trajectory_buffering")
        final = trajectory.positions[-1]
        positions = dict(zip(trajectory.joint_names,
                             (float(q) for q in final)))
        return self.move_to_joint_positions(
            positions, max(0.01, trajectory.duration))

    def command_gripper(self, command: GripperCommand) -> CommandAck:
        self.get_capabilities().require("gripper")
        profile = self._profile
        if profile is None or self._protocol is None:
            raise NotConnectedError("ESP32 adapter is not connected")
        if command.force is not None:
            raise UnsupportedCapabilityError("ESP32 force control is not configured")
        if command.width is not None and command.open is not None:
            raise CommandRejectedError(
                "gripper command must specify open or width, not both"
            )
        width = None
        if command.width is None:
            if type(command.open) is not bool:
                raise CommandRejectedError(
                    "gripper command must specify a boolean open value or numeric width"
                )
        else:
            if isinstance(command.width, bool) or not isinstance(command.width, Real):
                raise CommandRejectedError("gripper width must be a numeric value")
            width = float(command.width)
            spec = profile.gripper
            if (
                not math.isfinite(width)
                or spec is None
                or not spec.min_width <= width <= spec.max_width
            ):
                raise CommandRejectedError(
                    "gripper width is invalid or outside profile limits"
                )
        env = self._protocol.gripper(width, command.open)
        return self._send_and_wait(env)

    def stop(self, mode: StopMode = StopMode.HOLD) -> None:
        assert self._protocol is not None
        try:
            self._send_and_wait(self._protocol.stop(STOP_MODES[mode]))
        except _LINK_ERRORS as exc:
            raise CommandRejectedError(f"stop failed: {exc}") from exc

    def reset_fault(self) -> None:
        assert self._protocol is not None
        try:
            self._send_and_wait(self._protocol.reset_fault())
        except _LINK_ERRORS as exc:
            raise CommandRejectedError(
                f"fault reset failed: {exc}") from exc

    def get_telemetry(self) -> TelemetrySample | None:
        return self._telemetry

    # -- helpers ----------------------------------------------------------------------------- #
    def _send_and_wait(self, env: P.Envelope) -> CommandAck:
        assert env.command_id is not None
        event = threading.Event()
        with self._lock:
            self._pending[env.command_id] = event
        try:
            self.transport.send_line(env.encode())
            if not event.wait(timeout=2.0):
                raise CommandRejectedError(
                    f"no acknowledgement for {env.command_id}")
        finally:
            with self._lock:
                self._pending.pop(env.command_id, None)
                ack = self._acks.pop(env.command_id, None)
        if ack is None or not ack.accepted:
            reason = None if ack is None else ack.reason
            raise CommandRejectedError(
                f"device rejected {env.command_id}: {reason}")
        return ack
