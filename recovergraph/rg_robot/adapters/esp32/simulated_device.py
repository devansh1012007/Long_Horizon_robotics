"""Protocol-conformant ESP32 simulation for CI and local commissioning.

This model is explicitly a simulation; it never drives a physical actuator.
Mutating commands are idempotent by command_id. A repeated ID with the same
payload replays the original acknowledgement without repeating the effect;
reusing an ID for different content is rejected.
"""
from __future__ import annotations

import threading
import time
from collections import OrderedDict

from . import protocol as P
from .transport import Transport, TransportError

_LINK_ERRORS = (OSError, TransportError)
WATCHDOG_MS = 800
TELEMETRY_PERIOD_S = 0.05
COMMAND_CACHE_SIZE = 128


class SimulatedEsp32Device:
    """Protocol-conformant simulated device connected through a Transport."""

    def __init__(
        self,
        transport: Transport,
        device_id: str,
        joint_names: list,
        joint_lower,
        joint_upper,
        gripper: bool = True,
        emergency_stop_input: bool = False,
    ):
        self.transport = transport
        self.state = P.DeviceProtocolState(
            device_id=device_id,
            joint_count=len(joint_names),
            joint_lower=tuple(joint_lower),
            joint_upper=tuple(joint_upper),
            boot_id=P.new_boot_id(),
        )
        self.joint_names = list(joint_names)
        self.gripper = gripper
        self.emergency_stop_input = bool(emergency_stop_input)
        self.positions = [0.0] * len(joint_names)
        self.gripper_width = 0.0
        self.watchdog_expired = False
        self.observed_rejections: list[str] = []
        self.command_log: list[dict] = []
        self.applied_command_count = 0
        self._command_cache: OrderedDict[str, tuple[str, P.Envelope]] = OrderedDict()
        self._fault_pending: str | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._last_heartbeat = time.time()
        self._device_sequence = 0

    @property
    def environment(self) -> str:
        return "esp32_protocol_simulation"

    def start(self) -> None:
        self.transport.open()
        self._last_heartbeat = time.time()
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run,
            daemon=True,
            name=f"esp32sim-{self.state.device_id}",
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._thread = None
        self.transport.close()

    def trigger_emergency_stop(self) -> None:
        """Test hook representing an asserted local physical e-stop input."""
        with self._lock:
            self.state.emergency_stop = True
            self.state.fault_active = True
            self.state.local_reset_authorized = False
            self._fault_pending = "emergency_stop"

    def authorize_local_reset(self) -> None:
        """Test hook representing a local reset after the e-stop is released."""
        with self._lock:
            if self.state.emergency_stop:
                raise RuntimeError("release the physical e-stop before local reset")
            self.state.local_reset_authorized = True

    def _run(self) -> None:
        last_telemetry = 0.0
        while not self._stop.is_set():
            now = time.time()
            if (now - self._last_heartbeat > WATCHDOG_MS / 1000.0
                    and not self.watchdog_expired):
                with self._lock:
                    self.watchdog_expired = True
                    self.state.fault_active = True
                    self._fault_pending = "watchdog_expired"
            try:
                line = self.transport.read_line(timeout=0.02)
            except _LINK_ERRORS:
                break
            if line is not None:
                self._handle_line(line, now)
            if time.time() - last_telemetry >= TELEMETRY_PERIOD_S:
                self._send_telemetry()
                last_telemetry = time.time()

    def _handle_line(self, line: str, now: float) -> None:
        try:
            env = P.Envelope.decode(line)
        except P.CommandValidationError as exc:
            self.observed_rejections.append(exc.reason)
            return

        is_mutating = env.type in P.MUTATING_MESSAGES
        fingerprint = None
        if is_mutating:
            if not env.command_id:
                self.observed_rejections.append(
                    P.RejectionReason.MALFORMED_MESSAGE)
                return
            fingerprint = P.command_fingerprint(env)
            cached = self._command_cache.get(env.command_id)
            if cached is not None:
                cached_fingerprint, cached_ack = cached
                if cached_fingerprint == fingerprint:
                    # Replay only the acknowledgement. Do not replay the
                    # actuator effect and do not consume the new sequence.
                    self._send(cached_ack)
                else:
                    self.observed_rejections.append(
                        P.RejectionReason.COMMAND_ID_CONFLICT)
                    self._send(P.ack(
                        env, "rejected",
                        P.RejectionReason.COMMAND_ID_CONFLICT))
                return

        try:
            P.validate_command(env, self.state, now=now)
        except P.CommandValidationError as exc:
            self.observed_rejections.append(exc.reason)
            if env.type != P.HEARTBEAT:
                self._send(P.ack(env, "rejected", exc.reason))
            return

        response = self._dispatch(env, now)
        if is_mutating and fingerprint is not None and response is not None:
            self._command_cache[env.command_id] = (fingerprint, response)
            self._command_cache.move_to_end(env.command_id)
            while len(self._command_cache) > COMMAND_CACHE_SIZE:
                self._command_cache.popitem(last=False)
        if response is not None:
            # Publish the simulated commanded pose before the correlated ACK.
            # This ensures callers that return on ACK cannot observe a
            # stale pre-command telemetry sample as the latest state.
            if env.type == P.TRAJECTORY_SEGMENT and response.type == P.ACK:
                self._send_telemetry()
            self._send(response)
        self._publish_pending_fault()

    def _dispatch(self, env: P.Envelope, now: float) -> P.Envelope | None:
        if env.type == P.HEARTBEAT:
            with self._lock:
                self._last_heartbeat = now
                self.state.last_sequence = env.sequence
            return None

        with self._lock:
            self.state.last_sequence = env.sequence

        if env.type == P.HELLO:
            return self._hello_reply(env)
        if env.type == P.TRAJECTORY_SEGMENT:
            with self._lock:
                self.positions = [float(value) for value in env.payload["positions"]]
                self.applied_command_count += 1
                self.command_log.append({
                    "command_id": env.command_id,
                    "sequence": env.sequence,
                    "type": env.type,
                    "positions": list(self.positions),
                    "duration_ms": int(env.payload["duration_ms"]),
                })
            return P.ack(env, "accepted")
        if env.type == P.GRIPPER:
            if not self.gripper:
                self.observed_rejections.append(
                    P.RejectionReason.UNKNOWN_DRIVER)
                return P.ack(
                    env, "rejected", P.RejectionReason.UNKNOWN_DRIVER)
            with self._lock:
                if "width" in env.payload:
                    self.gripper_width = float(env.payload["width"])
                else:
                    self.gripper_width = (
                        0.08 if env.payload["open"] else 0.0)
                self.applied_command_count += 1
                self.command_log.append({
                    "command_id": env.command_id,
                    "sequence": env.sequence,
                    "type": env.type,
                    "width": self.gripper_width,
                })
            return P.ack(env, "accepted")
        if env.type == P.STOP:
            with self._lock:
                self.command_log.append({
                    "command_id": env.command_id,
                    "sequence": env.sequence,
                    "type": env.type,
                    "mode": env.payload.get("mode", "hold"),
                })
            return P.ack(env, "accepted")
        if env.type == P.RESET_FAULT:
            with self._lock:
                self.state.fault_active = False
                self.watchdog_expired = False
                self.state.local_reset_authorized = False
                self._last_heartbeat = time.time()
                self.command_log.append({
                    "command_id": env.command_id,
                    "sequence": env.sequence,
                    "type": env.type,
                })
            return P.ack(env, "accepted")
        return P.ack(env, "rejected", P.RejectionReason.UNKNOWN_DRIVER)

    def _hello_reply(self, env: P.Envelope) -> P.Envelope:
        manifest = {
            "device_id": self.state.device_id,
            "adapter": "esp32_servo",
            "protocol_version": "1.0",
            "actuator_count": self.state.joint_count,
            "joint_control": True,
            "joint_feedback": False,
            "cartesian_control": False,
            "gripper": self.gripper,
            "velocity_control": False,
            "trajectory_buffering": True,
            "emergency_stop_input": self.emergency_stop_input,
            "camera": False,
        }
        return P.Envelope(
            version=P.PROTOCOL_VERSION,
            type=P.HELLO,
            device_id=self.state.device_id,
            boot_id=self.state.boot_id,
            sequence=env.sequence,
            command_id=env.command_id,
            timestamp=time.time(),
            payload={"capabilities": manifest},
        )

    def _send_telemetry(self) -> None:
        with self._lock:
            positions = list(self.positions)
            state = P.telemetry(
                self.state, positions, self._next_sequence(), commanded=True)
        self._send(state)
        self._publish_pending_fault()

    def _publish_pending_fault(self) -> None:
        with self._lock:
            reason = self._fault_pending
            if reason is None:
                return
            self._fault_pending = None
            message = P.fault(self.state, reason, self._next_sequence())
        self._send(message)

    def _next_sequence(self) -> int:
        self._device_sequence += 1
        return self._device_sequence

    def _send(self, env: P.Envelope) -> None:
        try:
            self.transport.send_line(env.encode())
        except _LINK_ERRORS:
            # The watchdog remains latched. A future connection/hello causes
            # the pending fault to be emitted.
            if env.type == P.FAULT:
                with self._lock:
                    self._fault_pending = env.payload.get("reason", "device_fault")
