"""Simulated ESP32 device for tests and commissioning (§17.2).

Speaks the §6.3 protocol over any transport, enforcing the exact firmware
rejection rules (via ``validate_command``), the watchdog policy and the
fault/e-stop semantics. The host adapter under test connects to this
device through a ``PipeTransport`` pair, so protocol conformance is
exercised in CI without hardware.

The device holds position on watchdog expiry — the validated safe policy
for hobby-servo arms (§6.4) — and publishes the fault once communication
returns.
"""
from __future__ import annotations

import threading
import time

from . import protocol as P
from .transport import Transport, TransportError

_LINK_ERRORS = (OSError, TransportError)

WATCHDOG_MS = 800            # §6.3: heartbeat cadence 250 ms leaves margin
TELEMETRY_PERIOD_S = 0.05


class SimulatedEsp32Device:
    """Protocol-conformant device model. Instantiate with a transport end
    whose peer is owned by the host adapter."""

    def __init__(self, transport: Transport, device_id: str,
                 joint_names: list, joint_lower, joint_upper,
                 gripper: bool = True):
        self.transport = transport
        self.state = P.DeviceProtocolState(
            device_id=device_id,
            joint_count=len(joint_names),
            joint_lower=tuple(joint_lower),
            joint_upper=tuple(joint_upper),
            boot_id=P.new_boot_id())
        self.joint_names = list(joint_names)
        self.gripper = gripper
        self.positions = [0.0] * len(joint_names)   # commanded positions
        self.gripper_width = 0.0
        self.watchdog_expired = False
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._last_heartbeat = time.time()
        self._device_sequence = 0
        self.observed_rejections: list[str] = []    # for assertions in tests

    # -- lifecycle -------------------------------------------------------------- #
    def start(self) -> None:
        self.transport.open()
        self._last_heartbeat = time.time()
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name=f"esp32sim-{self.state.device_id}")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self.transport.close()

    # -- device loop ------------------------------------------------------------ #
    def _run(self) -> None:
        last_telemetry = time.time()
        while not self._stop.is_set():
            now = time.time()
            if now - self._last_heartbeat > WATCHDOG_MS / 1000.0 and \
                    not self.watchdog_expired:
                # §6.4: watchdog — stop accepting motion, hold position,
                # publish the fault when the link returns.
                self.watchdog_expired = True
                self.state.fault_active = True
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
        try:
            if env.type != P.HEARTBEAT:
                P.validate_command(env, self.state, now=now)
        except P.CommandValidationError as exc:
            self.observed_rejections.append(exc.reason)
            self._send(P.ack(env, "rejected", f"{exc.reason}: {exc.detail}"))
            return
        self._dispatch(env, now)

    def _dispatch(self, env: P.Envelope, now: float) -> None:
        if env.type == P.HEARTBEAT:
            with self._lock:
                self._last_heartbeat = now
                self.state.last_sequence = env.sequence
            return
        with self._lock:
            self.state.last_sequence = env.sequence
        if env.type == P.HELLO:
            self._send_hello(env)
        elif env.type == P.TRAJECTORY_SEGMENT:
            with self._lock:
                self.positions = [float(x) for x in env.payload["positions"]]
                duration_ms = int(env.payload.get("duration_ms", 500))
            self._send(P.ack(env, "accepted"))
            del duration_ms  # timing is simulated instantaneously in v0.1
        elif env.type == P.GRIPPER:
            if not self.gripper:
                self._send(P.ack(env, "rejected", P.RejectionReason.UNKNOWN_DRIVER))
                return
            with self._lock:
                if "width" in env.payload:
                    self.gripper_width = float(env.payload["width"])
                elif env.payload.get("open") is not None:
                    self.gripper_width = 0.08 if env.payload["open"] else 0.0
            self._send(P.ack(env, "accepted"))
        elif env.type == P.STOP:
            # Hold position (§6.4 device policy for this reference arm).
            self._send(P.ack(env, "accepted"))
        elif env.type == P.RESET_FAULT:
            with self._lock:
                self.state.fault_active = False
                self.state.emergency_stop = False
                self.watchdog_expired = False
                self._last_heartbeat = time.time()
            self._send(P.ack(env, "accepted"))
        else:
            self._send(P.ack(env, "rejected", P.RejectionReason.UNKNOWN_DRIVER))

    def _send_hello(self, env: P.Envelope) -> None:
        manifest = {
            "capabilities": {
                "device_id": self.state.device_id,
                "adapter": "esp32_servo",
                "protocol_version": str(P.PROTOCOL_VERSION),
                "actuator_count": self.state.joint_count,
                "joint_control": True,
                "joint_feedback": False,      # hobby servos: no encoders
                "cartesian_control": False,
                "gripper": self.gripper,
                "velocity_control": False,
                "trajectory_buffering": True,
                "emergency_stop_input": True,
                "camera": False,
            },
            "boot_id": self.state.boot_id,
        }
        hello = P.Envelope(
            version=P.PROTOCOL_VERSION, type=P.HELLO,
            device_id=self.state.device_id, boot_id=self.state.boot_id,
            sequence=env.sequence, command_id=env.command_id,
            timestamp=time.time(), payload=manifest)
        self._send(hello)

    def _send_telemetry(self) -> None:
        with self._lock:
            positions = list(self.positions)
            state = P.telemetry(self.state, positions,
                                self._next_sequence())
        self._send(state)

    def _next_sequence(self) -> int:
        self._device_sequence += 1
        return self._device_sequence

    def _send(self, env: P.Envelope) -> None:
        try:
            self.transport.send_line(env.encode())
        except _LINK_ERRORS:
            return                    # link down: drop; watchdog handles it
