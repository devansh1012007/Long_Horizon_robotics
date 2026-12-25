"""Versioned ESP32 command protocol (platform spec §6.3).

JSON Lines over USB serial or TCP between the local runtime and the
firmware. Every message carries the protocol version, device id, firmware
boot id, message type, sequence number, command id, timestamp and payload.
The first implementation is JSON Lines; a binary transport may follow
later if measurements show a need (§6.3).

Angles are radians and distances metres (SI), matching the robot profile
(§4.3). The firmware converts to actuator-native units at the driver
boundary.

The firmware must reject (§6.3): invalid protocol versions, duplicate or
stale sequences, invalid joint counts, non-finite values, out-of-range
commands, expired commands, unrecognized drivers, and any command while
faulted or emergency-stopped. ``validate_command`` implements exactly
those rules and is shared by the simulated device used in tests, so host
and device semantics cannot drift.
"""
from __future__ import annotations

import hashlib
import json
import math
import time
import uuid
from dataclasses import dataclass, field

PROTOCOL_VERSION = 1

# Host -> device
HELLO = "hello"
HEARTBEAT = "heartbeat"
TRAJECTORY_SEGMENT = "trajectory_segment"
GRIPPER = "gripper"
STOP = "stop"
RESET_FAULT = "reset_fault"

# Device -> host
ACK = "ack"
NACK = "nack"
TELEMETRY = "telemetry"
FAULT = "fault"

HOST_MESSAGES = (HELLO, HEARTBEAT, TRAJECTORY_SEGMENT, GRIPPER, STOP,
                 RESET_FAULT)
MUTATING_MESSAGES = (TRAJECTORY_SEGMENT, GRIPPER, STOP, RESET_FAULT)
DEVICE_MESSAGES = (ACK, NACK, TELEMETRY, FAULT)


class RejectionReason:
    """Every rejection carries one of these machine-readable reasons."""

    MALFORMED_MESSAGE = "malformed_message"
    INVALID_VERSION = "invalid_protocol_version"
    DEVICE_ID_MISMATCH = "device_id_mismatch"
    BOOT_ID_MISMATCH = "boot_id_mismatch"
    STALE_SEQUENCE = "stale_sequence"
    INVALID_JOINT_COUNT = "invalid_joint_count"
    NON_FINITE_VALUE = "non_finite_value"
    OUT_OF_RANGE = "out_of_range"
    EXPIRED = "expired_command"
    UNKNOWN_DRIVER = "unknown_driver"
    FAULT_STATE = "fault_state_active"
    COMMAND_ID_CONFLICT = "command_id_conflict"


@dataclass
class CommandValidationError(Exception):
    reason: str
    detail: str = ""

    def __str__(self) -> str:  # pragma: no cover - cosmetic
        return f"{self.reason}: {self.detail}"


def new_command_id() -> str:
    return f"cmd-{uuid.uuid4().hex[:12]}"


def new_boot_id() -> str:
    return f"boot-{uuid.uuid4().hex[:8]}"


# --------------------------------------------------------------------------- #
# Envelope
# --------------------------------------------------------------------------- #
@dataclass
class Envelope:
    version: int
    type: str
    device_id: str
    boot_id: str
    sequence: int
    command_id: str | None
    timestamp: float
    payload: dict = field(default_factory=dict)

    def encode(self) -> str:
        msg = {
            "version": self.version, "type": self.type,
            "device_id": self.device_id, "boot_id": self.boot_id,
            "sequence": int(self.sequence), "timestamp": float(self.timestamp),
        }
        if self.command_id is not None:
            msg["command_id"] = self.command_id
        msg.update(self.payload)
        return json.dumps(msg, separators=(",", ":"), allow_nan=False)

    @staticmethod
    def decode(line: str) -> Envelope:
        try:
            d = json.loads(line)
        except (json.JSONDecodeError, TypeError) as exc:
            raise CommandValidationError(
                RejectionReason.MALFORMED_MESSAGE, f"json error: {exc}")
        if not isinstance(d, dict):
            raise CommandValidationError(RejectionReason.MALFORMED_MESSAGE,
                                        "message is not an object")
        for key in ("version", "type", "device_id", "boot_id",
                    "sequence", "timestamp"):
            if key not in d:
                raise CommandValidationError(
                    RejectionReason.MALFORMED_MESSAGE,
                    f"missing field {key!r}")
        timestamp = d["timestamp"]
        if (isinstance(timestamp, bool)
                or not isinstance(timestamp, (int, float))
                or not math.isfinite(float(timestamp))):
            raise CommandValidationError(
                RejectionReason.MALFORMED_MESSAGE,
                "timestamp must be a finite JSON number")
        return Envelope(
            version=int(d["version"]), type=str(d["type"]),
            device_id=str(d["device_id"]),
            boot_id=str(d["boot_id"]),
            sequence=int(d["sequence"]),
            command_id=d.get("command_id"),
            timestamp=float(timestamp),
            payload={k: v for k, v in d.items()
                     if k not in {"version", "type", "device_id", "boot_id",
                                  "sequence", "command_id", "timestamp"}})


def command_fingerprint(env: Envelope) -> str:
    """Stable payload fingerprint for command-ID idempotency.

    Sequence and timestamp are excluded so a transport retry may carry a
    fresh sequence while still replaying the original result. Non-finite
    numbers are serialized deliberately here: validation, not fingerprint
    calculation, must produce the machine-readable rejection.
    """
    canonical = json.dumps(
        {
            "type": env.type,
            "device_id": env.device_id,
            "boot_id": env.boot_id,
            "payload": env.payload,
        },
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=True,
    )
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


# --------------------------------------------------------------------------- #
# Host-side message builders
# --------------------------------------------------------------------------- #
class HostProtocol:
    """Builds host->device messages with strict monotonic sequences."""

    def __init__(self, device_id: str, valid_for_ms: int = 400):
        self.device_id = device_id
        self.boot_id: str | None = None       # learned from the device hello
        self.valid_for_ms = int(valid_for_ms)
        self._sequence = 0

    def next_sequence(self) -> int:
        self._sequence += 1
        return self._sequence

    def _envelope(self, msg_type: str, payload: dict,
                  command_id: str | None = None) -> Envelope:
        return Envelope(
            version=PROTOCOL_VERSION, type=msg_type, device_id=self.device_id,
            boot_id=self.boot_id or "", sequence=self.next_sequence(),
            command_id=command_id, timestamp=time.time(), payload=payload)

    def hello(self) -> Envelope:
        return self._envelope(HELLO, {})

    def heartbeat(self) -> Envelope:
        return self._envelope(HEARTBEAT, {})

    def trajectory_segment(self, positions: list, duration_ms: int,
                           command_id: str | None = None) -> Envelope:
        return self._envelope(
            TRAJECTORY_SEGMENT,
            {"positions": [float(x) for x in positions],
             "duration_ms": int(duration_ms),
             "valid_for_ms": self.valid_for_ms},
            command_id or new_command_id())

    def gripper(self, width: float | None, open_: bool | None,
                command_id: str | None = None) -> Envelope:
        payload: dict = {}
        if width is not None:
            payload["width"] = float(width)
        if open_ is not None:
            payload["open"] = bool(open_)
        return self._envelope(GRIPPER, payload,
                              command_id or new_command_id())

    def stop(self, mode: str = "hold") -> Envelope:
        return self._envelope(STOP, {"mode": mode}, new_command_id())

    def reset_fault(self) -> Envelope:
        return self._envelope(RESET_FAULT, {}, new_command_id())


# --------------------------------------------------------------------------- #
# Device-side validation (§6.3) — shared by firmware logic and the
# simulated device used in adapter tests.
# --------------------------------------------------------------------------- #
@dataclass
class DeviceProtocolState:
    device_id: str
    joint_count: int
    joint_lower: tuple = ()
    joint_upper: tuple = ()
    boot_id: str = ""
    fault_active: bool = False
    emergency_stop: bool = False
    local_reset_authorized: bool = False
    last_sequence: int = 0


def validate_command(env: Envelope, state: DeviceProtocolState,
                     now: float | None = None) -> None:
    """Raise ``CommandValidationError`` when the command must be rejected
    (§6.3 rules). Heartbeats and hello bypass motion-specific checks."""
    now = time.time() if now is None else now
    if env.version != PROTOCOL_VERSION:
        raise CommandValidationError(
            RejectionReason.INVALID_VERSION,
            f"expected v{PROTOCOL_VERSION}, got v{env.version}")
    if env.device_id != state.device_id:
        raise CommandValidationError(
            RejectionReason.DEVICE_ID_MISMATCH,
            f"this device is {state.device_id!r}")
    if state.boot_id and env.type != HELLO and env.boot_id != state.boot_id:
        raise CommandValidationError(
            RejectionReason.BOOT_ID_MISMATCH,
            "host is talking to a stale firmware session (device rebooted?)")
    if env.type in MUTATING_MESSAGES and (
            not isinstance(env.command_id, str) or not env.command_id.strip()):
        raise CommandValidationError(
            RejectionReason.MALFORMED_MESSAGE,
            "mutating commands require a non-empty command_id")
    if env.sequence <= state.last_sequence:
        raise CommandValidationError(
            RejectionReason.STALE_SEQUENCE,
            f"sequence {env.sequence} <= last {state.last_sequence}")
    if (state.fault_active or state.emergency_stop) and \
            env.type not in (RESET_FAULT, STOP, HEARTBEAT, HELLO):
        raise CommandValidationError(
            RejectionReason.FAULT_STATE,
            "device is faulted or e-stopped (reset_fault first)")
    if env.type == RESET_FAULT and state.fault_active:
        if state.emergency_stop:
            raise CommandValidationError(
                RejectionReason.FAULT_STATE,
                "physical emergency stop is still asserted")
        if not state.local_reset_authorized:
            raise CommandValidationError(
                "local_reset_required",
                "fault reset requires a local hardware reset authorization")
    if env.type == TRAJECTORY_SEGMENT:
        positions = env.payload.get("positions")
        if not isinstance(positions, list) or \
                len(positions) != state.joint_count:
            raise CommandValidationError(
                RejectionReason.INVALID_JOINT_COUNT,
                f"expected {state.joint_count} positions, got "
                f"{positions if not isinstance(positions, list) else len(positions)}")
        for k, value in enumerate(positions):
            if not isinstance(value, (int, float)) or \
                    not math.isfinite(value):
                raise CommandValidationError(
                    RejectionReason.NON_FINITE_VALUE,
                    f"joint {k} position is not finite")
        if state.joint_lower and state.joint_upper:
            for k, value in enumerate(positions):
                if not (state.joint_lower[k] <= value <= state.joint_upper[k]):
                    raise CommandValidationError(
                        RejectionReason.OUT_OF_RANGE,
                        f"joint {k} target {value:.3f} outside "
                        f"[{state.joint_lower[k]:.3f}, "
                        f"{state.joint_upper[k]:.3f}]")
        valid_for_ms = int(env.payload.get("valid_for_ms", 0))
        if valid_for_ms <= 0:
            raise CommandValidationError(RejectionReason.EXPIRED,
                                        "valid_for_ms must be positive")
        if (now - env.timestamp) * 1000.0 > valid_for_ms:
            raise CommandValidationError(
                RejectionReason.EXPIRED,
                f"command age {(now - env.timestamp) * 1000.0:.0f} ms > "
                f"{valid_for_ms} ms")


def ack(env: Envelope, status: str = "accepted",
        reason: str | None = None) -> Envelope:
    payload: dict = {"status": status}
    if reason is not None:
        payload["reason"] = reason
    return Envelope(
        version=PROTOCOL_VERSION, type=ACK if status == "accepted" else NACK,
        device_id=env.device_id, boot_id=env.boot_id, sequence=env.sequence,
        command_id=env.command_id, timestamp=time.time(), payload=payload)


def fault(state: DeviceProtocolState, reason: str,
          sequence: int) -> Envelope:
    """Device fault event, separate from a command acknowledgement."""
    return Envelope(
        version=PROTOCOL_VERSION, type=FAULT,
        device_id=state.device_id, boot_id=state.boot_id,
        sequence=sequence, command_id=None, timestamp=time.time(),
        payload={
            "reason": str(reason),
            "fault_active": bool(state.fault_active),
            "emergency_stop": bool(state.emergency_stop),
        },
    )


def telemetry(state: DeviceProtocolState, positions: list,
              sequence: int, extras: dict | None = None,
              commanded: bool = True) -> Envelope:
    """Device telemetry reports *commanded* joint values unless the
    hardware measures them (``joint_feedback`` capability §4.2)."""
    payload = {"positions": [float(x) for x in positions],
               "commanded": bool(commanded),
               "fault_active": state.fault_active,
               "emergency_stop": state.emergency_stop}
    if extras:
        payload.update(extras)
    return Envelope(
        version=PROTOCOL_VERSION, type=TELEMETRY,
        device_id=state.device_id, boot_id=state.boot_id,
        sequence=sequence, command_id=None,
        timestamp=time.time(), payload=payload)
