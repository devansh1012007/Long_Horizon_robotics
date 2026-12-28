"""Robot adapter contract (platform spec §4.1-4.2).

A robot adapter is the only component that translates RecoverGraph motion
commands into device-specific communication. Adapters must:

* declare their capabilities honestly (§4.2) — an open-loop servo arm
  accepts position commands but must never report a commanded angle as a
  measured joint position;
* reject operations the hardware cannot perform by raising
  ``UnsupportedCapabilityError`` instead of emulating them;
* follow the lifecycle ``connect -> ... -> disconnect`` and expose
  telemetry with explicit freshness.

The contract is conceptual: ``connect``/``disconnect``/``get_capabilities``/
``get_robot_state`` are mandatory; every motion operation defaults to
raising ``UnsupportedCapabilityError`` so an adapter states exactly what it
supports. No task planner, LLM or browser component may ever bypass this
interface to command an actuator (§7.1).
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
from numbers import Real

import numpy as np


class StopMode(str, Enum):
    """Requested stop behaviour (§6.4).

    A universal safe state does not exist: for some mechanisms holding
    position is safer than removing torque, for others the reverse. The
    configured policy is validated per actuator system; this enum only
    carries the operator's request.
    """

    HOLD = "hold"              # hold current position (torque stays active)
    BRAKE = "brake"            # decelerate along the current trajectory
    TORQUE_OFF = "torque_off"  # remove actuator effort (validated policy)


class AdapterError(RuntimeError):
    """Base class for adapter failures."""


class NotConnectedError(AdapterError):
    """Operation attempted before ``connect()`` succeeded."""


class UnsupportedCapabilityError(AdapterError):
    """Operation requires a capability the device does not declare (§4.2)."""


class CommandRejectedError(AdapterError):
    """The device acknowledged but rejected the command (§6.3)."""


@dataclass(frozen=True)
class RobotCapabilities:
    """Capability manifest (§4.2), mirrored on the wire by the ESP32 hello
    message. Every field must reflect what the connected hardware and
    driver genuinely support — never what a task wants them to support."""

    device_id: str
    adapter: str
    protocol_version: str = "1.0"
    actuator_count: int = 0
    joint_control: bool = False
    joint_feedback: bool = False
    cartesian_control: bool = False
    gripper: bool = False
    velocity_control: bool = False
    trajectory_buffering: bool = False
    emergency_stop_input: bool = False
    camera: bool = False

    def __post_init__(self) -> None:
        for name in ("device_id", "adapter", "protocol_version"):
            value = getattr(self, name)
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"{name} must be a non-empty string")
        if (
            isinstance(self.actuator_count, bool)
            or not isinstance(self.actuator_count, int)
            or self.actuator_count < 0
        ):
            raise ValueError("actuator_count must be a non-negative integer")
        for name in (
            "joint_control",
            "joint_feedback",
            "cartesian_control",
            "gripper",
            "velocity_control",
            "trajectory_buffering",
            "emergency_stop_input",
            "camera",
        ):
            if type(getattr(self, name)) is not bool:
                raise ValueError(f"{name} must be a boolean")

    def to_dict(self) -> dict:
        return {
            "device_id": self.device_id, "adapter": self.adapter,
            "protocol_version": self.protocol_version,
            "actuator_count": self.actuator_count,
            "joint_control": self.joint_control,
            "joint_feedback": self.joint_feedback,
            "cartesian_control": self.cartesian_control,
            "gripper": self.gripper,
            "velocity_control": self.velocity_control,
            "trajectory_buffering": self.trajectory_buffering,
            "emergency_stop_input": self.emergency_stop_input,
            "camera": self.camera,
        }

    @staticmethod
    def from_dict(d: dict) -> RobotCapabilities:
        if not isinstance(d, dict):
            raise ValueError("capability manifest must be an object")
        # Preserve wire types: bool("false") is True in Python and can
        # accidentally advertise physical feedback or an e-stop input.
        return RobotCapabilities(
            device_id=d["device_id"],
            adapter=d["adapter"],
            protocol_version=d.get("protocol_version", "1.0"),
            actuator_count=d.get("actuator_count", 0),
            joint_control=d.get("joint_control", False),
            joint_feedback=d.get("joint_feedback", False),
            cartesian_control=d.get("cartesian_control", False),
            gripper=d.get("gripper", False),
            velocity_control=d.get("velocity_control", False),
            trajectory_buffering=d.get("trajectory_buffering", False),
            emergency_stop_input=d.get("emergency_stop_input", False),
            camera=d.get("camera", False),
        )

    def require(self, capability: str) -> None:
        """Raise ``UnsupportedCapabilityError`` when ``capability`` is not
        declared. A command that requires an unsupported capability must be
        rejected — never silently degraded (§4.2)."""
        if not bool(getattr(self, capability, False)):
            raise UnsupportedCapabilityError(
                f"device {self.device_id!r} (adapter {self.adapter!r}) does "
                f"not declare capability {capability!r}")


@dataclass
class JointReading:
    """Per-joint reading. ``measured``/``velocity`` are ``None`` unless the
    device declares ``joint_feedback`` — the runtime never fabricates
    missing sensor information (§4.1)."""

    name: str
    commanded: float | None = None
    measured: float | None = None
    velocity: float | None = None
    fault: bool = False


@dataclass
class GripperReading:
    state: str = "unknown"                    # open | closed | holding ...
    commanded_width: float | None = None      # metres
    measured_width: float | None = None       # None without feedback
    measured_force: float | None = None       # None without force sensing


@dataclass
class RobotState:
    connected: bool = False
    fault_active: bool = False
    fault_reason: str | None = None
    emergency_stop: bool = False
    joints: list[JointReading] = field(default_factory=list)
    gripper: GripperReading | None = None
    timestamp: float = 0.0                   # host clock, seconds


@dataclass
class CommandAck:
    """Device acknowledgement for one command (§6.3)."""

    command_id: str
    status: str                              # accepted | rejected | completed
    reason: str | None = None
    sequence: int | None = None

    @property
    def accepted(self) -> bool:
        return self.status == "accepted"

    def to_dict(self) -> dict:
        return {"command_id": self.command_id, "status": self.status,
                "reason": self.reason, "sequence": self.sequence}


@dataclass
class GripperCommand:
    """Gripper command: either a target width in metres or a discrete
    open/close request."""

    open: bool | None = None                 # True open / False close
    width: float | None = None               # metres (takes precedence)
    force: float | None = None               # commanded grip force (N)

    def describe(self) -> str:
        if self.width is not None:
            return f"gripper width {self.width:.4f} m"
        if self.open is None:
            return "gripper (no-op)"
        return "gripper open" if self.open else "gripper close"


@dataclass
class TelemetrySample:
    """One telemetry snapshot from the device stream (§12.1 telemetry
    service). ``extras`` carries driver-specific fields verbatim."""

    state: RobotState
    sequence: int | None = None
    extras: dict = field(default_factory=dict)

    def age(self, now: float) -> float:
        """Return signed sample age; negative values identify future timestamps."""
        return float(now) - float(self.state.timestamp)


def positions_match_profile(positions: dict, joint_order: list) -> None:
    """Reject joint command maps that do not name exactly the profile
    joints — an early guard shared by adapters (§4.3 joint_order)."""
    missing = [j for j in joint_order if j not in positions]
    extra = [j for j in positions if j not in joint_order]
    if missing or extra:
        raise ValueError(
            f"joint positions must name exactly {joint_order}; "
            f"missing={missing}, unknown={extra}")
    for name, value in positions.items():
        if isinstance(value, bool) or not isinstance(value, Real):
            raise ValueError(
                f"joint position for {name!r} must be a real numeric value"
            )
        if not np.isfinite(float(value)):
            raise ValueError(f"non-finite position for joint {name!r}")


class RobotAdapter(ABC):
    """Standard adapter contract (§4.1).

    Mandatory operations: lifecycle and introspection. Motion operations
    default to ``UnsupportedCapabilityError`` and are overridden only where
    the backend genuinely supports them.
    """

    adapter_name = "abstract"

    # -- lifecycle ------------------------------------------------------------ #
    def discover(self) -> list[dict]:
        """Return candidate devices visible on this host (§10.4)."""
        return []

    @abstractmethod
    def connect(self, profile) -> None:
        """Connect using a validated ``RobotProfile`` (§4.3)."""

    @abstractmethod
    def disconnect(self) -> None:
        """Close the device session; safe to call when already closed."""

    # -- introspection ---------------------------------------------------------- #
    @abstractmethod
    def get_capabilities(self) -> RobotCapabilities:
        """Capability manifest of the currently connected device."""

    @abstractmethod
    def get_robot_state(self) -> RobotState:
        """Most recent device state snapshot."""

    def validate_configuration(self) -> bool:
        """Best-effort configuration check performed at connect time."""
        return True

    # -- motion ------------------------------------------------------------------- #
    def move_to_joint_positions(self, positions: dict, duration_s: float,
                                ) -> CommandAck:
        """Move named joints to target positions (rad) within
        ``duration_s``. ``positions`` maps joint names to radians so the
        profile joint ordering cannot be violated by the caller."""
        raise UnsupportedCapabilityError(
            f"adapter {self.adapter_name!r} does not implement joint moves")

    def execute_joint_trajectory(self, trajectory,
                                 ) -> CommandAck:
        """Execute a bounded ``JointTrajectory`` segment (§7.4)."""
        raise UnsupportedCapabilityError(
            f"adapter {self.adapter_name!r} does not implement trajectories")

    def execute_cartesian_trajectory(self, waypoints) -> CommandAck:
        """Execute Cartesian waypoints. Requires ``cartesian_control``; a
        Cartesian command must be converted to a valid joint trajectory
        before physical execution (§7.4)."""
        raise UnsupportedCapabilityError(
            f"adapter {self.adapter_name!r} does not implement Cartesian moves")

    def command_gripper(self, command: GripperCommand) -> CommandAck:
        raise UnsupportedCapabilityError(
            f"adapter {self.adapter_name!r} does not implement gripper commands")

    def stop(self, mode: StopMode = StopMode.HOLD) -> None:
        raise UnsupportedCapabilityError(
            f"adapter {self.adapter_name!r} does not implement stop")

    def reset_fault(self) -> None:
        raise UnsupportedCapabilityError(
            f"adapter {self.adapter_name!r} does not implement fault reset")

    # -- telemetry ------------------------------------------------------------------- #
    def get_telemetry(self) -> TelemetrySample | None:
        """Latest telemetry sample, or ``None`` when none has arrived yet.
        Callers must treat old samples as stale using ``TelemetrySample.age``."""
        return None
