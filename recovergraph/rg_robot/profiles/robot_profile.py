"""Versioned robot profiles (platform spec §4.3).

A profile is the single declarative description of a robot: identity,
kinematic model, actuator limits, gripper, workspace, safety requirements
and communication settings. Values are validated on load; commissioning
must derive or confirm the actual numbers for the physical robot — the
bundled example ships the spec's illustrative values.

Profiles support import/export as YAML/JSON, duplication and version
history (§4.3). Changing a profile invalidates dependent calibrations and
triggers revalidation (§15.4).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path


class RobotProfileError(ValueError):
    """Raised for invalid or inconsistent profile data."""


@dataclass
class RobotIdentity:
    id: str
    name: str
    manufacturer: str = "custom"
    model: str = ""
    adapter: str = ""                         # adapter_registry key (§4.1)

    def to_dict(self) -> dict:
        return {"id": self.id, "name": self.name,
                "manufacturer": self.manufacturer, "model": self.model,
                "adapter": self.adapter}


@dataclass
class KinematicsSpec:
    model_type: str = "urdf"                  # urdf | analytic | none
    model_path: str | None = None
    base_frame: str = "base_link"
    tool_frame: str = "tool0"
    joint_order: list = field(default_factory=list)

    def to_dict(self) -> dict:
        return {"model_type": self.model_type, "model_path": self.model_path,
                "base_frame": self.base_frame, "tool_frame": self.tool_frame,
                "joint_order": list(self.joint_order)}


@dataclass
class ActuatorSpec:
    """One actuator and its validated limits (radians / rad/s)."""

    joint: str
    type: str = "servo_pwm"                   # servo_pwm | smart_servo | step_dir | custom
    channel: int | None = None
    min_position: float = 0.0
    max_position: float = 0.0
    max_velocity: float | None = None

    def to_dict(self) -> dict:
        return {"joint": self.joint, "type": self.type, "channel": self.channel,
                "min_position": self.min_position,
                "max_position": self.max_position,
                "max_velocity": self.max_velocity}

    def contains(self, q: float) -> bool:
        return self.min_position <= q <= self.max_position


@dataclass
class GripperSpec:
    type: str = "parallel_jaw"
    max_width: float = 0.08                   # metres
    min_width: float = 0.0

    def to_dict(self) -> dict:
        return {"type": self.type, "max_width": self.max_width,
                "min_width": self.min_width}


@dataclass
class WorkspaceSpec:
    min: tuple = (-0.45, -0.45, 0.0)
    max: tuple = (0.45, 0.45, 0.45)

    def to_dict(self) -> dict:
        return {"min": list(self.min), "max": list(self.max)}

    def contains(self, p) -> bool:
        for i, (lo, hi) in enumerate(zip(self.min, self.max)):
            if not (lo <= float(p[i]) <= hi):
                return False
        return True


@dataclass
class SafetySpec:
    require_calibration: bool = True
    require_camera: bool = True
    maximum_command_age_ms: int = 500
    max_joint_velocity: float | None = None   # rad/s, global fallback

    def to_dict(self) -> dict:
        return {"require_calibration": self.require_calibration,
                "require_camera": self.require_camera,
                "maximum_command_age_ms": self.maximum_command_age_ms,
                "max_joint_velocity": self.max_joint_velocity}


@dataclass
class CommunicationSpec:
    transport: str = "serial"                 # serial | tcp | ros2 | none
    port: str | None = None                  # device path or host
    baud_rate: int = 115200
    heartbeat_ms: int = 250

    def to_dict(self) -> dict:
        return {"transport": self.transport, "port": self.port,
                "baud_rate": self.baud_rate, "heartbeat_ms": self.heartbeat_ms}


@dataclass
class RobotProfile:
    """The complete description of one robot (§4.3)."""

    robot: RobotIdentity
    version: int = 1
    kinematics: KinematicsSpec = field(default_factory=KinematicsSpec)
    actuators: list = field(default_factory=list)      # [ActuatorSpec]
    gripper: GripperSpec | None = None
    workspace: WorkspaceSpec = field(default_factory=WorkspaceSpec)
    safety: SafetySpec = field(default_factory=SafetySpec)
    communication: CommunicationSpec = field(default_factory=CommunicationSpec)
    calibration_version: int = 0

    # -- construction -------------------------------------------------------- #
    @staticmethod
    def from_dict(d: dict) -> RobotProfile:
        robot = d["robot"]
        profile = RobotProfile(
            robot=RobotIdentity(
                id=robot["id"], name=robot.get("name", robot["id"]),
                manufacturer=robot.get("manufacturer", "custom"),
                model=robot.get("model", ""),
                adapter=robot.get("adapter", "")),
            version=int(d.get("version", 1)),
            kinematics=KinematicsSpec(**{
                **d.get("kinematics", {}),
                "joint_order": list(d.get("kinematics", {}).get(
                    "joint_order", []))}),
            actuators=[ActuatorSpec(
                joint=a["joint"], type=a.get("type", "servo_pwm"),
                channel=a.get("channel"),
                min_position=float(a["min_position"]),
                max_position=float(a["max_position"]),
                max_velocity=(float(a["max_velocity"])
                              if a.get("max_velocity") is not None else None))
                for a in d.get("actuators", [])],
            gripper=(GripperSpec(
                type=g.get("type", "parallel_jaw"),
                max_width=float(g.get("max_width", 0.08)),
                min_width=float(g.get("min_width", 0.0)))
                if (g := d.get("gripper")) is not None else None),
            workspace=WorkspaceSpec(
                min=tuple(d.get("workspace", {}).get(
                    "min", WorkspaceSpec().min)),
                max=tuple(d.get("workspace", {}).get(
                    "max", WorkspaceSpec().max))),
            safety=SafetySpec(
                require_calibration=bool(d.get("safety", {}).get(
                    "require_calibration", True)),
                require_camera=bool(d.get("safety", {}).get(
                    "require_camera", True)),
                maximum_command_age_ms=int(d.get("safety", {}).get(
                    "maximum_command_age_ms", 500)),
                max_joint_velocity=d.get("safety", {}).get(
                    "max_joint_velocity")),
            communication=CommunicationSpec(
                **{k: v for k, v in d.get("communication", {}).items()
                   if k in CommunicationSpec().__dataclass_fields__}),
            calibration_version=int(d.get("calibration_version", 0)),
        )
        profile.validate()
        return profile

    @staticmethod
    def from_yaml(path: str | Path) -> RobotProfile:
        import yaml  # local import: pyyaml is a recovergraph dependency
        with open(path, "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
        if not isinstance(data, dict):
            raise RobotProfileError(f"profile {path} is not a mapping")
        return RobotProfile.from_dict(data)

    def to_dict(self) -> dict:
        out = {
            "robot": self.robot.to_dict(),
            "version": self.version,
            "kinematics": self.kinematics.to_dict(),
            "actuators": [a.to_dict() for a in self.actuators],
            "workspace": self.workspace.to_dict(),
            "safety": self.safety.to_dict(),
            "communication": self.communication.to_dict(),
            "calibration_version": self.calibration_version,
        }
        if self.gripper is not None:
            out["gripper"] = self.gripper.to_dict()
        return out

    def to_yaml(self, path: str | Path) -> None:
        import yaml
        with open(path, "w", encoding="utf-8") as fh:
            yaml.safe_dump(self.to_dict(), fh, sort_keys=False)

    # -- derived views --------------------------------------------------------- #
    @property
    def joint_order(self) -> list:
        return list(self.kinematics.joint_order)

    def actuator(self, joint: str) -> ActuatorSpec | None:
        for a in self.actuators:
            if a.joint == joint:
                return a
        return None

    def joint_limits(self) -> dict:
        """joint -> (min, max) for every actuated joint."""
        return {a.joint: (a.min_position, a.max_position)
                for a in self.actuators}

    def duplicate(self, new_id: str) -> RobotProfile:
        d = self.to_dict()
        d["robot"]["id"] = new_id
        d["robot"]["name"] = f"{new_id} (copy)"
        return RobotProfile.from_dict(d)

    # -- validation --------------------------------------------------------------- #
    def validate(self) -> None:
        """Structural and consistency checks; raises RobotProfileError."""
        if not self.robot.id:
            raise RobotProfileError("robot.id must be non-empty")
        if not self.robot.adapter:
            raise RobotProfileError(
                f"robot {self.robot.id!r}: adapter must be set to a registry "
                "key (§4.1) so the runtime can build the right backend")

        joints = self.kinematics.joint_order
        if len(set(joints)) != len(joints):
            raise RobotProfileError("joint_order contains duplicates")
        if self.kinematics.model_type == "urdf" and not self.kinematics.model_path:
            raise RobotProfileError(
                "urdf kinematics require a model_path (§4.3)")

        names = [a.joint for a in self.actuators]
        if len(set(names)) != len(names):
            raise RobotProfileError("actuator joints contain duplicates")
        for a in self.actuators:
            if a.joint not in joints:
                raise RobotProfileError(
                    f"actuator joint {a.joint!r} missing from joint_order")
            if not a.max_position > a.min_position:
                raise RobotProfileError(
                    f"joint {a.joint!r}: max_position must exceed "
                    f"min_position (got {a.min_position}..{a.max_position})")
            if a.max_velocity is not None and a.max_velocity <= 0:
                raise RobotProfileError(
                    f"joint {a.joint!r}: max_velocity must be positive")
        missing = [j for j in joints if j not in names]
        if missing:
            raise RobotProfileError(
                f"joints without actuator limits: {missing} — the safety "
                "supervisor cannot validate motion for unlisted joints (§8.2)")

        if self.gripper is not None and self.gripper.max_width <= 0:
            raise RobotProfileError("gripper.max_width must be positive")

        if len(self.workspace.min) != 3 or len(self.workspace.max) != 3:
            raise RobotProfileError("workspace bounds must be 3-vectors")
        for axis, (lo, hi) in enumerate(zip(self.workspace.min,
                                            self.workspace.max)):
            if not hi > lo:
                raise RobotProfileError(
                    f"workspace axis {axis}: max must exceed min")
