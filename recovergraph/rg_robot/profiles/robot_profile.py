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

import json
import math
import os
import tempfile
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
class CoordinateConventionSpec:
    """Explicit robot base convention; lengths use metres and angles radians."""

    linear_unit: str = "m"
    angular_unit: str = "rad"
    handedness: str = "right_handed"
    forward_axis: str = "+x"
    left_axis: str = "+y"
    up_axis: str = "+z"

    def to_dict(self) -> dict:
        return {
            "linear_unit": self.linear_unit,
            "angular_unit": self.angular_unit,
            "handedness": self.handedness,
            "forward_axis": self.forward_axis,
            "left_axis": self.left_axis,
            "up_axis": self.up_axis,
        }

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
    joint_state_topic: str = "/joint_states"
    trajectory_action: str = "/joint_trajectory_controller/follow_joint_trajectory"
    gripper_action: str | None = None
    gripper_joint: str | None = None
    estop_topic: str | None = None

    def to_dict(self) -> dict:
        return {
            "transport": self.transport, "port": self.port,
            "baud_rate": self.baud_rate, "heartbeat_ms": self.heartbeat_ms,
            "joint_state_topic": self.joint_state_topic,
            "trajectory_action": self.trajectory_action,
            "gripper_action": self.gripper_action,
            "gripper_joint": self.gripper_joint,
            "estop_topic": self.estop_topic,
        }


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
    coordinate_convention: CoordinateConventionSpec = field(
        default_factory=CoordinateConventionSpec)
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
            coordinate_convention=CoordinateConventionSpec(
                **d.get("coordinate_convention", {})),
            calibration_version=int(d.get("calibration_version", 0)),
        )
        profile.validate()
        return profile

    @staticmethod
    def from_yaml_string(source: str) -> RobotProfile:
        import yaml
        if not isinstance(source, str) or not source.strip():
            raise RobotProfileError("YAML profile source must be non-empty text")
        try:
            data = yaml.safe_load(source)
        except yaml.YAMLError as exc:
            raise RobotProfileError(f"invalid profile YAML: {exc}") from exc
        if not isinstance(data, dict):
            raise RobotProfileError("YAML profile document must be a mapping")
        return RobotProfile.from_dict(data)

    @staticmethod
    def from_yaml(path: str | Path) -> RobotProfile:
        source_path = Path(path).expanduser()
        try:
            source = source_path.read_text(encoding="utf-8")
        except OSError as exc:
            raise RobotProfileError(f"cannot read profile {source_path}: {exc}") from exc
        return RobotProfile.from_yaml_string(source)

    @staticmethod
    def from_json(source: str) -> RobotProfile:
        if not isinstance(source, str) or not source.strip():
            raise RobotProfileError("JSON profile source must be non-empty text")
        def reject_constant(value: str):
            raise ValueError(f"non-finite JSON number {value!r} is not allowed")
        try:
            data = json.loads(source, parse_constant=reject_constant)
        except (json.JSONDecodeError, ValueError) as exc:
            raise RobotProfileError(f"invalid profile JSON: {exc}") from exc
        if not isinstance(data, dict):
            raise RobotProfileError("JSON profile document must be an object")
        return RobotProfile.from_dict(data)

    @staticmethod
    def from_file(path: str | Path) -> RobotProfile:
        source_path = Path(path).expanduser()
        suffix = source_path.suffix.lower()
        try:
            source = source_path.read_text(encoding="utf-8")
        except OSError as exc:
            raise RobotProfileError(f"cannot read profile {source_path}: {exc}") from exc
        if suffix == ".json":
            return RobotProfile.from_json(source)
        if suffix in {".yaml", ".yml"}:
            return RobotProfile.from_yaml_string(source)
        raise RobotProfileError("profile extension must be .json, .yaml or .yml")

    def to_dict(self) -> dict:
        out = {
            "robot": self.robot.to_dict(),
            "version": self.version,
            "kinematics": self.kinematics.to_dict(),
            "actuators": [a.to_dict() for a in self.actuators],
            "workspace": self.workspace.to_dict(),
            "safety": self.safety.to_dict(),
            "communication": self.communication.to_dict(),
            "coordinate_convention": self.coordinate_convention.to_dict(),
            "calibration_version": self.calibration_version,
        }
        if self.gripper is not None:
            out["gripper"] = self.gripper.to_dict()
        return out

    def to_json(self, *, indent: int = 2) -> str:
        return json.dumps(self.to_dict(), indent=indent, sort_keys=False, allow_nan=False)

    def to_yaml_string(self) -> str:
        import yaml
        return yaml.safe_dump(self.to_dict(), sort_keys=False, allow_unicode=True)

    @staticmethod
    def _atomic_write(path: str | Path, content: str) -> None:
        destination = Path(path).expanduser()
        destination.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", newline="\n",
                dir=destination.parent, prefix=f".{destination.name}.",
                suffix=".tmp", delete=False,
            ) as handle:
                temporary = Path(handle.name)
                handle.write(content)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temporary, destination)
            try:
                directory_fd = os.open(destination.parent, os.O_RDONLY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
            except OSError:
                pass
        finally:
            if temporary is not None:
                try:
                    temporary.unlink(missing_ok=True)
                except OSError:
                    pass

    def to_yaml(self, path: str | Path) -> None:
        self._atomic_write(path, self.to_yaml_string())

    def to_json_file(self, path: str | Path) -> None:
        self._atomic_write(path, self.to_json() + "\n")

    def export_file(self, path: str | Path) -> None:
        suffix = Path(path).suffix.lower()
        if suffix in {".yaml", ".yml"}:
            self.to_yaml(path)
        elif suffix == ".json":
            self.to_json_file(path)
        else:
            raise RobotProfileError("profile export extension must be .json, .yaml or .yml")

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
