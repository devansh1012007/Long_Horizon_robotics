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
                # Preserve wire types so validate() can reject values such
                # as the string "false" instead of coercing them to True.
                require_calibration=d.get("safety", {}).get(
                    "require_calibration", True),
                require_camera=d.get("safety", {}).get(
                    "require_camera", True),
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
        """Strict structural and coordinate validation for adapter imports."""
        def finite(value, label: str) -> float:
            try:
                result = float(value)
            except (TypeError, ValueError) as exc:
                raise RobotProfileError(f"{label} must be numeric") from exc
            if not math.isfinite(result):
                raise RobotProfileError(f"{label} must be finite")
            return result

        def nonempty(value, label: str) -> str:
            if not isinstance(value, str) or not value.strip():
                raise RobotProfileError(f"{label} must be a non-empty string")
            return value.strip()

        nonempty(self.robot.id, "robot.id")
        nonempty(self.robot.name, "robot.name")
        nonempty(self.robot.adapter, "robot.adapter")
        if isinstance(self.version, bool) or not isinstance(self.version, int) or self.version < 1:
            raise RobotProfileError("profile version must be a positive integer")
        if (isinstance(self.calibration_version, bool)
                or not isinstance(self.calibration_version, int)
                or self.calibration_version < 0):
            raise RobotProfileError("calibration_version must be a non-negative integer")

        if self.kinematics.model_type not in {"urdf", "analytic", "none"}:
            raise RobotProfileError("kinematics.model_type must be urdf, analytic or none")
        nonempty(self.kinematics.base_frame, "kinematics.base_frame")
        nonempty(self.kinematics.tool_frame, "kinematics.tool_frame")
        if not isinstance(self.kinematics.joint_order, list) or not self.kinematics.joint_order:
            raise RobotProfileError("kinematics.joint_order must contain at least one joint")
        joints = self.kinematics.joint_order
        if any(not isinstance(joint, str) or not joint.strip() for joint in joints):
            raise RobotProfileError("joint_order entries must be non-empty strings")
        if len(set(joints)) != len(joints):
            raise RobotProfileError("joint_order contains duplicates")
        if self.kinematics.model_type == "urdf":
            nonempty(self.kinematics.model_path, "kinematics.model_path")

        names = [actuator.joint for actuator in self.actuators]
        if len(set(names)) != len(names):
            raise RobotProfileError("actuator joints contain duplicates")
        allowed_actuator_types = {
            "servo_pwm", "smart_servo", "step_dir", "custom",
            "ros2_control", "vendor_sdk",
        }
        channels: list[int] = []
        for actuator in self.actuators:
            nonempty(actuator.joint, "actuator.joint")
            if actuator.type not in allowed_actuator_types:
                raise RobotProfileError(f"actuator {actuator.joint!r} type {actuator.type!r} is unsupported")
            if actuator.joint not in joints:
                raise RobotProfileError(f"actuator joint {actuator.joint!r} missing from joint_order")
            minimum = finite(actuator.min_position, f"{actuator.joint}.min_position")
            maximum = finite(actuator.max_position, f"{actuator.joint}.max_position")
            if maximum <= minimum:
                raise RobotProfileError(f"joint {actuator.joint!r}: max_position must exceed min_position")
            if actuator.max_velocity is not None:
                velocity = finite(actuator.max_velocity, f"{actuator.joint}.max_velocity")
                if velocity <= 0:
                    raise RobotProfileError(f"joint {actuator.joint!r}: max_velocity must be positive")
            if actuator.channel is not None:
                if isinstance(actuator.channel, bool) or not isinstance(actuator.channel, int) or actuator.channel < 0:
                    raise RobotProfileError(f"joint {actuator.joint!r}: channel must be a non-negative integer")
                channels.append(actuator.channel)
        if len(set(channels)) != len(channels):
            raise RobotProfileError("actuator channels must be unique")
        missing = [joint for joint in joints if joint not in names]
        if missing:
            raise RobotProfileError(f"joints without actuator limits: {missing}")

        if self.gripper is not None:
            nonempty(self.gripper.type, "gripper.type")
            lower = finite(self.gripper.min_width, "gripper.min_width")
            upper = finite(self.gripper.max_width, "gripper.max_width")
            if lower < 0 or upper <= lower:
                raise RobotProfileError("gripper limits must satisfy 0 <= min_width < max_width")

        if len(self.workspace.min) != 3 or len(self.workspace.max) != 3:
            raise RobotProfileError("workspace bounds must be 3-vectors")
        for axis, (lower, upper) in enumerate(zip(self.workspace.min, self.workspace.max)):
            low = finite(lower, f"workspace.min[{axis}]")
            high = finite(upper, f"workspace.max[{axis}]")
            if high <= low:
                raise RobotProfileError(f"workspace axis {axis}: max must exceed min")

        if not isinstance(self.safety.require_calibration, bool) or not isinstance(self.safety.require_camera, bool):
            raise RobotProfileError("safety requirements must be booleans")
        if (isinstance(self.safety.maximum_command_age_ms, bool)
                or not isinstance(self.safety.maximum_command_age_ms, int)
                or self.safety.maximum_command_age_ms <= 0):
            raise RobotProfileError("safety.maximum_command_age_ms must be a positive integer")
        if self.safety.max_joint_velocity is not None and finite(
            self.safety.max_joint_velocity, "safety.max_joint_velocity"
        ) <= 0:
            raise RobotProfileError("safety.max_joint_velocity must be positive")

        communication = self.communication
        if communication.transport not in {"serial", "tcp", "ros2", "none"}:
            raise RobotProfileError("communication.transport must be serial, tcp, ros2 or none")
        if (isinstance(communication.baud_rate, bool)
                or not isinstance(communication.baud_rate, int)
                or communication.baud_rate <= 0):
            raise RobotProfileError("communication.baud_rate must be a positive integer")
        if (isinstance(communication.heartbeat_ms, bool)
                or not isinstance(communication.heartbeat_ms, int)
                or communication.heartbeat_ms <= 0):
            raise RobotProfileError("communication.heartbeat_ms must be a positive integer")
        for field_name in ("joint_state_topic", "trajectory_action"):
            value = nonempty(getattr(communication, field_name), f"communication.{field_name}")
            if communication.transport == "ros2" and not value.startswith("/"):
                raise RobotProfileError(f"communication.{field_name} must be an absolute ROS name")
        for field_name in ("gripper_action", "estop_topic"):
            value = getattr(communication, field_name)
            if value is not None:
                value = nonempty(value, f"communication.{field_name}")
                if communication.transport == "ros2" and not value.startswith("/"):
                    raise RobotProfileError(f"communication.{field_name} must be an absolute ROS name")
        if (communication.gripper_action is None) != (communication.gripper_joint is None):
            raise RobotProfileError("communication.gripper_action and gripper_joint must be configured together")
        if communication.gripper_joint is not None:
            nonempty(communication.gripper_joint, "communication.gripper_joint")
            if self.gripper is None:
                raise RobotProfileError("gripper controller requires a profile gripper")

        coordinates = self.coordinate_convention
        if coordinates.linear_unit != "m" or coordinates.angular_unit != "rad":
            raise RobotProfileError("RecoverGraph profiles use metres and radians")
        if coordinates.handedness != "right_handed":
            raise RobotProfileError("only right-handed coordinate conventions are supported")
        axes = [coordinates.forward_axis, coordinates.left_axis, coordinates.up_axis]
        vectors = {
            "+x": (1, 0, 0), "-x": (-1, 0, 0),
            "+y": (0, 1, 0), "-y": (0, -1, 0),
            "+z": (0, 0, 1), "-z": (0, 0, -1),
        }
        if any(axis not in vectors for axis in axes):
            raise RobotProfileError("coordinate axes must be one of +/-x, +/-y, +/-z")
        if len({axis[-1] for axis in axes}) != 3:
            raise RobotProfileError("forward, left and up axes must use distinct coordinate axes")
        forward, left, up = (vectors[axis] for axis in axes)
        cross = (
            forward[1] * left[2] - forward[2] * left[1],
            forward[2] * left[0] - forward[0] * left[2],
            forward[0] * left[1] - forward[1] * left[0],
        )
        if cross != up:
            raise RobotProfileError("coordinate axes must form a right-handed basis (forward x left = up)")
