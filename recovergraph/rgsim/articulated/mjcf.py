"""Generate an articulated MuJoCo model from a validated robot profile + URDF.

The importer supports the kinematic URDF subset consumed by rg_robot:
fixed, revolute, continuous and prismatic serial-chain joints. Until link
visual/collision meshes are imported, link geometry is represented by
capsules inferred from successive joint origins. This is an articulated,
dimensionally grounded approximation, not a mesh importer.
"""
from __future__ import annotations

import math
from pathlib import Path
from xml.sax.saxutils import quoteattr

import numpy as np

from rg_robot.kinematics.kinematics import rpy_to_rotation
from rg_robot.kinematics.urdf import UrdfError, load_chain
from rg_robot.profiles.robot_profile import RobotProfile, RobotProfileError


class ArticulatedModelError(ValueError):
    """The profile or URDF cannot be represented as the requested MJCF arm."""


def _numbers(values, count: int, label: str) -> tuple[float, ...]:
    try:
        result = tuple(float(value) for value in values)
    except (TypeError, ValueError) as exc:
        raise ArticulatedModelError(
            f"{label} must contain {count} finite numbers"
        ) from exc
    if len(result) != count or not all(math.isfinite(value) for value in result):
        raise ArticulatedModelError(
            f"{label} must contain {count} finite numbers"
        )
    return result


def _fmt(values) -> str:
    return " ".join(f"{float(value):.9g}" for value in values)


def _attr(value) -> str:
    return quoteattr(str(value))


def _quat_wxyz(rotation: np.ndarray) -> tuple[float, float, float, float]:
    """Convert a proper 3x3 rotation matrix to MuJoCo's wxyz quaternion."""
    r = np.asarray(rotation, dtype=float)
    if r.shape != (3, 3) or not np.all(np.isfinite(r)):
        raise ArticulatedModelError("URDF origin rotation is malformed")
    trace = float(np.trace(r))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        q = (
            0.25 * scale,
            (r[2, 1] - r[1, 2]) / scale,
            (r[0, 2] - r[2, 0]) / scale,
            (r[1, 0] - r[0, 1]) / scale,
        )
    else:
        index = int(np.argmax(np.diag(r)))
        if index == 0:
            scale = math.sqrt(max(1.0 + r[0, 0] - r[1, 1] - r[2, 2], 0.0)) * 2.0
            if scale < 1e-12:
                raise ArticulatedModelError("URDF origin rotation is degenerate")
            q = (
                (r[2, 1] - r[1, 2]) / scale,
                0.25 * scale,
                (r[0, 1] + r[1, 0]) / scale,
                (r[0, 2] + r[2, 0]) / scale,
            )
        elif index == 1:
            scale = math.sqrt(max(1.0 + r[1, 1] - r[0, 0] - r[2, 2], 0.0)) * 2.0
            if scale < 1e-12:
                raise ArticulatedModelError("URDF origin rotation is degenerate")
            q = (
                (r[0, 2] - r[2, 0]) / scale,
                (r[0, 1] + r[1, 0]) / scale,
                0.25 * scale,
                (r[1, 2] + r[2, 1]) / scale,
            )
        else:
            scale = math.sqrt(max(1.0 + r[2, 2] - r[0, 0] - r[1, 1], 0.0)) * 2.0
            if scale < 1e-12:
                raise ArticulatedModelError("URDF origin rotation is degenerate")
            q = (
                (r[1, 0] - r[0, 1]) / scale,
                (r[0, 2] + r[2, 0]) / scale,
                (r[1, 2] + r[2, 1]) / scale,
                0.25 * scale,
            )
    norm = math.sqrt(sum(component * component for component in q))
    if norm < 1e-12 or not math.isfinite(norm):
        raise ArticulatedModelError("URDF origin rotation has no valid quaternion")
    return tuple(component / norm for component in q)


def _link_geom(joint, index: int, radius: float) -> str:
    """Build a link capsule in the child-link frame.

    The URDF joint origin translates from the parent link frame to the child
    joint frame. In the child frame, the previous link origin is therefore
    -R.T @ xyz. That gives a capsule spanning the declared joint offset.
    """
    xyz = np.asarray(joint.origin_xyz, dtype=float)
    rpy = np.asarray(joint.origin_rpy, dtype=float)
    if xyz.shape != (3,) or rpy.shape != (3,) or not (
        np.all(np.isfinite(xyz)) and np.all(np.isfinite(rpy))
    ):
        raise ArticulatedModelError(
            f"joint {joint.name!r} has a non-finite or malformed origin"
        )

    start = -(rpy_to_rotation(*rpy).T @ xyz)
    color = (
        "0.23 0.48 0.66 1"
        if index % 2 == 0
        else "0.34 0.61 0.72 1"
    )
    name = _attr(f"{joint.child}_visual")
    if float(np.linalg.norm(start)) < 1e-6:
        return (
            f"<geom name={name} type='sphere' pos='0 0 0' "
            f"size='{radius:.9g}' mass='0.08' rgba='{color}'/>"
        )
    return (
        f"<geom name={name} type='capsule' fromto={_attr(_fmt((*start, 0, 0, 0)))} "
        f"size='{radius:.9g}' mass='0.08' rgba='{color}'/>"
    )


def generate_articulated_mjcf(
    profile: RobotProfile,
    urdf_path: str | Path,
    *,
    timestep: float = 0.002,
    link_radius: float = 0.018,
    base_position=(0.0, 0.0, 0.05),
    gravity=(0.0, 0.0, -9.81),
    position_kp: float = 80.0,
) -> str:
    """Return an MJCF model for the serial chain declared by profile.

    Profile joint order is authoritative. The function rejects chain/order
    mismatches, missing actuator limits, unsupported joint types, malformed
    axes, and profile limits that exceed finite URDF limits. It never guesses
    a joint order or silently drops an unsupported joint.
    """
    if not isinstance(profile, RobotProfile):
        raise ArticulatedModelError("profile must be a validated RobotProfile")
    try:
        profile.validate()
    except RobotProfileError as exc:
        raise ArticulatedModelError(f"invalid robot profile: {exc}") from exc

    if profile.kinematics.model_type != "urdf":
        raise ArticulatedModelError(
            "articulated MuJoCo generation currently requires model_type='urdf'"
        )
    source = Path(urdf_path).expanduser()
    if not source.is_file():
        raise ArticulatedModelError(f"URDF file does not exist: {source}")

    timestep = float(timestep)
    link_radius = float(link_radius)
    position_kp = float(position_kp)
    base_position = _numbers(base_position, 3, "base_position")
    gravity = _numbers(gravity, 3, "gravity")
    if not math.isfinite(timestep) or timestep <= 0:
        raise ArticulatedModelError("timestep must be finite and positive")
    if not math.isfinite(link_radius) or link_radius <= 0:
        raise ArticulatedModelError("link_radius must be finite and positive")
    if not math.isfinite(position_kp) or position_kp <= 0:
        raise ArticulatedModelError("position_kp must be finite and positive")

    try:
        chain = load_chain(
            source,
            profile.kinematics.base_frame,
            profile.kinematics.tool_frame,
        )
    except (UrdfError, OSError) as exc:
        raise ArticulatedModelError(f"cannot load URDF chain: {exc}") from exc

    if not chain.joint_names:
        raise ArticulatedModelError("URDF chain has no movable joints")

    if chain.joint_names != profile.joint_order:
        raise ArticulatedModelError(
            "profile joint_order must exactly match the URDF base-to-tool "
            f"order; profile={profile.joint_order}, urdf={chain.joint_names}"
        )

    supported = {"fixed", "revolute", "continuous", "prismatic"}
    unsupported = [
        joint.name for joint in chain.joints if joint.type not in supported
    ]
    if unsupported:
        raise ArticulatedModelError(
            f"unsupported URDF joint type on: {unsupported}"
        )

    actuator_by_name = {
        actuator.joint: actuator for actuator in profile.actuators
    }
    actuator_xml: list[str] = []
    nested_body = (
        "<site name='tool_site' pos='0 0 0' "
        "size='0.006' rgba='0.95 0.72 0.22 1'/>"
    )

    for index in range(len(chain.joints) - 1, -1, -1):
        joint = chain.joints[index]
        origin_xyz = _numbers(
            joint.origin_xyz, 3, f"{joint.name}.origin_xyz"
        )
        origin_rpy = _numbers(
            joint.origin_rpy, 3, f"{joint.name}.origin_rpy"
        )
        rotation = rpy_to_rotation(*origin_rpy)
        quaternion = _quat_wxyz(rotation)
        body_attributes = (
            f"name={_attr(joint.child)} pos={_attr(_fmt(origin_xyz))} "
            f"quat={_attr(_fmt(quaternion))}"
        )
        joint_xml = ""
        if joint.movable:
            actuator = actuator_by_name.get(joint.name)
            if actuator is None:
                raise ArticulatedModelError(
                    f"missing actuator limits for joint {joint.name!r}"
                )
            low = float(actuator.min_position)
            high = float(actuator.max_position)
            if not (
                math.isfinite(low) and math.isfinite(high) and high > low
            ):
                raise ArticulatedModelError(
                    f"invalid position limits for joint {joint.name!r}"
                )
            if (joint.lower is None) != (joint.upper is None):
                raise ArticulatedModelError(
                    f"URDF joint {joint.name!r} has incomplete position limits"
                )
            if joint.lower is not None and (
                not math.isfinite(float(joint.lower))
                or not math.isfinite(float(joint.upper))
                or float(joint.upper) <= float(joint.lower)
            ):
                raise ArticulatedModelError(
                    f"URDF joint {joint.name!r} has invalid position limits"
                )
            if joint.lower is not None and (
                low < float(joint.lower) - 1e-8
                or high > float(joint.upper) + 1e-8
            ):
                raise ArticulatedModelError(
                    f"profile limits for {joint.name!r} exceed the URDF limits"
                )
            axis = np.asarray(joint.axis, dtype=float)
            if axis.shape != (3,) or not np.all(np.isfinite(axis)):
                raise ArticulatedModelError(
                    f"joint {joint.name!r} has an invalid axis"
                )
            axis_norm = float(np.linalg.norm(axis))
            if axis_norm < 1e-9:
                raise ArticulatedModelError(
                    f"joint {joint.name!r} has a zero-length axis"
                )
            axis /= axis_norm
            mujoco_kind = "slide" if joint.type == "prismatic" else "hinge"
            joint_xml = (
                f"<joint name={_attr(joint.name)} type='{mujoco_kind}' "
                f"axis={_attr(_fmt(axis))} limited='true' "
                f"range={_attr(_fmt((low, high)))}/>"
            )
            actuator_xml.append(
                f"<position name={_attr('position_' + joint.name)} "
                f"joint={_attr(joint.name)} kp='{position_kp:.9g}' "
                f"ctrllimited='true' ctrlrange={_attr(_fmt((low, high)))}/>"
            )

        visual_xml = _link_geom(joint, index, link_radius)
        nested_body = (
            f"<body {body_attributes}>{joint_xml}{visual_xml}"
            f"{nested_body}</body>"
        )

    base_geom = (
        f"<geom name={_attr(profile.kinematics.base_frame + '_base')} "
        "type='cylinder' size='0.045 0.025' pos='0 0 -0.025' "
        "mass='0.6' rgba='0.16 0.20 0.25 1'/>"
    )
    if not chain.joints:
        nested_body = (
            "<site name='tool_site' pos='0 0 0' "
            "size='0.006' rgba='0.95 0.72 0.22 1'/>"
        )

    return (
        f"<mujoco model={_attr(profile.robot.id + '_articulated')}>"
        "<compiler angle='radian'/>"
        f"<option timestep='{timestep:.9g}' integrator='implicitfast' "
        f"gravity={_attr(_fmt(gravity))}/>"
        "<size njmax='2000' nconmax='1000'/>"
        "<default>"
        "<joint damping='1.0' armature='0.01'/>"
        "<geom condim='3' friction='0.8 0.1 0.1'/>"
        "</default>"
        "<worldbody>"
        "<geom name='table' type='plane' pos='0 0 0' "
        "size='0.8 0.8 0.05' rgba='0.72 0.74 0.76 1'/>"
        f"<body name={_attr(chain.base_link)} "
        f"pos={_attr(_fmt(base_position))}>"
        f"{base_geom}{nested_body}</body>"
        "</worldbody>"
        f"<actuator>{''.join(reversed(actuator_xml))}</actuator>"
        "</mujoco>"
    )
