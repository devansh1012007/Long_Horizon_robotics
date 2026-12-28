"""Minimal URDF ingestion (platform spec §4.4).

Recovers the joint chain from base frame to tool frame: joint types,
origins, axes and limits. This parser intentionally reads only the
kinematic subset required by FK, IK and articulated model generation.
Unknown topology is rejected rather than guessed.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

MOVABLE_TYPES = ("revolute", "continuous", "prismatic")


@dataclass
class UrdfJoint:
    name: str
    type: str
    parent: str
    child: str
    origin_xyz: tuple = (0.0, 0.0, 0.0)
    origin_rpy: tuple = (0.0, 0.0, 0.0)
    axis: tuple = (0.0, 0.0, 1.0)
    lower: float | None = None
    upper: float | None = None
    max_velocity: float | None = None
    max_effort: float | None = None

    @property
    def movable(self) -> bool:
        return self.type in MOVABLE_TYPES


@dataclass
class UrdfChain:
    """Ordered joints from base_link to tool_link."""

    base_link: str
    tool_link: str
    joints: list = field(default_factory=list)

    @property
    def joint_names(self) -> list:
        return [joint.name for joint in self.joints if joint.movable]

    @property
    def movable_joints(self) -> list:
        return [joint for joint in self.joints if joint.movable]

    def joint(self, name: str) -> UrdfJoint:
        for joint in self.joints:
            if joint.name == name:
                return joint
        raise KeyError(f"joint {name!r} not in chain")


class UrdfError(ValueError):
    """Malformed or inconsistent URDF input."""


def _source_text(source: str | Path) -> str:
    """Accept XML text, Path objects, and existing filesystem path strings."""
    if isinstance(source, Path):
        try:
            return source.read_text(encoding="utf-8")
        except OSError as exc:
            raise UrdfError(f"cannot read URDF file {source}: {exc}") from exc
    if isinstance(source, str):
        candidate_text = source.lstrip()
        if not candidate_text.startswith("<"):
            candidate_path = Path(source).expanduser()
            try:
                if candidate_path.is_file():
                    return candidate_path.read_text(encoding="utf-8")
            except OSError:
                # Treat it as XML below so the caller gets a consistent parse error.
                pass
        return source
    raise UrdfError("URDF source must be XML text or a filesystem path")


def _floats(text: str, count: int) -> tuple:
    try:
        parts = [float(value) for value in text.split()]
    except (TypeError, ValueError) as exc:
        raise UrdfError(f"invalid numeric value {text!r}") from exc
    if len(parts) != count:
        raise UrdfError(f"expected {count} floats, got {text!r}")
    return tuple(parts)


def parse_urdf(source: str | Path) -> list[UrdfJoint]:
    """Parse all joints from a URDF file path or XML string."""
    try:
        root = ET.fromstring(_source_text(source))
    except (ET.ParseError, UnicodeError) as exc:
        raise UrdfError(f"invalid URDF XML: {exc}") from exc
    if root.tag != "robot":
        raise UrdfError("URDF root element must be <robot>")
    joints: list[UrdfJoint] = []
    for element in root.findall("joint"):
        name = element.get("name")
        joint_type = element.get("type")
        parent = element.find("parent")
        child = element.find("child")
        if (
            name is None
            or joint_type is None
            or parent is None
            or child is None
            or not parent.get("link")
            or not child.get("link")
        ):
            raise UrdfError("joint requires name, type, parent link and child link")
        joint = UrdfJoint(
            name=name,
            type=joint_type,
            parent=parent.get("link"),
            child=child.get("link"),
        )
        origin = element.find("origin")
        if origin is not None:
            if origin.get("xyz"):
                joint.origin_xyz = _floats(origin.get("xyz"), 3)
            if origin.get("rpy"):
                joint.origin_rpy = _floats(origin.get("rpy"), 3)
        axis = element.find("axis")
        if axis is not None and axis.get("xyz"):
            joint.axis = _floats(axis.get("xyz"), 3)
        limit = element.find("limit")
        if limit is not None:
            if limit.get("lower") is not None:
                joint.lower = float(limit.get("lower"))
            if limit.get("upper") is not None:
                joint.upper = float(limit.get("upper"))
            if limit.get("velocity") is not None:
                joint.max_velocity = float(limit.get("velocity"))
            if limit.get("effort") is not None:
                joint.max_effort = float(limit.get("effort"))
        if joint_type in ("revolute", "prismatic") and limit is None:
            raise UrdfError(
                f"joint {name!r}: {joint_type} joints require a <limit> element"
            )
        joints.append(joint)
    return joints


def build_chain(
    joints: list[UrdfJoint],
    base_link: str,
    tool_link: str,
) -> UrdfChain:
    """Select the ordered joint path base_link -> tool_link."""
    by_child = {joint.child: joint for joint in joints}
    if len(by_child) != len(joints):
        raise UrdfError("multiple joints define the same child link")
    path: list[UrdfJoint] = []
    visited: set[str] = set()
    link = tool_link
    while link != base_link:
        if link in visited:
            raise UrdfError(f"cycle detected while resolving link {link!r}")
        visited.add(link)
        joint = by_child.get(link)
        if joint is None:
            raise UrdfError(
                f"no joint connects {link!r} toward base {base_link!r}; "
                "is tool_link reachable from base_link?"
            )
        path.append(joint)
        link = joint.parent
    path.reverse()
    return UrdfChain(base_link=base_link, tool_link=tool_link, joints=path)


def load_chain(
    source: str | Path,
    base_link: str,
    tool_link: str,
) -> UrdfChain:
    """Parse a URDF file or XML string and return its base-to-tool chain."""
    return build_chain(parse_urdf(source), base_link, tool_link)
