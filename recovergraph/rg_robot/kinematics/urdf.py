"""Minimal URDF ingestion (platform spec §4.4).

Recovers the joint chain from base frame to tool frame: joint types,
origins, axes and limits. This parser is intentionally small — it reads
the subset of URDF needed for kinematics and safety checks, and refuses
files it cannot fully understand rather than guessing. Arms with 4–7
axes are all representable (§4.4); the chain length is not fixed.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

MOVABLE_TYPES = ("revolute", "continuous", "prismatic")


@dataclass
class UrdfJoint:
    name: str
    type: str                      # revolute | continuous | prismatic | fixed
    parent: str
    child: str
    origin_xyz: tuple = (0.0, 0.0, 0.0)
    origin_rpy: tuple = (0.0, 0.0, 0.0)
    axis: tuple = (0.0, 0.0, 1.0)
    lower: float | None = None     # None for continuous joints
    upper: float | None = None
    max_velocity: float | None = None
    max_effort: float | None = None

    @property
    def movable(self) -> bool:
        return self.type in MOVABLE_TYPES


@dataclass
class UrdfChain:
    """Ordered joints from ``base_link`` to ``tool_link`` (§4.3 frames)."""

    base_link: str
    tool_link: str
    joints: list = field(default_factory=list)     # all joints, base->tool

    @property
    def joint_names(self) -> list:
        return [j.name for j in self.joints if j.movable]

    @property
    def movable_joints(self) -> list:
        return [j for j in self.joints if j.movable]

    def joint(self, name: str) -> UrdfJoint:
        for j in self.joints:
            if j.name == name:
                return j
        raise KeyError(f"joint {name!r} not in chain")


class UrdfError(ValueError):
    """Malformed or inconsistent URDF input."""


def _floats(text: str, count: int) -> tuple:
    parts = [float(x) for x in text.split()]
    if len(parts) != count:
        raise UrdfError(f"expected {count} floats, got {text!r}")
    return tuple(parts)


def parse_urdf(source: str | Path) -> list[UrdfJoint]:
    """Parse all joints from a URDF file path or XML string."""
    try:
        root = ET.fromstring(source)
    except ET.ParseError as exc:
        raise UrdfError(f"invalid URDF XML: {exc}") from exc
    if root.tag != "robot":
        raise UrdfError("URDF root element must be <robot>")
    joints: list[UrdfJoint] = []
    for el in root.findall("joint"):
        name = el.get("name")
        jtype = el.get("type")
        parent = el.find("parent")
        child = el.find("child")
        if name is None or jtype is None or parent is None or child is None:
            raise UrdfError("joint requires name, type, parent and child")
        joint = UrdfJoint(name=name, type=jtype,
                          parent=parent.get("link"), child=child.get("link"))
        origin = el.find("origin")
        if origin is not None:
            if origin.get("xyz"):
                joint.origin_xyz = _floats(origin.get("xyz"), 3)
            if origin.get("rpy"):
                joint.origin_rpy = _floats(origin.get("rpy"), 3)
        axis = el.find("axis")
        if axis is not None and axis.get("xyz"):
            joint.axis = _floats(axis.get("xyz"), 3)
        limit = el.find("limit")
        if limit is not None:
            if limit.get("lower") is not None:
                joint.lower = float(limit.get("lower"))
            if limit.get("upper") is not None:
                joint.upper = float(limit.get("upper"))
            if limit.get("velocity") is not None:
                joint.max_velocity = float(limit.get("velocity"))
            if limit.get("effort") is not None:
                joint.max_effort = float(limit.get("effort"))
        if jtype in ("revolute", "prismatic") and limit is None:
            raise UrdfError(
                f"joint {name!r}: {jtype} joints require a <limit> element")
        joints.append(joint)
    return joints


def build_chain(joints: list[UrdfJoint], base_link: str,
                tool_link: str) -> UrdfChain:
    """Select the ordered joint path base_link -> tool_link."""
    by_child = {j.child: j for j in joints}
    path: list[UrdfJoint] = []
    link = tool_link
    while link != base_link:
        joint = by_child.get(link)
        if joint is None:
            raise UrdfError(
                f"no joint connects {link!r} toward base {base_link!r}; "
                "is tool_link reachable from base_link?")
        path.append(joint)
        link = joint.parent
    path.reverse()
    return UrdfChain(base_link=base_link, tool_link=tool_link, joints=path)


def load_chain(source: str | Path, base_link: str,
               tool_link: str) -> UrdfChain:
    """Parse a URDF and return the base->tool chain (§4.4)."""
    return build_chain(parse_urdf(source), base_link, tool_link)
