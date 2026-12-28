"""URDF ingestion for kinematics and articulated collision checking.

Recovers the base-to-tool joint chain, joint limits and per-link collision
primitives needed by FK, IK, motion safety review and articulated model
generation. Unknown topology or malformed collision geometry is rejected
rather than guessed.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

from .mesh_resources import MeshResourceError, MeshResourceResolver

MOVABLE_TYPES = ("revolute", "continuous", "prismatic")


@dataclass(frozen=True)
class UrdfCollision:
    """One URDF link collision primitive, expressed in the link frame."""

    name: str
    geometry_type: str
    dimensions: tuple[float, ...]
    origin_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    origin_rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mesh_filename: str | None = None
    mesh_center_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mesh_radius_m: float | None = None

    @property
    def bounding_center(self) -> tuple[float, float, float]:
        """Center of the conservative local-frame proxy sphere."""
        if self.geometry_type == "mesh":
            return self.mesh_center_xyz
        return (0.0, 0.0, 0.0)

    @property
    def bounding_radius(self) -> float | None:
        """Conservative origin-centred sphere radius for supported primitives.

        Boxes and cylinders are enclosed by a sphere. A mesh has a bound only
        when its local asset was resolved and validated during URDF parsing.
        """
        if self.geometry_type == "sphere":
            return self.dimensions[0]
        if self.geometry_type == "cylinder":
            radius, length = self.dimensions
            return math.hypot(radius, length / 2.0)
        if self.geometry_type == "box":
            return math.sqrt(sum((side / 2.0) ** 2 for side in self.dimensions))
        if self.geometry_type == "mesh":
            return self.mesh_radius_m
        return None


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
    parent_collision_geometry: list[UrdfCollision] = field(default_factory=list)
    child_collision_geometry: list[UrdfCollision] = field(default_factory=list)

    @property
    def movable(self) -> bool:
        return self.type in MOVABLE_TYPES


@dataclass
class UrdfChain:
    """Ordered joints from base_link to tool_link."""

    base_link: str
    tool_link: str
    joints: list = field(default_factory=list)
    link_collisions: dict[str, list[UrdfCollision]] = field(default_factory=dict)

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


def _finite_floats(text: str, count: int) -> tuple[float, ...]:
    values = _floats(text, count)
    if not all(math.isfinite(value) for value in values):
        raise UrdfError(f"non-finite numeric value {text!r}")
    return values


def _parse_link_collision(
    link_name: str,
    element: ET.Element,
    index: int,
    mesh_resolver: MeshResourceResolver | None = None,
) -> UrdfCollision:
    origins = element.findall("origin")
    if len(origins) > 1:
        raise UrdfError(
            f"link {link_name!r} collision {index} has multiple origin elements"
        )
    origin = origins[0] if origins else None
    xyz = (0.0, 0.0, 0.0)
    rpy = (0.0, 0.0, 0.0)
    if origin is not None:
        if origin.get("xyz") is not None:
            xyz = _finite_floats(origin.get("xyz", ""), 3)
        if origin.get("rpy") is not None:
            rpy = _finite_floats(origin.get("rpy", ""), 3)

    geometries = element.findall("geometry")
    if len(geometries) != 1:
        raise UrdfError(
            f"link {link_name!r} collision {index} requires exactly one "
            "geometry element"
        )
    geometry = geometries[0]
    primitives = list(geometry)
    if len(primitives) != 1 or primitives[0].tag not in {
        "sphere", "cylinder", "box", "mesh"
    }:
        raise UrdfError(
            f"link {link_name!r} collision {index} requires exactly one "
            "supported geometry primitive (sphere, cylinder, box or mesh)"
        )
    primitive = primitives[0]
    kind = primitive.tag
    mesh_filename = None
    mesh_center_xyz = (0.0, 0.0, 0.0)
    mesh_radius_m = None

    if kind == "sphere":
        try:
            dimensions = (float(primitive.attrib["radius"]),)
        except (KeyError, ValueError) as exc:
            raise UrdfError("sphere collision requires a numeric radius") from exc
    elif kind == "cylinder":
        try:
            dimensions = (
                float(primitive.attrib["radius"]),
                float(primitive.attrib["length"]),
            )
        except (KeyError, ValueError) as exc:
            raise UrdfError(
                "cylinder collision requires numeric radius and length"
            ) from exc
    elif kind == "box":
        size = primitive.get("size")
        if size is None:
            raise UrdfError("box collision requires a size attribute")
        dimensions = _finite_floats(size, 3)
    else:
        mesh_filename = primitive.get("filename")
        if not mesh_filename or not mesh_filename.strip():
            raise UrdfError("mesh collision requires a non-empty filename")
        scale = primitive.get("scale", "1 1 1")
        dimensions = _finite_floats(scale, 3)
        if mesh_resolver is not None:
            try:
                bounds = mesh_resolver.load_bounds(mesh_filename, dimensions)
            except MeshResourceError as exc:
                raise UrdfError(
                    f"link {link_name!r} collision {index} mesh could not be loaded: {exc}"
                ) from exc
            mesh_center_xyz = bounds.center_xyz
            mesh_radius_m = bounds.radius_m

    if not all(math.isfinite(value) and value > 0 for value in dimensions):
        raise UrdfError(
            f"link {link_name!r} collision {index} dimensions must be "
            "finite and positive"
        )
    return UrdfCollision(
        name=element.get("name") or f"{link_name}:collision:{index}",
        geometry_type=kind,
        dimensions=dimensions,
        origin_xyz=xyz,
        origin_rpy=rpy,
        mesh_filename=mesh_filename,
        mesh_center_xyz=mesh_center_xyz,
        mesh_radius_m=mesh_radius_m,
    )


def _source_path(source: str | Path) -> Path | None:
    """Return the source file path when URDF input is filesystem-backed."""
    if isinstance(source, Path):
        return source.expanduser()
    if isinstance(source, str) and not source.lstrip().startswith("<"):
        candidate = Path(source).expanduser()
        try:
            if candidate.is_file():
                return candidate
        except OSError:
            return None
    return None


def parse_urdf(
    source: str | Path,
    *,
    mesh_resource_root: str | Path | None = None,
    package_dirs: dict[str, str | Path] | None = None,
    max_mesh_file_bytes: int = 64 * 1024 * 1024,
    max_mesh_vertices: int = 1_000_000,
    max_mesh_faces: int = 500_000,
) -> list[UrdfJoint]:
    """Parse a URDF and optionally resolve its local mesh collision assets.

    A filesystem URDF resolves relative mesh paths beneath its own directory.
    XML-string inputs need mesh_resource_root for relative paths. package://
    assets require an explicit package_dirs allow-list. Without a resolver,
    mesh declarations remain unresolved and collision checking fails closed.
    """
    source_path = _source_path(source)
    try:
        source_text = _source_text(source)
        root = ET.fromstring(source_text)
    except (ET.ParseError, UnicodeError) as exc:
        raise UrdfError(f"invalid URDF XML: {exc}") from exc
    if root.tag != "robot":
        raise UrdfError("URDF root element must be <robot>")

    try:
        resolver = None
        base_dir = source_path.resolve().parent if source_path is not None else None
        if base_dir is not None or mesh_resource_root is not None or package_dirs:
            resolver = MeshResourceResolver(
                base_dir=base_dir,
                mesh_resource_root=mesh_resource_root,
                package_dirs=package_dirs,
                max_file_bytes=max_mesh_file_bytes,
                max_vertices=max_mesh_vertices,
                max_faces=max_mesh_faces,
            )
    except MeshResourceError as exc:
        raise UrdfError(f"invalid mesh resource configuration: {exc}") from exc

    link_collisions: dict[str, list[UrdfCollision]] = {}
    for link in root.findall("link"):
        link_name = link.get("name")
        if not link_name or not link_name.strip():
            raise UrdfError("link requires a non-empty name")
        if link_name in link_collisions:
            raise UrdfError(f"duplicate link name {link_name!r}")
        entries = [
            _parse_link_collision(link_name, collision, index, resolver)
            for index, collision in enumerate(link.findall("collision"))
        ]
        link_collisions[link_name] = entries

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
            parent_collision_geometry=list(link_collisions.get(parent.get("link"), [])),
            child_collision_geometry=list(link_collisions.get(child.get("link"), [])),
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
    link_collisions: dict[str, list[UrdfCollision]] = {}
    if path:
        link_collisions[base_link] = list(path[0].parent_collision_geometry)
        for joint in path:
            link_collisions[joint.child] = list(joint.child_collision_geometry)
    return UrdfChain(
        base_link=base_link,
        tool_link=tool_link,
        joints=path,
        link_collisions=link_collisions,
    )


def load_chain(
    source: str | Path,
    base_link: str,
    tool_link: str,
    *,
    mesh_resource_root: str | Path | None = None,
    package_dirs: dict[str, str | Path] | None = None,
    max_mesh_file_bytes: int = 64 * 1024 * 1024,
    max_mesh_vertices: int = 1_000_000,
    max_mesh_faces: int = 500_000,
) -> UrdfChain:
    """Parse a URDF and return its base-to-tool chain with bounded mesh assets."""
    return build_chain(
        parse_urdf(
            source,
            mesh_resource_root=mesh_resource_root,
            package_dirs=package_dirs,
            max_mesh_file_bytes=max_mesh_file_bytes,
            max_mesh_vertices=max_mesh_vertices,
            max_mesh_faces=max_mesh_faces,
        ),
        base_link,
        tool_link,
    )
