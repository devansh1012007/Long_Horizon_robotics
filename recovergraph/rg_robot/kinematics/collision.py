"""Conservative self- and scene-collision checks for URDF link geometry.

URDF spheres, cylinders, boxes and resolved mesh assets are represented by
enclosing spheres. This is deliberately conservative: it may reject a safe
path, but unresolved meshes and incomplete models must never be skipped.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .kinematics import Kinematics, homogeneous
from rg_robot.trajectory.joint_trajectory import JointTrajectory


@dataclass(frozen=True)
class CollisionSphere:
    link_name: str
    geometry_name: str
    center: np.ndarray
    radius_m: float


@dataclass(frozen=True)
class SelfCollisionPair:
    link_a: str
    geometry_a: str
    link_b: str
    geometry_b: str
    separation_m: float
    required_separation_m: float


@dataclass(frozen=True)
class SelfCollisionResult:
    geometry_configured: bool
    missing_links: tuple[str, ...] = ()
    unsupported_geometries: tuple[str, ...] = ()
    collisions: tuple[SelfCollisionPair, ...] = ()

    @property
    def model_complete(self) -> bool:
        return (
            self.geometry_configured
            and not self.missing_links
            and not self.unsupported_geometries
        )


@dataclass(frozen=True)
class SceneCollisionPair:
    link_name: str
    geometry_name: str
    object_name: str
    separation_m: float
    required_separation_m: float


@dataclass(frozen=True)
class SceneClearanceResult:
    geometry_configured: bool
    missing_links: tuple[str, ...] = ()
    unsupported_geometries: tuple[str, ...] = ()
    collisions: tuple[SceneCollisionPair, ...] = ()

    @property
    def model_complete(self) -> bool:
        return (
            self.geometry_configured
            and not self.missing_links
            and not self.unsupported_geometries
        )


def _collision_spheres_at(
    kinematics: Kinematics,
    q,
) -> tuple[
    bool,
    tuple[str, ...],
    tuple[str, ...],
    list[CollisionSphere],
]:
    """Resolve a complete link collision model at one joint configuration."""
    chain = kinematics.chain
    link_names = [chain.base_link, *(joint.child for joint in chain.joints)]
    configured_links = {
        name for name, shapes in chain.link_collisions.items() if shapes
    }
    if not configured_links:
        return False, (), (), []

    missing_links = tuple(
        name for name in link_names if name not in configured_links
    )
    unsupported = tuple(
        f"{link_name}/{shape.name}:{shape.geometry_type}"
        for link_name, shapes in chain.link_collisions.items()
        for shape in shapes
        if shape.bounding_radius is None
    )
    if missing_links or unsupported:
        return True, missing_links, unsupported, []

    q = np.asarray(q, float)
    if not np.all(np.isfinite(q)):
        raise ValueError("joint configuration must contain only finite values")
    transforms = kinematics.link_transforms(q)
    spheres: list[CollisionSphere] = []
    for link_name in link_names:
        link_transform = transforms[link_name]
        for shape in chain.link_collisions.get(link_name, []):
            collision_transform = link_transform @ homogeneous(
                shape.origin_xyz, shape.origin_rpy
            )
            radius = shape.bounding_radius
            assert radius is not None
            local_center = np.asarray(shape.bounding_center, dtype=float)
            world_center = (
                collision_transform[:3, :3] @ local_center
                + collision_transform[:3, 3]
            )
            spheres.append(CollisionSphere(
                link_name=link_name,
                geometry_name=shape.name,
                center=world_center.copy(),
                radius_m=radius,
            ))
    return True, (), (), spheres


def inspect_self_collision(
    kinematics: Kinematics,
    q,
    *,
    margin_m: float = 0.0,
) -> SelfCollisionResult:
    """Inspect non-adjacent link pairs at one joint configuration.

    The configured URDF collision model must cover every link in the selected
    base-to-tool chain. Adjacent links are excluded because their collision
    volumes commonly overlap at their connecting joint. Unresolved meshes
    are unsupported; resolved meshes use vertex-derived enclosing spheres.
    """
    if not math.isfinite(margin_m) or margin_m < 0:
        raise ValueError("margin_m must be finite and non-negative")

    configured, missing, unsupported, spheres = _collision_spheres_at(
        kinematics, q
    )
    if not configured:
        return SelfCollisionResult(geometry_configured=False)
    if missing or unsupported:
        return SelfCollisionResult(
            geometry_configured=True,
            missing_links=missing,
            unsupported_geometries=unsupported,
        )

    adjacent = {
        frozenset((joint.parent, joint.child))
        for joint in kinematics.chain.joints
    }
    collisions: list[SelfCollisionPair] = []
    for index, first in enumerate(spheres):
        for second in spheres[index + 1:]:
            if first.link_name == second.link_name:
                continue
            if frozenset((first.link_name, second.link_name)) in adjacent:
                continue
            separation = float(np.linalg.norm(first.center - second.center))
            required = first.radius_m + second.radius_m + margin_m
            if separation <= required:
                collisions.append(SelfCollisionPair(
                    link_a=first.link_name,
                    geometry_a=first.geometry_name,
                    link_b=second.link_name,
                    geometry_b=second.geometry_name,
                    separation_m=separation,
                    required_separation_m=required,
                ))
    return SelfCollisionResult(
        geometry_configured=True,
        collisions=tuple(collisions),
    )


def inspect_scene_clearance(
    kinematics: Kinematics,
    q,
    objects,
    *,
    margin_m: float = 0.0,
) -> SceneClearanceResult:
    """Check link collision volumes against spherical scene obstacles.

    Each obstacle is a tuple of name, XYZ position in metres and radius in
    metres. Link primitives use conservative enclosing spheres, so this
    checks the physical link volume rather than joint-frame points. Resolved
    meshes use vertex-derived bounds; unresolved assets and incomplete models
    fail closed and are never silently skipped.
    """
    if not math.isfinite(margin_m) or margin_m < 0:
        raise ValueError("margin_m must be finite and non-negative")

    configured, missing, unsupported, spheres = _collision_spheres_at(
        kinematics, q
    )
    if not configured:
        return SceneClearanceResult(geometry_configured=False)
    if missing or unsupported:
        return SceneClearanceResult(
            geometry_configured=True,
            missing_links=missing,
            unsupported_geometries=unsupported,
        )

    validated_objects: list[tuple[str, np.ndarray, float]] = []
    for item in objects:
        try:
            name, position, radius = item
            center = np.asarray(position, dtype=float)
            radius_m = float(radius)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                "scene objects must be (name, finite xyz position, radius) tuples"
            ) from exc
        if not isinstance(name, str) or not name.strip():
            raise ValueError("scene object name must be a non-empty string")
        if center.shape != (3,) or not np.all(np.isfinite(center)):
            raise ValueError(
                f"scene object {name!r} position must contain three finite values"
            )
        if not math.isfinite(radius_m) or radius_m < 0:
            raise ValueError(
                f"scene object {name!r} radius must be finite and non-negative"
            )
        validated_objects.append((name, center, radius_m))

    collisions: list[SceneCollisionPair] = []
    for sphere in spheres:
        for object_name, center, object_radius in validated_objects:
            separation = float(np.linalg.norm(sphere.center - center))
            required = sphere.radius_m + object_radius + margin_m
            if separation <= required:
                collisions.append(SceneCollisionPair(
                    link_name=sphere.link_name,
                    geometry_name=sphere.geometry_name,
                    object_name=object_name,
                    separation_m=separation,
                    required_separation_m=required,
                ))
    return SceneClearanceResult(
        geometry_configured=True,
        collisions=tuple(collisions),
    )

def sampled_trajectory_waypoints(
    trajectory: JointTrajectory,
    *,
    max_interval_s: float = 0.02,
    max_samples: int = 50_000,
) -> list[tuple[float, np.ndarray]]:
    """Densify a piecewise-linear trajectory for continuous-path inspection."""
    if not math.isfinite(max_interval_s) or max_interval_s <= 0:
        raise ValueError("max_interval_s must be finite and positive")
    if (
        isinstance(max_samples, bool)
        or not isinstance(max_samples, int)
        or max_samples < 1
    ):
        raise ValueError("max_samples must be a positive integer")

    times = trajectory.times
    if len(times) == 1:
        return [(float(times[0]), trajectory.positions[0].copy())]

    required = 1
    segment_steps: list[int] = []
    for start, end in zip(times[:-1], times[1:]):
        steps = max(1, math.ceil(float(end - start) / max_interval_s))
        segment_steps.append(steps)
        required += steps
        if required > max_samples:
            raise ValueError(
                f"collision inspection requires more than {max_samples} samples"
            )

    samples: list[tuple[float, np.ndarray]] = [
        (float(times[0]), trajectory.positions[0].copy())
    ]
    for index, steps in enumerate(segment_steps):
        start = float(times[index])
        end = float(times[index + 1])
        for step in range(1, steps + 1):
            timestamp = start + (end - start) * (step / steps)
            samples.append((timestamp, trajectory.sample(timestamp)))
    return samples
