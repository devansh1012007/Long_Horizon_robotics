"""Conservative self-collision checks for URDF link collision primitives.

URDF spheres, cylinders and boxes are represented by enclosing spheres. This
is deliberately conservative: it may reject a safe path, but it must not
claim that an unsupported mesh or incomplete model was checked.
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


def inspect_self_collision(
    kinematics: Kinematics,
    q,
    *,
    margin_m: float = 0.0,
) -> SelfCollisionResult:
    """Inspect non-adjacent link pairs at one joint configuration.

    The configured URDF collision model must cover every link in the selected
    base-to-tool chain. Adjacent links are excluded because their collision
    volumes commonly overlap at their connecting joint. Meshes are reported
    as unsupported rather than approximated from their scale metadata.
    """
    if not math.isfinite(margin_m) or margin_m < 0:
        raise ValueError("margin_m must be finite and non-negative")

    chain = kinematics.chain
    link_names = [chain.base_link, *(joint.child for joint in chain.joints)]
    configured_links = {
        name for name, shapes in chain.link_collisions.items() if shapes
    }
    if not configured_links:
        return SelfCollisionResult(geometry_configured=False)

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
        return SelfCollisionResult(
            geometry_configured=True,
            missing_links=missing_links,
            unsupported_geometries=unsupported,
        )

    transforms = kinematics.link_transforms(q)
    spheres: list[CollisionSphere] = []
    for link_name in link_names:
        link_transform = transforms[link_name]
        for shape in chain.link_collisions.get(link_name, []):
            collision_transform = link_transform @ homogeneous(
                shape.origin_xyz, shape.origin_rpy
            )
            radius = shape.bounding_radius
            # The completeness check above guarantees a supported primitive.
            assert radius is not None
            spheres.append(CollisionSphere(
                link_name=link_name,
                geometry_name=shape.name,
                center=collision_transform[:3, 3].copy(),
                radius_m=radius,
            ))

    adjacent = {
        frozenset((joint.parent, joint.child))
        for joint in chain.joints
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
