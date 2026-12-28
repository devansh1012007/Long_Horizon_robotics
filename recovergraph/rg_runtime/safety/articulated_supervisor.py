"""Independent articulated safety supervisor (platform spec §8).

Safety is independent of the task optimizer (§8): the recovery engine may
choose among safe actions but can never negotiate away a constraint. The
executor must request explicit approval for every trajectory; only an
accepted trajectory may proceed to the adapter (§8.3). Rejections are
visible in Robot Studio and persisted in the execution record.

Checks implemented in the articulated runtime: finite values, joint
position/velocity limits, workspace bounds, object/table clearance, stale
perception, calibration version, hardware fault state and sampled link-level
self-collision. Collision checks use conservative enclosing spheres for
URDF sphere, cylinder and box primitives. Missing, partial or unsupported
(mesh) geometry blocks motion by default; an explicit diagnostics-only
compatibility option retains a visible ``not_evaluated`` verdict.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np
from rg_motion.validation import validate_trajectory
from rg_robot.kinematics.collision import (
    inspect_scene_clearance,
    inspect_self_collision,
    sampled_trajectory_waypoints,
)
from rg_robot.kinematics.kinematics import Kinematics
from rg_robot.profiles.robot_profile import RobotProfile
from rg_robot.trajectory.joint_trajectory import JointTrajectory


@dataclass
class SceneSnapshot:
    """Perception-side scene state the supervisor checks against."""

    objects: list = field(default_factory=list)   # [(name, pos(3,), radius)]
    last_observation: float = 0.0                # timestamp, seconds
    calibration_version: int = 0
    held: str | None = None                       # object in gripper (§6.8)


@dataclass
class ArticulatedSafetyVerdict:
    """Verdict in the §8.3 wire shape."""

    accepted: bool
    reason: str | None = None
    violations: list = field(default_factory=list)
    checked_profile_version: int = 0
    checked_calibration_version: int = 0
    checked_at: float = 0.0

    def to_dict(self) -> dict:
        return {
            "accepted": self.accepted,
            "reason": self.reason,
            "violations": [dict(v) if not isinstance(v, dict) else v
                           for v in self.violations],
            "checked_profile_version": self.checked_profile_version,
            "checked_calibration_version": self.checked_calibration_version,
            "checked_at": self.checked_at,
        }


class ArticulatedSafetySupervisor:
    """Composes motion-level validation with runtime checks (§8.2-8.3).

    Runs in the local runtime, separate from the task executor. It is not
    a recovery agent: it cannot trade a violation for a lower-cost plan.
    """

    def __init__(self, profile: RobotProfile,
                 kinematics: Kinematics | None = None,
                 perception_max_age_s: float = 0.5,
                 clearance_margin_m: float = 0.05,
                 table_z: float = 0.0,
                 max_condition_number: float = 50.0,
                 require_collision_geometry: bool = True):
        if not isinstance(require_collision_geometry, bool):
            raise ValueError("require_collision_geometry must be a boolean")
        self.profile = profile
        self.kinematics = kinematics or self._try_load_model(profile)
        self.perception_max_age_s = perception_max_age_s
        self.clearance_margin_m = clearance_margin_m
        self.table_z = table_z
        self.max_condition_number = max_condition_number
        self.require_collision_geometry = require_collision_geometry

    @staticmethod
    def _try_load_model(profile: RobotProfile) -> Kinematics | None:
        """Lazy-load the profile's URDF when present; fail-closed
        (workspace unverifiable) when it is missing (§8.2)."""
        if profile.kinematics.model_type != "urdf" or \
                not profile.kinematics.model_path:
            return None
        import os
        if not os.path.exists(profile.kinematics.model_path):
            return None
        from rg_robot.kinematics.urdf import UrdfError, load_chain
        try:
            chain = load_chain(profile.kinematics.model_path,
                               profile.kinematics.base_frame,
                               profile.kinematics.tool_frame)
            return Kinematics(chain)
        except (OSError, UrdfError, ValueError, KeyError):
            return None

    # -- review -------------------------------------------------------------------- #
    def review_trajectory(self, trajectory: JointTrajectory,
                          scene: SceneSnapshot | None = None,
                          now: float | None = None,
                          hardware_fault: bool = False,
                          ) -> ArticulatedSafetyVerdict:
        """Approve or reject one planned trajectory. Safety inspection
        covers the complete path, not only its endpoint (§8.2)."""
        now = time.time() if now is None else now
        verdict = ArticulatedSafetyVerdict(
            accepted=False,
            checked_profile_version=self.profile.version,
            checked_calibration_version=self.profile.calibration_version,
            checked_at=now)
        violations: list[dict] = []

        if hardware_fault:
            verdict.reason = "hardware_fault_state"
            verdict.violations.append(
                {"check": "hardware_fault_state",
                 "detail": "device reports a fault; motion rejected"})
            return verdict

        # Motion-level checks (finite / joint limits / velocity / workspace).
        hard = [v for v in validate_trajectory(self.profile, trajectory,
                                                self.kinematics)
                if v.check != "model_unavailable"]
        soft = [v for v in validate_trajectory(self.profile, trajectory,
                                               self.kinematics)
                if v.check == "model_unavailable"]
        violations.extend(v.to_dict() for v in hard)
        if any(v["check"] in ("joint_limit_violation", "non_finite_value",
                              "joint_order_mismatch",
                              "velocity_limit_violation") for v in violations):
            verdict.reason = violations[0]["check"]
            verdict.violations = violations
            return verdict

        # Scene checks (§8.2: stale or uncertain perception).
        if scene is not None:
            age = now - scene.last_observation
            if age > self.perception_max_age_s:
                violations.append({
                    "check": "stale_perception",
                    "detail": f"observation age {age:.3f} s exceeds "
                              f"{self.perception_max_age_s:.3f} s"})
            if scene.calibration_version != \
                    self.profile.calibration_version:
                violations.append({
                    "check": "calibration_version_mismatch",
                    "detail": f"scene calibration v{scene.calibration_version}"
                              f" != profile v{self.profile.calibration_version}"
                              f" — recalibrate or retire the scene (§5.3)"})

        trajectory_samples: list[tuple[float, np.ndarray]] = []
        if self.kinematics is not None:
            try:
                trajectory_samples = sampled_trajectory_waypoints(trajectory)
            except ValueError as exc:
                violations.append({
                    "check": "trajectory_sampling_limit",
                    "detail": str(exc),
                })
                verdict.reason = "trajectory_sampling_limit"
                verdict.violations = violations
                return verdict

        # Scene clearance uses each link's URDF collision volume, not
        # only its joint-frame origin. The held object is attached to the tool
        # and is excluded from the external-obstacle list (§6.8).
        if self.kinematics is not None and scene is not None:
            try:
                scene_items = list(scene.objects)
                if any(
                    not isinstance(item, (tuple, list)) or len(item) != 3
                    for item in scene_items
                ):
                    raise ValueError(
                        "scene objects must be (name, position, radius) tuples"
                    )
                if scene.held is not None and (
                    not isinstance(scene.held, str) or not scene.held.strip()
                ):
                    raise ValueError(
                        "held object name must be a non-empty string or None"
                    )
                obstacles = [
                    item for item in scene_items
                    if scene.held is None or item[0] != scene.held
                ]
            except (TypeError, ValueError) as exc:
                violations.append({
                    "check": "invalid_scene_collision_geometry",
                    "detail": str(exc),
                })
                obstacles = []
            if obstacles:
                for sample_time, positions in trajectory_samples:
                    try:
                        result = inspect_scene_clearance(
                            self.kinematics,
                            positions,
                            obstacles,
                            margin_m=self.clearance_margin_m,
                        )
                    except ValueError as exc:
                        violations.append({
                            "check": "invalid_scene_collision_geometry",
                            "detail": str(exc),
                            "sample_t": float(sample_time),
                        })
                        break
                    if not result.geometry_configured:
                        violations.append({
                            "check": "scene_collision_geometry_unavailable",
                            "detail": (
                                "URDF has no link collision geometry; "
                                "scene clearance cannot be evaluated"
                            ),
                            "sample_t": float(sample_time),
                        })
                        break
                    if not result.model_complete:
                        violations.append({
                            "check": "scene_collision_geometry_incomplete",
                            "detail": (
                                f"missing links={list(result.missing_links)}; "
                                f"unsupported geometries="
                                f"{list(result.unsupported_geometries)}"
                            ),
                            "sample_t": float(sample_time),
                        })
                        break
                    if result.collisions:
                        pair = result.collisions[0]
                        violations.append({
                            "check": "object_clearance",
                            "detail": (
                                f"link {pair.link_name} ({pair.geometry_name}) "
                                f"within {pair.separation_m:.3f} m of "
                                f"{pair.object_name}; "
                                f"required separation is "
                                f"{pair.required_separation_m:.3f} m at "
                                f"t={sample_time:.2f}"
                            ),
                            "link": pair.link_name,
                            "object": pair.object_name,
                            "sample_t": float(sample_time),
                        })
                        break

        # Table clearance: every link must stay above the table plane.
        if self.kinematics is not None:
            for t, q in trajectory_samples:
                for joint_name, pos in self.kinematics.link_positions(q).items():
                    if float(pos[2]) < self.table_z - 0.005:
                        violations.append({
                            "check": "table_clearance",
                            "detail": f"link {joint_name} below table at "
                                      f"t={t:.2f}",
                            "joint": joint_name, "sample_t": float(t)})

        # Self-collision is checked only when every chain link has supported
        # collision geometry. An entirely unmodelled profile remains explicit
        # not_evaluated for backwards compatibility; a partial/mesh model
        # blocks motion instead of implying that unchecked links are safe.
        if self.kinematics is None:
            violations.extend(v.to_dict() for v in soft)   # fail-closed
            violations.append({
                "check": "self_collision",
                "detail": "not_evaluated: no kinematic/collision model "
                          "available for this profile (§8.2)"})
        else:
            model = inspect_self_collision(
                self.kinematics,
                trajectory_samples[0][1],
                margin_m=self.clearance_margin_m,
            )
            if not model.geometry_configured:
                if self.require_collision_geometry:
                    violations.append({
                        "check": "self_collision_geometry_unavailable",
                        "detail": (
                            "URDF has no link collision geometry; motion is "
                            "blocked because self-collision cannot be evaluated"
                        ),
                    })
                else:
                    violations.append({
                        "check": "self_collision",
                        "detail": "not_evaluated: URDF has no link collision "
                                  "geometry (§8.2)",
                    })
            elif not model.model_complete:
                violations.append({
                    "check": "self_collision_geometry_incomplete",
                    "detail": (
                        f"missing link geometry={list(model.missing_links)}; "
                        f"unsupported geometry={list(model.unsupported_geometries)}"
                    ),
                })
            else:
                for sample_time, positions in trajectory_samples:
                    result = inspect_self_collision(
                        self.kinematics,
                        positions,
                        margin_m=self.clearance_margin_m,
                    )
                    if result.collisions:
                        pair = result.collisions[0]
                        violations.append({
                            "check": "self_collision",
                            "detail": (
                                f"link {pair.link_a} ({pair.geometry_a}) "
                                f"overlaps link {pair.link_b} ({pair.geometry_b}) "
                                f"at t={sample_time:.3f}s: separation "
                                f"{pair.separation_m:.4f} m is below "
                                f"{pair.required_separation_m:.4f} m"
                            ),
                            "link_a": pair.link_a,
                            "link_b": pair.link_b,
                            "sample_t": sample_time,
                        })
                        break
            violations.extend(v.to_dict() for v in soft)

        verdict.violations = violations
        blocking = [v for v in violations
                    if not (v["check"] == "self_collision"
                            and "not_evaluated" in str(v.get("detail", "")))]
        if blocking:
            verdict.reason = blocking[0]["check"]
            return verdict
        verdict.accepted = True
        verdict.reason = "ok"
        return verdict
