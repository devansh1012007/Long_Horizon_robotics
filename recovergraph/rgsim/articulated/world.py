"""A small articulated MuJoCo world driven by a RobotProfile + URDF.

This is separate from rgsim.MuJoCoWorld. That class is the frozen mocap-hand
research backend used by formal results. This module provides joint-space
simulation and animation frames for platform Milestone 1.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from rg_robot.kinematics.urdf import load_chain
from rg_robot.profiles.robot_profile import RobotProfile

from .mjcf import ArticulatedModelError, generate_articulated_mjcf


class ArticulatedSimulationError(RuntimeError):
    """MuJoCo could not construct or operate the articulated model."""


class ArticulatedRobotWorld:
    """Profile-ordered articulated robot model with bounded joint control.

    This class is intentionally independent of the long-horizon episode
    runner. It does not replace the research mocap backend or the runtime
    safety supervisor. Returned frames always identify themselves as a
    MuJoCo simulation.
    """

    environment = "mujoco_simulation"

    def __init__(
        self,
        profile: RobotProfile,
        urdf_path: str | Path,
        *,
        initial_positions: dict[str, float] | None = None,
        timestep: float = 0.002,
        link_radius: float = 0.018,
        base_position=(0.0, 0.0, 0.05),
    ):
        try:
            import mujoco
        except ImportError as exc:
            raise ArticulatedSimulationError(
                "MuJoCo is required for articulated simulation; install "
                "mujoco or the recovergraph simulation extra"
            ) from exc

        self.profile = profile
        self.urdf_path = Path(urdf_path).expanduser().resolve()
        try:
            profile.validate()
            self.chain = load_chain(
                self.urdf_path,
                profile.kinematics.base_frame,
                profile.kinematics.tool_frame,
            )
            self.mjcf = generate_articulated_mjcf(
                profile,
                self.urdf_path,
                timestep=timestep,
                link_radius=link_radius,
                base_position=base_position,
            )
            self.model = mujoco.MjModel.from_xml_string(self.mjcf)
            self.data = mujoco.MjData(self.model)
        except Exception as exc:
            if isinstance(exc, ArticulatedModelError):
                raise
            raise ArticulatedSimulationError(
                f"failed to construct articulated MuJoCo world: {exc}"
            ) from exc

        self._mujoco = mujoco
        self.joint_order = tuple(profile.joint_order)
        self._limits = {
            actuator.joint: (
                float(actuator.min_position),
                float(actuator.max_position),
            )
            for actuator in profile.actuators
        }
        self._joint_qpos: dict[str, int] = {}
        self._joint_dof: dict[str, int] = {}
        self._position_actuators: dict[str, int] = {}

        for name in self.joint_order:
            joint_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, name
            )
            if joint_id < 0:
                raise ArticulatedSimulationError(
                    f"compiled MJCF is missing joint {name!r}"
                )
            self._joint_qpos[name] = int(self.model.jnt_qposadr[joint_id])
            self._joint_dof[name] = int(self.model.jnt_dofadr[joint_id])
            actuator_id = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_ACTUATOR,
                "position_" + name,
            )
            if actuator_id < 0:
                raise ArticulatedSimulationError(
                    f"compiled MJCF is missing position actuator for {name!r}"
                )
            self._position_actuators[name] = int(actuator_id)

        self._link_names = [profile.kinematics.base_frame] + [
            joint.child for joint in self.chain.joints
        ]
        self._site_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "tool_site"
        )
        if self._site_id < 0:
            raise ArticulatedSimulationError(
                "compiled MJCF is missing tool_site"
            )

        defaults = {
            name: min(max(0.0, low), high)
            for name, (low, high) in self._limits.items()
        }
        self.set_joint_positions(
            defaults if initial_positions is None else initial_positions
        )

    @classmethod
    def from_profile_file(
        cls,
        profile_path: str | Path,
        **kwargs,
    ) -> "ArticulatedRobotWorld":
        """Load a YAML profile and resolve its URDF path relative to that file."""
        path = Path(profile_path).expanduser().resolve()
        profile = RobotProfile.from_yaml(path)
        model_path = Path(profile.kinematics.model_path or "")
        if not model_path.is_absolute():
            model_path = path.parent / model_path
        if not model_path.is_file():
            raise ArticulatedModelError(
                f"URDF model_path from profile does not exist: {model_path}"
            )
        return cls(profile, model_path, **kwargs)

    def _normalise_targets(self, targets: dict[str, float]) -> dict[str, float]:
        if not isinstance(targets, dict):
            raise ValueError(
                "joint targets must be a mapping keyed by profile joint names"
            )
        expected = set(self.joint_order)
        provided = set(targets)
        if provided != expected:
            raise ValueError(
                "joint target keys must exactly match profile joint_order; "
                f"missing={sorted(expected - provided)}, "
                f"unknown={sorted(provided - expected)}"
            )
        values: dict[str, float] = {}
        for name in self.joint_order:
            value = float(targets[name])
            low, high = self._limits[name]
            if not math.isfinite(value):
                raise ValueError(f"target for {name!r} must be finite")
            if value < low or value > high:
                raise ValueError(
                    f"target for {name!r}={value} is outside [{low}, {high}]"
                )
            values[name] = value
        return values

    def joint_positions(self) -> dict[str, float]:
        """Return current simulated positions in profile joint order."""
        return {
            name: float(self.data.qpos[self._joint_qpos[name]])
            for name in self.joint_order
        }

    def joint_velocities(self) -> dict[str, float]:
        """Return current simulated velocities in profile joint order."""
        return {
            name: float(self.data.qvel[self._joint_dof[name]])
            for name in self.joint_order
        }

    def set_joint_positions(self, targets: dict[str, float]) -> None:
        """Set a simulated state for reset, replay or deterministic animation."""
        values = self._normalise_targets(targets)
        for name in self.joint_order:
            self.data.qpos[self._joint_qpos[name]] = values[name]
            self.data.qvel[self._joint_dof[name]] = 0.0
            self.data.ctrl[self._position_actuators[name]] = values[name]
        self._mujoco.mj_forward(self.model, self.data)

    def step(self, steps: int = 1) -> dict:
        """Advance physics by a non-negative integer number of MuJoCo steps."""
        if isinstance(steps, bool) or not isinstance(steps, int) or steps < 0:
            raise ValueError("steps must be a non-negative integer")
        for _ in range(steps):
            self._mujoco.mj_step(self.model, self.data)
        return self.frame()

    def move_to_joint_positions(
        self,
        targets: dict[str, float],
        duration_s: float = 0.5,
    ) -> dict:
        """Track a bounded joint target through MuJoCo position actuators."""
        values = self._normalise_targets(targets)
        duration_s = float(duration_s)
        if not math.isfinite(duration_s) or duration_s <= 0:
            raise ValueError("duration_s must be finite and positive")
        for name in self.joint_order:
            self.data.ctrl[self._position_actuators[name]] = values[name]
        n_steps = max(1, int(math.ceil(duration_s / self.model.opt.timestep)))
        return self.step(n_steps)

    def frame(self) -> dict:
        """Return a renderer-neutral animation frame with explicit provenance."""
        links: dict[str, dict] = {}
        for name in self._link_names:
            body_id = self._mujoco.mj_name2id(
                self.model, self._mujoco.mjtObj.mjOBJ_BODY, name
            )
            if body_id < 0:
                continue
            links[name] = {
                "position_m": [
                    float(value) for value in self.data.xpos[body_id]
                ],
                "quaternion_wxyz": [
                    float(value) for value in self.data.xquat[body_id]
                ],
            }

        rotation = self.data.site_xmat[self._site_id].reshape(3, 3)
        tool_pose = np.eye(4)
        tool_pose[:3, :3] = rotation
        tool_pose[:3, 3] = self.data.site_xpos[self._site_id]
        return {
            "environment": self.environment,
            "robot_id": self.profile.robot.id,
            "profile_version": self.profile.version,
            "joint_order": list(self.joint_order),
            "joint_positions_rad": self.joint_positions(),
            "joint_velocities_rad_s": self.joint_velocities(),
            "links": links,
            "tool_pose_matrix": tool_pose.tolist(),
            "simulation_time_s": float(self.data.time),
        }
