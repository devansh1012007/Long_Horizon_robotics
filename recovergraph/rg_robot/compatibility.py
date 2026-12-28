"""Profile and adapter compatibility reports (platform spec §4.3, §17)."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

from .interfaces.robot_adapter import RobotCapabilities
from .kinematics.urdf import UrdfChain, UrdfError, load_chain
from .profiles.robot_profile import RobotProfile, RobotProfileError


@dataclass
class CompatibilityIssue:
    code: str
    message: str
    severity: str = "blocker"

    def to_dict(self) -> dict:
        return {"code": self.code, "message": self.message, "severity": self.severity}


@dataclass
class RobotCompatibilityReport:
    robot_id: str
    adapter_key: str
    environment: str
    status: str
    motion_ready: bool
    gripper_ready: bool
    features: dict[str, bool] = field(default_factory=dict)
    checks: list[CompatibilityIssue] = field(default_factory=list)

    @property
    def blockers(self) -> list[CompatibilityIssue]:
        return [check for check in self.checks if check.severity == "blocker"]

    @property
    def warnings(self) -> list[CompatibilityIssue]:
        return [check for check in self.checks if check.severity == "warning"]

    def to_dict(self) -> dict:
        return {
            "robot_id": self.robot_id,
            "adapter_key": self.adapter_key,
            "environment": self.environment,
            "status": self.status,
            "motion_ready": self.motion_ready,
            "gripper_ready": self.gripper_ready,
            "features": dict(self.features),
            "blockers": [issue.to_dict() for issue in self.blockers],
            "warnings": [issue.to_dict() for issue in self.warnings],
            "checks": [issue.to_dict() for issue in self.checks],
        }


def build_compatibility_report(
    profile: RobotProfile,
    capabilities: RobotCapabilities | None = None,
    *,
    environment: str = "hardware",
    model_path_base: str | Path | None = None,
    validated_chain: UrdfChain | None = None,
) -> RobotCompatibilityReport:
    """Assess a profile against a connected adapter and its kinematic model.

    A profile can be valid without a connected adapter. In that case the
    report remains unverified and motion_ready is false.
    """
    checks: list[CompatibilityIssue] = []

    def add(code: str, message: str, severity: str = "blocker") -> None:
        checks.append(CompatibilityIssue(code, message, severity))

    profile_valid = True
    try:
        profile.validate()
    except (RobotProfileError, TypeError, ValueError) as exc:
        profile_valid = False
        add("profile_invalid", str(exc))

    adapter_key = (
        profile.robot.adapter
        if isinstance(profile.robot.adapter, str)
        else ""
    )
    allowed_environments = {
        "kinematic_sim": {"kinematic_simulation"},
        "esp32_servo": {"hardware", "esp32_protocol_simulation"},
        "ros2": {"hardware"},
        "vendor_sdk": {"hardware"},
    }.get(adapter_key, {"hardware"})
    if not adapter_key:
        add(
            "environment_mismatch",
            "adapter identity is invalid; environment compatibility cannot be established",
        )
    elif (
        not isinstance(environment, str)
        or environment not in allowed_environments
    ):
        add(
            "environment_mismatch",
            f"environment {environment!r} is not valid for adapter "
            f"{adapter_key!r}; expected one of "
            f"{sorted(allowed_environments)}",
        )

    model_ready = False
    if profile.kinematics.model_type == "urdf":
        try:
            chain = validated_chain
            if chain is None:
                raw_path = profile.kinematics.model_path
                if not raw_path:
                    raise UrdfError("profile has no URDF model_path")
                model_path = Path(raw_path).expanduser()
                if not model_path.is_absolute() and model_path_base is not None:
                    model_path = Path(model_path_base).expanduser() / model_path
                chain = load_chain(
                    model_path,
                    profile.kinematics.base_frame,
                    profile.kinematics.tool_frame,
                )
            if chain.base_link != profile.kinematics.base_frame or chain.tool_link != profile.kinematics.tool_frame:
                add(
                    "urdf_frame_mismatch",
                    "validated kinematic chain uses different base/tool frames than the profile",
                )
            elif chain.joint_names != profile.joint_order:
                add(
                    "urdf_joint_order_mismatch",
                    "URDF base-to-tool joint order does not exactly match profile joint_order",
                )
            else:
                model_ready = True
                actuator_by_joint = {
                    actuator.joint: actuator for actuator in profile.actuators
                }
                for joint in chain.movable_joints:
                    actuator = actuator_by_joint[joint.name]
                    if joint.type == "revolute":
                        if joint.lower is None or joint.upper is None:
                            add(
                                "urdf_joint_limits_missing",
                                f"revolute joint {joint.name!r} has no position limits",
                            )
                        elif (
                            actuator.min_position < joint.lower - 1e-9
                            or actuator.max_position > joint.upper + 1e-9
                        ):
                            add(
                                "profile_exceeds_urdf_limits",
                                f"profile limits for {joint.name!r} exceed its URDF limits",
                            )
                    if joint.max_velocity is not None:
                        configured_velocity = (
                            actuator.max_velocity
                            if actuator.max_velocity is not None
                            else profile.safety.max_joint_velocity
                        )
                        if configured_velocity is None:
                            add(
                                "joint_velocity_limit_missing",
                                f"no profile velocity limit is configured for {joint.name!r}",
                            )
                        elif (
                            not math.isfinite(float(configured_velocity))
                            or configured_velocity > joint.max_velocity + 1e-9
                        ):
                            add(
                                "profile_exceeds_urdf_velocity",
                                f"profile velocity limit for {joint.name!r} exceeds its URDF limit",
                            )
        except (OSError, UrdfError, ValueError, KeyError) as exc:
            add("urdf_unavailable_or_invalid", f"URDF compatibility check failed: {exc}")
    elif profile.kinematics.model_type == "analytic":
        add(
            "analytic_model_not_inspected",
            "analytic kinematics are declared but no analytic-chain compatibility plugin is registered",
            "warning",
        )
    else:
        add(
            "kinematics_model_missing",
            "physical manipulation requires a validated URDF or analytic kinematic model",
        )

    capabilities_valid = capabilities is not None
    if capabilities is None:
        add(
            "adapter_capabilities_unverified",
            "adapter is not connected; controller and device capabilities have not been verified",
            "warning",
        )
    else:
        if not capabilities.device_id.strip() or not capabilities.adapter.strip():
            add("capability_identity_missing", "adapter capability identity is incomplete")
            capabilities_valid = False
        expected_adapter = profile.robot.adapter
        adapter_matches = (
            capabilities.adapter == expected_adapter
            if expected_adapter != "vendor_sdk"
            else capabilities.adapter == "vendor_sdk" or capabilities.adapter.startswith("vendor:")
        )
        if not adapter_matches:
            add(
                "adapter_key_mismatch",
                f"profile requests adapter {expected_adapter!r} but connected adapter reports {capabilities.adapter!r}",
            )
            capabilities_valid = False
        if capabilities.actuator_count != len(profile.joint_order):
            add(
                "actuator_count_mismatch",
                f"adapter reports {capabilities.actuator_count} actuators; profile defines {len(profile.joint_order)} joints",
            )
            capabilities_valid = False
        if not capabilities.joint_control:
            add("joint_control_unavailable", "adapter does not declare joint_control")
        if not capabilities.joint_feedback:
            add(
                "joint_feedback_unavailable",
                "adapter does not declare measured joint feedback",
                "blocker" if environment == "hardware" else "warning",
            )
        if environment == "hardware" and not capabilities.emergency_stop_input:
            add(
                "physical_estop_input_unavailable",
                "hardware adapter has no fresh, validated emergency-stop input",
            )
        if capabilities.gripper and profile.gripper is None:
            add(
                "gripper_profile_missing",
                "adapter declares gripper capability but profile has no gripper limits",
            )
            capabilities_valid = False
        if profile.gripper is not None and not capabilities.gripper:
            add(
                "gripper_unavailable",
                "profile defines a gripper but adapter does not declare gripper support",
                "warning",
            )
        if profile.robot.adapter == "ros2" and capabilities.adapter != "ros2":
            add(
                "adapter_key_mismatch",
                f"profile requests ros2 but device reports adapter {capabilities.adapter!r}",
            )
        if profile.robot.adapter == "vendor_sdk" and not (
            capabilities.adapter == "vendor_sdk"
            or capabilities.adapter.startswith("vendor:")
        ):
            add(
                "adapter_key_mismatch",
                f"profile requests vendor_sdk but device reports adapter {capabilities.adapter!r}",
            )

    features = {
        "joint_control": bool(capabilities and capabilities.joint_control),
        "joint_feedback": bool(capabilities and capabilities.joint_feedback),
        "cartesian_control": bool(capabilities and capabilities.cartesian_control),
        "velocity_control": bool(capabilities and capabilities.velocity_control),
        "trajectory_buffering": bool(capabilities and capabilities.trajectory_buffering),
        "gripper": bool(capabilities and capabilities.gripper and profile.gripper is not None),
        "emergency_stop_input": bool(capabilities and capabilities.emergency_stop_input),
        "kinematics": model_ready,
    }
    blockers = [issue for issue in checks if issue.severity == "blocker"]
    warnings = [issue for issue in checks if issue.severity == "warning"]
    motion_ready = bool(
        profile_valid
        and capabilities is not None
        and capabilities_valid
        and capabilities.joint_control
        and (capabilities.joint_feedback or environment != "hardware")
        and (capabilities.emergency_stop_input or environment != "hardware")
        and model_ready
        and not blockers
    )
    gripper_ready = bool(motion_ready and features["gripper"])
    if blockers:
        status = "blocked"
    elif capabilities is None:
        status = "unverified"
    elif warnings:
        status = "limited"
    else:
        status = "ready"
    return RobotCompatibilityReport(
        robot_id=profile.robot.id,
        adapter_key=profile.robot.adapter,
        environment=environment,
        status=status,
        motion_ready=motion_ready,
        gripper_ready=gripper_ready,
        features=features,
        checks=checks,
    )
