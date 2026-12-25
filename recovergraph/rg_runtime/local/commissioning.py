"""Fail-closed hardware commissioning record validation.

A commissioning file is an operator-maintained checklist, not a safety
certificate. It binds the approval to one exact robot profile version and
calibration revision. Physical motion is blocked when the record is absent,
stale, incomplete or inconsistent.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

import yaml

from rg_robot.profiles.robot_profile import RobotProfile


REQUIRED_COMMISSIONING_CHECKS = (
    "mechanical_mount_secure",
    "power_interlock_verified",
    "actuator_mapping_verified",
    "joint_zeroes_verified",
    "joint_limits_verified",
    "stop_behavior_verified",
    "physical_estop_verified",
    "workspace_limits_verified",
    "operator_supervision_available",
)


class CommissioningValidationError(ValueError):
    """Hardware commissioning data cannot authorize the requested motion."""


def _parse_time(value, field_name: str) -> datetime:
    if not isinstance(value, str) or not value.strip():
        raise CommissioningValidationError(
            f"{field_name} must be an ISO-8601 timestamp")
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError as exc:
        raise CommissioningValidationError(
            f"{field_name} is not a valid ISO-8601 timestamp") from exc
    if parsed.tzinfo is None:
        raise CommissioningValidationError(
            f"{field_name} must include a timezone")
    return parsed.astimezone(timezone.utc)


@dataclass(frozen=True)
class CommissioningRecord:
    robot_id: str
    profile_version: int
    calibration_version: int
    commissioned: bool
    approved_by: str
    approved_at: datetime | None
    expires_at: datetime | None
    checks: dict[str, bool]
    initial_joint_positions_rad: dict[str, float]
    camera_feed_verified: bool = False
    camera_calibration_verified: bool = False

    @classmethod
    def from_dict(cls, data: dict) -> "CommissioningRecord":
        if not isinstance(data, dict):
            raise CommissioningValidationError(
                "commissioning document must be a YAML mapping")
        robot_id = data.get("robot_id")
        if not isinstance(robot_id, str) or not robot_id.strip():
            raise CommissioningValidationError("robot_id is required")
        checks = data.get("checks", {})
        positions = data.get("initial_joint_positions_rad", {})
        if not isinstance(checks, dict) or not isinstance(positions, dict):
            raise CommissioningValidationError(
                "checks and initial_joint_positions_rad must be mappings")
        parsed_checks = {
            str(key): value for key, value in checks.items()
            if isinstance(key, str) and isinstance(value, bool)
        }
        if len(parsed_checks) != len(checks):
            raise CommissioningValidationError(
                "every commissioning check must have a boolean value")
        parsed_positions: dict[str, float] = {}
        for name, value in positions.items():
            if not isinstance(name, str) or not name:
                raise CommissioningValidationError(
                    "initial joint position keys must be non-empty strings")
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise CommissioningValidationError(
                    f"initial position for {name!r} must be numeric")
            numeric = float(value)
            if not math.isfinite(numeric):
                raise CommissioningValidationError(
                    f"initial position for {name!r} must be finite")
            parsed_positions[name] = numeric

        approved_at = (None if data.get("approved_at") in (None, "")
                       else _parse_time(data["approved_at"], "approved_at"))
        expires_at = (None if data.get("expires_at") in (None, "")
                      else _parse_time(data["expires_at"], "expires_at"))
        return cls(
            robot_id=robot_id,
            profile_version=int(data.get("profile_version", -1)),
            calibration_version=int(data.get("calibration_version", -1)),
            commissioned=data.get("commissioned") is True,
            approved_by=str(data.get("approved_by", "")).strip(),
            approved_at=approved_at,
            expires_at=expires_at,
            checks=parsed_checks,
            initial_joint_positions_rad=parsed_positions,
            camera_feed_verified=data.get("camera_feed_verified") is True,
            camera_calibration_verified=(
                data.get("camera_calibration_verified") is True),
        )

    @classmethod
    def from_yaml(cls, path: str | Path) -> "CommissioningRecord":
        source = Path(path).expanduser()
        try:
            with source.open("r", encoding="utf-8") as handle:
                data = yaml.safe_load(handle)
        except OSError as exc:
            raise CommissioningValidationError(
                f"cannot read commissioning file {source}: {exc}") from exc
        except yaml.YAMLError as exc:
            raise CommissioningValidationError(
                f"invalid commissioning YAML: {exc}") from exc
        return cls.from_dict(data)

    def validate(
        self,
        profile: RobotProfile,
        *,
        emergency_stop_input: bool,
        now: datetime | None = None,
    ) -> list[str]:
        """Return blockers; an empty list means the record matches the profile.

        This validation is intentionally separate from connect/discovery:
        status inspection is allowed before commissioning, but motion is not.
        """
        now = (now or datetime.now(timezone.utc)).astimezone(timezone.utc)
        errors: list[str] = []
        if not self.commissioned:
            errors.append("commissioning record is not approved")
        if self.robot_id != profile.robot.id:
            errors.append("commissioned robot_id does not match the loaded profile")
        if self.profile_version != profile.version:
            errors.append("commissioning profile_version is stale")
        if self.calibration_version != profile.calibration_version:
            errors.append("commissioning calibration_version is stale")
        if not self.approved_by:
            errors.append("approved_by is required")
        if self.approved_at is None:
            errors.append("approved_at is required")
        elif self.approved_at > now:
            errors.append("approved_at is in the future")
        if self.expires_at is not None and self.expires_at <= now:
            errors.append("commissioning record has expired")

        for check in REQUIRED_COMMISSIONING_CHECKS:
            if self.checks.get(check) is not True:
                errors.append(f"commissioning check is incomplete: {check}")
        if not emergency_stop_input:
            errors.append(
                "firmware does not report a validated physical emergency-stop input")
        if profile.safety.require_camera and not self.camera_feed_verified:
            errors.append("profile requires a verified camera feed")
        if profile.safety.require_calibration and not self.camera_calibration_verified:
            errors.append("profile requires a verified camera calibration")

        expected_joints = set(profile.joint_order)
        supplied_joints = set(self.initial_joint_positions_rad)
        if supplied_joints != expected_joints:
            errors.append(
                "initial joint positions must name exactly the profile joints")
        else:
            for actuator in profile.actuators:
                value = self.initial_joint_positions_rad[actuator.joint]
                if not actuator.contains(value):
                    errors.append(
                        f"initial position for {actuator.joint!r} is outside "
                        "the profile joint limits")
        return errors
