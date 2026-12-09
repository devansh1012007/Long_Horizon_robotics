"""Robot-independent skill library (platform spec §7.2).

Skills are the task-level vocabulary shared by planners, the task builder
(§10.7) and the execution state machine. Each skill declares its
preconditions, parameters, required capabilities, motion-generation
method, safety requirements, expected effect, timeout, verification
strategy, failure classifications and recovery suggestions (§7.2).

Skills never reference a specific arm: the adapter and motion planner
decide how an individual robot realizes them. A skill whose required
capabilities are not declared by the connected device must be rejected
explicitly (§4.2) — ``SkillLibrary.executable_with`` implements that gate.
"""
from __future__ import annotations

from dataclasses import dataclass

# Verification strategies (§5.6, §9.3)
VERIFY_NONE = "none"
VERIFY_TELEMETRY = "telemetry"
VERIFY_CAMERA = "camera_observation"
VERIFY_PROBE = "probe"


@dataclass(frozen=True)
class SkillDefinition:
    name: str
    description: str
    required_capabilities: tuple = ()        # RobotCapabilities fields (§4.2)
    preconditions: tuple = ()                # predicate expressions (§7.2)
    parameters: tuple = ()                   # parameter names
    motion_method: str = "none"              # joint_trajectory | cartesian_ik | gripper | none
    safety_requirements: tuple = ()
    expected_effect: str = ""
    timeout_s: float = 20.0
    verification: str = VERIFY_NONE
    failure_classifications: tuple = ()
    recovery_suggestions: tuple = ()

    def to_dict(self) -> dict:
        return {
            "name": self.name, "description": self.description,
            "required_capabilities": list(self.required_capabilities),
            "preconditions": list(self.preconditions),
            "parameters": list(self.parameters),
            "motion_method": self.motion_method,
            "safety_requirements": list(self.safety_requirements),
            "expected_effect": self.expected_effect,
            "timeout_s": self.timeout_s,
            "verification": self.verification,
            "failure_classifications": list(self.failure_classifications),
            "recovery_suggestions": list(self.recovery_suggestions),
        }

    def is_executable_with(self, capabilities) -> bool:
        """True when the device declares every required capability."""
        return all(bool(getattr(capabilities, c, False))
                   for c in self.required_capabilities)


def _skill(name, description, capabilities, effect, motion, verification,
           preconditions=(), parameters=("target",), timeout=20.0,
           failures=("f_miss", "f_pose"), recovery=("reobserve", "retry")):
    return SkillDefinition(
        name=name, description=description,
        required_capabilities=tuple(capabilities),
        preconditions=tuple(preconditions), parameters=tuple(parameters),
        motion_method=motion, expected_effect=effect, timeout_s=timeout,
        verification=verification, failure_classifications=tuple(failures),
        recovery_suggestions=tuple(recovery))


_INITIAL_SKILLS = (
    _skill("observe_workspace", "Capture a fresh camera observation of the "
            "workspace and update tracked objects.", [],
            "fresh object estimates", "none", VERIFY_CAMERA,
            preconditions=("camera_available",), parameters=(),
            failures=("f_perception",),
            recovery=("reobserve", "recalibrate")),
    _skill("move_to_home", "Move the arm to its configured home pose.",
            ["joint_control"], "arm at home configuration", "joint_trajectory",
            VERIFY_TELEMETRY, parameters=(), timeout=30.0),
    _skill("move_to_joint_configuration",
            "Move named joints to target positions.",
            ["joint_control"], "arm at target configuration",
            "joint_trajectory", VERIFY_TELEMETRY,
            parameters=("joint_positions",)),
    _skill("move_to_cartesian_pose",
            "Move the tool to a Cartesian pose.",
            ["joint_control"], "tool at target pose", "cartesian_ik",
            VERIFY_TELEMETRY, failures=("f_pose",),
            recovery=("replan", "reduce_speed")),
    _skill("open_gripper", "Open the gripper to its validated width.",
            ["gripper"], "gripper open", "gripper", VERIFY_TELEMETRY,
            preconditions=("gripper_present",), parameters=(), timeout=5.0),
    _skill("close_gripper", "Close the gripper on the target object.",
            ["gripper"], "object grasped", "gripper", VERIFY_CAMERA,
            preconditions=("gripper_present", "object_visible"),
            failures=("f_miss", "f_slip"),
            recovery=("reobserve", "retry", "change_grasp_orientation")),
    _skill("approach_object",
            "Move above the target object along the grasp approach.",
            ["joint_control"], "tool at approach pose", "cartesian_ik",
            VERIFY_TELEMETRY, preconditions=("object_visible",),
            failures=("f_collision", "f_pose"),
            recovery=("replan", "reduce_speed")),
    _skill("pick_object",
            "Approach, close the gripper and lift the target object.",
            ["joint_control", "gripper"], "holding(object)",
            "cartesian_ik", VERIFY_CAMERA,
            preconditions=("object_visible", "gripper_present"),
            failures=("f_miss", "f_slip", "f_pose", "f_collision"),
            recovery=("reobserve", "retry", "change_grasp_orientation",
                      "probe_object"), timeout=60.0),
    _skill("lift_object", "Raise the held object clear of the surface.",
            ["joint_control"], "object lifted", "joint_trajectory",
            VERIFY_CAMERA, preconditions=("holding(object)",),
            failures=("f_slip",), recovery=("verify_grasp", "escalate")),
    _skill("move_while_holding",
            "Transport the held object to a target region.",
            ["joint_control"], "object above target region",
            "cartesian_ik", VERIFY_TELEMETRY,
            preconditions=("holding(object)",), failures=("f_slip",),
            recovery=("verify_grasp", "return_to_safe_pose")),
    _skill("place_object", "Lower and release the held object.",
            ["joint_control", "gripper"], "in(object,region)",
            "cartesian_ik", VERIFY_CAMERA,
            preconditions=("holding(object)",),
            failures=("f_slip", "f_pose", "f_collision"),
            recovery=("reobserve", "retry", "probe_object")),
    _skill("release_object", "Open the gripper at the current pose.",
            ["gripper"], "object released", "gripper", VERIFY_CAMERA,
            preconditions=("holding(object)",), timeout=5.0,
            failures=("f_slip",), recovery=("reobserve",)),
    _skill("retreat", "Retreat the tool to a safe clearance pose.",
            ["joint_control"], "tool at retreat pose", "cartesian_ik",
            VERIFY_TELEMETRY, failures=("f_collision",),
            recovery=("reduce_speed", "return_to_safe_pose")),
    _skill("reobserve", "Re-capture the scene and refresh belief.",
            [], "refreshed object estimates", "none",
            VERIFY_CAMERA, preconditions=("camera_available",),
            parameters=(), failures=("f_perception",),
            recovery=("recalibrate", "escalate")),
    _skill("probe_object",
            "Probe the object position by gentle contact.",
            ["joint_control"], "refined object pose estimate",
            "cartesian_ik", VERIFY_PROBE, preconditions=("object_visible",),
            failures=("f_collision", "f_pose"),
            recovery=("retreat", "escalate"), timeout=30.0),
    _skill("recover_from_failed_grasp",
            "Diagnose and recover a failed grasp attempt.",
            ["joint_control", "gripper"], "grasp retried or escalated",
            "joint_trajectory", VERIFY_CAMERA,
            preconditions=("not_holding(object)",), timeout=90.0,
            failures=("f_miss", "f_slip", "f_perception"),
            recovery=("reobserve", "change_grasp_orientation", "escalate")),
)


class SkillLibrary:
    """Registry of task-level skills (§7.2)."""

    def __init__(self, skills: tuple = _INITIAL_SKILLS):
        self._skills = {s.name: s for s in skills}

    def get(self, name: str) -> SkillDefinition:
        try:
            return self._skills[name]
        except KeyError:
            raise KeyError(
                f"unknown skill {name!r}; known: {sorted(self._skills)}") \
                from None

    def names(self) -> list:
        return sorted(self._skills)

    def executable_with(self, capabilities) -> list:
        """Skills the device can actually run (§4.2 capability gate)."""
        return [s.name for s in self._skills.values()
                if s.is_executable_with(capabilities)]

    def validate_call(self, name: str, capabilities,
                       parameters: dict | None = None) -> SkillDefinition:
        """Validate a skill call against capabilities and parameters —
        the host-side guard also used by the task executor (§7.5)."""
        skill = self.get(name)
        if not skill.is_executable_with(capabilities):
            missing = [c for c in skill.required_capabilities
                        if not bool(getattr(capabilities, c, False))]
            raise ValueError(
                f"skill {name!r} requires capabilities {missing} that the "
                f"device {capabilities.device_id!r} does not declare (§4.2)")
        if parameters is not None:
            unknown = [p for p in parameters if p not in skill.parameters]
            if unknown:
                raise ValueError(
                    f"skill {name!r} got unknown parameters {unknown}; "
                    f"accepted: {list(skill.parameters)}")
        return skill

    def to_dicts(self) -> list:
        return [s.to_dict() for s in self._skills.values()]


DEFAULT_LIBRARY = SkillLibrary()
