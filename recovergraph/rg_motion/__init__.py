"""rg_motion: task-level motion planning (platform spec §7).

Translates task-level actions into robot-specific, validated joint motion.
The pipeline (§7.1) always ends at the robot adapter — no task planner,
LLM or browser component ever commands an actuator directly.

Subpackages:
  planner    Joint and Cartesian motion planning via IK
  skills     Robot-independent skill library (§7.2)
  grasp      Grasp candidate synthesis (§7.3)
  validation Motion-level trajectory validation (§7.4)
"""
from .grasp.synthesis import GraspCandidate, generate_top_down_grasp
from .planner.planner import MotionPlanner, MotionPlanningError
from .skills.library import SkillDefinition, SkillLibrary
from .validation.trajectory_validation import Violation, validate_trajectory

__all__ = [
    "GraspCandidate",
    "MotionPlanner",
    "MotionPlanningError",
    "SkillDefinition",
    "SkillLibrary",
    "Violation",
    "generate_top_down_grasp",
    "validate_trajectory",
]
