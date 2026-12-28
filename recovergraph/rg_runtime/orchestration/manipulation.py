"""Verified task execution and recovery proposals for local robot runtimes.

This module deliberately executes one bounded trajectory at a time. A task
step advances only after a fresh, persisted perception observation verifies
its declared effect. Recovery selection is advisory: recovery motion requires
a second explicit operator approval and a separately supplied trajectory.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
import threading
import time
import uuid
from dataclasses import dataclass, field
from numbers import Real
from typing import Any

import numpy as np

from rg_core.diagnosis import diagnose, suggest_probe
from rg_core.recovery import choose_recovery, record_recovery_failure
from rg_core.task_graph import TaskGraph
from rg_core.types import pred_parts
from rg_perception.verification import ExpectedEffect, verify_observation
from rg_robot.interfaces.robot_adapter import GripperCommand
from rg_robot.trajectory.joint_trajectory import JointTrajectory
from rg_runtime.execution.ledger import HardwareLedgerEntry, LedgerStage
from rg_runtime.safety.articulated_supervisor import SceneSnapshot
from rg_runtime.local.runtime import RuntimeInterlockError, RuntimeStateError
from .task_store import TaskRunStore, TaskStoreError


class ManipulationTaskError(ValueError):
    """A task, step, lease state or execution transition is invalid."""


def _finite_task_number(value, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ManipulationTaskError(f"{label} must be a real numeric value")
    number = float(value)
    if not math.isfinite(number):
        raise ManipulationTaskError(f"{label} must be finite")
    return number


def _profile_gripper_width(value, spec, *, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ManipulationTaskError(f"{label} must be a numeric width")
    width = float(value)
    if (
        not math.isfinite(width)
        or spec is None
        or not spec.min_width <= width <= spec.max_width
    ):
        raise ManipulationTaskError(f"{label} is invalid or outside profile limits")
    return width


class _CancellationToken:
    def __init__(self, current_generation, baseline: int):
        self._current_generation = current_generation
        self._baseline = baseline

    def is_set(self) -> bool:
        return self._current_generation() != self._baseline


_SUPPORTED_SKILLS = {"pick", "move", "place"}
_SAFE_STEP_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")
_ALLOWED_RECOVERIES = {
    "regrasp", "reobserve_retry_modified", "retry_modified",
    "reobserve_redetect", "correction_move", "regrasp_replace",
    "reobserve_replan", "rollback", "replan_motion",
}


@dataclass
class StepPlan:
    subgoal_id: str
    skill: str
    trajectory: JointTrajectory
    expected_effect: ExpectedEffect
    gripper_command: GripperCommand | None = None
    post_gripper_trajectory: JointTrajectory | None = None
    recovery_trajectories: dict[str, JointTrajectory] = field(default_factory=dict)
    recovery_gripper_commands: dict[str, GripperCommand] = field(default_factory=dict)


@dataclass
class StepState:
    status: str = "pending"  # pending | executing | verified | stale | recovery_required | blocked
    attempts: int = 0
    recovery_attempts: int = 0
    last_outcome: dict | None = None
    last_recovery: dict | None = None


@dataclass
class TaskRun:
    task_id: str
    owner_id: str
    graph: TaskGraph
    plans: dict[str, StepPlan]
    steps: dict[str, StepState]
    created_at: float
    status: str = "ready"  # ready | running | recovery_required | completed | blocked
    loop_guard: dict = field(default_factory=dict)
    invariant_sources: dict[str, str] = field(default_factory=dict)
    active_invariants: set[str] = field(default_factory=set)
    violated_invariants: set[str] = field(default_factory=set)
    last_failure: dict | None = None
    definition: dict = field(default_factory=dict)
    profile_digest: str = ""
    revision: int = 0


class ManipulationTaskManager:
    """Per-robot task registry coordinating runtime, perception and diagnosis."""

    def __init__(
        self,
        runtime,
        perception=None,
        *,
        perception_lock=None,
        verification_confidence: float = 0.90,
        observation_max_age_s: float = 0.50,
        start_state_tolerance_rad: float = 0.035,
        max_trajectory_duration_s: float = 60.0,
        max_trajectory_points: int = 2001,
        max_task_subgoals: int = 128,
        max_task_edges: int = 256,
        task_store_path: str | os.PathLike | None = None,
        robot_id: str | None = None,
    ):
        for name, value in (
            ("verification_confidence", verification_confidence),
            ("observation_max_age_s", observation_max_age_s),
            ("start_state_tolerance_rad", start_state_tolerance_rad),
            ("max_trajectory_duration_s", max_trajectory_duration_s),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not 0.5 <= verification_confidence <= 1.0:
            raise ValueError("verification_confidence must be in [0.5, 1]")
        if max_trajectory_points < 2:
            raise ValueError("max_trajectory_points must be at least 2")
        if (isinstance(max_task_subgoals, bool) or max_task_subgoals < 1
                or isinstance(max_task_edges, bool) or max_task_edges < 0):
            raise ValueError("task graph size limits are invalid")
        self.runtime = runtime
        self.perception = perception
        self.perception_lock = perception_lock or threading.RLock()
        self.verification_confidence = verification_confidence
        self.observation_max_age_s = observation_max_age_s
        self.start_state_tolerance_rad = start_state_tolerance_rad
        self.max_trajectory_duration_s = max_trajectory_duration_s
        self.max_trajectory_points = max_trajectory_points
        self.max_task_subgoals = max_task_subgoals
        self.max_task_edges = max_task_edges
        self._runs: dict[str, TaskRun] = {}
        self._archived_tasks: list[dict] = []
        self._lock = threading.RLock()
        self._stop_generation = 0
        self.robot_id = robot_id or runtime.profile.robot.id
        if self.robot_id != runtime.profile.robot.id:
            raise ValueError("task manager robot_id must match the selected runtime profile")
        self.task_store = (
            TaskRunStore(task_store_path, robot_id=self.robot_id)
            if task_store_path is not None else None
        )
        self._profile_digest = hashlib.sha256(
            json.dumps(
                runtime.profile.to_dict(),
                sort_keys=True,
                separators=(",", ":"),
                ensure_ascii=False,
                allow_nan=False,
            ).encode("utf-8")
        ).hexdigest()
        if self.task_store is not None:
            self._restore_tasks()

    def _persist_run(
        self,
        run: TaskRun,
        event_type: str,
        event_payload: dict | None = None,
    ) -> None:
        if self.task_store is None:
            return
        snapshot = {
            "schema_version": 1,
            "robot_id": self.robot_id,
            "profile_digest": run.profile_digest,
            "task_id": run.task_id,
            "owner_id": run.owner_id,
            "definition": run.definition,
            "created_at": run.created_at,
            "status": run.status,
            "steps": {
                step_id: {
                    "status": state.status,
                    "attempts": state.attempts,
                    "recovery_attempts": state.recovery_attempts,
                    "last_outcome": state.last_outcome,
                    "last_recovery": state.last_recovery,
                }
                for step_id, state in run.steps.items()
            },
            "loop_guard": run.loop_guard,
            "invariant_sources": run.invariant_sources,
            "active_invariants": sorted(run.active_invariants),
            "violated_invariants": sorted(run.violated_invariants),
            "last_failure": run.last_failure,
        }
        run.revision = self.task_store.save_task(
            task_id=run.task_id,
            owner_id=run.owner_id,
            snapshot=snapshot,
            expected_revision=run.revision,
            event_type=event_type,
            event_payload=event_payload or {},
        )

    def _restore_tasks(self) -> None:
        """Restore definitions without reissuing commands after a process restart."""
        if self.task_store is None:
            return
        for record in self.task_store.load_tasks():
            snapshot = record["snapshot"]
            definition = snapshot.get("definition")
            if (
                snapshot.get("profile_digest") != self._profile_digest
                or snapshot.get("robot_id") != self.robot_id
                or not isinstance(definition, dict)
                or not isinstance(definition.get("task_graph"), dict)
                or not isinstance(definition.get("step_plans"), dict)
            ):
                self._archived_tasks.append({
                    "task_id": record["task_id"],
                    "owner_id": record["owner_id"],
                    "status": "blocked",
                    "created_at": record["created_at"],
                    "steps": [],
                    "verified_steps": [],
                    "stale_steps": [],
                    "last_failure": {
                        "reason": "stored_task_profile_or_definition_mismatch",
                        "detail": "task is retained in history but cannot be attached to the current runtime profile",
                    },
                    "persistence": {
                        "durable": True,
                        "revision": record["revision"],
                        "archived": True,
                    },
                })
                continue

            self.create_task(
                record["owner_id"],
                definition["task_graph"],
                definition["step_plans"],
                _task_id=record["task_id"],
                _persist=False,
            )
            run = self._runs[record["task_id"]]
            run.created_at = float(snapshot.get("created_at", record["created_at"]))
            run.revision = int(record["revision"])
            persisted_steps = snapshot.get("steps")
            if not isinstance(persisted_steps, dict) or set(persisted_steps) != set(run.steps):
                self._archived_tasks.append({
                    "task_id": run.task_id,
                    "owner_id": run.owner_id,
                    "status": "blocked",
                    "created_at": run.created_at,
                    "steps": [],
                    "verified_steps": [],
                    "stale_steps": [],
                    "last_failure": {
                        "reason": "stored_task_step_schema_mismatch",
                        "detail": "persisted step states do not match the validated task definition",
                    },
                    "persistence": {
                        "durable": True,
                        "revision": record["revision"],
                        "archived": True,
                    },
                })
                self._runs.pop(run.task_id, None)
                continue
            allowed_statuses = {
                "pending", "executing", "verified", "stale",
                "recovery_required", "blocked", "interrupted",
            }
            for step_id, stored_state in persisted_steps.items():
                if not isinstance(stored_state, dict):
                    raise TaskStoreError(f"stored step state for {step_id!r} is invalid")
                status = stored_state.get("status", "pending")
                attempts = stored_state.get("attempts", 0)
                recovery_attempts = stored_state.get("recovery_attempts", 0)
                if status not in allowed_statuses:
                    raise TaskStoreError(f"stored step status for {step_id!r} is unsupported")
                if (
                    isinstance(attempts, bool) or not isinstance(attempts, int) or attempts < 0
                    or isinstance(recovery_attempts, bool)
                    or not isinstance(recovery_attempts, int) or recovery_attempts < 0
                ):
                    raise TaskStoreError(f"stored attempt counters for {step_id!r} are invalid")
                state = run.steps[step_id]
                state.status = status
                state.attempts = attempts
                state.recovery_attempts = recovery_attempts
                state.last_outcome = stored_state.get("last_outcome")
                state.last_recovery = stored_state.get("last_recovery")
            run.loop_guard = snapshot.get("loop_guard", {})
            run.invariant_sources = snapshot.get("invariant_sources", run.invariant_sources)
            run.active_invariants = set(snapshot.get("active_invariants", []))
            run.violated_invariants = set(snapshot.get("violated_invariants", []))
            run.last_failure = snapshot.get("last_failure")
            run.status = str(snapshot.get("status", "ready"))

            if run.status != "completed":
                interrupted_steps = []
                for step_id, state in run.steps.items():
                    if state.status == "executing":
                        state.status = "recovery_required"
                        state.last_outcome = {
                            "verified": False,
                            "reason": "runtime_restarted_during_step",
                            "recovery_required": True,
                            "motion_resumed": False,
                        }
                        interrupted_steps.append(step_id)
                    elif state.status == "verified":
                        state.status = "stale"
                        interrupted_steps.append(step_id)
                run.status = "interrupted"
                run.last_failure = {
                    "reason": "process_restart_requires_revalidation",
                    "interrupted_steps": sorted(interrupted_steps),
                    "motion_resumed": False,
                    "detail": "observe and revalidate affected steps before any later task step can execute",
                }
                self._persist_run(
                    run,
                    "runtime_restart_interrupted",
                    {"interrupted_steps": sorted(interrupted_steps), "motion_resumed": False},
                )

    @property
    def stop_generation(self) -> int:
        return self._stop_generation

    def request_stop(self) -> None:
        """Invalidate all task execution requests already in flight."""
        self._stop_generation += 1

    @staticmethod
    def _finite_vector(values, length: int, label: str) -> tuple[float, ...]:
        try:
            raw = np.asarray(values, dtype=object)
        except (TypeError, ValueError) as exc:
            raise ManipulationTaskError(
                f"{label} must contain {length} real numeric values"
            ) from exc
        if raw.shape != (length,):
            raise ManipulationTaskError(f"{label} must contain {length} finite values")
        return tuple(
            _finite_task_number(value, label) for value in raw
        )

    def _trajectory(self, raw: dict, *, label: str) -> JointTrajectory:
        if not isinstance(raw, dict):
            raise ManipulationTaskError(f"{label} trajectory must be an object")
        names = raw.get("joint_names")
        times = raw.get("times")
        positions = raw.get("positions")
        if not isinstance(names, list) or names != self.runtime.profile.joint_order:
            raise ManipulationTaskError(
                f"{label} joint_names must exactly match the selected robot profile order")
        if not isinstance(times, list) or not isinstance(positions, list):
            raise ManipulationTaskError(f"{label} trajectory requires times and positions arrays")
        if len(times) < 2 or len(times) > self.max_trajectory_points or len(times) != len(positions):
            raise ManipulationTaskError(
                f"{label} trajectory must contain 2..{self.max_trajectory_points} paired points")
        try:
            raw_times = np.asarray(times, dtype=object)
            raw_positions = np.asarray(positions, dtype=object)
        except (TypeError, ValueError) as exc:
            raise ManipulationTaskError(
                f"{label} trajectory arrays must be rectangular"
            ) from exc
        if raw_times.ndim != 1:
            raise ManipulationTaskError(f"{label} times must be a one-dimensional array")
        if raw_positions.shape != (len(raw_times), len(names)):
            raise ManipulationTaskError(
                f"{label} positions must be a points-by-joints matrix")
        t = np.asarray(
            [_finite_task_number(value, f"{label} time") for value in raw_times],
            dtype=float,
        )
        q = np.asarray(
            [
                [
                    _finite_task_number(value, f"{label} joint position")
                    for value in row
                ]
                for row in raw_positions
            ],
            dtype=float,
        )
        if np.any(np.diff(t) <= 0):
            raise ManipulationTaskError(f"{label} times must be strictly increasing")
        if abs(float(t[0])) > 1e-9:
            raise ManipulationTaskError(f"{label} trajectory must start at t=0")
        if float(t[-1]) > self.max_trajectory_duration_s:
            raise ManipulationTaskError(
                f"{label} trajectory exceeds {self.max_trajectory_duration_s:.1f}s")
        try:
            return JointTrajectory(names, t, q)
        except (TypeError, ValueError) as exc:
            raise ManipulationTaskError(f"invalid {label} trajectory: {exc}") from exc

    def _step_plan(self, subgoal, raw: dict) -> StepPlan:
        if not isinstance(raw, dict):
            raise ManipulationTaskError(f"step plan {subgoal.id!r} must be an object")
        skill = raw.get("skill", subgoal.skill)
        if skill not in _SUPPORTED_SKILLS or skill != subgoal.skill:
            raise ManipulationTaskError(
                f"step {subgoal.id!r} skill must match its task graph skill")
        expected = raw.get("expected_effect")
        if not isinstance(expected, dict):
            raise ManipulationTaskError(
                f"step {subgoal.id!r} requires an expected_effect object")
        object_id = expected.get("object_id")
        predicate = expected.get("predicate")
        if not isinstance(object_id, str) or not object_id.strip():
            raise ManipulationTaskError("expected_effect.object_id is required")
        if predicate not in {"object_lifted", "object_at_pose"}:
            raise ManipulationTaskError("expected_effect.predicate is unsupported")
        target_pose = self._finite_vector(
            expected.get("target_pose", ()), 4, "expected_effect.target_pose")
        tolerance = _finite_task_number(
            expected.get("tolerance_m", 0.02),
            "expected_effect.tolerance_m",
        )
        lift_height = _finite_task_number(
            expected.get("lift_height_m", 0.05),
            "expected_effect.lift_height_m",
        )
        if tolerance <= 0:
            raise ManipulationTaskError("expected_effect.tolerance_m must be positive")
        if predicate == "object_lifted" and lift_height <= 0:
            raise ManipulationTaskError("lift_height_m must be positive")
        object_class = subgoal.args.get("obj")
        if subgoal.skill in {"pick", "place"} and (
            not isinstance(object_class, str) or not object_class.strip()
        ):
            raise ManipulationTaskError(
                f"{subgoal.skill} subgoal requires a non-empty args.obj object class")
        if object_class is not None and (
            not isinstance(object_class, str) or not object_class.strip()
        ):
            raise ManipulationTaskError("subgoal obj must be a non-empty object class name")
        if subgoal.skill in {"pick", "place"} and not self.runtime.profile.workspace.contains(target_pose[:3]):
            raise ManipulationTaskError(
                f"{subgoal.skill} expected object pose must lie inside the configured robot workspace")
        if subgoal.skill == "pick" and object_class:
            required_preconditions = {f"reachable({object_class})", "gripper_empty"}
            missing_preconditions = required_preconditions - set(subgoal.pre)
            if missing_preconditions:
                raise ManipulationTaskError(
                    f"pick subgoal must declare preconditions: {sorted(missing_preconditions)}")
            if f"holding({object_class})" not in subgoal.eff:
                raise ManipulationTaskError(
                    "pick subgoal must declare holding(obj) in its effects")
            if predicate != "object_lifted":
                raise ManipulationTaskError(
                    "pick verification must use the object_lifted predicate")
        expected_effect = ExpectedEffect(
            object_id=object_id.strip(),
            predicate=predicate,
            target_pose=target_pose,
            tolerance_m=tolerance,
            lift_height_m=lift_height,
            class_name=object_class,
            require_gripper_holding=bool(
                subgoal.skill == "pick" and object_class
                and f"holding({object_class})" in subgoal.eff
            ),
            required_gripper_state=(
                "open"
                if subgoal.skill == "place" and "gripper_empty" in subgoal.eff
                else None
            ),
        )
        gripper_raw = raw.get("gripper_command")
        gripper_command = None
        if gripper_raw is not None:
            if not isinstance(gripper_raw, dict) or gripper_raw.get("force") is not None:
                raise ManipulationTaskError(
                    "gripper_command must contain only open or width; force commands are disabled")
            if "open" in gripper_raw:
                if not isinstance(gripper_raw["open"], bool) or "width" in gripper_raw:
                    raise ManipulationTaskError("gripper_command must specify one boolean open value or one width")
                gripper_command = GripperCommand(open=gripper_raw["open"])
            elif "width" in gripper_raw:
                width = _profile_gripper_width(
                    gripper_raw["width"],
                    self.runtime.profile.gripper,
                    label="gripper command width",
                )
                gripper_command = GripperCommand(width=width)
            else:
                raise ManipulationTaskError("gripper_command requires open or width")
            spec = self.runtime.profile.gripper
            if spec is None:
                raise ManipulationTaskError("robot profile has no configured gripper")
        if subgoal.skill == "pick" and object_class:
            if gripper_command is None:
                raise ManipulationTaskError("pick step requires an explicit gripper close command")
            close_command = (
                gripper_command.open is False
                or (
                    gripper_command.width is not None
                    and gripper_command.width <= (
                        self.runtime.profile.gripper.min_width
                        + (self.runtime.profile.gripper.max_width - self.runtime.profile.gripper.min_width) * 0.5
                    )
                )
            )
            if not close_command:
                raise ManipulationTaskError("pick step must close the configured gripper")
        if subgoal.skill == "place" and object_class:
            if f"holding({object_class})" not in subgoal.pre:
                raise ManipulationTaskError(
                    f"place subgoal must require holding({object_class})")
            if not self.runtime.profile.workspace.contains(target_pose[:3]):
                raise ManipulationTaskError(
                    "place expected target pose must lie inside the configured robot workspace")
            if "gripper_empty" not in subgoal.eff:
                raise ManipulationTaskError("place subgoal must declare gripper_empty in its effects")
            if predicate != "object_at_pose":
                raise ManipulationTaskError("place verification must use the object_at_pose predicate")
            if gripper_command is None:
                raise ManipulationTaskError("place step requires an explicit gripper open command")
            open_command = (
                gripper_command.open is True
                or (
                    gripper_command.width is not None
                    and gripper_command.width >= (
                        self.runtime.profile.gripper.min_width
                        + (self.runtime.profile.gripper.max_width - self.runtime.profile.gripper.min_width) * 0.5
                    )
                )
            )
            if not open_command:
                raise ManipulationTaskError("place step must open the configured gripper")

        trajectory = self._trajectory(raw.get("trajectory"), label=subgoal.id)
        post_gripper_raw = raw.get("post_gripper_trajectory")
        post_gripper_trajectory = (
            self._trajectory(post_gripper_raw, label=f"{subgoal.id}/post-gripper")
            if post_gripper_raw is not None else None
        )
        if subgoal.skill == "pick" and post_gripper_trajectory is None:
            raise ManipulationTaskError(
                "pick step requires a separately supervised post_gripper_trajectory to lift the grasped object")
        if subgoal.skill != "pick" and post_gripper_trajectory is not None:
            raise ManipulationTaskError(
                "post_gripper_trajectory is only supported for pick steps")
        if gripper_command is not None and subgoal.skill not in {"pick", "place"}:
            raise ManipulationTaskError(
                "gripper commands are only supported by pick/place steps")
        recovery_raw = raw.get("recovery_trajectories", {})
        if not isinstance(recovery_raw, dict):
            raise ManipulationTaskError("recovery_trajectories must be an object")
        recovery_trajectories = {}
        for action, definition in recovery_raw.items():
            if action not in _ALLOWED_RECOVERIES:
                raise ManipulationTaskError(f"unsupported recovery action {action!r}")
            recovery_trajectories[action] = self._trajectory(
                definition, label=f"{subgoal.id}/{action}")
        recovery_gripper_raw = raw.get("recovery_gripper_commands", {})
        if not isinstance(recovery_gripper_raw, dict):
            raise ManipulationTaskError("recovery_gripper_commands must be an object")
        recovery_gripper_commands: dict[str, GripperCommand] = {}
        for action, definition in recovery_gripper_raw.items():
            if action not in _ALLOWED_RECOVERIES or not isinstance(definition, dict):
                raise ManipulationTaskError("recovery gripper command action is invalid")
            if definition.get("force") is not None:
                raise ManipulationTaskError("gripper force commands are disabled")
            if "open" in definition and isinstance(definition["open"], bool) and "width" not in definition:
                recovery_gripper_commands[action] = GripperCommand(open=definition["open"])
            elif "width" in definition and "open" not in definition:
                width = _profile_gripper_width(
                    definition["width"],
                    self.runtime.profile.gripper,
                    label="recovery gripper width",
                )
                recovery_gripper_commands[action] = GripperCommand(width=width)
            else:
                raise ManipulationTaskError("recovery gripper command must specify open or width")
        return StepPlan(
            subgoal_id=subgoal.id,
            skill=skill,
            trajectory=trajectory,
            expected_effect=expected_effect,
            gripper_command=gripper_command,
            post_gripper_trajectory=post_gripper_trajectory,
            recovery_trajectories=recovery_trajectories,
            recovery_gripper_commands=recovery_gripper_commands,
        )

    @staticmethod
    def _invariant_predicate(invariant: str) -> str:
        if not isinstance(invariant, str):
            raise ManipulationTaskError("task invariants must be strings")
        suffix = " must hold until end"
        if not invariant.endswith(suffix):
            raise ManipulationTaskError(
                "task invariant must use the '<predicate> must hold until end' form")
        predicate = invariant[:-len(suffix)].strip()
        if not predicate:
            raise ManipulationTaskError("task invariant predicate is empty")
        if ("(" in predicate or ")" in predicate) and (
            predicate.count("(") != 1 or predicate.count(")") != 1
            or not predicate.endswith(")")
        ):
            raise ManipulationTaskError(f"task invariant predicate {predicate!r} is malformed")
        head, args = pred_parts(predicate)
        valid = (
            (head == "gripper_empty" and not args)
            or (head == "holding" and len(args) == 1 and bool(args[0]))
            or (head == "in" and len(args) == 2 and all(args))
            or (head == "on" and len(args) == 2 and all(args))
        )
        if not valid:
            raise ManipulationTaskError(
                f"task invariant {invariant!r} is unsupported by live camera/gripper verification")
        return predicate

    def _invariant_facts(self, observation, gripper_state: str | None) -> set[str]:
        """Ground supported task invariants in current confirmed 3D tracks."""
        tracks = [
            track for track in observation.tracks
            if int(getattr(track, "misses", 0)) == 0
            and not bool(getattr(track, "occluded_by_robot", False))
            and math.isfinite(float(getattr(track, "confidence", 0.0)))
            and float(getattr(track, "confidence", 0.0)) >= self.verification_confidence
        ]
        facts: set[str] = set()
        normalized_gripper = gripper_state.lower() if isinstance(gripper_state, str) else None
        if normalized_gripper in {"open", "empty"}:
            facts.add("gripper_empty")

        by_class: dict[str, list] = {}
        for track in tracks:
            by_class.setdefault(str(track.class_name), []).append(track)
        if normalized_gripper in {"closed", "holding"}:
            for object_class, candidates in by_class.items():
                if len(candidates) != 1:
                    continue
                track = candidates[0]
                position = np.asarray(track.position, dtype=float)
                if (position.shape == (3,) and np.all(np.isfinite(position))
                        and float(position[2]) >= 0.05):
                    facts.add(f"holding({object_class})")

        def bounds(track):
            position = np.asarray(track.position, dtype=float)
            dimensions = np.asarray(track.dimensions, dtype=float)
            if (position.shape != (3,) or dimensions.shape != (3,)
                    or not np.all(np.isfinite(position))
                    or not np.all(np.isfinite(dimensions))
                    or np.any(dimensions <= 0)):
                return None
            return position, dimensions * 0.5

        for object_class, objects in by_class.items():
            # Class-only predicates are ambiguous when multiple objects of
            # the same detector class are simultaneously visible.
            if len(objects) != 1:
                continue
            for object_track in objects:
                object_bounds = bounds(object_track)
                if object_bounds is None:
                    continue
                object_position, object_half = object_bounds
                for region_class, regions in by_class.items():
                    if region_class == object_class or len(regions) != 1:
                        continue
                    for region_track in regions:
                        region_bounds = bounds(region_track)
                        if region_bounds is None:
                            continue
                        region_position, region_half = region_bounds
                        # in(obj, region) is true only when the complete
                        # detected object box fits inside the detected region.
                        if np.all(
                            np.abs(object_position - region_position) + object_half
                            <= region_half + 0.01
                        ):
                            facts.add(f"in({object_class},{region_class})")
                        # on(obj, support) requires horizontal footprint
                        # overlap and bottom-to-top contact within 3 cm.
                        horizontal_supported = np.all(
                            np.abs(object_position[:2] - region_position[:2])
                            + object_half[:2] <= region_half[:2] + 0.01
                        )
                        vertical_gap = float(
                            object_position[2] - object_half[2]
                            - (region_position[2] + region_half[2])
                        )
                        if horizontal_supported and -0.005 <= vertical_gap <= 0.03:
                            facts.add(f"on({object_class},{region_class})")

                table_z = float(getattr(
                    self.runtime.safety_supervisor,
                    "table_z",
                    self.runtime.profile.workspace.min[2],
                ))
                object_bottom = float(object_position[2] - object_half[2])
                workspace_min = np.asarray(self.runtime.profile.workspace.min, dtype=float)
                workspace_max = np.asarray(self.runtime.profile.workspace.max, dtype=float)
                footprint_inside_workspace = bool(
                    np.all(object_position - object_half >= workspace_min - 0.01)
                    and np.all(object_position + object_half <= workspace_max + 0.01)
                )
                if (-0.005 <= object_bottom - table_z <= 0.03
                        and footprint_inside_workspace):
                    facts.add(f"on({object_class},table)")
        return facts

    @staticmethod
    def _invariant_violations(run: TaskRun, facts: set[str],
                              active: set[str] | None = None) -> list[str]:
        checking = run.active_invariants if active is None else active
        return sorted(
            invariant for invariant in checking
            if ManipulationTaskManager._invariant_predicate(invariant) not in facts
        )

    def create_task(
        self,
        owner_id: str,
        graph_data: dict,
        plans_data: dict,
        *,
        _task_id: str | None = None,
        _persist: bool = True,
    ) -> dict:
        if not isinstance(owner_id, str) or not owner_id.strip():
            raise ManipulationTaskError("owner_id is required")
        if not isinstance(graph_data, dict):
            raise ManipulationTaskError("task_graph must be an object")
        if not isinstance(plans_data, dict):
            raise ManipulationTaskError("step_plans must be an object")
        try:
            raw_subgoals = graph_data.get("subgoals", [])
            raw_edges = graph_data.get("depends_on", [])
            raw_invariants = graph_data.get("invariants", [])
            if not isinstance(raw_invariants, list) or not all(
                isinstance(value, str) for value in raw_invariants
            ):
                raise ManipulationTaskError("task graph invariants must be a list of strings")
            if not isinstance(raw_subgoals, list) or len(raw_subgoals) > self.max_task_subgoals:
                raise ManipulationTaskError(
                    f"task graph must contain at most {self.max_task_subgoals} subgoals")
            if not isinstance(raw_edges, list) or len(raw_edges) > self.max_task_edges:
                raise ManipulationTaskError(
                    f"task graph must contain at most {self.max_task_edges} dependency edges")
            ids = [item.get("id") for item in raw_subgoals if isinstance(item, dict)]
            if len(ids) != len(raw_subgoals) or len(set(ids)) != len(ids):
                raise ManipulationTaskError("task graph subgoal IDs must be unique")
            if any(
                not isinstance(identifier, str) or not _SAFE_STEP_ID.fullmatch(identifier)
                for identifier in ids
            ):
                raise ManipulationTaskError(
                    "subgoal IDs must be 1-64 URL-safe letters, digits, dots, underscores or hyphens")
            graph = TaskGraph.from_dict(graph_data)
        except ManipulationTaskError:
            raise
        except Exception as exc:
            raise ManipulationTaskError(f"invalid task graph: {exc}") from exc
        if not graph.subgoals:
            raise ManipulationTaskError("task graph must contain at least one subgoal")
        if set(plans_data) != set(graph.subgoals):
            missing = sorted(set(graph.subgoals) - set(plans_data))
            extra = sorted(set(plans_data) - set(graph.subgoals))
            raise ManipulationTaskError(
                f"step_plans must cover each graph subgoal exactly; missing={missing}, extra={extra}")
        for subgoal in graph.subgoals.values():
            if (not isinstance(subgoal.args, dict)
                    or not isinstance(subgoal.pre, list)
                    or not all(isinstance(value, str) for value in subgoal.pre)
                    or not isinstance(subgoal.eff, list)
                    or not all(isinstance(value, str) for value in subgoal.eff)):
                raise ManipulationTaskError(
                    f"subgoal {subgoal.id!r} args/pre/eff have invalid types")
        invariant_sources: dict[str, str] = {}
        for invariant in graph.invariants:
            predicate = self._invariant_predicate(invariant)
            head, args = pred_parts(predicate)
            producers = []
            for sid, subgoal in graph.subgoals.items():
                if predicate not in subgoal.eff:
                    continue
                plan_data = plans_data[sid]
                expected = (
                    plan_data.get("expected_effect", {})
                    if isinstance(plan_data, dict) else None
                )
                expected_predicate = (
                    expected.get("predicate") if isinstance(expected, dict) else None
                )
                if head in {"holding", "in", "on"}:
                    if subgoal.args.get("obj") != args[0]:
                        continue
                    if head == "holding" and (
                        subgoal.skill != "pick" or expected_predicate != "object_lifted"
                    ):
                        continue
                    if head in {"in", "on"} and expected_predicate != "object_at_pose":
                        continue
                if head == "gripper_empty" and (
                    subgoal.skill != "place"
                    or expected_predicate != "object_at_pose"
                    or not isinstance(
                        plan_data.get("gripper_command") if isinstance(plan_data, dict) else None,
                        dict,
                    )
                    or plan_data["gripper_command"].get("open") is not True
                ):
                    continue
                producers.append(sid)
            if not producers:
                raise ManipulationTaskError(
                    f"task invariant {invariant!r} has no matching subgoal effect and verified camera/gripper producer")
            invariant_sources[invariant] = producers[0]
        try:
            plans = {
                sid: self._step_plan(graph.subgoal(sid), plans_data[sid])
                for sid in graph.topo_order()
            }
        except ManipulationTaskError:
            raise
        except Exception as exc:
            raise ManipulationTaskError(f"invalid step plan: {exc}") from exc
        try:
            definition = json.loads(json.dumps(
                {"task_graph": graph_data, "step_plans": plans_data},
                ensure_ascii=False,
                allow_nan=False,
            ))
        except (TypeError, ValueError) as exc:
            raise ManipulationTaskError(f"task definition must be finite JSON: {exc}") from exc
        task_id = _task_id or f"task-{uuid.uuid4().hex}"
        if not isinstance(task_id, str) or not re.fullmatch(r"task-[0-9a-f]{32}", task_id):
            raise ManipulationTaskError("task_id has an invalid persisted identity")
        run = TaskRun(
            task_id=task_id,
            owner_id=owner_id,
            graph=graph,
            plans=plans,
            steps={sid: StepState() for sid in graph.topo_order()},
            created_at=time.time(),
            invariant_sources=invariant_sources,
            definition=definition,
            profile_digest=self._profile_digest,
        )
        with self._lock:
            if _persist:
                self._persist_run(run, "task_created", {"created_at": run.created_at})
            self._runs[task_id] = run
        return self._snapshot(run)

    def list_tasks(self, owner_id: str) -> list[dict]:
        with self._lock:
            runs = [run for run in self._runs.values() if run.owner_id == owner_id]
            items = [self._snapshot(run, include_graph=False) for run in runs]
            items.extend(
                dict(item) for item in self._archived_tasks
                if item.get("owner_id") == owner_id
            )
            return sorted(items, key=lambda value: value.get("created_at", 0), reverse=True)

    def get_task(self, owner_id: str, task_id: str) -> dict:
        return self._snapshot(self._get(owner_id, task_id))

    def get_task_history(self, owner_id: str, task_id: str) -> list[dict]:
        if self.task_store is None:
            return []
        return self.task_store.list_events(task_id, owner_id=owner_id)

    def _get(self, owner_id: str, task_id: str) -> TaskRun:
        with self._lock:
            run = self._runs.get(task_id)
        if run is None or run.owner_id != owner_id:
            raise KeyError("task is not available to this operator")
        return run

    def _snapshot(self, run: TaskRun, *, include_graph: bool = True) -> dict:
        steps = []
        for sid in run.graph.topo_order():
            subgoal = run.graph.subgoal(sid)
            state = run.steps[sid]
            steps.append({
                "step_id": sid,
                "skill": subgoal.skill,
                "args": dict(subgoal.args),
                "preconditions": list(subgoal.pre),
                "effects": list(subgoal.eff),
                "dependencies": sorted(run.graph.g.predecessors(sid)),
                "status": state.status,
                "attempts": state.attempts,
                "recovery_attempts": state.recovery_attempts,
                "last_outcome": state.last_outcome,
                "last_recovery": state.last_recovery,
                "recovery_options": sorted(run.plans[sid].recovery_trajectories),
            })
        body = {
            "task_id": run.task_id,
            "owner_id": run.owner_id,
            "label": run.graph.goal or run.graph.task_id,
            "status": run.status,
            "created_at": run.created_at,
            "steps": steps,
            "verified_steps": [sid for sid, state in run.steps.items()
                               if state.status == "verified"],
            "stale_steps": [sid for sid, state in run.steps.items()
                            if state.status == "stale"],
            "last_failure": run.last_failure,
            "active_invariants": sorted(run.active_invariants),
            "violated_invariants": sorted(run.violated_invariants),
            "invariants": list(run.graph.invariants),
            "persistence": {
                "durable": self.task_store is not None,
                "revision": run.revision,
                "recovery_required_after_restart": run.status == "interrupted",
            },
        }
        if include_graph:
            body["task_graph"] = run.graph.to_dict()
        return body

    def _capture(self):
        if self.perception is None:
            raise ManipulationTaskError(
                "camera/perception service is required for verified manipulation")
        with self.perception_lock:
            observation = self.perception.observe()
        if not observation.usable_for_motion_review:
            raise ManipulationTaskError(
                "perception did not produce a fresh persisted observation: "
                f"{observation.reason or observation.persistence_error or 'unavailable'}")
        try:
            scene_data = observation.to_safety_scene(
                max_scene_age_s=self.observation_max_age_s)
        except Exception as exc:
            raise ManipulationTaskError(f"perception scene cannot authorize motion: {exc}") from exc
        objects = []
        for detection in observation.detections:
            dimensions = np.asarray(detection.dimensions, dtype=float)
            radius = float(max(dimensions) * 0.5) if dimensions.size else 0.0
            objects.append((
                detection.object_id,
                tuple(float(v) for v in detection.position),
                radius,
            ))
        scene = SceneSnapshot(
            objects=objects,
            last_observation=float(scene_data["timestamp"]),
            calibration_version=int(scene_data["calibration_version"]),
        )
        return observation, scene

    def _check_preconditions(self, subgoal, observation) -> None:
        """Verify supported predicates from current camera and robot state.

        Unknown predicates are rejected. This prevents an unobserved
        assumption from being treated as true.
        """
        tracks = [
            track for track in observation.tracks
            if int(getattr(track, "misses", 0)) == 0
            and not bool(getattr(track, "occluded_by_robot", False))
            and math.isfinite(float(getattr(track, "confidence", 0.0)))
            and float(getattr(track, "confidence", 0.0)) >= self.verification_confidence
        ]
        raw_gripper = self.runtime.adapter.get_robot_state().gripper
        gripper_state = (
            str(raw_gripper.state).lower()
            if raw_gripper is not None and isinstance(raw_gripper.state, str)
            else None
        )
        scene_facts = self._invariant_facts(observation, gripper_state)
        for predicate in subgoal.pre:
            if predicate == "gripper_empty":
                if gripper_state not in {"open", "empty"}:
                    raise ManipulationTaskError(
                        "precondition gripper_empty is not confirmed by device telemetry")
                continue
            if not isinstance(predicate, str) or "(" not in predicate or not predicate.endswith(")"):
                raise ManipulationTaskError(
                    f"unsupported task precondition {predicate!r}; no motion is authorized")
            head, raw_args = predicate.split("(", 1)
            args = [part.strip() for part in raw_args[:-1].split(",")]
            expected_arity = 2 if head in {"in", "on"} else 1
            if len(args) != expected_arity or any(not value for value in args):
                raise ManipulationTaskError(f"invalid task precondition {predicate!r}")
            object_class = args[0]
            candidates = [
                track for track in tracks
                if getattr(track, "class_name", None) == object_class
            ]
            if head == "reachable":
                if len(candidates) != 1:
                    raise ManipulationTaskError(
                        f"precondition reachable({object_class}) requires exactly one current matching object track")
                lower = np.asarray(self.runtime.profile.workspace.min, dtype=float)
                upper = np.asarray(self.runtime.profile.workspace.max, dtype=float)
                reachable = False
                for track in candidates:
                    position = np.asarray(track.position, dtype=float)
                    if (position.shape == (3,) and np.all(np.isfinite(position))
                            and np.all(position >= lower) and np.all(position <= upper)):
                        reachable = True
                        break
                if not reachable:
                    raise ManipulationTaskError(
                        f"precondition reachable({object_class}) is outside the configured workspace")
                continue
            if head == "holding":
                if predicate not in scene_facts:
                    raise ManipulationTaskError(
                        f"precondition holding({object_class}) is not confirmed by gripper and camera")
                continue
            if head in {"in", "on"}:
                if predicate not in scene_facts:
                    raise ManipulationTaskError(
                        f"precondition {predicate} is not confirmed by current 3D camera tracks")
                continue
            raise ManipulationTaskError(
                f"unsupported task precondition {predicate!r}; no motion is authorized")
    def _validate_start_state(self, trajectory: JointTrajectory) -> None:
        runtime = self.runtime
        runtime._require_connected()
        runtime._require_fresh_telemetry()
        capabilities = runtime.adapter.get_capabilities()
        if runtime.environment == "hardware" and not capabilities.joint_feedback:
            raise RuntimeInterlockError(
                "verified manipulation on hardware requires measured joint feedback")
        state = runtime.adapter.get_robot_state()
        readings = {joint.name: joint for joint in state.joints}
        current = []
        for joint_name in runtime.profile.joint_order:
            reading = readings.get(joint_name)
            value = None
            if reading is not None:
                value = (reading.measured if capabilities.joint_feedback
                         else (reading.measured if reading.measured is not None
                               else reading.commanded))
            if value is None or not math.isfinite(float(value)):
                raise RuntimeInterlockError(
                    f"fresh joint state is unavailable for {joint_name}")
            current.append(float(value))
        start = np.asarray(trajectory.positions[0], dtype=float)
        error = float(np.max(np.abs(np.asarray(current) - start)))
        if not math.isfinite(error) or error > self.start_state_tolerance_rad:
            raise RuntimeInterlockError(
                f"trajectory start state differs from current joint state by {error:.4f} rad "
                f"(allowed {self.start_state_tolerance_rad:.4f})")

    @staticmethod
    def _evidence(pre, post, verification, target_object_id: str) -> dict:
        evidence: dict[str, bool] = {}
        if post is None or not post.usable_for_motion_review or verification is None:
            evidence["low_visibility_ee_nominal"] = True
            return evidence
        if not verification.matched or verification.confidence < 0.90:
            evidence["low_visibility_ee_nominal"] = True
        elif not verification.verified:
            evidence["tracked_obj_final_pose_off"] = True

        if pre is not None and pre.usable_for_motion_review:
            before = {track.track_id: track for track in pre.tracks}
            after = {track.track_id: track for track in post.tracks}
            for track_id, old_track in before.items():
                if track_id == target_object_id:
                    continue
                new_track = after.get(track_id)
                if new_track is None:
                    continue
                displacement = float(np.linalg.norm(
                    np.asarray(new_track.position) - np.asarray(old_track.position)))
                if displacement > 0.03:
                    evidence["non_target_object_moved"] = True
                    break
        return evidence or {"tracked_obj_final_pose_off": True}
    def _corrupted_predicates(self, run: TaskRun, step_id: str, fault: str) -> list[str]:
        subgoal = run.graph.subgoal(step_id)
        obj = subgoal.args.get("obj")
        corrupted = []
        if fault == "f_miss" and subgoal.skill == "pick" and obj:
            corrupted.append(f"holding({obj})")
        elif fault == "f_slip" and obj:
            corrupted.extend([f"holding({obj})", f"pose({obj})"])
        elif fault in {"f_pose", "f_perception"} and obj:
            corrupted.append(f"pose({obj})")
            if subgoal.skill == "pick":
                corrupted.append(f"holding({obj})")
            elif subgoal.skill == "place":
                corrupted.extend(subgoal.eff)
        elif fault == "f_collision":
            objects = {
                str(candidate.args.get("obj"))
                for candidate in run.graph.subgoals.values()
                if candidate.args.get("obj")
            }
            for name in sorted(objects):
                corrupted.extend([f"pose({name})", f"holding({name})"])
        elif fault == "f_controller":
            corrupted.extend(subgoal.eff)
        return corrupted

    def _persist_step_approval(
        self,
        run: TaskRun,
        step_id: str,
        skill: str,
        trajectory: JointTrajectory,
        observation_id: str | None,
        gripper_command: GripperCommand | None,
        post_gripper_trajectory: JointTrajectory | None = None,
    ) -> str:
        """Durably record the operator-approved step before actuator motion."""
        path = self.runtime.ledger_path
        if path is None:
            raise ManipulationTaskError(
                "configure a durable per-robot ledger_path before verified manipulation")
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a", encoding="utf-8") as handle:
                handle.flush()
                os.fsync(handle.fileno())
        except OSError as exc:
            raise ManipulationTaskError(
                f"execution ledger is not writable; motion was not started: {exc}") from exc

        execution_id = f"{run.task_id}:{step_id}:{uuid.uuid4().hex}"
        start = len(self.runtime.ledger.entries)
        gripper = None
        if gripper_command is not None:
            gripper = {
                "open": gripper_command.open,
                "width_m": gripper_command.width,
            }
        self.runtime.ledger.record(HardwareLedgerEntry(
            execution_id=execution_id,
            step_id=step_id,
            robot_id=self.runtime.profile.robot.id,
            skill=skill,
            environment=self.runtime.environment,
            stage=LedgerStage.PLANNED,
            planned_target={
                "joint_names": list(trajectory.joint_names),
                "point_count": len(trajectory.times),
                "duration_s": float(trajectory.duration),
                "post_gripper_trajectory": (
                    {
                        "joint_names": list(post_gripper_trajectory.joint_names),
                        "point_count": len(post_gripper_trajectory.times),
                        "duration_s": float(post_gripper_trajectory.duration),
                    }
                    if post_gripper_trajectory is not None else None
                ),
                "gripper": gripper,
            },
            observation_id=observation_id,
        ))
        try:
            self.runtime.persist_ledger_entries(start)
        except OSError as exc:
            raise ManipulationTaskError(
                f"could not durably record step approval; motion was not started: {exc}") from exc
        return execution_id

    def _record_verification(
        self, execution_id: str, step_id: str, skill: str,
        observation_id: str | None, verification: dict,
        diagnosis: dict | None, recovery: dict | None,
        stale_steps: list[str], failure_reason: str | None,
    ) -> None:
        from rg_runtime.execution.ledger import HardwareLedgerEntry

        if self.runtime.ledger_path is None:
            raise ManipulationTaskError("durable ledger_path is required to record manipulation evidence")
        start = len(self.runtime.ledger.entries)
        self.runtime.ledger.record(HardwareLedgerEntry(
            execution_id=execution_id,
            step_id=step_id,
            robot_id=self.runtime.profile.robot.id,
            skill=skill,
            environment=self.runtime.environment,
            stage=LedgerStage.EFFECT_VERIFIED,
            planned_target={},
            observation_id=observation_id,
            effect_verified=bool(verification.get("verified")),
            failure_reason=failure_reason,
            verification=verification,
            diagnosis=diagnosis,
            recovery_decision=recovery,
            stale_subgoals=list(stale_steps),
        ))
        self.runtime.persist_ledger_entries(start)

    def execute_step(
        self,
        owner_id: str,
        task_id: str,
        step_id: str,
        *,
        explicit_confirmation: bool,
        recovery_action: str | None = None,
        motion_guard=None,
        cancel_generation: int | None = None,
    ) -> dict:
        if explicit_confirmation is not True:
            raise ManipulationTaskError("each task step requires explicit operator confirmation")
        if self.runtime.ledger_path is None:
            raise ManipulationTaskError("configure a durable per-robot ledger_path before verified manipulation")
        run = self._get(owner_id, task_id)
        baseline_generation = (
            self._stop_generation if cancel_generation is None else cancel_generation
        )
        cancel_token = _CancellationToken(
            lambda: self._stop_generation, baseline_generation)
        with self._lock:
            step_state = run.steps.get(step_id)
            if step_state is None:
                raise ManipulationTaskError("unknown task step")
            plan = run.plans[step_id]
            if recovery_action is None:
                if step_state.status != "pending":
                    raise ManipulationTaskError(
                        f"step is {step_state.status}; only pending steps can execute normally")
                incomplete = [
                    parent for parent in run.graph.g.predecessors(step_id)
                    if run.steps[parent].status != "verified"
                ]
                if incomplete:
                    raise ManipulationTaskError(
                        f"step dependencies are not verified: {sorted(incomplete)}")
                trajectory = plan.trajectory
                gripper_command = plan.gripper_command
                post_gripper_trajectory = plan.post_gripper_trajectory
                skill_label = plan.skill
            else:
                if step_state.status != "recovery_required":
                    raise ManipulationTaskError("recovery is only valid for a failed/unverified step")
                if recovery_action not in _ALLOWED_RECOVERIES:
                    raise ManipulationTaskError("unsupported recovery action")
                last = step_state.last_outcome or {}
                proposal = last.get("recovery_decision") or {}
                feasible = proposal.get("feasible") or []
                chosen = proposal.get("chosen")
                allowed = {item[0] if isinstance(item, (list, tuple)) else item.get("action")
                           for item in feasible}
                if chosen:
                    allowed.add(chosen)
                if recovery_action not in allowed:
                    raise ManipulationTaskError(
                        "recovery action was not proposed by the latest diagnosis")
                trajectory = plan.recovery_trajectories.get(recovery_action)
                gripper_command = plan.recovery_gripper_commands.get(recovery_action)
                post_gripper_trajectory = None
                if trajectory is None:
                    raise ManipulationTaskError(
                        f"no operator-authored trajectory is configured for {recovery_action}")
                skill_label = f"recovery:{recovery_action}"

            if gripper_command is not None:
                if self.runtime.profile.gripper is None:
                    raise RuntimeInterlockError("robot profile has no gripper specification")
                if not self.runtime.adapter.get_capabilities().gripper:
                    raise RuntimeInterlockError("selected adapter does not declare gripper capability")

            try:
                # Keep every bounded sub-action in one runtime execution
                # critical section. Software stop remains out-of-band.
                with self.runtime._execution_lock:
                    if self.runtime.state_machine.state.value != "idle":
                        raise RuntimeStateError(
                            "verified task motion requires runtime IDLE; clear faults locally before continuing")
                    self._validate_start_state(trajectory)
                    pre, scene = self._capture()
                    pre_device_state = self.runtime.adapter.get_robot_state()
                    pre_gripper_state = (
                        pre_device_state.gripper.state
                        if pre_device_state.gripper is not None else None
                    )
                    invariant_violations = self._invariant_violations(
                        run,
                        self._invariant_facts(pre, pre_gripper_state),
                    )
                    if invariant_violations:
                        run.violated_invariants.update(invariant_violations)
                        stale_descendants = set()
                        for invariant in invariant_violations:
                            predicate = self._invariant_predicate(invariant)
                            source_id = run.invariant_sources[invariant]
                            descendants, _ = run.graph.mark_stale([predicate])
                            stale_descendants.update(descendants)
                            source_state = run.steps[source_id]
                            source_state.status = "recovery_required"
                            source_state.last_outcome = {
                                "verified": False,
                                "reason": "active_task_invariant_violated_before_next_step",
                                "invariant_violations": invariant_violations,
                                "observation_record_id": pre.observation_record_id,
                                "recovery_required": True,
                            }
                            self._record_verification(
                                f"invariant-check-{uuid.uuid4().hex}",
                                source_id,
                                run.graph.subgoal(source_id).skill,
                                pre.observation_record_id,
                                source_state.last_outcome,
                                None,
                                None,
                                sorted(descendants),
                                "active_task_invariant_violated_before_next_step",
                            )
                        for stale_id in stale_descendants:
                            run.steps[stale_id].status = "stale"
                        run.status = "recovery_required"
                        run.last_failure = {
                            "step_id": step_id,
                            "invariant_violations": invariant_violations,
                            "stale_steps": sorted(stale_descendants),
                        }
                        self._persist_run(run, "preflight_invariant_violated", {
                            "step_id": step_id,
                            "invariant_violations": invariant_violations,
                            "stale_steps": sorted(stale_descendants),
                        })
                        return self._snapshot(run)
                    self._check_preconditions(run.graph.subgoal(step_id), pre)
                    if any(item.startswith("holding(") for item in run.graph.subgoal(step_id).pre):
                        scene.held = plan.expected_effect.object_id
                    if cancel_token.is_set():
                        step_state.status = "blocked"
                        step_state.last_outcome = {
                            "verified": False,
                            "reason": "operator_stop_before_motion",
                            "recovery_required": False,
                        }
                        run.status = "blocked"
                        self._persist_run(run, "step_blocked_before_motion", {
                            "step_id": step_id, "reason": "operator_stop_before_motion"
                        })
                        return self._snapshot(run)
                    if motion_guard is not None:
                        motion_guard()
                    approval_record_id = self._persist_step_approval(
                        run, step_id, skill_label, trajectory,
                        pre.observation_record_id, gripper_command,
                        post_gripper_trajectory,
                    )
                    step_state.status = "executing"
                    step_state.attempts += 1
                    if recovery_action is not None:
                        step_state.recovery_attempts += 1
                    run.status = "running"
                    # Commit the in-flight marker before the runtime is armed.
                    # After a crash it is reconciled as recovery_required.
                    try:
                        self._persist_run(run, "step_execution_started", {
                            "step_id": step_id,
                            "skill": skill_label,
                            "recovery_action": recovery_action,
                            "approval_record_id": approval_record_id,
                            "motion_resumed": False,
                        })
                    except TaskStoreError as store_exc:
                        step_state.status = "blocked"
                        step_state.last_outcome = {
                            "verified": False,
                            "reason": "task_state_persistence_failed_before_motion",
                            "detail": str(store_exc),
                            "motion_started": False,
                            "recovery_required": False,
                        }
                        run.status = "blocked"
                        run.last_failure = {"step_id": step_id, **step_state.last_outcome}
                        raise ManipulationTaskError(
                            "task state could not be persisted; motion was not started"
                        ) from store_exc

                    self.runtime.arm(owner_id, explicit_confirmation=True)
                    result = self.runtime.execute_joint_trajectory(
                        trajectory,
                        operator_id=owner_id,
                        scene=scene,
                        cancel_event=cancel_token,
                        motion_guard=motion_guard,
                    )
                    gripper_result = None
                    post_gripper_result = None
                    pre_lift_observation_id = None
                    if gripper_command is not None:
                        if cancel_token.is_set():
                            raise RuntimeInterlockError("operator stop requested before gripper action")
                        if motion_guard is not None:
                            motion_guard()
                        gripper_result = self.runtime.execute_gripper_command(
                            gripper_command,
                            operator_id=owner_id,
                            cancel_event=cancel_token,
                            motion_guard=motion_guard,
                        )

                    if post_gripper_trajectory is not None:
                        if cancel_token.is_set():
                            raise RuntimeInterlockError("operator stop requested before lift trajectory")
                        if motion_guard is not None:
                            motion_guard()
                        # A grasp is only considered safe to lift after a
                        # fresh persisted image still sees the intended class
                        # and the gripper reports a closed/holding state.
                        lift_observation, lift_scene = self._capture()
                        lift_track = next(
                            (track for track in lift_observation.tracks
                             if track.track_id == plan.expected_effect.object_id),
                            None,
                        )
                        lift_device_state = self.runtime.adapter.get_robot_state()
                        lift_gripper_state = (
                            lift_device_state.gripper.state
                            if lift_device_state.gripper is not None else None
                        )
                        track_age = (
                            time.time() - float(lift_track.last_seen)
                            if lift_track is not None else float("inf")
                        )
                        if (
                            lift_track is None
                            or lift_observation.observation_record_id is None
                            or int(getattr(lift_track, "misses", 0)) != 0
                            or bool(getattr(lift_track, "occluded_by_robot", False))
                            or getattr(lift_track, "class_name", None) != plan.expected_effect.class_name
                            or not math.isfinite(float(lift_track.confidence))
                            or float(lift_track.confidence) < self.verification_confidence
                            or not math.isfinite(track_age)
                            or track_age < -0.10
                            or track_age > self.observation_max_age_s
                            or lift_gripper_state not in {"closed", "holding"}
                        ):
                            raise RuntimeInterlockError(
                                "grasp was not confirmed by a fresh object track and closed gripper; lift motion was withheld")
                        pre_lift_observation_id = lift_observation.observation_record_id
                        lift_scene.held = plan.expected_effect.object_id
                        self._validate_start_state(post_gripper_trajectory)
                        self.runtime.arm(owner_id, explicit_confirmation=True)
                        post_gripper_result = self.runtime.execute_joint_trajectory(
                            post_gripper_trajectory,
                            operator_id=owner_id,
                            scene=lift_scene,
                            cancel_event=cancel_token,
                            motion_guard=motion_guard,
                        )
            except Exception as exc:
                if self.runtime.state_machine.state.value == "armed":
                    try:
                        self.runtime.disarm()
                    except Exception:
                        pass
                step_state.status = "blocked"
                failure = {
                    "execution_id": None,
                    "verified": False,
                    "reason": f"motion_not_completed:{type(exc).__name__}",
                    "detail": str(exc),
                    "recovery_required": False,
                    "safety_verdict": getattr(self.runtime, "last_safety_verdict", None),
                }
                step_state.last_outcome = failure
                run.status = "blocked"
                run.last_failure = {"step_id": step_id, **failure}
                try:
                    self._persist_run(run, "step_execution_blocked", {
                        "step_id": step_id, "reason": failure["reason"]
                    })
                except TaskStoreError as store_exc:
                    failure["task_persistence_error"] = str(store_exc)
                return self._snapshot(run)

            post = None
            verification = None
            post_gripper_state = None
            observation_error = None
            try:
                post, _post_scene = self._capture()
                post_device_state = self.runtime.adapter.get_robot_state()
                post_gripper_state = (
                    post_device_state.gripper.state
                    if post_device_state.gripper is not None else None
                )
                verification = verify_observation(
                    plan.expected_effect,
                    post.tracks,
                    now=time.time(),
                    max_observation_age_s=self.observation_max_age_s,
                    min_confidence=self.verification_confidence,
                    gripper_state=post_gripper_state,
                )
            except Exception as exc:
                observation_error = f"{type(exc).__name__}: {exc}"

            verified = bool(
                verification is not None
                and verification.verified
                and verification.confidence >= self.verification_confidence
                and post is not None
                and post.observation_record_id is not None
            )
            verification_dict = (
                verification.to_dict() if verification is not None else {
                    "matched": False, "verified": False, "reason": observation_error,
                    "confidence": 0.0, "fault_hypotheses": ["f_perception"],
                }
            )
            if observation_error:
                verification_dict["reason"] = observation_error
            candidate_active_invariants = set(run.active_invariants)
            if verified:
                for invariant, source_id in run.invariant_sources.items():
                    if source_id == step_id:
                        candidate_active_invariants.add(invariant)
            invariant_violations = self._invariant_violations(
                run,
                self._invariant_facts(post, post_gripper_state) if post is not None else set(),
                candidate_active_invariants,
            )
            if invariant_violations:
                run.violated_invariants.update(invariant_violations)
                verified = False
                verification_dict["verified"] = False
                verification_dict["reason"] = "task_invariant_violation"
                verification_dict["invariant_violations"] = invariant_violations
            elif verified:
                run.active_invariants = candidate_active_invariants
                run.violated_invariants.difference_update(candidate_active_invariants)
            verification_dict["approach_execution_id"] = result.execution_id
            verification_dict["gripper_execution_id"] = (
                gripper_result.get("execution_id") if gripper_result else None
            )
            verification_dict["lift_execution_id"] = (
                post_gripper_result.execution_id if post_gripper_result else None
            )
            verification_dict["pre_lift_observation_record_id"] = pre_lift_observation_id

            if verified:
                try:
                    self._record_verification(
                        result.execution_id, step_id, skill_label,
                        post.observation_record_id, verification_dict,
                        None, None, [], None,
                    )
                except OSError as exc:
                    # Physical action and visual verification are not enough:
                    # the result is not declared verified unless evidence is
                    # durable in the execution ledger.
                    step_state.status = "blocked"
                    step_state.last_outcome = {
                        "execution_id": result.execution_id,
                        "verified": False,
                        "reason": "verification_ledger_persistence_failed",
                        "detail": str(exc),
                        "observation_record_id": post.observation_record_id,
                        "recovery_required": False,
                    }
                    run.status = "blocked"
                    run.last_failure = {"step_id": step_id, **step_state.last_outcome}
                    try:
                        self._persist_run(run, "verification_ledger_persistence_failed", {
                            "step_id": step_id, "execution_id": result.execution_id
                        })
                    except TaskStoreError as store_exc:
                        step_state.last_outcome["task_persistence_error"] = str(store_exc)
                    return self._snapshot(run)
                step_state.status = "verified"
                step_state.last_outcome = {
                    "execution_id": result.execution_id,
                    "approval_record_id": approval_record_id,
                    "verified": True,
                    "verification": verification_dict,
                    "observation_record_id": post.observation_record_id,
                    "safety_verdict": result.safety_verdict,
                    "gripper_result": gripper_result,
                    "post_gripper_execution_id": (
                        post_gripper_result.execution_id if post_gripper_result else None
                    ),
                    "pre_lift_observation_record_id": pre_lift_observation_id,
                    "recovery_required": False,
                }
                run.status = (
                    "completed" if all(state.status == "verified"
                                        for state in run.steps.values())
                    else "recovery_required" if any(
                        state.status in {"stale", "recovery_required"}
                        for state in run.steps.values())
                    else "ready"
                )
                run.last_failure = None
                step_state.last_recovery = None
                try:
                    self._persist_run(run, "step_effect_verified", {
                        "step_id": step_id,
                        "execution_id": result.execution_id,
                        "observation_record_id": post.observation_record_id,
                    })
                except TaskStoreError as store_exc:
                    step_state.status = "blocked"
                    run.status = "blocked"
                    run.last_failure = {
                        "step_id": step_id,
                        "reason": "task_state_persistence_failed_after_verification",
                        "detail": str(store_exc),
                    }
                    raise
                return self._snapshot(run)

            evidence = self._evidence(pre, post, verification, plan.expected_effect.object_id)
            if invariant_violations:
                evidence["non_target_object_moved"] = True
            skill = plan.skill
            diagnosis = diagnose(evidence, skill)
            probe = suggest_probe(diagnosis)
            corrupted = self._corrupted_predicates(run, step_id, diagnosis.argmax)
            for invariant in invariant_violations:
                corrupted.append(self._invariant_predicate(invariant))
            stale, _final_corrupted = run.graph.mark_stale(corrupted)
            stale_steps = set(stale)
            for invariant in invariant_violations:
                source_id = run.invariant_sources[invariant]
                stale_steps.add(source_id)
            stale_steps = sorted(stale_steps)
            for stale_id in stale_steps:
                # Previously verified downstream effects become uncertain
                # too when an upstream fact they depend on is corrupted.
                run.steps[stale_id].status = "stale"
            decision = choose_recovery(
                diagnosis,
                subgoal_id=step_id,
                loop_guard=run.loop_guard,
                scale=max(0.25, (len(run.graph.topo_order()) - run.graph.topo_order().index(step_id)) / max(1, len(run.graph.topo_order()))),
                evidence=[key for key, value in evidence.items() if value],
                stale_subgoals=stale_steps,
            )
            recovery_dict = decision.to_dict()
            try:
                self._record_verification(
                    result.execution_id, step_id, skill_label,
                    post.observation_record_id if post is not None else None,
                    verification_dict,
                    diagnosis.to_dict(),
                    recovery_dict,
                    stale_steps,
                    "expected_effect_not_verified",
                )
            except OSError as exc:
                step_state.status = "blocked"
                step_state.last_outcome = {
                    "execution_id": result.execution_id,
                    "verified": False,
                    "reason": "diagnosis_ledger_persistence_failed",
                    "detail": str(exc),
                    "recovery_required": False,
                }
                run.status = "blocked"
                run.last_failure = {"step_id": step_id, **step_state.last_outcome}
                try:
                    self._persist_run(run, "diagnosis_ledger_persistence_failed", {
                        "step_id": step_id, "execution_id": result.execution_id
                    })
                except TaskStoreError as store_exc:
                    step_state.last_outcome["task_persistence_error"] = str(store_exc)
                return self._snapshot(run)
            step_state.status = "recovery_required"
            step_state.last_outcome = {
                "execution_id": result.execution_id,
                "verified": False,
                "verification": verification_dict,
                "invariant_violations": invariant_violations,
                "observation_record_id": (
                    post.observation_record_id if post is not None else None),
                "diagnosis": diagnosis.to_dict(),
                "probe_suggestion": (
                    {"name": probe[0], "expected_information_gain": probe[1]}
                    if probe else None),
                "recovery_decision": recovery_dict,
                "recovery_required": True,
                "safety_verdict": result.safety_verdict,
            }
            run.status = "recovery_required"
            run.last_failure = {
                "step_id": step_id,
                "diagnosis": diagnosis.to_dict(),
                "recovery_decision": recovery_dict,
                "stale_steps": stale_steps,
                "invariant_violations": invariant_violations,
            }
            if recovery_action is not None:
                record_recovery_failure(
                    run.loop_guard, step_id, diagnosis.argmax, recovery_action)
            self._persist_run(run, "step_recovery_required", {
                "step_id": step_id,
                "execution_id": result.execution_id,
                "stale_steps": stale_steps,
                "invariant_violations": invariant_violations,
            })
            return self._snapshot(run)

    def revalidate_step(self, owner_id: str, task_id: str, step_id: str) -> dict:
        """Re-check a stale step from a new persisted observation without motion."""
        if self.runtime.ledger_path is None:
            raise ManipulationTaskError("configure a durable per-robot ledger_path before verified manipulation")
        run = self._get(owner_id, task_id)
        with self._lock:
            state = run.steps.get(step_id)
            if state is None:
                raise ManipulationTaskError("unknown task step")
            if state.status not in {"stale", "recovery_required", "interrupted"}:
                raise ManipulationTaskError("only stale, interrupted or failed steps can be revalidated")
            predecessors = [
                parent for parent in run.graph.g.predecessors(step_id)
                if run.steps[parent].status != "verified"
            ]
            if predecessors:
                raise ManipulationTaskError(
                    f"revalidate dependencies first: {sorted(predecessors)}")
            observation, _scene = self._capture()
            expected = run.plans[step_id].expected_effect
            device_state = self.runtime.adapter.get_robot_state()
            gripper_state = (
                device_state.gripper.state
                if device_state.gripper is not None else None
            )
            verification = verify_observation(
                expected,
                observation.tracks,
                now=time.time(),
                max_observation_age_s=self.observation_max_age_s,
                min_confidence=self.verification_confidence,
                gripper_state=gripper_state,
            )
            candidate_active_invariants = set(run.active_invariants)
            if verification.verified:
                for invariant, source_id in run.invariant_sources.items():
                    if source_id == step_id:
                        candidate_active_invariants.add(invariant)
            verification_dict = verification.to_dict()
            invariant_violations = self._invariant_violations(
                run,
                self._invariant_facts(observation, gripper_state),
                candidate_active_invariants,
            )
            if invariant_violations:
                run.violated_invariants.update(invariant_violations)
                verification_dict["verified"] = False
                verification_dict["reason"] = "task_invariant_violation"
                verification_dict["invariant_violations"] = invariant_violations
            state.last_outcome = {
                "verified": bool(verification_dict["verified"]),
                "verification": verification_dict,
                "observation_record_id": observation.observation_record_id,
                "revalidated": True,
                "invariant_violations": invariant_violations,
            }
            self._record_verification(
                f"revalidate-{uuid.uuid4().hex}",
                step_id,
                run.plans[step_id].skill,
                observation.observation_record_id,
                verification_dict,
                None,
                None,
                [],
                None if verification_dict["verified"] else "revalidation_did_not_confirm_effect",
            )
            if verification_dict["verified"] and observation.observation_record_id is not None:
                run.active_invariants = candidate_active_invariants
                run.violated_invariants.difference_update(candidate_active_invariants)
                state.status = "verified"
            else:
                state.status = "recovery_required"
            run.status = (
                "completed" if all(s.status == "verified" for s in run.steps.values())
                else "recovery_required" if any(
                    s.status in {"stale", "recovery_required", "interrupted"}
                    for s in run.steps.values())
                else "ready"
            )
            try:
                self._persist_run(run, "step_revalidated", {
                    "step_id": step_id,
                    "verified": bool(verification_dict["verified"]),
                    "observation_record_id": observation.observation_record_id,
                })
            except TaskStoreError as store_exc:
                state.status = "stale"
                run.status = "interrupted"
                run.last_failure = {
                    "reason": "task_state_persistence_failed_after_revalidation",
                    "detail": str(store_exc),
                    "step_id": step_id,
                }
                raise
            return self._snapshot(run)

