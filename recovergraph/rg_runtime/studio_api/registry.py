"""In-process registry for Robot Studio's local runtime gateway.

This layer does not construct hardware adapters from browser input. The host
process must explicitly attach already-configured LocalRobotRuntime instances
and their camera/calibration services. The web application can only inspect
those registered instances and request operations through their contracts.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from rg_perception.calibration import CalibrationError, CalibrationStore
from rg_perception.pipeline import PerceptionService
from rg_robot.kinematics.kinematics import Kinematics
from rg_robot.kinematics.urdf import UrdfError, load_chain
from rg_runtime.local.runtime import LocalRobotRuntime
from rg_runtime.orchestration import ManipulationTaskManager
from rg_runtime.sessions.lease import ControlLease, LeaseError, LeaseManager


class StudioRegistryError(RuntimeError):
    """A Robot Studio resource could not be resolved or operated on."""


@dataclass
class RobotStudioHandle:
    runtime: LocalRobotRuntime
    authorized_user_ids: frozenset[str]
    perception: PerceptionService | None = None
    calibration_store: CalibrationStore | None = None
    camera_id: str | None = None
    lease_manager: LeaseManager = field(default_factory=LeaseManager)
    lock: threading.RLock = field(default_factory=threading.RLock)
    perception_lock: threading.RLock = field(default_factory=threading.RLock)
    armed_session_id: str | None = None
    disconnecting: bool = False
    task_execution_active: bool = False
    active_motion_cancel_event: threading.Event | None = None
    last_safety_verdict: dict | None = None
    kinematics: Kinematics | None = None
    kinematics_error: str | None = None
    manipulation_manager: ManipulationTaskManager | None = None

    @property
    def robot_id(self) -> str:
        return self.runtime.profile.robot.id

    def active_lease(self) -> ControlLease | None:
        with self.lock:
            lease = self.lease_manager.active(self.robot_id)
            if lease is None and self.armed_session_id is not None:
                # Expiry revokes the web session immediately. An already
                # completed bounded segment returns to IDLE; an ARMED state
                # is disarmed before a new operator may acquire control.
                if self.runtime.state_machine.state.value == "armed":
                    try:
                        self.runtime.disarm()
                    except Exception:
                        pass
                self.armed_session_id = None
            return lease

    def _load_kinematics(self) -> None:
        profile = self.runtime.profile
        model_path = profile.kinematics.model_path
        if profile.kinematics.model_type != "urdf" or not model_path:
            self.kinematics_error = "profile_has_no_urdf_model"
            return
        try:
            chain = load_chain(
                model_path,
                profile.kinematics.base_frame,
                profile.kinematics.tool_frame,
            )
            if chain.joint_names != profile.joint_order:
                self.kinematics_error = "urdf_joint_order_does_not_match_profile"
                return
            self.kinematics = Kinematics(chain)
            self.kinematics_error = None
        except (OSError, UrdfError, ValueError, KeyError) as exc:
            self.kinematics_error = f"kinematic_model_unavailable:{type(exc).__name__}"

    def __post_init__(self) -> None:
        self._load_kinematics()
        if self.manipulation_manager is None:
            task_store_path = (
                self.runtime.ledger_path.with_name(
                    f"{self.runtime.ledger_path.stem}.tasks.sqlite3"
                )
                if self.runtime.ledger_path is not None else None
            )
            self.manipulation_manager = ManipulationTaskManager(
                self.runtime,
                self.perception,
                perception_lock=self.perception_lock,
                task_store_path=task_store_path,
                robot_id=self.robot_id,
            )

    def lease_view(self) -> dict | None:
        lease = self.active_lease()
        return lease.to_dict() if lease is not None else None

    def detail(self) -> dict:
        with self.lock:
            return self._detail()

    def _detail(self) -> dict:
        runtime = self.runtime
        try:
            diagnostics = runtime.diagnostics()
        except Exception as exc:
            diagnostics = {
                "runtime_id": runtime.runtime_id,
                "robot_id": self.robot_id,
                "environment": runtime.environment,
                "state": runtime.state_machine.state.value,
                "connected": False,
                "diagnostics_error": type(exc).__name__,
            }

        state = None
        capabilities = None
        telemetry = None
        if diagnostics.get("connected"):
            try:
                raw_state = runtime.adapter.get_robot_state()
                state = {
                    "connected": bool(raw_state.connected),
                    "fault_active": bool(raw_state.fault_active),
                    "fault_reason": raw_state.fault_reason,
                    "emergency_stop": bool(raw_state.emergency_stop),
                    "timestamp": raw_state.timestamp,
                    "joints": [
                        {
                            "name": joint.name,
                            "commanded": joint.commanded,
                            "measured": joint.measured,
                            "velocity": joint.velocity,
                            "fault": bool(joint.fault),
                        }
                        for joint in raw_state.joints
                    ],
                    "gripper": (
                        {
                            "state": raw_state.gripper.state,
                            "commanded_width": raw_state.gripper.commanded_width,
                            "measured_width": raw_state.gripper.measured_width,
                            "measured_force": raw_state.gripper.measured_force,
                        }
                        if raw_state.gripper is not None else None
                    ),
                }
                capabilities = runtime.adapter.get_capabilities().to_dict()
                sample = runtime.adapter.get_telemetry()
                if sample is not None:
                    telemetry = {
                        "sequence": sample.sequence,
                        "age_s": sample.age(time.time()),
                        "source": (
                            "measured" if capabilities.get("joint_feedback")
                            else "commanded"
                        ),
                        "extras": sample.extras,
                    }
            except Exception as exc:
                diagnostics["telemetry_error"] = type(exc).__name__

        joints = []
        limits = runtime.profile.joint_limits()
        readings = {j["name"]: j for j in (state or {}).get("joints", [])}
        for name in runtime.profile.joint_order:
            reading = readings.get(name, {})
            lower, upper = limits.get(name, (None, None))
            joints.append({
                "name": name,
                "lower": lower,
                "upper": upper,
                "commanded": reading.get("commanded"),
                "measured": reading.get("measured"),
                "velocity": reading.get("velocity"),
                "fault": reading.get("fault", False),
            })

        return {
            "robot": runtime.profile.robot.to_dict(),
            "profile": runtime.profile.to_dict(),
            "diagnostics": diagnostics,
            "state": state,
            "capabilities": capabilities,
            "telemetry": telemetry,
            "joints": joints,
            "lease": self.lease_view(),
            "manual_control": {
                "armed": self.armed_session_id is not None,
                "feedback_required_for_hardware_jog": True,
                "jog_step_max_duration_s": 0.15,
                "jog_speed_limit_rad_s": 0.25,
            },
            "viewer": self.viewer_state(state, capabilities),
            "last_safety_verdict": self.last_safety_verdict,
            "camera_configured": self.perception is not None,
        }

    def viewer_state(self, state: dict | None, capabilities: dict | None) -> dict:
        if self.kinematics is None:
            return {
                "available": False,
                "reason": self.kinematics_error or "kinematic_model_unavailable",
                "links": [],
                "state_source": "none",
            }
        if state is None or not state.get("connected"):
            return {
                "available": False,
                "reason": "robot_disconnected_no_joint_state",
                "links": [],
                "state_source": "none",
            }
        readings = {joint["name"]: joint for joint in state.get("joints", [])}
        feedback = bool(capabilities and capabilities.get("joint_feedback"))
        q = []
        for name in self.runtime.profile.joint_order:
            reading = readings.get(name, {})
            value = reading.get("measured") if feedback else reading.get("commanded")
            if value is None or not math.isfinite(float(value)):
                source = "measured" if feedback else "commanded"
                return {
                    "available": False,
                    "reason": f"{source}_joint_state_unavailable:{name}",
                    "links": [],
                    "state_source": "none",
                }
            q.append(float(value))
        try:
            positions = self.kinematics.link_positions(q)
        except (ValueError, FloatingPointError) as exc:
            return {
                "available": False,
                "reason": f"forward_kinematics_failed:{type(exc).__name__}",
                "links": [],
                "state_source": "none",
            }
        return {
            "available": True,
            "reason": None,
            "links": [
                {"name": name, "position_m": [float(v) for v in xyz]}
                for name, xyz in positions.items()
            ],
            "state_source": "measured" if feedback else "commanded",
        }


class RobotStudioRegistry:
    """Explicit registry of preconfigured robot runtimes for a local host."""

    def __init__(self) -> None:
        self._handles: dict[str, RobotStudioHandle] = {}
        self._lock = threading.RLock()

    def register(
        self,
        runtime: LocalRobotRuntime,
        *,
        perception: PerceptionService | None = None,
        calibration_store: CalibrationStore | None = None,
        camera_id: str | None = None,
        authorized_user_ids: set[str] | list[str] | tuple[str, ...] | None = None,
    ) -> RobotStudioHandle:
        if not isinstance(runtime, LocalRobotRuntime):
            raise TypeError("runtime must be a LocalRobotRuntime")
        robot_id = runtime.profile.robot.id
        if not robot_id or not robot_id.strip():
            raise ValueError("runtime profile has no robot ID")
        if not authorized_user_ids:
            raise ValueError("authorized_user_ids must include at least one trusted application user ID")
        allowed_users = frozenset(
            value.strip() for value in authorized_user_ids
            if isinstance(value, str) and value.strip()
        )
        if not allowed_users:
            raise ValueError("authorized_user_ids must include non-empty user IDs")
        handle = RobotStudioHandle(
            runtime=runtime,
            authorized_user_ids=allowed_users,
            perception=perception,
            calibration_store=calibration_store,
            camera_id=camera_id or (
                perception.calibration.camera_id
                if perception is not None and perception.calibration is not None
                else None
            ),
        )
        with self._lock:
            if robot_id in self._handles:
                raise StudioRegistryError(f"robot {robot_id!r} is already registered")
            self._handles[robot_id] = handle
        return handle

    def unregister(self, robot_id: str) -> None:
        with self._lock:
            handle = self._handles.pop(robot_id, None)
        if handle is None:
            return
        try:
            with handle.lock:
                handle.disconnecting = True
                if handle.active_motion_cancel_event is not None:
                    handle.active_motion_cancel_event.set()
                if handle.manipulation_manager is not None:
                    handle.manipulation_manager.request_stop()
                lease = handle.active_lease()
                if lease is not None:
                    try:
                        handle.runtime.stop()
                    except Exception:
                        pass
                    handle.lease_manager.release(lease)
                handle.armed_session_id = None
            # Runtime disconnect takes the execution lock and therefore must
            # run after releasing the lease/registry lock.
            handle.runtime.disconnect()
        finally:
            if handle.perception is not None:
                with handle.perception_lock:
                    try:
                        handle.perception.stop()
                    except Exception:
                        # Registry removal must not leak a camera worker if
                        # the source has already failed or disconnected.
                        pass

    def get(self, robot_id: str, user_id: str) -> RobotStudioHandle:
        with self._lock:
            handle = self._handles.get(robot_id)
        if handle is None or user_id not in handle.authorized_user_ids:
            # Do not reveal whether another tenant owns this robot.
            raise KeyError(f"robot {robot_id!r} is not available to this operator")
        return handle

    def is_authorized_user(self, user_id: str) -> bool:
        """Return whether an operator is allow-listed for any registered robot.

        This deliberately reveals no robot IDs or per-robot membership.
        """
        if not isinstance(user_id, str) or not user_id:
            return False
        with self._lock:
            return any(
                user_id in handle.authorized_user_ids
                for handle in self._handles.values()
            )

    def list(self, user_id: str) -> list[dict]:
        with self._lock:
            handles = [
                handle for handle in self._handles.values()
                if user_id in handle.authorized_user_ids
            ]
        return [handle.detail() for handle in handles]

    def __len__(self) -> int:
        with self._lock:
            return len(self._handles)
