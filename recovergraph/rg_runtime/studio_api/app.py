"""Authenticated FastAPI surface for the Robot Studio local gateway.

Only the same-host Next.js gateway should call this service. Bind uvicorn to
127.0.0.1 and require a shared server-side secret. The browser never receives
that secret and never talks directly to actuator adapters.
"""
from __future__ import annotations

import base64
import hmac
import math
import os
import threading
import time
from pathlib import Path

from fastapi import FastAPI, Header, HTTPException, Request
from fastapi.responses import JSONResponse
from pydantic import BaseModel, Field

from rg_perception.calibration import CalibrationError, CalibrationWizard
from rg_robot.compatibility import build_compatibility_report
from rg_robot.profiles.robot_profile import RobotProfile, RobotProfileError
from rg_robot.trajectory.joint_trajectory import JointTrajectory
from rg_runtime.local.runtime import RuntimeInterlockError
from rg_runtime.safety.articulated_supervisor import SceneSnapshot
from rg_runtime.sessions.lease import LeaseError

from .registry import RobotStudioHandle, RobotStudioRegistry
from rg_runtime.orchestration.task_store import TaskStoreError


class LeaseRequest(BaseModel):
    mode: str = Field(default="manual", pattern="^manual$")
    ttl_s: float = Field(default=15.0, ge=3.0, le=30.0)


class LeaseHeartbeat(BaseModel):
    session_id: str = Field(min_length=8, max_length=128)
    ttl_s: float = Field(default=15.0, ge=3.0, le=30.0)


class LeaseRelease(BaseModel):
    session_id: str = Field(min_length=8, max_length=128)


class ArmRequest(BaseModel):
    session_id: str = Field(min_length=8, max_length=128)
    explicit_confirmation: bool


class JogStepRequest(BaseModel):
    session_id: str = Field(min_length=8, max_length=128)
    joint: str = Field(min_length=1, max_length=128)
    direction: int = Field(ge=-1, le=1)
    speed_rad_s: float = Field(default=0.12, gt=0.0, le=0.25)
    duration_s: float = Field(default=0.12, gt=0.0, le=0.15)


class StopRequest(BaseModel):
    session_id: str | None = Field(default=None, min_length=8, max_length=128)


class PlanarCalibrationRequest(BaseModel):
    image_points: list[list[float]] = Field(min_length=4, max_length=100)
    world_points: list[list[float]] = Field(min_length=4, max_length=100)
    image_width: int = Field(gt=0, le=16384)
    image_height: int = Field(gt=0, le=16384)
    table_z: float = Field(default=0.0, ge=-10.0, le=10.0)


class TaskCreateRequest(BaseModel):
    task_graph: dict
    step_plans: dict[str, dict]


class ProfileValidationRequest(BaseModel):
    profile: dict | None = None
    profile_yaml: str | None = Field(default=None, min_length=1, max_length=64 * 1024)


class TaskStepRequest(BaseModel):
    session_id: str = Field(min_length=32, max_length=128)
    explicit_confirmation: bool


class TaskRecoveryRequest(TaskStepRequest):
    action: str = Field(min_length=1, max_length=64)


class AppState:
    def __init__(self, registry: RobotStudioRegistry, token: str):
        self.registry = registry
        self.token = token


def create_app(registry: RobotStudioRegistry, *, gateway_token: str | None = None) -> FastAPI:
    token = gateway_token or os.getenv("ROBOT_STUDIO_GATEWAY_TOKEN")
    if not token or len(token) < 32:
        raise ValueError(
            "ROBOT_STUDIO_GATEWAY_TOKEN must contain at least 32 characters")

    app = FastAPI(
        title="RecoverGraph Robot Studio Local Gateway",
        version="0.1.0",
        docs_url=None,
        redoc_url=None,
    )
    app.state.robot_studio = AppState(registry, token)

    @app.middleware("http")
    async def require_trusted_application_gateway(request: Request, call_next):
        if request.url.path.startswith("/api/v1/"):
            supplied = request.headers.get("X-RG-Gateway-Token", "")
            operator = request.headers.get("X-RG-Operator-ID", "")
            if (not hmac.compare_digest(supplied, app.state.robot_studio.token)
                    or not operator or len(operator) > 128):
                return JSONResponse(
                    {"detail": "authenticated application gateway required"},
                    status_code=401,
                )
        return await call_next(request)

    def handle_for(robot_id: str, user_id: str) -> RobotStudioHandle:
        try:
            return registry.get(robot_id, user_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc

    def require_lease(handle: RobotStudioHandle, user_id: str, session_id: str):
        lease = handle.active_lease()
        if lease is None:
            raise HTTPException(status_code=423, detail="robot has no active control lease")
        if lease.user_id != user_id or lease.session_id != session_id or lease.mode != "manual":
            raise HTTPException(status_code=403, detail="control lease does not belong to this operator session")
        return lease

    @app.get("/health")
    async def health():
        return {"status": "ok", "service": "robot-studio-local", "robots": len(registry)}

    @app.get("/api/v1/robots")
    def list_robots(_operator: str = Header(alias="X-RG-Operator-ID"),
                          gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        # Reuse the same constant-time gateway validation used by control APIs.
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        return {"robots": registry.list(_operator)}

    @app.get("/api/v1/robots/{robot_id}")
    def get_robot(robot_id: str,
                        operator: str = Header(alias="X-RG-Operator-ID"),
                        gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        return handle.detail()

    @app.post("/api/v1/robots/{robot_id}/connect")
    def connect_robot(robot_id: str, operator: str = Header(alias="X-RG-Operator-ID"),
                            gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        with handle.lock:
            if handle.disconnecting:
                raise HTTPException(status_code=409, detail="robot disconnect is already in progress")
            if handle.runtime.state_machine.state.value != "disconnected":
                return handle.detail()
            try:
                handle.runtime.connect()
            except Exception as exc:
                raise HTTPException(status_code=409, detail=str(exc)) from exc
            return handle.detail()

    @app.post("/api/v1/robots/{robot_id}/disconnect")
    def disconnect_robot(robot_id: str, operator: str = Header(alias="X-RG-Operator-ID"),
                         gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        with handle.lock:
            if handle.disconnecting:
                raise HTTPException(status_code=409, detail="robot disconnect is already in progress")
            lease = handle.active_lease()
            if lease is not None and lease.user_id != operator:
                raise HTTPException(
                    status_code=423,
                    detail="another operator holds the control lease; ask them to release it before disconnecting",
                )
            handle.disconnecting = True
            if handle.active_motion_cancel_event is not None:
                handle.active_motion_cancel_event.set()
            if handle.manipulation_manager is not None:
                handle.manipulation_manager.request_stop()
            if lease is not None:
                try:
                    if handle.runtime.state_machine.state.value not in ("faulted", "emergency_stopped"):
                        handle.runtime.stop()
                except Exception:
                    pass
                handle.lease_manager.release(lease)
            handle.armed_session_id = None
        # Do not hold handle.lock while waiting for the runtime execution lock:
        # an in-flight segment may need the lease check callback to return.
        try:
            handle.runtime.disconnect()
        finally:
            with handle.lock:
                handle.disconnecting = False
        return handle.detail()

    @app.post("/api/v1/robots/{robot_id}/control-lease")
    def acquire_lease(robot_id: str, payload: LeaseRequest,
                            operator: str = Header(alias="X-RG-Operator-ID"),
                            gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        with handle.lock:
            if handle.disconnecting:
                raise HTTPException(status_code=409, detail="robot disconnect is in progress")
            # Reconcile expiry with the runtime's armed state before allowing
            # a new operator to become the single lease holder.
            handle.active_lease()
            if not handle.runtime.diagnostics().get("connected"):
                raise HTTPException(status_code=409, detail="connect the local robot before requesting control")
            try:
                lease = handle.lease_manager.acquire(
                    robot_id, operator, mode=payload.mode, ttl_s=payload.ttl_s)
            except LeaseError as exc:
                raise HTTPException(status_code=423, detail=str(exc)) from exc
        return {"lease": lease.to_dict()}

    @app.post("/api/v1/robots/{robot_id}/control-lease/heartbeat")
    def heartbeat_lease(robot_id: str, payload: LeaseHeartbeat,
                              operator: str = Header(alias="X-RG-Operator-ID"),
                              gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        lease = require_lease(handle, operator, payload.session_id)
        with handle.lock:
            lease = require_lease(handle, operator, payload.session_id)
            try:
                handle.lease_manager.renew(lease, ttl_s=payload.ttl_s)
            except LeaseError as exc:
                raise HTTPException(status_code=423, detail=str(exc)) from exc
        return {"lease": lease.to_dict()}

    @app.delete("/api/v1/robots/{robot_id}/control-lease")
    def release_lease(robot_id: str, payload: LeaseRelease,
                            operator: str = Header(alias="X-RG-Operator-ID"),
                            gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        lease = require_lease(handle, operator, payload.session_id)
        with handle.lock:
            lease = require_lease(handle, operator, payload.session_id)
            if handle.active_motion_cancel_event is not None:
                handle.active_motion_cancel_event.set()
            if handle.manipulation_manager is not None:
                handle.manipulation_manager.request_stop()
            try:
                handle.runtime.stop()
            except Exception:
                pass
            handle.runtime.disarm()
            handle.armed_session_id = None
            handle.lease_manager.release(lease)
        return {"released": True, "robot_id": robot_id}

    @app.post("/api/v1/robots/{robot_id}/arm")
    def arm_robot(robot_id: str, payload: ArmRequest,
                        operator: str = Header(alias="X-RG-Operator-ID"),
                        gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        require_lease(handle, operator, payload.session_id)
        if payload.explicit_confirmation is not True:
            raise HTTPException(status_code=400, detail="explicit arming confirmation is required")
        with handle.lock:
            if handle.disconnecting:
                raise HTTPException(status_code=409, detail="robot disconnect is in progress")
            if handle.task_execution_active:
                raise HTTPException(status_code=409, detail="a verified manipulation step is active")
            require_lease(handle, operator, payload.session_id)
            try:
                handle.runtime.arm(operator, explicit_confirmation=True)
            except Exception as exc:
                raise HTTPException(status_code=409, detail=str(exc)) from exc
            handle.armed_session_id = payload.session_id
        return {"armed": True, "robot_id": robot_id, "state": handle.runtime.state_machine.state.value}

    @app.post("/api/v1/robots/{robot_id}/jog-step")
    def jog_step(robot_id: str, payload: JogStepRequest,
                       operator: str = Header(alias="X-RG-Operator-ID"),
                       gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        require_lease(handle, operator, payload.session_id)
        if payload.direction not in (-1, 1):
            raise HTTPException(status_code=422, detail="direction must be -1 or +1")
        runtime = handle.runtime
        cancel_event = threading.Event()

        # Validate and reserve the one active jog under the short control
        # lock. Never hold this lock while waiting for runtime execution:
        # a task's per-segment lease callback and the stop endpoint need it.
        with handle.lock:
            if handle.disconnecting:
                raise HTTPException(status_code=409, detail="robot disconnect is in progress")
            if handle.task_execution_active:
                raise HTTPException(status_code=409, detail="a verified manipulation step is active")
            require_lease(handle, operator, payload.session_id)
            if handle.armed_session_id != payload.session_id:
                raise HTTPException(status_code=423, detail="explicitly arm the robot before jogging")
            if handle.active_motion_cancel_event is not None:
                raise HTTPException(status_code=423, detail="another jog is in progress or stopping")
            try:
                runtime._require_connected()
                runtime._require_fresh_telemetry()
                capabilities = runtime.adapter.get_capabilities()
                capabilities.require("joint_control")
                if runtime.environment == "hardware" and not capabilities.joint_feedback:
                    raise RuntimeInterlockError(
                        "hardware jog is disabled because this device does not report measured joint feedback")
                telemetry = runtime.adapter.get_telemetry()
                if telemetry is None:
                    raise RuntimeInterlockError("no current joint telemetry is available")
                telemetry_timestamp = float(telemetry.state.timestamp)
                if (not math.isfinite(telemetry_timestamp)
                        or telemetry_timestamp > time.time() + 0.05):
                    raise RuntimeInterlockError("joint telemetry timestamp is invalid or from the future")
                readings = {joint.name: joint for joint in telemetry.state.joints}
                if payload.joint not in runtime.profile.joint_order:
                    raise RuntimeInterlockError("joint is not in the selected robot profile")
                current = []
                for name in runtime.profile.joint_order:
                    reading = readings.get(name)
                    value = (reading.measured if capabilities.joint_feedback
                             else (reading.measured if reading and reading.measured is not None
                                   else reading.commanded if reading else None))
                    if value is None or not math.isfinite(float(value)):
                        raise RuntimeInterlockError(f"no usable joint value for {name}")
                    current.append(float(value))
                index = runtime.profile.joint_order.index(payload.joint)
                delta = payload.direction * payload.speed_rad_s * payload.duration_s
                target = list(current)
                target[index] += delta
                limits = runtime.profile.actuator(payload.joint)
                if limits is None or not limits.contains(target[index]):
                    raise RuntimeInterlockError("jog step would exceed the configured joint position limit")

                scene = None
                if runtime.environment == "hardware" and runtime.profile.safety.require_camera:
                    if handle.perception is None:
                        raise RuntimeInterlockError("profile requires a configured camera/perception service")
                    with handle.perception_lock:
                        observation = handle.perception.observe()
                    if not observation.usable_for_motion_review:
                        raise RuntimeInterlockError(
                            f"camera/perception gate rejected jog: {observation.reason or observation.persistence_error}")
                    scene_dict = observation.to_safety_scene()
                    objects = []
                    for detection in observation.detections:
                        radius = max(detection.dimensions) * 0.5 if detection.dimensions else 0.0
                        objects.append((detection.object_id, detection.position, radius))
                    scene = SceneSnapshot(
                        objects=objects,
                        last_observation=float(scene_dict["timestamp"]),
                        calibration_version=int(scene_dict["calibration_version"]),
                    )

                if runtime.state_machine.state.value == "idle":
                    runtime.arm(operator, explicit_confirmation=True)
                trajectory = JointTrajectory(
                    runtime.profile.joint_order,
                    [0.0, payload.duration_s],
                    [current, target],
                )
                handle.active_motion_cancel_event = cancel_event
            except HTTPException:
                raise
            except Exception as exc:
                handle.last_safety_verdict = {
                    "accepted": False,
                    "reason": str(exc),
                    "violations": [{"check": "runtime_rejection", "detail": str(exc)}],
                    "checked_profile_version": runtime.profile.version,
                    "checked_calibration_version": runtime.profile.calibration_version,
                    "checked_at": time.time(),
                }
                raise HTTPException(status_code=409, detail=str(exc)) from exc

        try:
            result = runtime.execute_joint_trajectory(
                trajectory,
                operator_id=operator,
                scene=scene,
                cancel_event=cancel_event,
                motion_guard=lambda: require_lease(handle, operator, payload.session_id),
            )
            with handle.lock:
                handle.last_safety_verdict = result.safety_verdict
                if runtime.state_machine.state.value != "armed":
                    if handle.armed_session_id == payload.session_id:
                        handle.armed_session_id = None
            return {
                "accepted": True,
                "execution_id": result.execution_id,
                "environment": result.environment,
                "joint": payload.joint,
                "target_rad": target[index],
                "duration_s": payload.duration_s,
                "safety_verdict": result.safety_verdict,
            }
        except HTTPException:
            raise
        except Exception as exc:
            with handle.lock:
                if runtime.state_machine.state.value != "armed":
                    if handle.armed_session_id == payload.session_id:
                        handle.armed_session_id = None
                handle.last_safety_verdict = {
                    "accepted": False,
                    "reason": str(exc),
                    "violations": [{"check": "runtime_rejection", "detail": str(exc)}],
                    "checked_profile_version": runtime.profile.version,
                    "checked_calibration_version": runtime.profile.calibration_version,
                    "checked_at": time.time(),
                }
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        finally:
            with handle.lock:
                if handle.active_motion_cancel_event is cancel_event:
                    handle.active_motion_cancel_event = None

    @app.post("/api/v1/robots/{robot_id}/stop")
    def stop_robot(robot_id: str, payload: StopRequest,
                         operator: str = Header(alias="X-RG-Operator-ID"),
                         gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        with handle.lock:
            try:
                state = handle.runtime.adapter.get_robot_state()
            except Exception as exc:
                raise HTTPException(status_code=409, detail=f"robot state unavailable: {type(exc).__name__}") from exc
            if state.emergency_stop:
                # The physical circuit is already in control. Do not attempt a
                # software reset or report that the browser cleared the stop.
                return {
                    "stopped": False,
                    "physical_estop": True,
                    "reason": "physical emergency stop is asserted",
                }
            try:
                if handle.active_motion_cancel_event is not None:
                    handle.active_motion_cancel_event.set()
                if handle.manipulation_manager is not None:
                    handle.manipulation_manager.request_stop()
                handle.runtime.stop()
                handle.runtime.disarm()
            except Exception as exc:
                raise HTTPException(status_code=409, detail=str(exc)) from exc
            handle.armed_session_id = None
        return {"stopped": True, "physical_estop": False}

    @app.post("/api/v1/profiles/validate")
    def validate_imported_profile(
        payload: ProfileValidationRequest,
        operator: str = Header(alias="X-RG-Operator-ID"),
        gateway_token: str = Header(alias="X-RG-Gateway-Token"),
    ):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        if not registry.is_authorized_user(operator):
            raise HTTPException(status_code=401, detail="trusted application operator required")
        if (payload.profile is None) == (payload.profile_yaml is None):
            raise HTTPException(
                status_code=422,
                detail="provide exactly one of profile (JSON object) or profile_yaml",
            )
        try:
            profile = (
                RobotProfile.from_yaml_string(payload.profile_yaml)
                if payload.profile_yaml is not None
                else RobotProfile.from_dict(payload.profile)
            )
        except (RobotProfileError, TypeError, ValueError, KeyError) as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        return {
            "valid": True,
            "profile": profile.to_dict(),
            "profile_id": profile.robot.id,
            "adapter": profile.robot.adapter,
            "joint_count": len(profile.joint_order),
            "coordinate_convention": profile.coordinate_convention.to_dict(),
            "activation": "host_configuration_required",
            "message": (
                "Profile is structurally valid. This endpoint does not activate it, "
                "change a live runtime, inspect a user-supplied URDF path, or approve commissioning."
            ),
        }

    @app.get("/api/v1/robots/{robot_id}/profile")
    def export_robot_profile(
        robot_id: str,
        operator: str = Header(alias="X-RG-Operator-ID"),
        gateway_token: str = Header(alias="X-RG-Gateway-Token"),
    ):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        profile = handle.runtime.profile
        capabilities = None
        try:
            if handle.runtime.diagnostics().get("connected"):
                capabilities = handle.runtime.adapter.get_capabilities()
        except Exception:
            capabilities = None
        compatibility = build_compatibility_report(
            profile,
            capabilities,
            environment=handle.runtime.environment,
            model_path_base=Path.cwd(),
            validated_chain=(
                handle.kinematics.chain if handle.kinematics is not None else None
            ),
        )
        return {
            "profile": profile.to_dict(),
            "json": profile.to_json(),
            "yaml": profile.to_yaml_string(),
            "compatibility": compatibility.to_dict(),
            "read_only": True,
        }

    @app.get("/api/v1/robots/{robot_id}/tasks")
    def list_manipulation_tasks(
        robot_id: str,
        operator: str = Header(alias="X-RG-Operator-ID"),
        gateway_token: str = Header(alias="X-RG-Gateway-Token"),
    ):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.manipulation_manager is None:
            raise HTTPException(status_code=503, detail="manipulation task manager is unavailable")
        return {"tasks": handle.manipulation_manager.list_tasks(operator)}

    @app.post("/api/v1/robots/{robot_id}/tasks")
    def create_manipulation_task(
        robot_id: str,
        payload: TaskCreateRequest,
        operator: str = Header(alias="X-RG-Operator-ID"),
        gateway_token: str = Header(alias="X-RG-Gateway-Token"),
    ):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.manipulation_manager is None:
            raise HTTPException(status_code=503, detail="manipulation task manager is unavailable")
        try:
            return handle.manipulation_manager.create_task(
                operator, payload.task_graph, payload.step_plans)
        except TaskStoreError as exc:
            raise HTTPException(status_code=503, detail="task state storage is unavailable") from exc
        except (ValueError, TypeError) as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc

    @app.get("/api/v1/robots/{robot_id}/tasks/{task_id}")
    def get_manipulation_task(
        robot_id: str,
        task_id: str,
        operator: str = Header(alias="X-RG-Operator-ID"),
        gateway_token: str = Header(alias="X-RG-Gateway-Token"),
    ):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.manipulation_manager is None:
            raise HTTPException(status_code=503, detail="manipulation task manager is unavailable")
        try:
            return handle.manipulation_manager.get_task(operator, task_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail="task is not available to this operator") from exc


    @app.get("/api/v1/robots/{robot_id}/tasks/{task_id}/history")
    def manipulation_task_history(
        robot_id: str,
        task_id: str,
        operator: str = Header(alias="X-RG-Operator-ID"),
        gateway_token: str = Header(alias="X-RG-Gateway-Token"),
    ):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.manipulation_manager is None:
            raise HTTPException(status_code=503, detail="manipulation task manager is unavailable")
        try:
            return {
                "task_id": task_id,
                "events": handle.manipulation_manager.get_task_history(operator, task_id),
                "durable": handle.manipulation_manager.task_store is not None,
            }
        except KeyError as exc:
            raise HTTPException(status_code=404, detail="task is not available to this operator") from exc
        except TaskStoreError as exc:
            raise HTTPException(status_code=503, detail="task history storage is unavailable") from exc

    @app.post("/api/v1/robots/{robot_id}/tasks/{task_id}/steps/{step_id}/execute")
    def execute_manipulation_step(
        robot_id: str,
        task_id: str,
        step_id: str,
        payload: TaskStepRequest,
        operator: str = Header(alias="X-RG-Operator-ID"),
        gateway_token: str = Header(alias="X-RG-Gateway-Token"),
    ):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.manipulation_manager is None:
            raise HTTPException(status_code=503, detail="manipulation task manager is unavailable")
        # Capture before the control lock so a stop racing this request
        # invalidates it rather than being cleared by task-manager entry.
        cancel_generation = handle.manipulation_manager.stop_generation
        with handle.lock:
            if handle.disconnecting:
                raise HTTPException(status_code=409, detail="robot disconnect is in progress")
            if handle.task_execution_active:
                raise HTTPException(status_code=409, detail="another manipulation step is active")
            if handle.active_motion_cancel_event is not None:
                raise HTTPException(status_code=409, detail="a manual jog is in progress or stopping")
            require_lease(handle, operator, payload.session_id)
            handle.task_execution_active = True
        try:
            return handle.manipulation_manager.execute_step(
                operator, task_id, step_id,
                explicit_confirmation=payload.explicit_confirmation,
                motion_guard=lambda: require_lease(handle, operator, payload.session_id),
                cancel_generation=cancel_generation,
            )
        except KeyError as exc:
            raise HTTPException(status_code=404, detail="task is not available to this operator") from exc
        except HTTPException:
            raise
        except (RuntimeError, ValueError, TypeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        finally:
            with handle.lock:
                handle.task_execution_active = False
                if handle.runtime.state_machine.state.value != "armed":
                    if handle.armed_session_id == payload.session_id:
                        handle.armed_session_id = None

    @app.post("/api/v1/robots/{robot_id}/tasks/{task_id}/steps/{step_id}/recover")
    def execute_approved_recovery(
        robot_id: str,
        task_id: str,
        step_id: str,
        payload: TaskRecoveryRequest,
        operator: str = Header(alias="X-RG-Operator-ID"),
        gateway_token: str = Header(alias="X-RG-Gateway-Token"),
    ):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.manipulation_manager is None:
            raise HTTPException(status_code=503, detail="manipulation task manager is unavailable")
        cancel_generation = handle.manipulation_manager.stop_generation
        with handle.lock:
            if handle.disconnecting:
                raise HTTPException(status_code=409, detail="robot disconnect is in progress")
            if handle.task_execution_active:
                raise HTTPException(status_code=409, detail="another manipulation step is active")
            require_lease(handle, operator, payload.session_id)
            handle.task_execution_active = True
        try:
            return handle.manipulation_manager.execute_step(
                operator, task_id, step_id,
                explicit_confirmation=payload.explicit_confirmation,
                recovery_action=payload.action,
                motion_guard=lambda: require_lease(handle, operator, payload.session_id),
                cancel_generation=cancel_generation,
            )
        except KeyError as exc:
            raise HTTPException(status_code=404, detail="task is not available to this operator") from exc
        except HTTPException:
            raise
        except (RuntimeError, ValueError, TypeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        finally:
            with handle.lock:
                handle.task_execution_active = False
                if handle.runtime.state_machine.state.value != "armed":
                    if handle.armed_session_id == payload.session_id:
                        handle.armed_session_id = None

    @app.post("/api/v1/robots/{robot_id}/tasks/{task_id}/steps/{step_id}/revalidate")
    def revalidate_manipulation_step(
        robot_id: str,
        task_id: str,
        step_id: str,
        operator: str = Header(alias="X-RG-Operator-ID"),
        gateway_token: str = Header(alias="X-RG-Gateway-Token"),
    ):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.manipulation_manager is None:
            raise HTTPException(status_code=503, detail="manipulation task manager is unavailable")
        with handle.lock:
            if handle.disconnecting:
                raise HTTPException(status_code=409, detail="robot disconnect is in progress")
            if handle.task_execution_active:
                raise HTTPException(status_code=409, detail="a manipulation step is active")
        try:
            return handle.manipulation_manager.revalidate_step(
                operator, task_id, step_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail="task is not available to this operator") from exc
        except (OSError, RuntimeError, ValueError, TypeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.get("/api/v1/robots/{robot_id}/camera")
    def camera_snapshot(robot_id: str,
                              operator: str = Header(alias="X-RG-Operator-ID"),
                              gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.perception is None:
            return {
                "available": False, "frozen": True,
                "reason": "no_camera_perception_service_registered",
                "camera_health": None, "frame": None, "image_data_url": None,
            }
        with handle.perception_lock:
            frame, preview_error, camera_health = handle.perception.preview(
                camera_id=handle.camera_id
            )
        image_data_url = None
        if frame is not None:
            try:
                import cv2
                bgr = cv2.cvtColor(frame.image, cv2.COLOR_RGB2BGR)
                height, width = bgr.shape[:2]
                scale = min(1.0, 1280.0 / width, 720.0 / height)
                if scale < 1.0:
                    preview_width = max(1, int(round(width * scale)))
                    preview_height = max(1, int(round(height * scale)))
                    bgr = cv2.resize(
                        bgr,
                        (preview_width, preview_height),
                        interpolation=cv2.INTER_AREA,
                    )
                ok, encoded = cv2.imencode(
                    ".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 78]
                )
                if ok:
                    image_data_url = "data:image/jpeg;base64," + base64.b64encode(
                        encoded.tobytes()
                    ).decode("ascii")
                else:
                    preview_error = "camera_frame_encoding_failed"
            except Exception:
                preview_error = "camera_frame_encoding_unavailable"
        available = frame is not None and image_data_url is not None
        return {
            "available": available,
            "frozen": not available,
            "preview_only": True,
            "reason": preview_error or (
                None if available else "camera_frame_preview_unavailable"
            ),
            "camera_health": camera_health,
            "frame": frame.to_dict() if frame is not None else None,
            "image_data_url": image_data_url,
            # The preview path deliberately does not invoke the detector. A
            # persisted perception sample is created only by observe() for
            # motion review, never merely because this panel is polling.
            "objects": [],
        }

    @app.get("/api/v1/robots/{robot_id}/calibration")
    def calibration_status(robot_id: str,
                                 operator: str = Header(alias="X-RG-Operator-ID"),
                                 gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.calibration_store is None or handle.camera_id is None:
            return {"available": False, "reason": "calibration_store_not_configured"}
        try:
            with handle.perception_lock:
                artifact = handle.calibration_store.load_current(handle.camera_id)
                versions = handle.calibration_store.versions(handle.camera_id)
            return {
                "available": True,
                "camera_id": artifact.camera_id,
                "version": artifact.version,
                "approved": artifact.approved,
                "active_for_runtime": bool(
                    artifact.approved
                    and handle.runtime.profile.calibration_version == artifact.version
                    and handle.perception is not None
                    and handle.perception.calibration is not None
                    and handle.perception.calibration.version == artifact.version
                ),
                "approved_by": artifact.approved_by,
                "created_at": artifact.created_at,
                "image_width": artifact.image_width,
                "image_height": artifact.image_height,
                "usable_for_planar_perception": artifact.usable_for_planar_perception,
                "usable_for_3d_perception": artifact.usable_for_3d_perception,
                "homography_rms_m": artifact.homography.rms_m if artifact.homography else None,
                "max_reprojection_rms_m": artifact.max_reprojection_rms_m,
                "extrinsics_rms_m": artifact.extrinsics_rms_m,
                "versions": versions,
            }
        except CalibrationError as exc:
            with handle.perception_lock:
                versions = handle.calibration_store.versions(handle.camera_id)
            return {"available": False, "reason": str(exc), "versions": versions}

    @app.post("/api/v1/robots/{robot_id}/calibration/fit-planar")
    def fit_planar_calibration(robot_id: str, payload: PlanarCalibrationRequest,
                                     operator: str = Header(alias="X-RG-Operator-ID"),
                                     gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.calibration_store is None or handle.camera_id is None:
            raise HTTPException(status_code=409, detail="calibration store is not configured")
        if handle.perception is None:
            raise HTTPException(status_code=409, detail="a camera/perception service must be registered for calibration")
        try:
            with handle.perception_lock:
                camera = handle.perception.camera
                if not camera.is_open():
                    raise CalibrationError("camera source is not open")
                frame = camera.capture(calibration_version=0)
                if frame is None or not frame.is_usable(time.time(), max_age_s=1.0):
                    raise CalibrationError("camera did not provide a fresh, usable calibration frame")
                if frame.camera_id != handle.camera_id:
                    raise CalibrationError("fresh camera frame identity does not match the selected camera")
                if (frame.width != payload.image_width
                        or frame.height != payload.image_height):
                    raise CalibrationError(
                        f"submitted image size {payload.image_width}x{payload.image_height} "
                        f"does not match fresh camera frame {frame.width}x{frame.height}"
                    )
                if len(payload.image_points) != len(payload.world_points):
                    raise CalibrationError("image_points and world_points must have the same number of rows")
                for pixel, world in zip(payload.image_points, payload.world_points):
                    if len(pixel) != 2 or len(world) != 2:
                        raise CalibrationError("each image/world correspondence must be a 2D point")
                    values = [float(pixel[0]), float(pixel[1]), float(world[0]), float(world[1])]
                    if not all(math.isfinite(value) for value in values):
                        raise CalibrationError("calibration correspondences must be finite")
                    px, py, wx, wy = values
                    if not (0.0 <= px < payload.image_width
                            and 0.0 <= py < payload.image_height):
                        raise CalibrationError("image point lies outside the supplied camera frame dimensions")
                    if not handle.runtime.profile.workspace.contains(
                        [wx, wy, payload.table_z]
                    ):
                        raise CalibrationError("workspace point lies outside the selected robot profile bounds")

                wizard = CalibrationWizard(handle.camera_id, handle.calibration_store)
                current = None
                try:
                    current = handle.calibration_store.load_current(handle.camera_id)
                except CalibrationError:
                    current = None
                if current is not None and (
                    current.image_width != payload.image_width
                    or current.image_height != payload.image_height
                ):
                    # Resolution changes create a new version while preserving
                    # the prior approved artifact in the store.
                    wizard.reset_capture_state()
                artifact = wizard.fit_tabletop(
                    payload.image_points, payload.world_points,
                    image_width=payload.image_width,
                    image_height=payload.image_height,
                    table_z=payload.table_z,
                    approve=False,
                )
            return {
                "available": True, "approved": False,
                "version": artifact.version,
                "rms_m": artifact.homography.rms_m,
                "max_rms_m": artifact.max_reprojection_rms_m,
                "message": "Calibration saved pending explicit operator approval.",
            }
        except (CalibrationError, ValueError) as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc

    @app.post("/api/v1/robots/{robot_id}/calibration/approve")
    def approve_calibration(robot_id: str,
                                  operator: str = Header(alias="X-RG-Operator-ID"),
                                  gateway_token: str = Header(alias="X-RG-Gateway-Token")):
        if not hmac.compare_digest(gateway_token, app.state.robot_studio.token):
            raise HTTPException(status_code=401, detail="trusted application gateway required")
        handle = handle_for(robot_id, operator)
        if handle.calibration_store is None or handle.camera_id is None:
            raise HTTPException(status_code=409, detail="calibration store is not configured")
        try:
            with handle.perception_lock:
                current = handle.calibration_store.load_current(handle.camera_id)
                if current.approved:
                    # Approval is idempotent. A client retry after a lost
                    # response must not mint another immutable version.
                    artifact = current
                else:
                    wizard = CalibrationWizard(handle.camera_id, handle.calibration_store)
                    artifact = wizard.approve_current(operator)
            return {
                "available": True, "approved": True,
                "version": artifact.version,
                "approved_by": artifact.approved_by,
                "rms_m": artifact.homography.rms_m if artifact.homography else artifact.extrinsics_rms_m,
            }
        except (CalibrationError, ValueError) as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc

    return app
