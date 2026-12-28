"""Offline-capable local runtime for supervised, bounded robot execution.

The runtime is authoritative for local execution. It does not call the cloud
engine and does not infer hardware state from requested commands. Hardware
motion requires a matching commissioning record, a fresh device heartbeat /
telemetry stream, explicit operator acknowledgement and a positive safety
verdict before each trajectory is sent.
"""
from __future__ import annotations

import json
import math
import time
import threading
import uuid
from dataclasses import dataclass
from pathlib import Path

from rg_robot.interfaces.robot_adapter import (
    CommandAck,
    GripperCommand,
    RobotAdapter,
    StopMode,
)
from rg_robot.profiles.robot_profile import RobotProfile
from rg_robot.trajectory.joint_trajectory import JointTrajectory
from rg_runtime.execution.ledger import (
    ExecutionLedger,
    HardwareLedgerEntry,
    LedgerStage,
    append_jsonl,
)
from rg_runtime.execution.state_machine import (
    ExecutionState,
    InvalidTransition,
    RobotExecutionStateMachine,
)
from .commissioning import CommissioningRecord, CommissioningValidationError
from .instance_lock import (
    RuntimeInstanceLock,
    RuntimeInstanceLockError,
    default_runtime_instance_lock_path,
)


class RuntimeInterlockError(RuntimeError):
    """A local hardware or safety interlock blocked an operation."""


class RuntimeStateError(RuntimeError):
    """The runtime is not in a state that allows the requested operation."""


@dataclass
class RuntimeExecutionResult:
    execution_id: str
    environment: str
    acknowledged_segments: int
    final_ack: CommandAck | None
    safety_verdict: dict


class LocalRobotRuntime:
    """A single-robot local process wrapping a profile and an adapter."""

    def __init__(
        self,
        profile: RobotProfile,
        adapter: RobotAdapter,
        *,
        commissioning: CommissioningRecord | None = None,
        safety_supervisor=None,
        telemetry_stale_after_s: float = 1.0,
        ledger_path: str | Path | None = None,
        instance_lock_path: str | Path | None = None,
    ):
        if not math.isfinite(telemetry_stale_after_s) or telemetry_stale_after_s <= 0:
            raise ValueError("telemetry_stale_after_s must be finite and positive")
        self.profile = profile
        self.adapter = adapter
        self.commissioning = commissioning
        self.safety_supervisor = safety_supervisor
        self.telemetry_stale_after_s = telemetry_stale_after_s
        self.ledger_path = Path(ledger_path).expanduser() if ledger_path else None
        self.runtime_id = f"runtime-{uuid.uuid4().hex[:12]}"
        self.state_machine = RobotExecutionStateMachine()
        self.ledger = ExecutionLedger()
        self._execution_lock = threading.RLock()
        self._lifecycle_lock = threading.RLock()
        self._connected = False
        self._last_diagnostics: list[str] = []
        simulation_environments = {
            "kinematic_simulation",
            "esp32_protocol_simulation",
            "mujoco_simulation",
        }
        if instance_lock_path is not None:
            self.instance_lock = RuntimeInstanceLock(instance_lock_path)
        elif self.environment not in simulation_environments:
            self.instance_lock = RuntimeInstanceLock(
                default_runtime_instance_lock_path(self.profile.robot.id)
            )
        else:
            self.instance_lock = None

    @property
    def environment(self) -> str:
        return getattr(self.adapter, "environment", "unknown")

    def connect(self) -> dict:
        with self._lifecycle_lock:
            return self._connect_locked()

    def _connect_locked(self) -> dict:
        if self._connected:
            raise RuntimeStateError("runtime is already connected")
        self.profile.validate()
        if self.instance_lock is not None:
            try:
                self.instance_lock.acquire(
                    robot_id=self.profile.robot.id,
                    runtime_id=self.runtime_id,
                )
            except RuntimeInstanceLockError as exc:
                raise RuntimeInterlockError(str(exc)) from exc

        adapter_connect_attempted = False
        try:
            adapter_connect_attempted = True
            self.adapter.connect(self.profile)
            capabilities = self.adapter.get_capabilities()
            if capabilities.device_id != self.profile.robot.id:
                raise RuntimeInterlockError(
                    "connected device ID does not match robot profile")
            expected_adapter = self.profile.robot.adapter
            reported_adapter = capabilities.adapter
            adapter_matches = (
                reported_adapter == expected_adapter
                or (
                    expected_adapter == "vendor_sdk"
                    and reported_adapter.startswith("vendor:")
                )
            )
            if not adapter_matches:
                raise RuntimeInterlockError(
                    "connected adapter does not match robot profile")
            if capabilities.actuator_count != len(self.profile.joint_order):
                raise RuntimeInterlockError(
                    "connected actuator count does not match profile joint count")
            state = self.adapter.get_robot_state()
            if not state.connected:
                raise RuntimeInterlockError(
                    "adapter handshake completed but device is disconnected"
                )
            self._connected = True
            self.state_machine.transition(
                ExecutionState.CONNECTED, "device handshake complete"
            )
            if self.environment == "hardware":
                blockers = self._commissioning_blockers()
                if blockers:
                    self._last_diagnostics = blockers
                    self.state_machine.transition(
                        ExecutionState.CALIBRATION_REQUIRED,
                        "hardware commissioning is incomplete",
                    )
                else:
                    self.state_machine.transition(
                        ExecutionState.IDLE, "commissioning record validated"
                    )
            else:
                self.state_machine.transition(
                    ExecutionState.IDLE, "non-hardware adapter connected"
                )
            return self.diagnostics()
        except Exception:
            cleanup_succeeded = not adapter_connect_attempted
            if adapter_connect_attempted:
                try:
                    self.adapter.disconnect()
                    cleanup_succeeded = True
                except Exception:
                    cleanup_succeeded = False
            self._connected = False
            if cleanup_succeeded:
                if self.instance_lock is not None and self.instance_lock.held:
                    self.instance_lock.release()
                if self.state_machine.state is not ExecutionState.DISCONNECTED:
                    try:
                        self.state_machine.transition(
                            ExecutionState.DISCONNECTED,
                            "adapter connection attempt was rolled back",
                        )
                    except InvalidTransition:
                        pass
            else:
                # Keep the process lock when transport teardown cannot be
                # confirmed. An operator may retry disconnect; a second
                # runtime must not be allowed to claim the possibly-live arm.
                if self.state_machine.state not in (
                    ExecutionState.DISCONNECTED, ExecutionState.FAULTED,
                ):
                    try:
                        self.state_machine.transition(
                            ExecutionState.FAULTED,
                            "adapter teardown failed after connection attempt",
                        )
                    except InvalidTransition:
                        pass
            raise

    def _commissioning_blockers(self) -> list[str]:
        if self.commissioning is None:
            return ["no hardware commissioning record is loaded"]
        try:
            capabilities = self.adapter.get_capabilities()
            return self.commissioning.validate(
                self.profile,
                emergency_stop_input=capabilities.emergency_stop_input,
            )
        except CommissioningValidationError as exc:
            return [str(exc)]

    def diagnostics(self) -> dict:
        connected = False
        capabilities = None
        state = None
        telemetry_age = None
        if self._connected:
            capabilities = self.adapter.get_capabilities().to_dict()
            state = self.adapter.get_robot_state()
            connected = bool(state.connected)
            telemetry = self.adapter.get_telemetry()
            if telemetry is not None:
                telemetry_age = telemetry.age(time.time())
        blockers = (
            self._commissioning_blockers()
            if self.environment == "hardware" else []
        )
        self._last_diagnostics = blockers
        return {
            "runtime_id": self.runtime_id,
            "robot_id": self.profile.robot.id,
            "profile_version": self.profile.version,
            "calibration_version": self.profile.calibration_version,
            "environment": self.environment,
            "state": self.state_machine.state.value,
            "connected": connected,
            "capabilities": capabilities,
            "fault_active": bool(state and state.fault_active),
            "fault_reason": state.fault_reason if state else None,
            "emergency_stop": bool(state and state.emergency_stop),
            "telemetry_age_s": telemetry_age,
            "commissioning_blockers": blockers,
            "runtime_instance_lock": (
                self.instance_lock.diagnostics()
                if self.instance_lock is not None
                else {"enabled": False, "held": False, "path": None, "owner": None}
            ),
            "cloud_dependency": False,
        }

    def _require_connected(self) -> None:
        if not self._connected:
            raise RuntimeStateError("local runtime is not connected")
        state = self.adapter.get_robot_state()
        if not state.connected:
            if self.state_machine.state not in (
                ExecutionState.FAULTED, ExecutionState.EMERGENCY_STOPPED,
                ExecutionState.DISCONNECTED,
            ):
                self.state_machine.transition(
                    ExecutionState.FAULTED, "device connection was lost")
            raise RuntimeInterlockError("robot connection is lost")
        if state.emergency_stop:
            if self.state_machine.state is not ExecutionState.EMERGENCY_STOPPED:
                self.state_machine.transition(
                    ExecutionState.EMERGENCY_STOPPED, "physical e-stop asserted")
            raise RuntimeInterlockError("physical emergency stop is asserted")
        if state.fault_active:
            if self.state_machine.state not in (
                ExecutionState.FAULTED, ExecutionState.EMERGENCY_STOPPED,
            ):
                self.state_machine.transition(
                    ExecutionState.FAULTED, state.fault_reason or "device fault")
            raise RuntimeInterlockError(
                state.fault_reason or "device reports an active fault")

    def _require_fresh_telemetry(self) -> None:
        telemetry = self.adapter.get_telemetry()
        if telemetry is None:
            raise RuntimeInterlockError("no device telemetry has been received")
        age = telemetry.age(time.time())
        if not math.isfinite(age) or age < 0:
            raise RuntimeInterlockError(
                f"device telemetry timestamp is invalid or from the future ({age:.3f}s)")
        if age > self.telemetry_stale_after_s:
            raise RuntimeInterlockError(
                f"device telemetry is stale ({age:.3f}s old)")

    def arm(self, operator_id: str, *, explicit_confirmation: bool = False) -> None:
        self._require_connected()
        if self.state_machine.state is ExecutionState.CALIBRATION_REQUIRED:
            blockers = self._commissioning_blockers()
            if blockers:
                raise RuntimeInterlockError(
                    "hardware commissioning blocks arming: " + "; ".join(blockers))
            self.state_machine.transition(
                ExecutionState.IDLE, "commissioning record revalidated")
        if self.state_machine.state is not ExecutionState.IDLE:
            raise RuntimeStateError(
                f"arming requires idle state, got {self.state_machine.state.value}")
        if not isinstance(operator_id, str) or not operator_id.strip():
            raise RuntimeInterlockError("operator_id is required")
        if explicit_confirmation is not True:
            raise RuntimeInterlockError(
                "arming requires explicit operator confirmation")
        capabilities = self.adapter.get_capabilities()
        capabilities.require("joint_control")
        if self.environment == "hardware":
            blockers = self._commissioning_blockers()
            if blockers:
                raise RuntimeInterlockError(
                    "hardware commissioning blocks arming: " + "; ".join(blockers))
            if not capabilities.emergency_stop_input:
                raise RuntimeInterlockError(
                    "hardware motion requires a validated physical e-stop input")
        self._require_fresh_telemetry()
        self.state_machine.transition(
            ExecutionState.ARMED, f"operator {operator_id.strip()} acknowledged arming")

    def execute_joint_trajectory(
        self,
        trajectory: JointTrajectory,
        *,
        operator_id: str,
        scene=None,
        cancel_event=None,
        motion_guard=None,
    ) -> RuntimeExecutionResult:
        """Serialize motion commands while leaving stop out-of-band.

        The stop endpoint intentionally does not take this execution lock, so
        a software stop can reach the adapter during a long trajectory.
        """
        with self._execution_lock:
            return self._execute_joint_trajectory_locked(
                trajectory,
                operator_id=operator_id,
                scene=scene,
                cancel_event=cancel_event,
                motion_guard=motion_guard,
            )

    def _execute_joint_trajectory_locked(
        self,
        trajectory: JointTrajectory,
        *,
        operator_id: str,
        scene=None,
        cancel_event=None,
        motion_guard=None,
    ) -> RuntimeExecutionResult:
        self._require_connected()
        self._require_fresh_telemetry()
        self.state_machine.assert_may_start_motion()
        if self.state_machine.state is not ExecutionState.ARMED:
            raise RuntimeStateError("trajectory execution requires an armed runtime")
        if not isinstance(trajectory, JointTrajectory):
            raise TypeError("trajectory must be a JointTrajectory")
        if trajectory.joint_names != self.profile.joint_order:
            raise RuntimeInterlockError(
                "trajectory joint order does not exactly match the robot profile")
        if len(trajectory.times) < 2 or trajectory.duration <= 0:
            raise RuntimeInterlockError(
                "trajectory must contain at least two points and positive duration")
        if not (isinstance(operator_id, str) and operator_id.strip()):
            raise RuntimeInterlockError("operator_id is required")

        if (self.environment == "hardware" and self.profile.safety.require_camera
                and scene is None):
            raise RuntimeInterlockError(
                "profile requires a current camera scene before physical motion")
        if self.safety_supervisor is None:
            raise RuntimeInterlockError(
                "no independent safety supervisor is configured")

        state = self.adapter.get_robot_state()
        verdict = self.safety_supervisor.review_trajectory(
            trajectory,
            scene=scene,
            now=time.time(),
            hardware_fault=state.fault_active or state.emergency_stop,
        )
        if not verdict.accepted:
            raise RuntimeInterlockError(
                f"safety supervisor rejected trajectory: {verdict.reason}")

        if cancel_event is not None and cancel_event.is_set():
            raise RuntimeInterlockError("trajectory cancelled before motion began")

        execution_id = self.ledger.new_execution_id()
        environment = self.environment
        final_ack: CommandAck | None = None
        acknowledged = 0
        start_index = len(self.ledger.entries)

        self._record(execution_id, "trajectory", LedgerStage.PLANNED,
                     environment, planned_target={
                         "joint_names": list(trajectory.joint_names),
                         "duration_s": trajectory.duration,
                     }, safety_verdict=verdict.to_dict())
        self._record(execution_id, "trajectory", LedgerStage.ACCEPTED,
                     environment, safety_verdict=verdict.to_dict())
        # Persist the safety-approved plan before the first actuator command.
        self._persist_ledger_slice(start_index)
        persisted_index = len(self.ledger.entries)
        self.state_machine.transition(
            ExecutionState.EXECUTING, "independent safety supervisor approved trajectory")

        try:
            for index in range(1, len(trajectory.times)):
                if cancel_event is not None and cancel_event.is_set():
                    raise RuntimeInterlockError("trajectory cancelled by operator stop")
                if motion_guard is not None:
                    motion_guard()
                self._require_connected()
                self._require_fresh_telemetry()
                duration_s = float(
                    trajectory.times[index] - trajectory.times[index - 1])
                if not math.isfinite(duration_s) or duration_s <= 0:
                    raise RuntimeInterlockError(
                        "trajectory segment times must be strictly increasing")
                target = {
                    name: float(value)
                    for name, value in zip(
                        trajectory.joint_names, trajectory.positions[index])
                }
                command_id = f"{execution_id}-seg-{index:04d}"
                step_id = f"segment-{index:04d}"
                self._record(
                    execution_id, step_id, LedgerStage.COMMAND_SENT,
                    environment, planned_target=target,
                    safety_verdict=verdict.to_dict(),
                    command_id=command_id,
                )
                # A process crash after command transmission must leave a
                # durable record that the command was issued.
                self._persist_ledger_slice(persisted_index)
                persisted_index = len(self.ledger.entries)
                final_ack = self.adapter.move_to_joint_positions(
                    target, duration_s, command_id=command_id)
                if not final_ack.accepted or final_ack.command_id != command_id:
                    raise RuntimeInterlockError(
                        "device acknowledgement does not match the submitted command")
                acknowledged += 1
                self._record(
                    execution_id, step_id, LedgerStage.DRIVER_ACKED,
                    environment, planned_target=target,
                    command_id=command_id,
                    adapter_status=final_ack.status,
                )
                telemetry = self.adapter.get_telemetry()
                capabilities = self.adapter.get_capabilities()
                if telemetry is not None and capabilities.joint_feedback:
                    self._record(
                        execution_id, step_id, LedgerStage.MEASURED,
                        environment, planned_target=target,
                        command_id=command_id,
                        adapter_status="measured_telemetry_received",
                    )
                self._persist_ledger_slice(persisted_index)
                persisted_index = len(self.ledger.entries)
                if cancel_event is not None and cancel_event.is_set():
                    raise RuntimeInterlockError("trajectory cancelled by operator stop")
                if motion_guard is not None:
                    motion_guard()
            self.state_machine.transition(
                ExecutionState.IDLE, "all trajectory segments acknowledged")
        except Exception as exc:
            try:
                self.adapter.stop(StopMode.HOLD)
            except Exception:
                pass
            if self.state_machine.state is ExecutionState.EXECUTING:
                self.state_machine.transition(
                    ExecutionState.FAULTED, f"trajectory aborted: {exc}")
            self._record(
                execution_id, "trajectory", LedgerStage.COMMAND_SENT,
                environment, failure_reason=str(exc),
            )
            self._persist_ledger_slice(persisted_index)
            raise

        self._persist_ledger_slice(persisted_index)
        return RuntimeExecutionResult(
            execution_id=execution_id,
            environment=environment,
            acknowledged_segments=acknowledged,
            final_ack=final_ack,
            safety_verdict=verdict.to_dict(),
        )

    def execute_gripper_command(
        self,
        command: GripperCommand,
        *,
        operator_id: str,
        cancel_event=None,
        motion_guard=None,
    ) -> dict:
        """Execute one profile-bounded gripper command under the runtime lock.

        This is intentionally a single operator-approved command, not an
        automated grasp loop. The adapter must advertise gripper capability
        and return current gripper telemetry for subsequent effect verification.
        """
        with self._execution_lock:
            self._require_connected()
            self._require_fresh_telemetry()
            if self.state_machine.state not in (
                ExecutionState.IDLE, ExecutionState.ARMED
            ):
                raise RuntimeStateError(
                    f"gripper command requires IDLE or ARMED, got {self.state_machine.state.value}")
            if not isinstance(command, GripperCommand):
                raise TypeError("command must be a GripperCommand")
            if not isinstance(operator_id, str) or not operator_id.strip():
                raise RuntimeInterlockError("operator_id is required")
            if self.ledger_path is None:
                raise RuntimeInterlockError(
                    "durable execution ledger_path is required before manipulation")

            capabilities = self.adapter.get_capabilities()
            capabilities.require("gripper")
            spec = self.profile.gripper
            if spec is None:
                raise RuntimeInterlockError("robot profile has no validated gripper specification")
            if command.force is not None:
                raise RuntimeInterlockError(
                    "force commands are disabled until a validated gripper force limit is configured")
            if command.width is not None and command.open is not None:
                raise RuntimeInterlockError(
                    "gripper command must specify width or open/close, not both")
            if command.width is None:
                if not isinstance(command.open, bool):
                    raise RuntimeInterlockError("gripper command must specify width or open/close")
                width = spec.max_width if command.open else spec.min_width
            else:
                width = float(command.width)
            if not math.isfinite(width) or not spec.min_width <= width <= spec.max_width:
                raise RuntimeInterlockError(
                    f"gripper width must be within [{spec.min_width:.4f}, {spec.max_width:.4f}] m")
            normalized = GripperCommand(width=width)

            if cancel_event is not None and cancel_event.is_set():
                raise RuntimeInterlockError("gripper command cancelled before motion")
            if motion_guard is not None:
                motion_guard()

            state = self.adapter.get_robot_state()
            if state.fault_active or state.emergency_stop:
                raise RuntimeInterlockError("device fault or physical emergency stop blocks gripper motion")

            # Re-arm while holding the execution lock, only after cancellation,
            # lease and device checks. This prevents a stop from being followed
            # by a late arm transition from the task manager.
            if self.state_machine.state is ExecutionState.IDLE:
                self.arm(operator_id, explicit_confirmation=True)
            elif self.state_machine.state is not ExecutionState.ARMED:
                raise RuntimeStateError("runtime left ARMED before gripper command")

            execution_id = self.ledger.new_execution_id()
            start_index = len(self.ledger.entries)
            environment = self.environment

            def record(stage: LedgerStage, **kwargs) -> None:
                self.ledger.record(HardwareLedgerEntry(
                    execution_id=execution_id,
                    step_id="gripper-command",
                    robot_id=self.profile.robot.id,
                    skill="gripper_command",
                    environment=environment,
                    stage=stage,
                    **kwargs,
                ))

            record(
                LedgerStage.PLANNED,
                planned_target={"width_m": width},
            )
            record(LedgerStage.ACCEPTED, planned_target={"width_m": width})
            # A writable durable ledger is required before sending the
            # actuator command; failed persistence therefore prevents motion.
            self._persist_ledger_slice(start_index)
            persisted_index = len(self.ledger.entries)
            self.state_machine.transition(
                ExecutionState.EXECUTING, "operator-approved gripper command")
            try:
                if cancel_event is not None and cancel_event.is_set():
                    raise RuntimeInterlockError("gripper command cancelled before adapter call")
                if motion_guard is not None:
                    motion_guard()
                record(
                    LedgerStage.COMMAND_SENT,
                    planned_target={"width_m": width},
                    command_id=None,
                )
                self._persist_ledger_slice(persisted_index)
                persisted_index = len(self.ledger.entries)

                ack = self.adapter.command_gripper(normalized)
                if not ack.accepted or not ack.command_id:
                    raise RuntimeInterlockError(
                        f"gripper command was not accepted: {ack.reason or ack.status}")
                record(
                    LedgerStage.DRIVER_ACKED,
                    planned_target={"width_m": width},
                    command_id=ack.command_id,
                    adapter_status=ack.status,
                )
                self._persist_ledger_slice(persisted_index)
                persisted_index = len(self.ledger.entries)

                measured = self.adapter.get_robot_state()
                gripper = measured.gripper
                if gripper is not None and (
                    gripper.measured_width is not None
                    or (isinstance(gripper.state, str) and gripper.state.lower() != "unknown")
                ):
                    record(
                        LedgerStage.MEASURED,
                        planned_target={"width_m": width},
                        command_id=ack.command_id,
                        adapter_status=f"gripper_state:{gripper.state}",
                    )
                    self._persist_ledger_slice(persisted_index)
                    persisted_index = len(self.ledger.entries)
                if cancel_event is not None and cancel_event.is_set():
                    raise RuntimeInterlockError("gripper command cancelled by operator stop")
                if motion_guard is not None:
                    motion_guard()
                self.state_machine.transition(
                    ExecutionState.IDLE, "gripper command acknowledged")
            except Exception as exc:
                try:
                    self.adapter.stop(StopMode.HOLD)
                except Exception:
                    pass
                if self.state_machine.state is ExecutionState.EXECUTING:
                    self.state_machine.transition(
                        ExecutionState.FAULTED, f"gripper command aborted: {exc}")
                record(
                    LedgerStage.COMMAND_SENT,
                    planned_target={"width_m": width},
                    failure_reason=str(exc),
                )
                self._persist_ledger_slice(persisted_index)
                raise

            return {
                "execution_id": execution_id,
                "environment": environment,
                "command_id": ack.command_id,
                "width_m": width,
                "gripper_state": gripper.state if gripper is not None else None,
                "measured_width_m": gripper.measured_width if gripper is not None else None,
                "acknowledged": True,
            }

    def _record(
        self,
        execution_id: str,
        step_id: str,
        stage: LedgerStage,
        environment: str,
        **kwargs,
    ) -> None:
        self.ledger.record(HardwareLedgerEntry(
            execution_id=execution_id,
            step_id=step_id,
            robot_id=self.profile.robot.id,
            skill="joint_trajectory",
            environment=environment,
            stage=stage,
            **kwargs,
        ))

    def _persist_ledger_slice(self, start_index: int) -> None:
        if self.ledger_path is None:
            return
        append_jsonl(self.ledger_path, self.ledger.entries[start_index:])

    def persist_ledger_entries(self, start_index: int) -> None:
        """Serialize and persist ledger entries appended from start_index onward."""
        with self._execution_lock:
            if isinstance(start_index, bool) or not isinstance(start_index, int):
                raise ValueError("start_index must be an integer")
            if start_index < 0 or start_index > len(self.ledger.entries):
                raise ValueError("start_index is outside the current ledger")
            self._persist_ledger_slice(start_index)

    def disarm(self) -> None:
        if self.state_machine.state is not ExecutionState.ARMED:
            return
        self.state_machine.transition(ExecutionState.IDLE, "operator disarmed")

    def stop(self, mode: StopMode = StopMode.HOLD) -> None:
        self._require_connected()
        self.adapter.stop(mode)
        if self.state_machine.state is ExecutionState.EXECUTING:
            self.state_machine.transition(ExecutionState.PAUSED, "operator stop requested")
        elif self.state_machine.state is ExecutionState.ARMED:
            self.state_machine.transition(ExecutionState.IDLE, "operator stop requested")

    def disconnect(self) -> None:
        # Serialize connect/disconnect lifecycle operations. The execution lock
        # then waits for bounded motion work; stop remains out-of-band.
        with self._lifecycle_lock:
            with self._execution_lock:
                self._disconnect_locked()

    def _disconnect_locked(self) -> None:
        if not self._connected:
            if self.instance_lock is not None and self.instance_lock.held:
                # A previous connection attempt could not confirm teardown.
                # Retry it before releasing exclusive process ownership.
                self.adapter.disconnect()
                self.instance_lock.release()
                if self.state_machine.state is not ExecutionState.DISCONNECTED:
                    try:
                        self.state_machine.transition(
                            ExecutionState.DISCONNECTED,
                            "adapter teardown confirmed after failed connect",
                        )
                    except InvalidTransition:
                        pass
            return
        current = self.state_machine.state
        if current in (
            ExecutionState.ARMED,
            ExecutionState.EXECUTING,
            ExecutionState.PAUSED,
        ):
            try:
                self.adapter.stop(StopMode.HOLD)
            except Exception:
                pass
        # Keep the instance lock and the current execution state until adapter
        # teardown has succeeded. In-flight bounded motion may settle into PAUSED
        # while stop() unblocks it, so normalize the state only after disconnect.
        self.adapter.disconnect()
        self._connected = False
        current = self.state_machine.state
        if current is ExecutionState.ARMED:
            self.state_machine.transition(
                ExecutionState.IDLE, "runtime disconnect"
            )
            current = ExecutionState.IDLE
        elif current is ExecutionState.EXECUTING:
            self.state_machine.transition(
                ExecutionState.PAUSED, "runtime disconnect"
            )
            current = ExecutionState.PAUSED
        if current in (ExecutionState.PAUSED, ExecutionState.RECOVERING):
            self.state_machine.transition(
                ExecutionState.FAULTED, "execution interrupted by disconnect"
            )
            current = ExecutionState.FAULTED
        if current is not ExecutionState.DISCONNECTED:
            self.state_machine.transition(
                ExecutionState.DISCONNECTED, "local adapter disconnected"
            )
        if self.instance_lock is not None and self.instance_lock.held:
            self.instance_lock.release()

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.disconnect()
        return False
