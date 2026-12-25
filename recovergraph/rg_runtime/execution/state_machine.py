"""Robot safety state machine (platform spec §8.4).

Required states: Disconnected, Connected, Unconfigured, Calibration
required, Idle, Armed, Executing, Paused, Recovering, Faulted, Emergency
stopped. Transitions are explicit; an emergency stop or serious
communications failure must never lead to automatic motion resumption
(§8.4). Reset requires a local hardware reset where applicable, valid
telemetry, operator acknowledgement and a fresh safety assessment.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class ExecutionState(str, Enum):
    DISCONNECTED = "disconnected"
    CONNECTED = "connected"
    UNCONFIGURED = "unconfigured"
    CALIBRATION_REQUIRED = "calibration_required"
    IDLE = "idle"
    ARMED = "armed"
    EXECUTING = "executing"
    PAUSED = "paused"
    RECOVERING = "recovering"
    FAULTED = "faulted"
    EMERGENCY_STOPPED = "emergency_stopped"


_TRANSITIONS: dict = {
    ExecutionState.DISCONNECTED: {ExecutionState.CONNECTED},
    ExecutionState.CONNECTED: {ExecutionState.UNCONFIGURED,
                               ExecutionState.CALIBRATION_REQUIRED,
                               ExecutionState.IDLE,
                               ExecutionState.DISCONNECTED,
                               ExecutionState.EMERGENCY_STOPPED},
    ExecutionState.UNCONFIGURED: {ExecutionState.CALIBRATION_REQUIRED,
                                  ExecutionState.CONNECTED,
                                  ExecutionState.DISCONNECTED},
    ExecutionState.CALIBRATION_REQUIRED: {ExecutionState.IDLE,
                                          ExecutionState.CONNECTED,
                                          ExecutionState.DISCONNECTED},
    ExecutionState.IDLE: {ExecutionState.ARMED, ExecutionState.FAULTED,
                         ExecutionState.EMERGENCY_STOPPED,
                         ExecutionState.CALIBRATION_REQUIRED,
                         ExecutionState.DISCONNECTED},
    ExecutionState.ARMED: {ExecutionState.EXECUTING, ExecutionState.IDLE,
                           ExecutionState.PAUSED, ExecutionState.FAULTED,
                           ExecutionState.EMERGENCY_STOPPED},
    ExecutionState.EXECUTING: {ExecutionState.PAUSED, ExecutionState.IDLE,
                               ExecutionState.RECOVERING,
                               ExecutionState.FAULTED,
                               ExecutionState.EMERGENCY_STOPPED},
    ExecutionState.PAUSED: {ExecutionState.ARMED, ExecutionState.EXECUTING,
                            ExecutionState.IDLE, ExecutionState.FAULTED,
                            ExecutionState.EMERGENCY_STOPPED},
    ExecutionState.RECOVERING: {ExecutionState.IDLE,
                                ExecutionState.EXECUTING,
                                ExecutionState.FAULTED,
                                ExecutionState.EMERGENCY_STOPPED},
    # §8.4: faulted / e-stopped states may only leave via explicit reset.
    ExecutionState.FAULTED: {ExecutionState.DISCONNECTED},
    ExecutionState.EMERGENCY_STOPPED: {ExecutionState.DISCONNECTED},
}


class InvalidTransition(RuntimeError):
    """Illegal or implicit state change attempted (§8.4)."""


@dataclass
class RobotExecutionStateMachine:
    state: ExecutionState = ExecutionState.DISCONNECTED
    history: list = field(default_factory=list)

    def transition(self, target: ExecutionState, reason: str = "") -> None:
        """Explicit transition only — there is no implicit resume."""
        if target not in _TRANSITIONS[self.state]:
            raise InvalidTransition(
                f"illegal transition {self.state.value} -> {target.value}"
                f"{f' ({reason})' if reason else ''} (§8.4)")
        self.history.append((self.state, target, reason))
        self.state = target

    @property
    def can_move(self) -> bool:
        return self.state in (ExecutionState.ARMED, ExecutionState.EXECUTING,
                              ExecutionState.RECOVERING)

    def assert_may_start_motion(self) -> None:
        """Only armed states may begin autonomous execution (§8.4)."""
        if self.state is not ExecutionState.ARMED:
            raise InvalidTransition(
                f"motion requires ARMED, current state {self.state.value}")
