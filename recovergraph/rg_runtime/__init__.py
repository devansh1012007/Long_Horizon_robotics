"""rg_runtime: local robot execution, safety, sessions and telemetry.

The local runtime is authoritative for actual robot execution. It must keep
enforcing safety limits when the browser closes, the cloud is unreachable,
the internet drops or the controller reports an error.
"""
from .execution.ledger import (
    ExecutionLedger,
    HardwareLedgerEntry,
    LedgerStage,
)
from .execution.state_machine import (
    ExecutionState,
    InvalidTransition,
    RobotExecutionStateMachine,
)
from .local import (
    CommissioningRecord,
    CommissioningValidationError,
    LocalRobotRuntime,
    RuntimeExecutionResult,
    RuntimeInterlockError,
    RuntimeStateError,
)
from .safety.articulated_supervisor import (
    ArticulatedSafetySupervisor,
    ArticulatedSafetyVerdict,
    SceneSnapshot,
)
from .sessions.lease import ControlLease, LeaseError, LeaseManager
from .telemetry.types import TelemetryBuffer

__all__ = [
    "ArticulatedSafetySupervisor", "ArticulatedSafetyVerdict",
    "CommissioningRecord", "CommissioningValidationError", "ControlLease",
    "ExecutionLedger", "ExecutionState", "HardwareLedgerEntry",
    "InvalidTransition", "LeaseError", "LeaseManager", "LedgerStage",
    "LocalRobotRuntime", "RobotExecutionStateMachine",
    "RuntimeExecutionResult", "RuntimeInterlockError", "RuntimeStateError",
    "SceneSnapshot", "TelemetryBuffer",
]
