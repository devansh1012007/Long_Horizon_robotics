"""rg_runtime: the local robot runtime (platform spec §3.2, §12).

The local runtime is authoritative for actual robot execution. It must
keep enforcing safety limits when the browser closes, the cloud becomes
unreachable, the internet drops, a WebSocket disconnects, authentication
is lost, the camera stream fails or the controller reports an error
(§3.2). The browser may request actions; this runtime decides whether
they execute.

Subpackages:
  safety    Independent articulated safety supervisor (§8)
  sessions  Device sessions and operator control leases (§11.2)
  execution Execution ledger and safety state machine (§8.4, §9.2)
  telemetry Telemetry collection with freshness (§12.1)
  gateway   Local cloud-relay boundary (§11.1)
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
from .safety.articulated_supervisor import (
    ArticulatedSafetySupervisor,
    ArticulatedSafetyVerdict,
    SceneSnapshot,
)
from .sessions.lease import ControlLease, LeaseError, LeaseManager
from .telemetry.types import TelemetryBuffer

__all__ = [
    "ArticulatedSafetySupervisor", "ArticulatedSafetyVerdict",
    "ControlLease", "ExecutionLedger", "ExecutionState",
    "HardwareLedgerEntry", "InvalidTransition", "LeaseError", "LeaseManager",
    "LedgerStage", "RobotExecutionStateMachine", "SceneSnapshot",
    "TelemetryBuffer",
]
