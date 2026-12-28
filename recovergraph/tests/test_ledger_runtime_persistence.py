"""Integration coverage for runtime use of the hash-chained ledger writer."""
from __future__ import annotations

import threading

from rg_runtime.execution.ledger import (
    ExecutionLedger,
    HardwareLedgerEntry,
    LedgerStage,
    verify_jsonl,
)
from rg_runtime.local.runtime import LocalRobotRuntime


def test_local_runtime_persists_new_rows_through_integrity_writer(tmp_path):
    runtime = object.__new__(LocalRobotRuntime)
    runtime._execution_lock = threading.RLock()
    runtime.ledger_path = tmp_path / "robot" / "execution.jsonl"
    runtime.ledger = ExecutionLedger()
    runtime.ledger.record(HardwareLedgerEntry(
        execution_id="exec-runtime",
        step_id="step-1",
        robot_id="arm-runtime",
        skill="joint_trajectory",
        environment="kinematic_simulation",
        stage=LedgerStage.PLANNED,
    ))

    runtime.persist_ledger_entries(0)

    report = verify_jsonl(runtime.ledger_path)
    assert report.status == "verified"
    assert report.sealed_entries == 1
