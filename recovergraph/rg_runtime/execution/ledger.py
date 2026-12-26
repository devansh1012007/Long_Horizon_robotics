"""Unified execution ledger (platform spec §9.2).

Every physical action produces a ledger entry, and the ledger must
distinguish planned, accepted, commanded, driver-acknowledged, measured
and verified events — these are not equivalent stages (§9.2). Entries
persist as JSONL so executions can be inspected afterwards, including
camera observations, planned trajectories, telemetry, safety decisions
and recovery events (§1, §10.8).
"""
from __future__ import annotations

import json
import time
import uuid
from dataclasses import dataclass, field
from enum import Enum


class LedgerStage(str, Enum):
    PLANNED = "planned"                # motion planned
    ACCEPTED = "accepted"              # safety supervisor approved
    COMMAND_SENT = "command_sent"      # adapter transmitted
    DRIVER_ACKED = "driver_acked"      # device acknowledged
    MEASURED = "measured"              # telemetry received
    EFFECT_VERIFIED = "effect_verified"  # camera verification done


@dataclass
class HardwareLedgerEntry:
    execution_id: str
    step_id: str
    robot_id: str
    skill: str
    environment: str                     # §3.1: kinematic_simulation | mujoco_simulation | hardware
    stage: LedgerStage
    timestamp: float = 0.0
    planned_target: dict = field(default_factory=dict)
    trajectory_id: str | None = None
    safety_verdict: dict | None = None
    command_id: str | None = None
    adapter_status: str | None = None
    observation_id: str | None = None
    effect_verified: bool | None = None
    failure_reason: str | None = None
    verification: dict | None = None
    diagnosis: dict | None = None
    recovery_decision: dict | None = None
    stale_subgoals: list[str] = field(default_factory=list)

    def to_dict(self) -> dict:
        d = {
            "execution_id": self.execution_id, "step_id": self.step_id,
            "robot_id": self.robot_id, "skill": self.skill,
            "environment": self.environment, "stage": self.stage.value,
            "timestamp": self.timestamp,
            "planned_target": self.planned_target,
            "trajectory_id": self.trajectory_id,
            "safety_verdict": self.safety_verdict,
            "command_id": self.command_id,
            "adapter_status": self.adapter_status,
            "observation_id": self.observation_id,
            "effect_verified": self.effect_verified,
            "failure_reason": self.failure_reason,
            "verification": self.verification,
            "diagnosis": self.diagnosis,
            "recovery_decision": self.recovery_decision,
            "stale_subgoals": list(self.stale_subgoals),
        }
        return d

    @staticmethod
    def from_dict(d: dict) -> HardwareLedgerEntry:
        return HardwareLedgerEntry(
            execution_id=d["execution_id"], step_id=d["step_id"],
            robot_id=d["robot_id"], skill=d["skill"],
            environment=d["environment"], stage=LedgerStage(d["stage"]),
            timestamp=d.get("timestamp", 0.0),
            planned_target=d.get("planned_target", {}),
            trajectory_id=d.get("trajectory_id"),
            safety_verdict=d.get("safety_verdict"),
            command_id=d.get("command_id"),
            adapter_status=d.get("adapter_status"),
            observation_id=d.get("observation_id"),
            effect_verified=d.get("effect_verified"),
            failure_reason=d.get("failure_reason"),
            verification=d.get("verification"),
            diagnosis=d.get("diagnosis"),
            recovery_decision=d.get("recovery_decision"),
            stale_subgoals=list(d.get("stale_subgoals", [])))

    def to_json(self) -> str:
        return json.dumps(self.to_dict())


class ExecutionLedger:
    """In-memory ledger with JSONL persistence (§9.2, §13)."""

    def __init__(self):
        self.entries: list[HardwareLedgerEntry] = []

    @staticmethod
    def new_execution_id() -> str:
        return f"exec-{uuid.uuid4().hex[:8]}"

    def record(self, entry: HardwareLedgerEntry) -> HardwareLedgerEntry:
        if entry.timestamp == 0.0:
            entry.timestamp = time.time()
        self.entries.append(entry)
        return entry

    def query(self, execution_id: str | None = None,
              step_id: str | None = None) -> list:
        out = self.entries
        if execution_id is not None:
            out = [e for e in out if e.execution_id == execution_id]
        if step_id is not None:
            out = [e for e in out if e.step_id == step_id]
        return list(out)

    # -- persistence --------------------------------------------------------------- #
    def persist_jsonl(self, path) -> int:
        with open(path, "a", encoding="utf-8") as fh:
            fh.writelines(entry.to_json() + "\n" for entry in self.entries)
        return len(self.entries)

    @staticmethod
    def load_jsonl(path) -> ExecutionLedger:
        ledger = ExecutionLedger()
        with open(path, "r", encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if line:
                    ledger.entries.append(
                        HardwareLedgerEntry.from_dict(json.loads(line)))
        return ledger
