"""Unified execution ledger with append-only, tamper-evident JSONL storage.

Legacy JSONL rows remain readable but are reported as unsealed. New rows are
SHA-256 linked to the previous row. This detects edits, deletions, reordering
and truncation inside a sealed chain; it is not a digital signature and cannot
prove that an attacker with write access did not rewrite the entire file.
"""
from __future__ import annotations

import hashlib
import hmac
import json
import os
import re
import time
import uuid
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Iterable


INTEGRITY_VERSION = 2
_SUPPORTED_INTEGRITY_VERSIONS = {1, 2}
GENESIS_HASH = "0" * 64
_HASH_RE = re.compile(r"^[0-9a-f]{64}$")
_INTEGRITY_FIELDS = {
    "integrity_version",
    "integrity_sequence",
    "previous_hash",
    "entry_hash",
}


class LedgerIntegrityError(ValueError):
    """A JSONL ledger is malformed or its integrity chain does not verify."""

    def __init__(self, message: str, *, line_number: int | None = None):
        super().__init__(message)
        self.line_number = line_number


@dataclass(frozen=True)
class LedgerVerification:
    """Read-only verification summary for an execution ledger file."""

    status: str
    chain_valid: bool
    fully_verified: bool
    line_count: int
    sealed_entries: int
    legacy_entries: int
    chain_tip: str
    error_line: int | None = None
    error: str | None = None

    def to_dict(self) -> dict:
        return {
            "status": self.status,
            "chain_valid": self.chain_valid,
            "fully_verified": self.fully_verified,
            "line_count": self.line_count,
            "sealed_entries": self.sealed_entries,
            "legacy_entries": self.legacy_entries,
            "chain_tip": self.chain_tip,
            "error_line": self.error_line,
            "error": self.error,
        }


class LedgerStage(str, Enum):
    PLANNED = "planned"
    ACCEPTED = "accepted"
    COMMAND_SENT = "command_sent"
    DRIVER_ACKED = "driver_acked"
    MEASURED = "measured"
    EFFECT_VERIFIED = "effect_verified"


@dataclass
class HardwareLedgerEntry:
    execution_id: str
    step_id: str
    robot_id: str
    skill: str
    environment: str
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
        return {
            "execution_id": self.execution_id,
            "step_id": self.step_id,
            "robot_id": self.robot_id,
            "skill": self.skill,
            "environment": self.environment,
            "stage": self.stage.value,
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

    @staticmethod
    def from_dict(d: dict) -> HardwareLedgerEntry:
        if not isinstance(d, dict):
            raise ValueError("ledger entry must be a JSON object")
        return HardwareLedgerEntry(
            execution_id=d["execution_id"],
            step_id=d["step_id"],
            robot_id=d["robot_id"],
            skill=d["skill"],
            environment=d["environment"],
            stage=LedgerStage(d["stage"]),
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
            stale_subgoals=list(d.get("stale_subgoals", [])),
        )

    def to_json(self) -> str:
        """Return the historic unsealed representation for compatibility."""
        return json.dumps(self.to_dict(), ensure_ascii=False, allow_nan=False)


def _canonical_json(value: dict) -> bytes:
    try:
        return json.dumps(
            value,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            allow_nan=False,
        ).encode("utf-8")
    except (TypeError, ValueError) as exc:
        raise LedgerIntegrityError(f"ledger entry is not canonical JSON: {exc}") from exc


def _reject_duplicate_keys(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON object key: {key}")
        result[key] = value
    return result


def _reject_json_constant(value: str):
    raise ValueError(f"non-finite JSON number is not allowed: {value}")


def _parse_json_object(raw: bytes, line_number: int) -> dict:
    try:
        value = json.loads(
            raw.decode("utf-8"),
            object_pairs_hook=_reject_duplicate_keys,
            parse_constant=_reject_json_constant,
        )
        if not isinstance(value, dict):
            raise ValueError("ledger row must be a JSON object")
        HardwareLedgerEntry.from_dict(value)
        return value
    except (UnicodeDecodeError, json.JSONDecodeError, ValueError, TypeError, KeyError) as exc:
        raise LedgerIntegrityError(
            f"invalid ledger row: {exc}", line_number=line_number
        ) from exc


def _legacy_anchor(raw_line: bytes, previous_hash: str) -> str:
    """Extend a rolling digest over every byte of a legacy JSONL prefix."""
    return hashlib.sha256(
        b"recovergraph-legacy-jsonl-v1:"
        + bytes.fromhex(previous_hash)
        + raw_line
    ).hexdigest()

def _legacy_anchor_v1(raw_line: bytes) -> str:
    """Reproduce the original M7 v1 anchor for backwards compatibility."""
    return hashlib.sha256(b"recovergraph-legacy-jsonl-v1:" + raw_line).hexdigest()


def _invalid_report(
    *,
    line_count: int,
    sealed_entries: int,
    legacy_entries: int,
    chain_tip: str,
    line_number: int,
    error: str,
) -> LedgerVerification:
    return LedgerVerification(
        status="invalid",
        chain_valid=False,
        fully_verified=False,
        line_count=line_count,
        sealed_entries=sealed_entries,
        legacy_entries=legacy_entries,
        chain_tip=chain_tip,
        error_line=line_number,
        error=error,
    )


def _apply_expected_tip(
    report: LedgerVerification,
    expected_chain_tip: str | None,
) -> LedgerVerification:
    if expected_chain_tip is None:
        return report
    if not isinstance(expected_chain_tip, str) or not _HASH_RE.fullmatch(expected_chain_tip):
        raise ValueError("expected_chain_tip must be a lowercase SHA-256 hex digest")
    if report.status == "invalid":
        return report
    if hmac.compare_digest(report.chain_tip, expected_chain_tip):
        return report
    return LedgerVerification(
        status="invalid",
        chain_valid=False,
        fully_verified=False,
        line_count=report.line_count,
        sealed_entries=report.sealed_entries,
        legacy_entries=report.legacy_entries,
        chain_tip=report.chain_tip,
        error_line=report.line_count or None,
        error="chain_tip does not match the independently stored expected value",
    )


def _verify_data(
    data: bytes,
    *,
    expected_chain_tip: str | None = None,
) -> LedgerVerification:
    """Verify a ledger without loading adapters or issuing robot commands.

    Legacy rows are readable but remain unsealed. When sealed rows follow a
    legacy prefix, the first sealed row is anchored to the exact legacy bytes;
    the report still marks the file legacy_unsealed.
    """
    if not data:
        return _apply_expected_tip(LedgerVerification(
            status="empty",
            chain_valid=True,
            fully_verified=False,
            line_count=0,
            sealed_entries=0,
            legacy_entries=0,
            chain_tip=GENESIS_HASH,
        ), expected_chain_tip)

    raw_lines = data.splitlines(keepends=True)
    if not data.endswith(b"\n"):
        return _invalid_report(
            line_count=max(0, len(raw_lines) - 1),
            sealed_entries=0,
            legacy_entries=0,
            chain_tip=GENESIS_HASH,
            line_number=len(raw_lines),
            error="ledger ends with a truncated line (missing newline)",
        )

    previous_hash = GENESIS_HASH
    sealed_entries = 0
    legacy_entries = 0
    last_legacy_raw: bytes | None = None
    sealed_started = False

    for line_number, raw_line in enumerate(raw_lines, start=1):
        raw_body = raw_line[:-1]
        if raw_body.endswith(b"\r"):
            raw_body = raw_body[:-1]
        if not raw_body.strip():
            return _invalid_report(
                line_count=line_number - 1,
                sealed_entries=sealed_entries,
                legacy_entries=legacy_entries,
                chain_tip=previous_hash,
                line_number=line_number,
                error="blank ledger rows are not allowed",
            )
        try:
            record = _parse_json_object(raw_body, line_number)
        except LedgerIntegrityError as exc:
            return _invalid_report(
                line_count=line_number - 1,
                sealed_entries=sealed_entries,
                legacy_entries=legacy_entries,
                chain_tip=previous_hash,
                line_number=line_number,
                error=str(exc),
            )

        present = _INTEGRITY_FIELDS.intersection(record)
        if not present:
            if sealed_started:
                return _invalid_report(
                    line_count=line_number - 1,
                    sealed_entries=sealed_entries,
                    legacy_entries=legacy_entries,
                    chain_tip=previous_hash,
                    line_number=line_number,
                    error="legacy unsealed rows may not follow sealed rows",
                )
            legacy_entries += 1
            last_legacy_raw = raw_line
            previous_hash = _legacy_anchor(raw_line, previous_hash)
            continue

        if present != _INTEGRITY_FIELDS:
            return _invalid_report(
                line_count=line_number - 1,
                sealed_entries=sealed_entries,
                legacy_entries=legacy_entries,
                chain_tip=previous_hash,
                line_number=line_number,
                error="incomplete ledger integrity metadata",
            )
        version = record.get("integrity_version")
        sequence = record.get("integrity_sequence")
        claimed_previous = record.get("previous_hash")
        claimed_entry_hash = record.get("entry_hash")
        if isinstance(version, bool) or not isinstance(version, int) or version not in _SUPPORTED_INTEGRITY_VERSIONS:
            return _invalid_report(
                line_count=line_number - 1,
                sealed_entries=sealed_entries,
                legacy_entries=legacy_entries,
                chain_tip=previous_hash,
                line_number=line_number,
                error=f"unsupported integrity version: {version!r}",
            )
        if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence != line_number:
            return _invalid_report(
                line_count=line_number - 1,
                sealed_entries=sealed_entries,
                legacy_entries=legacy_entries,
                chain_tip=previous_hash,
                line_number=line_number,
                error="integrity sequence does not match physical ledger row",
            )
        expected_previous_candidates = [previous_hash]
        if sealed_entries == 0 and legacy_entries and version == 1:
            # Two unmerged M7 draft-v1 heads existed: one anchored only its
            # final legacy row; the next used a rolling v1 prefix digest.
            # Accept both layouts so no draft-v1 log becomes unreadable.
            if last_legacy_raw is None:
                return _invalid_report(
                    line_count=line_number - 1,
                    sealed_entries=sealed_entries,
                    legacy_entries=legacy_entries,
                    chain_tip=previous_hash,
                    line_number=line_number,
                    error="legacy prefix is missing its final raw row",
                )
            expected_previous_candidates.append(_legacy_anchor_v1(last_legacy_raw))
        previous_matches = (
            isinstance(claimed_previous, str)
            and any(
                hmac.compare_digest(claimed_previous, candidate)
                for candidate in expected_previous_candidates
            )
        )
        if not previous_matches:
            return _invalid_report(
                line_count=line_number - 1,
                sealed_entries=sealed_entries,
                legacy_entries=legacy_entries,
                chain_tip=previous_hash,
                line_number=line_number,
                error="previous_hash does not match the preceding ledger row",
            )
        if not isinstance(claimed_entry_hash, str) or not _HASH_RE.fullmatch(claimed_entry_hash):
            return _invalid_report(
                line_count=line_number - 1,
                sealed_entries=sealed_entries,
                legacy_entries=legacy_entries,
                chain_tip=previous_hash,
                line_number=line_number,
                error="entry_hash must be a lowercase SHA-256 hex digest",
            )
        payload = {key: value for key, value in record.items() if key != "entry_hash"}
        try:
            expected_hash = hashlib.sha256(_canonical_json(payload)).hexdigest()
        except LedgerIntegrityError as exc:
            return _invalid_report(
                line_count=line_number - 1,
                sealed_entries=sealed_entries,
                legacy_entries=legacy_entries,
                chain_tip=previous_hash,
                line_number=line_number,
                error=str(exc),
            )
        if not hmac.compare_digest(claimed_entry_hash, expected_hash):
            return _invalid_report(
                line_count=line_number - 1,
                sealed_entries=sealed_entries,
                legacy_entries=legacy_entries,
                chain_tip=previous_hash,
                line_number=line_number,
                error="entry_hash does not match ledger row content",
            )
        sealed_started = True
        sealed_entries += 1
        previous_hash = claimed_entry_hash

    if legacy_entries:
        report = LedgerVerification(
            status="legacy_unsealed",
            chain_valid=sealed_entries > 0,
            fully_verified=False,
            line_count=len(raw_lines),
            sealed_entries=sealed_entries,
            legacy_entries=legacy_entries,
            chain_tip=previous_hash,
        )
    else:
        report = LedgerVerification(
            status="verified",
            chain_valid=True,
            fully_verified=True,
            line_count=len(raw_lines),
            sealed_entries=sealed_entries,
            legacy_entries=0,
            chain_tip=previous_hash,
        )
    return _apply_expected_tip(report, expected_chain_tip)



def verify_jsonl(
    path: str | Path,
    *,
    expected_chain_tip: str | None = None,
) -> LedgerVerification:
    """Read and verify one byte snapshot of a JSONL ledger."""
    data = Path(path).expanduser().read_bytes()
    return _verify_data(data, expected_chain_tip=expected_chain_tip)

def append_jsonl(path: str | Path, entries: Iterable[HardwareLedgerEntry]) -> int:
    """Append a sealed batch and fsync it; refuse to extend an invalid log."""
    batch = list(entries)
    if not batch:
        return 0
    if any(not isinstance(entry, HardwareLedgerEntry) for entry in batch):
        raise TypeError("entries must contain only HardwareLedgerEntry objects")

    destination = Path(path).expanduser()
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        report = verify_jsonl(destination)
        if report.status == "invalid":
            raise LedgerIntegrityError(
                f"refusing to append to invalid ledger at line {report.error_line}: {report.error}"
            )
        previous_hash = report.chain_tip
        sequence = report.line_count
    else:
        previous_hash = GENESIS_HASH
        sequence = 0

    serialized = []
    for entry in batch:
        sequence += 1
        payload = entry.to_dict()
        collision = _INTEGRITY_FIELDS.intersection(payload)
        if collision:
            raise LedgerIntegrityError(
                f"entry uses reserved integrity fields: {sorted(collision)}"
            )
        payload.update({
            "integrity_version": INTEGRITY_VERSION,
            "integrity_sequence": sequence,
            "previous_hash": previous_hash,
        })
        entry_hash = hashlib.sha256(_canonical_json(payload)).hexdigest()
        sealed = {**payload, "entry_hash": entry_hash}
        serialized.append(json.dumps(
            sealed,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            allow_nan=False,
        ))
        previous_hash = entry_hash

    with destination.open("a", encoding="utf-8", newline="\n") as handle:
        handle.write("".join(line + "\n" for line in serialized))
        handle.flush()
        os.fsync(handle.fileno())
    return len(batch)


class ExecutionLedger:
    """In-memory ledger with append-only, verifiable JSONL persistence."""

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
              step_id: str | None = None) -> list[HardwareLedgerEntry]:
        out = self.entries
        if execution_id is not None:
            out = [entry for entry in out if entry.execution_id == execution_id]
        if step_id is not None:
            out = [entry for entry in out if entry.step_id == step_id]
        return list(out)

    def persist_jsonl(self, path) -> int:
        """Append all in-memory entries as one new sealed batch."""
        return append_jsonl(path, self.entries)

    @staticmethod
    def verify_jsonl(
        path,
        *,
        expected_chain_tip: str | None = None,
    ) -> LedgerVerification:
        return verify_jsonl(path, expected_chain_tip=expected_chain_tip)

    @staticmethod
    def load_jsonl(
        path,
        *,
        expected_chain_tip: str | None = None,
    ) -> ExecutionLedger:
        """Load only the exact byte snapshot that has just passed verification."""
        data = Path(path).expanduser().read_bytes()
        report = _verify_data(data, expected_chain_tip=expected_chain_tip)
        if report.status == "invalid":
            raise LedgerIntegrityError(
                f"ledger integrity check failed at line {report.error_line}: {report.error}",
                line_number=report.error_line,
            )
        ledger = ExecutionLedger()
        for line_number, raw_line in enumerate(data.splitlines(keepends=True), start=1):
            raw_body = raw_line[:-1]
            if raw_body.endswith(b"\r"):
                raw_body = raw_body[:-1]
            record = _parse_json_object(raw_body, line_number)
            ledger.entries.append(HardwareLedgerEntry.from_dict(record))
        return ledger
