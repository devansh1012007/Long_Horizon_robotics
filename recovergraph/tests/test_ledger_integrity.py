"""Tamper-evident JSONL ledger and read-only replay tests."""
from __future__ import annotations

import hashlib
import json

import pytest

from rg_runtime.execution.cli import main
from rg_runtime.execution.ledger import (
    ExecutionLedger,
    HardwareLedgerEntry,
    LedgerIntegrityError,
    LedgerStage,
    append_jsonl,
    verify_jsonl,
)


def make_entry(step_id: str, *, execution_id: str = "exec-test") -> HardwareLedgerEntry:
    return HardwareLedgerEntry(
        execution_id=execution_id,
        step_id=step_id,
        robot_id="arm-test",
        skill="joint_trajectory",
        environment="hardware",
        stage=LedgerStage.PLANNED,
        timestamp=1700000000.0,
        planned_target={"joint_names": ["joint_1"], "positions": [[0.1]]},
    )


def test_new_jsonl_entries_are_hash_linked_and_round_trip(tmp_path):
    path = tmp_path / "ledger.jsonl"
    ledger = ExecutionLedger()
    ledger.record(make_entry("step-1"))
    ledger.record(make_entry("step-2"))
    assert ledger.persist_jsonl(path) == 2

    report = verify_jsonl(path)
    assert report.status == "verified"
    assert report.chain_valid is True
    assert report.fully_verified is True
    assert report.line_count == report.sealed_entries == 2
    assert report.legacy_entries == 0

    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert rows[0]["integrity_version"] == 2
    assert rows[1]["integrity_version"] == 2
    assert rows[0]["integrity_sequence"] == 1
    assert rows[1]["integrity_sequence"] == 2
    assert rows[1]["previous_hash"] == rows[0]["entry_hash"]
    loaded = ExecutionLedger.load_jsonl(path)
    assert [entry.step_id for entry in loaded.entries] == ["step-1", "step-2"]


def test_separate_appends_continue_existing_hash_chain(tmp_path):
    path = tmp_path / "ledger.jsonl"
    append_jsonl(path, [make_entry("step-1")])
    append_jsonl(path, [make_entry("step-2", execution_id="exec-next")])

    report = verify_jsonl(path)
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert report.status == "verified"
    assert [row["integrity_sequence"] for row in rows] == [1, 2]
    assert rows[1]["previous_hash"] == rows[0]["entry_hash"]


def test_payload_modification_is_detected(tmp_path):
    path = tmp_path / "ledger.jsonl"
    append_jsonl(path, [make_entry("step-1")])
    row = json.loads(path.read_text())
    row["planned_target"]["positions"][0][0] = 0.9
    path.write_text(json.dumps(row, sort_keys=True, separators=(",", ":")) + "\n")

    report = verify_jsonl(path)
    assert report.status == "invalid"
    assert report.error_line == 1
    with pytest.raises(LedgerIntegrityError, match="integrity check failed"):
        ExecutionLedger.load_jsonl(path)


def test_deletion_and_reordering_are_detected(tmp_path):
    path = tmp_path / "ledger.jsonl"
    append_jsonl(path, [make_entry("step-1"), make_entry("step-2"), make_entry("step-3")])
    rows = path.read_text().splitlines()

    path.write_text("\n".join(rows[1:]) + "\n")
    assert verify_jsonl(path).status == "invalid"

    path.write_text("\n".join(reversed(rows)) + "\n")
    assert verify_jsonl(path).status == "invalid"


def test_truncated_final_record_is_detected(tmp_path):
    path = tmp_path / "ledger.jsonl"
    append_jsonl(path, [make_entry("step-1")])
    path.write_bytes(path.read_bytes().rstrip(b"\n"))
    report = verify_jsonl(path)
    assert report.status == "invalid"
    assert "truncated line" in report.error


def test_legacy_jsonl_remains_readable_but_is_never_marked_verified(tmp_path):
    path = tmp_path / "legacy.jsonl"
    path.write_text(make_entry("old-step").to_json() + "\n")

    report = verify_jsonl(path)
    assert report.status == "legacy_unsealed"
    assert report.fully_verified is False
    assert report.legacy_entries == 1
    assert ExecutionLedger.load_jsonl(path).entries[0].step_id == "old-step"


def test_sealed_suffix_is_anchored_to_legacy_prefix_and_prefix_edits_are_detected(tmp_path):
    path = tmp_path / "mixed.jsonl"
    legacy = make_entry("legacy-step").to_json()
    path.write_text(legacy + "\n")
    append_jsonl(path, [make_entry("sealed-step")])

    report = verify_jsonl(path)
    assert report.status == "legacy_unsealed"
    assert report.chain_valid is True
    assert report.sealed_entries == 1
    assert report.legacy_entries == 1

    old = json.loads(legacy)
    old["skill"] = "changed-after-sealing"
    sealed = path.read_text().splitlines()[1]
    path.write_text(json.dumps(old) + "\n" + sealed + "\n")
    assert verify_jsonl(path).status == "invalid"


def test_legacy_rows_after_sealed_rows_are_rejected(tmp_path):
    path = tmp_path / "mixed-order.jsonl"
    append_jsonl(path, [make_entry("sealed")])
    with path.open("a") as handle:
        handle.write(make_entry("legacy").to_json() + "\n")
    report = verify_jsonl(path)
    assert report.status == "invalid"
    assert "may not follow sealed rows" in report.error


def test_append_refuses_corrupt_log_without_changing_bytes(tmp_path):
    path = tmp_path / "corrupt.jsonl"
    append_jsonl(path, [make_entry("step-1")])
    row = json.loads(path.read_text())
    row["skill"] = "tampered"
    path.write_text(json.dumps(row) + "\n")
    before = path.read_bytes()

    with pytest.raises(LedgerIntegrityError, match="refusing to append"):
        append_jsonl(path, [make_entry("step-2")])
    assert path.read_bytes() == before


@pytest.mark.parametrize(
    "content",
    [
        '{"execution_id":"x","execution_id":"y","step_id":"s","robot_id":"r","skill":"k","environment":"hardware","stage":"planned"}\n',
        '{"execution_id":"x","step_id":"s","robot_id":"r","skill":"k","environment":"hardware","stage":"planned","timestamp":NaN}\n',
        '{"not":"a ledger entry"}\n',
        '[]\n',
        '\n',
    ],
)
def test_malformed_legacy_jsonl_is_rejected(tmp_path, content):
    path = tmp_path / "malformed.jsonl"
    path.write_text(content)
    assert verify_jsonl(path).status == "invalid"


def test_empty_ledger_is_distinguished_from_a_verified_nonempty_ledger(tmp_path):
    path = tmp_path / "empty.jsonl"
    path.write_bytes(b"")
    report = verify_jsonl(path)
    assert report.status == "empty"
    assert report.line_count == 0


def test_cli_verify_returns_success_for_sealed_ledger(tmp_path, capsys):
    path = tmp_path / "ledger.jsonl"
    append_jsonl(path, [make_entry("step-1")])
    assert main(["verify", str(path)]) == 0
    output = json.loads(capsys.readouterr().out)
    assert output["verification"]["status"] == "verified"


def test_cli_replay_is_read_only_and_filters_execution(tmp_path, capsys):
    path = tmp_path / "ledger.jsonl"
    append_jsonl(path, [
        make_entry("first", execution_id="exec-a"),
        make_entry("second", execution_id="exec-b"),
    ])
    assert main(["replay", str(path), "--execution-id", "exec-a"]) == 0
    output = json.loads(capsys.readouterr().out)
    assert output["replay_type"] == "read_only_ledger_inspection"
    assert output["motion_executed"] is False
    assert output["event_count"] == 1
    assert output["events"][0]["step_id"] == "first"


def test_cli_reports_legacy_status_with_distinct_exit_code(tmp_path, capsys):
    path = tmp_path / "legacy.jsonl"
    path.write_text(make_entry("old").to_json() + "\n")
    assert main(["verify", str(path)]) == 2
    output = json.loads(capsys.readouterr().out)
    assert output["verification"]["status"] == "legacy_unsealed"


def test_cli_replay_refuses_invalid_ledger(tmp_path, capsys):
    path = tmp_path / "bad.jsonl"
    append_jsonl(path, [make_entry("step-1")])
    row = json.loads(path.read_text())
    row["failure_reason"] = "forged"
    path.write_text(json.dumps(row) + "\n")
    assert main(["replay", str(path)]) == 1
    output = json.loads(capsys.readouterr().out)
    assert output["events"] == []
    assert output["motion_executed"] is False
    assert output["verification"]["status"] == "invalid"


def test_expected_chain_tip_detects_complete_trailing_row_deletion(tmp_path):
    path = tmp_path / "ledger.jsonl"
    append_jsonl(path, [make_entry("step-1"), make_entry("step-2")])
    original_tip = verify_jsonl(path).chain_tip
    original_rows = path.read_text().splitlines()

    # Without an out-of-band checkpoint the surviving prefix is internally valid.
    path.write_text(original_rows[0] + "\n")
    assert verify_jsonl(path).status == "verified"

    report = verify_jsonl(path, expected_chain_tip=original_tip)
    assert report.status == "invalid"
    assert "independently stored expected value" in report.error


def test_expected_chain_tip_must_be_sha256_hex(tmp_path):
    path = tmp_path / "ledger.jsonl"
    append_jsonl(path, [make_entry("step-1")])
    with pytest.raises(ValueError, match="expected_chain_tip"):
        verify_jsonl(path, expected_chain_tip="not-a-digest")


def test_cli_expected_tip_detects_suffix_deletion(tmp_path, capsys):
    path = tmp_path / "ledger.jsonl"
    append_jsonl(path, [make_entry("step-1"), make_entry("step-2")])
    original_tip = verify_jsonl(path).chain_tip
    rows = path.read_text().splitlines()
    path.write_text(rows[0] + "\n")

    assert main([
        "verify",
        str(path),
        "--expected-chain-tip",
        original_tip,
    ]) == 1
    output = json.loads(capsys.readouterr().out)
    assert output["verification"]["status"] == "invalid"
    assert "independently stored expected value" in output["verification"]["error"]



def test_sealed_suffix_anchors_entire_multi_row_legacy_prefix(tmp_path):
    path = tmp_path / "multi-legacy.jsonl"
    first = make_entry("legacy-first").to_json()
    second = make_entry("legacy-second").to_json()
    path.write_text(first + "\n" + second + "\n")
    append_jsonl(path, [make_entry("sealed-after-legacy")])

    before = verify_jsonl(path)
    assert before.status == "legacy_unsealed"
    assert before.legacy_entries == 2
    assert before.sealed_entries == 1

    # Change only the first legacy line, preserving the later legacy line and
    # the sealed suffix. The rolling prefix anchor must detect this edit.
    changed_first = json.loads(first)
    changed_first["skill"] = "edited-legacy-first"
    rows = path.read_text().splitlines()
    path.write_text(json.dumps(changed_first) + "\n" + rows[1] + "\n" + rows[2] + "\n")
    report = verify_jsonl(path)
    assert report.status == "invalid"
    assert "previous_hash" in report.error



def test_original_m7_v1_mixed_legacy_ledger_remains_readable(tmp_path):
    path = tmp_path / "m7-v1-legacy.jsonl"
    legacy_row = make_entry("legacy-v1").to_json().encode("utf-8") + b"\n"
    old_anchor = hashlib.sha256(
        b"recovergraph-legacy-jsonl-v1:" + legacy_row
    ).hexdigest()

    payload = make_entry("sealed-v1").to_dict()
    payload.update({
        "integrity_version": 1,
        "integrity_sequence": 2,
        "previous_hash": old_anchor,
    })
    entry_hash = hashlib.sha256(json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    ).encode("utf-8")).hexdigest()
    sealed_row = json.dumps(
        {**payload, "entry_hash": entry_hash},
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    ).encode("utf-8") + b"\n"
    path.write_bytes(legacy_row + sealed_row)

    report = verify_jsonl(path)
    assert report.status == "legacy_unsealed"
    assert report.sealed_entries == 1
    assert report.legacy_entries == 1
    assert [entry.step_id for entry in ExecutionLedger.load_jsonl(path).entries] == [
        "legacy-v1",
        "sealed-v1",
    ]



def test_original_m7_v1_rolling_prefix_draft_remains_readable(tmp_path):
    path = tmp_path / "m7-v1-rolling.jsonl"
    legacy_rows = [
        make_entry("legacy-first").to_json().encode("utf-8") + b"\n",
        make_entry("legacy-second").to_json().encode("utf-8") + b"\n",
    ]
    previous_hash = "0" * 64
    for raw_line in legacy_rows:
        previous_hash = hashlib.sha256(
            b"recovergraph-legacy-jsonl-v1:"
            + bytes.fromhex(previous_hash)
            + raw_line
        ).hexdigest()

    payload = make_entry("sealed-v1-rolling").to_dict()
    payload.update({
        "integrity_version": 1,
        "integrity_sequence": 3,
        "previous_hash": previous_hash,
    })
    entry_hash = hashlib.sha256(json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    ).encode("utf-8")).hexdigest()
    sealed_row = json.dumps(
        {**payload, "entry_hash": entry_hash},
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    ).encode("utf-8") + b"\n"
    path.write_bytes(b"".join(legacy_rows) + sealed_row)

    report = verify_jsonl(path)
    assert report.status == "legacy_unsealed"
    assert report.legacy_entries == 2
    assert report.sealed_entries == 1
