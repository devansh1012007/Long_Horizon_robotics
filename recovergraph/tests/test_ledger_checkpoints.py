"""Regression coverage for signed RecoverGraph execution-ledger checkpoints."""
from __future__ import annotations

import json

import pytest
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

from rg_runtime.execution.checkpoints import (
    LedgerCheckpointError,
    create_checkpoint,
    verify_checkpoint,
)
from rg_runtime.execution.cli import main
from rg_runtime.execution.ledger import HardwareLedgerEntry, LedgerStage, append_jsonl


def _entry(step_id: str) -> HardwareLedgerEntry:
    return HardwareLedgerEntry(
        execution_id="exec-signed",
        step_id=step_id,
        robot_id="arm-signed",
        skill="joint_trajectory",
        environment="kinematic_simulation",
        stage=LedgerStage.PLANNED,
        timestamp=1700000000.0,
        planned_target={"joint_names": ["joint_1"], "positions": [[0.2]]},
    )


@pytest.fixture
def key_files(tmp_path):
    private_key = Ed25519PrivateKey.generate()
    private_path = tmp_path / "signing-private.pem"
    public_path = tmp_path / "signing-public.pem"
    private_path.write_bytes(private_key.private_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PrivateFormat.PKCS8,
        encryption_algorithm=serialization.NoEncryption(),
    ))
    public_path.write_bytes(private_key.public_key().public_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PublicFormat.SubjectPublicKeyInfo,
    ))
    return private_path, public_path


@pytest.fixture
def signed_ledger(tmp_path, key_files):
    ledger_path = tmp_path / "execution.jsonl"
    append_jsonl(ledger_path, [_entry("step-1"), _entry("step-2")])
    checkpoint_path = tmp_path / "ledger.checkpoint.json"
    private_path, public_path = key_files
    created = create_checkpoint(
        ledger_path,
        private_key_path=private_path,
        output_path=checkpoint_path,
    )
    return ledger_path, checkpoint_path, private_path, public_path, created


def test_signed_checkpoint_round_trip_binds_exact_ledger_tip(signed_ledger):
    ledger_path, checkpoint_path, _, public_path, created = signed_ledger
    result = verify_checkpoint(
        ledger_path,
        checkpoint_path=checkpoint_path,
        public_key_path=public_path,
    )

    assert created["status"] == "created"
    assert result["status"] == "verified"
    assert result["signature_valid"] is True
    assert result["ledger_matches_checkpoint"] is True
    assert result["line_count"] == 2
    assert result["chain_tip"] == created["chain_tip"]


def test_signed_checkpoint_detects_new_appended_rows(signed_ledger):
    ledger_path, checkpoint_path, _, public_path, _ = signed_ledger
    append_jsonl(ledger_path, [_entry("step-3")])

    with pytest.raises(LedgerCheckpointError, match="does not match the signed checkpoint"):
        verify_checkpoint(
            ledger_path,
            checkpoint_path=checkpoint_path,
            public_key_path=public_path,
        )


def test_signed_checkpoint_detects_complete_trailing_row_deletion(signed_ledger):
    ledger_path, checkpoint_path, _, public_path, _ = signed_ledger
    rows = ledger_path.read_bytes().splitlines(keepends=True)
    ledger_path.write_bytes(rows[0])

    with pytest.raises(LedgerCheckpointError, match="does not match the signed checkpoint"):
        verify_checkpoint(
            ledger_path,
            checkpoint_path=checkpoint_path,
            public_key_path=public_path,
        )


def test_checkpoint_rejects_wrong_public_key(signed_ledger, tmp_path):
    ledger_path, checkpoint_path, _, _, _ = signed_ledger
    wrong_key = Ed25519PrivateKey.generate().public_key()
    wrong_path = tmp_path / "wrong-public.pem"
    wrong_path.write_bytes(wrong_key.public_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PublicFormat.SubjectPublicKeyInfo,
    ))

    with pytest.raises(LedgerCheckpointError, match="fingerprint"):
        verify_checkpoint(
            ledger_path,
            checkpoint_path=checkpoint_path,
            public_key_path=wrong_path,
        )


def test_checkpoint_rejects_signature_tampering(signed_ledger):
    ledger_path, checkpoint_path, _, public_path, _ = signed_ledger
    document = json.loads(checkpoint_path.read_text())
    document["chain_tip"] = "0" * 64
    checkpoint_path.write_text(json.dumps(document) + "\n")

    with pytest.raises(LedgerCheckpointError, match="signature is invalid"):
        verify_checkpoint(
            ledger_path,
            checkpoint_path=checkpoint_path,
            public_key_path=public_path,
        )


def test_checkpoint_rejects_duplicate_json_keys(signed_ledger):
    ledger_path, checkpoint_path, _, public_path, _ = signed_ledger
    document = checkpoint_path.read_text().strip()
    checkpoint_path.write_text(document[:-1] + ',"algorithm":"Ed25519"}\n')

    with pytest.raises(LedgerCheckpointError, match="duplicate JSON object key"):
        verify_checkpoint(
            ledger_path,
            checkpoint_path=checkpoint_path,
            public_key_path=public_path,
        )


def test_checkpoint_refuses_legacy_unsealed_ledger(key_files, tmp_path):
    private_path, _ = key_files
    ledger_path = tmp_path / "legacy.jsonl"
    entry = _entry("legacy")
    ledger_path.write_text(json.dumps(entry.to_dict()) + "\n")

    with pytest.raises(LedgerCheckpointError, match="fully sealed"):
        create_checkpoint(
            ledger_path,
            private_key_path=private_path,
            output_path=tmp_path / "legacy.checkpoint.json",
        )


def test_checkpoint_refuses_empty_ledger(key_files, tmp_path):
    private_path, _ = key_files
    ledger_path = tmp_path / "empty.jsonl"
    ledger_path.write_bytes(b"")

    with pytest.raises(LedgerCheckpointError, match="fully sealed"):
        create_checkpoint(
            ledger_path,
            private_key_path=private_path,
            output_path=tmp_path / "empty.checkpoint.json",
        )


def test_checkpoint_refuses_overwrite_without_force(signed_ledger):
    ledger_path, checkpoint_path, private_path, _, _ = signed_ledger
    before = checkpoint_path.read_bytes()

    with pytest.raises(LedgerCheckpointError, match="already exists"):
        create_checkpoint(
            ledger_path,
            private_key_path=private_path,
            output_path=checkpoint_path,
        )
    assert checkpoint_path.read_bytes() == before


def test_checkpoint_force_replaces_atomically(signed_ledger):
    ledger_path, checkpoint_path, private_path, public_path, _ = signed_ledger
    created = create_checkpoint(
        ledger_path,
        private_key_path=private_path,
        output_path=checkpoint_path,
        overwrite=True,
    )
    assert created["status"] == "created"
    assert verify_checkpoint(
        ledger_path,
        checkpoint_path=checkpoint_path,
        public_key_path=public_path,
    )["status"] == "verified"


def test_checkpoint_output_cannot_overwrite_ledger_or_private_key(key_files, tmp_path):
    private_path, _ = key_files
    ledger_path = tmp_path / "ledger.jsonl"
    append_jsonl(ledger_path, [_entry("step-1")])

    with pytest.raises(LedgerCheckpointError, match="must not overwrite"):
        create_checkpoint(
            ledger_path,
            private_key_path=private_path,
            output_path=ledger_path,
            overwrite=True,
        )
    with pytest.raises(LedgerCheckpointError, match="must not overwrite"):
        create_checkpoint(
            ledger_path,
            private_key_path=private_path,
            output_path=private_path,
            overwrite=True,
        )


def test_checkpoint_cli_create_and_verify(signed_ledger, capsys):
    ledger_path, _, private_path, public_path, _ = signed_ledger
    checkpoint_path = ledger_path.parent / "from-cli.checkpoint.json"

    assert main([
        "checkpoint", "create", str(ledger_path),
        "--private-key", str(private_path),
        "--output", str(checkpoint_path),
    ]) == 0
    created = json.loads(capsys.readouterr().out)
    assert created["checkpoint"]["status"] == "created"

    assert main([
        "checkpoint", "verify", str(ledger_path),
        "--checkpoint", str(checkpoint_path),
        "--public-key", str(public_path),
    ]) == 0
    verified = json.loads(capsys.readouterr().out)
    assert verified["checkpoint"]["status"] == "verified"


def test_checkpoint_verification_rejects_ledger_tampering(signed_ledger):
    ledger_path, checkpoint_path, _, public_path, _ = signed_ledger
    rows = [json.loads(line) for line in ledger_path.read_text().splitlines()]
    rows[0]["skill"] = "tampered-but-still-parseable"
    # Preserve valid row JSON but the hash chain is now invalid.
    ledger_path.write_text("\n".join(json.dumps(row) for row in rows) + "\n")

    with pytest.raises(LedgerCheckpointError, match="not fully sealed"):
        verify_checkpoint(
            ledger_path,
            checkpoint_path=checkpoint_path,
            public_key_path=public_path,
        )



def test_checkpoint_rejects_malformed_base64_signature(signed_ledger):
    ledger_path, checkpoint_path, _, public_path, _ = signed_ledger
    document = json.loads(checkpoint_path.read_text())
    document["signature"] = "not valid base64!"
    checkpoint_path.write_text(json.dumps(document) + "\n")

    with pytest.raises(LedgerCheckpointError, match="signature is not valid base64"):
        verify_checkpoint(
            ledger_path,
            checkpoint_path=checkpoint_path,
            public_key_path=public_path,
        )


def test_checkpoint_rejects_non_ed25519_public_key(signed_ledger, tmp_path):
    from cryptography.hazmat.primitives.asymmetric import rsa

    ledger_path, checkpoint_path, _, _, _ = signed_ledger
    rsa_key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    public_path = tmp_path / "rsa-public.pem"
    public_path.write_bytes(rsa_key.public_key().public_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PublicFormat.SubjectPublicKeyInfo,
    ))

    with pytest.raises(LedgerCheckpointError, match="public key must be an Ed25519"):
        verify_checkpoint(
            ledger_path,
            checkpoint_path=checkpoint_path,
            public_key_path=public_path,
        )
