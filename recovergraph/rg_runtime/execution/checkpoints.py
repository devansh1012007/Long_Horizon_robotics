"""Ed25519-signed checkpoints for verified RecoverGraph execution ledgers.

The signature binds an exact hash-chain tip and row count. This module never
uploads checkpoints, stores signing keys, or contacts a remote timestamping
service. Keep the private key and exported checkpoint outside the ledger host
when independent tamper evidence is required.
"""
from __future__ import annotations

import base64
import hashlib
import hmac
import json
import os
import re
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .ledger import _canonical_json, _verify_data


CHECKPOINT_VERSION = 1
CHECKPOINT_ALGORITHM = "Ed25519"
_CHECKPOINT_FIELDS = {
    "checkpoint_version",
    "algorithm",
    "key_id",
    "chain_tip",
    "line_count",
    "sealed_entries",
    "created_at",
}
_HEX_256 = re.compile(r"^[0-9a-f]{64}$")
_MAX_CHECKPOINT_BYTES = 64 * 1024


class LedgerCheckpointError(ValueError):
    """A ledger checkpoint cannot be created or verified."""


def _crypto_types():
    try:
        from cryptography.hazmat.primitives import serialization
        from cryptography.hazmat.primitives.asymmetric.ed25519 import (
            Ed25519PrivateKey,
            Ed25519PublicKey,
        )
    except ImportError as exc:
        raise LedgerCheckpointError(
            "Ed25519 checkpoint signing requires the audit-signing extra; "
            'install with: pip install -e "recovergraph[audit-signing]"'
        ) from exc
    return serialization, Ed25519PrivateKey, Ed25519PublicKey


def _load_private_key(path: str | Path):
    serialization, private_type, _ = _crypto_types()
    key_path = Path(path).expanduser()
    try:
        key = serialization.load_pem_private_key(
            key_path.read_bytes(),
            password=None,
        )
    except (OSError, TypeError, ValueError) as exc:
        raise LedgerCheckpointError(
            f"cannot load unencrypted PEM private key {key_path}: {exc}"
        ) from exc
    if not isinstance(key, private_type):
        raise LedgerCheckpointError("private key must be an Ed25519 PEM key")
    return key


def _load_public_key(path: str | Path):
    serialization, _, public_type = _crypto_types()
    key_path = Path(path).expanduser()
    try:
        key = serialization.load_pem_public_key(key_path.read_bytes())
    except (OSError, TypeError, ValueError) as exc:
        raise LedgerCheckpointError(
            f"cannot load PEM public key {key_path}: {exc}"
        ) from exc
    if not isinstance(key, public_type):
        raise LedgerCheckpointError("public key must be an Ed25519 PEM key")
    return key


def _key_id(public_key) -> str:
    serialization, _, _ = _crypto_types()
    raw = public_key.public_bytes(
        encoding=serialization.Encoding.Raw,
        format=serialization.PublicFormat.Raw,
    )
    return hashlib.sha256(raw).hexdigest()


def _canonical_checkpoint_payload(document: dict[str, Any]) -> dict[str, Any]:
    expected = _CHECKPOINT_FIELDS | {"signature"}
    if set(document) != expected:
        missing = sorted(expected - set(document))
        unexpected = sorted(set(document) - expected)
        raise LedgerCheckpointError(
            f"checkpoint fields do not match schema; missing={missing}, "
            f"unexpected={unexpected}"
        )

    version = document["checkpoint_version"]
    if isinstance(version, bool) or not isinstance(version, int) or version != CHECKPOINT_VERSION:
        raise LedgerCheckpointError("unsupported checkpoint_version")
    if document["algorithm"] != CHECKPOINT_ALGORITHM:
        raise LedgerCheckpointError("unsupported checkpoint signature algorithm")

    for field in ("key_id", "chain_tip"):
        value = document[field]
        if not isinstance(value, str) or not _HEX_256.fullmatch(value):
            raise LedgerCheckpointError(f"{field} must be a lowercase SHA-256 hex digest")

    for field in ("line_count", "sealed_entries"):
        value = document[field]
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise LedgerCheckpointError(f"{field} must be a positive integer")
    if document["line_count"] != document["sealed_entries"]:
        raise LedgerCheckpointError(
            "signed checkpoints may only describe fully sealed ledgers"
        )

    created_at = document["created_at"]
    if not isinstance(created_at, str) or not created_at.endswith("Z"):
        raise LedgerCheckpointError("created_at must be a UTC ISO-8601 timestamp ending in Z")
    try:
        parsed = datetime.fromisoformat(created_at[:-1] + "+00:00")
    except ValueError as exc:
        raise LedgerCheckpointError("created_at is not a valid ISO-8601 timestamp") from exc
    if parsed.utcoffset() is None or parsed.utcoffset().total_seconds() != 0:
        raise LedgerCheckpointError("created_at must be UTC")

    signature = document["signature"]
    if not isinstance(signature, str):
        raise LedgerCheckpointError("signature must be base64 text")
    try:
        signature_bytes = base64.b64decode(signature, validate=True)
    except (ValueError, TypeError) as exc:
        raise LedgerCheckpointError("signature is not valid base64") from exc
    if len(signature_bytes) != 64:
        raise LedgerCheckpointError("Ed25519 signatures must be exactly 64 bytes")

    return {field: document[field] for field in sorted(_CHECKPOINT_FIELDS)}


def _reject_duplicate_keys(pairs):
    value = {}
    for key, item in pairs:
        if key in value:
            raise ValueError(f"duplicate JSON object key: {key}")
        value[key] = item
    return value


def _reject_json_constant(constant: str):
    raise ValueError(f"non-finite JSON constant is not allowed: {constant}")


def _read_checkpoint(path: str | Path) -> dict[str, Any]:
    checkpoint_path = Path(path).expanduser()
    try:
        raw = checkpoint_path.read_bytes()
    except OSError as exc:
        raise LedgerCheckpointError(f"cannot read checkpoint {checkpoint_path}: {exc}") from exc
    if len(raw) > _MAX_CHECKPOINT_BYTES:
        raise LedgerCheckpointError("checkpoint file exceeds 64 KiB")
    try:
        document = json.loads(
            raw.decode("utf-8"),
            object_pairs_hook=_reject_duplicate_keys,
            parse_constant=_reject_json_constant,
        )
    except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
        raise LedgerCheckpointError(f"invalid checkpoint JSON: {exc}") from exc
    if not isinstance(document, dict):
        raise LedgerCheckpointError("checkpoint must be a JSON object")
    return document


def _atomic_write(path: Path, content: bytes, *, overwrite: bool) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary_name = tempfile.mkstemp(
        prefix=f".{path.name}.",
        suffix=".tmp",
        dir=str(path.parent),
    )
    temporary = Path(temporary_name)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(content)
            handle.flush()
            os.fsync(handle.fileno())

        if overwrite:
            os.replace(temporary, path)
        else:
            # A hard link is an atomic create-if-absent on the same filesystem.
            # It prevents accidentally replacing a previously exported trust anchor.
            try:
                os.link(temporary, path)
            except FileExistsError as exc:
                raise LedgerCheckpointError(
                    f"checkpoint already exists: {path}; use --force to replace it"
                ) from exc
            finally:
                temporary.unlink(missing_ok=True)

        if hasattr(os, "O_DIRECTORY"):
            try:
                directory_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
            except OSError:
                # The file itself has already been fsynced; directory fsync is
                # an additional durability measure and is platform-dependent.
                pass
    finally:
        temporary.unlink(missing_ok=True)


def create_checkpoint(
    ledger_path: str | Path,
    *,
    private_key_path: str | Path,
    output_path: str | Path,
    overwrite: bool = False,
) -> dict[str, Any]:
    """Sign one exact, fully sealed ledger snapshot and export its checkpoint."""
    ledger_file = Path(ledger_path).expanduser()
    private_file = Path(private_key_path).expanduser()
    output_file = Path(output_path).expanduser()
    if output_file.resolve() in {ledger_file.resolve(), private_file.resolve()}:
        raise LedgerCheckpointError(
            "checkpoint output must not overwrite the ledger or private key"
        )

    try:
        ledger_bytes = ledger_file.read_bytes()
    except OSError as exc:
        raise LedgerCheckpointError(f"cannot read ledger {ledger_file}: {exc}") from exc
    report = _verify_data(ledger_bytes)
    if report.status != "verified" or not report.fully_verified or report.line_count == 0:
        raise LedgerCheckpointError(
            "only non-empty, fully sealed ledgers can be checkpointed; "
            f"ledger status is {report.status!r}"
        )

    private_key = _load_private_key(private_file)
    public_key = private_key.public_key()
    payload = {
        "checkpoint_version": CHECKPOINT_VERSION,
        "algorithm": CHECKPOINT_ALGORITHM,
        "key_id": _key_id(public_key),
        "chain_tip": report.chain_tip,
        "line_count": report.line_count,
        "sealed_entries": report.sealed_entries,
        "created_at": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
    }
    signature = private_key.sign(_canonical_json(payload))
    document = {
        **payload,
        "signature": base64.b64encode(signature).decode("ascii"),
    }
    serialized = _canonical_json(document) + b"\n"
    _atomic_write(output_file, serialized, overwrite=overwrite)
    return {
        "status": "created",
        "checkpoint_path": str(output_file),
        "checkpoint_version": CHECKPOINT_VERSION,
        "algorithm": CHECKPOINT_ALGORITHM,
        "key_id": payload["key_id"],
        "chain_tip": report.chain_tip,
        "line_count": report.line_count,
        "sealed_entries": report.sealed_entries,
        "created_at": payload["created_at"],
    }


def verify_checkpoint(
    ledger_path: str | Path,
    *,
    checkpoint_path: str | Path,
    public_key_path: str | Path,
) -> dict[str, Any]:
    """Verify the Ed25519 signature and ensure the current ledger matches it."""
    document = _read_checkpoint(checkpoint_path)
    payload = _canonical_checkpoint_payload(document)
    public_key = _load_public_key(public_key_path)

    calculated_key_id = _key_id(public_key)
    if not hmac.compare_digest(document["key_id"], calculated_key_id):
        raise LedgerCheckpointError("public key fingerprint does not match checkpoint key_id")

    signature = base64.b64decode(document["signature"], validate=True)
    try:
        public_key.verify(signature, _canonical_json(payload))
    except Exception as exc:
        # cryptography exposes InvalidSignature; catch only the verification
        # boundary so parser and filesystem errors remain actionable.
        from cryptography.exceptions import InvalidSignature
        if isinstance(exc, InvalidSignature):
            raise LedgerCheckpointError("checkpoint signature is invalid") from exc
        raise

    ledger_file = Path(ledger_path).expanduser()
    try:
        ledger_bytes = ledger_file.read_bytes()
    except OSError as exc:
        raise LedgerCheckpointError(f"cannot read ledger {ledger_file}: {exc}") from exc
    report = _verify_data(ledger_bytes)
    if report.status != "verified" or not report.fully_verified:
        raise LedgerCheckpointError(
            f"ledger is not fully sealed and verified (status={report.status!r})"
        )
    if (
        report.line_count != document["line_count"]
        or report.sealed_entries != document["sealed_entries"]
        or not hmac.compare_digest(report.chain_tip, document["chain_tip"])
    ):
        raise LedgerCheckpointError(
            "ledger does not match the signed checkpoint (chain tip or row count changed)"
        )

    return {
        "status": "verified",
        "signature_valid": True,
        "ledger_matches_checkpoint": True,
        "checkpoint_version": document["checkpoint_version"],
        "algorithm": document["algorithm"],
        "key_id": document["key_id"],
        "chain_tip": report.chain_tip,
        "line_count": report.line_count,
        "sealed_entries": report.sealed_entries,
        "created_at": document["created_at"],
    }
