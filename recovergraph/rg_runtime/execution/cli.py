"""Read-only verification, inspection and signing for execution-ledger files."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .checkpoints import LedgerCheckpointError, create_checkpoint, verify_checkpoint
from .ledger import ExecutionLedger, verify_jsonl


def _emit(payload: dict) -> None:
    print(json.dumps(payload, indent=2, sort_keys=True, ensure_ascii=False, allow_nan=False))


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="recovergraph-ledger",
        description="Verify, inspect and sign RecoverGraph execution ledgers.",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    verify = commands.add_parser("verify", help="verify JSONL integrity without executing anything")
    verify.add_argument("path", help="path to an execution-ledger JSONL file")
    verify.add_argument(
        "--expected-chain-tip",
        help="independently stored SHA-256 tip; detects deletion of complete trailing rows",
    )

    replay = commands.add_parser(
        "replay",
        help="inspect recorded events in append order; this does not replay robot motion",
    )
    replay.add_argument("path", help="path to an execution-ledger JSONL file")
    replay.add_argument("--execution-id", help="show only this execution ID")
    replay.add_argument(
        "--expected-chain-tip",
        help="independently stored SHA-256 tip; detects deletion of complete trailing rows",
    )

    checkpoint = commands.add_parser(
        "checkpoint",
        help="create or verify an Ed25519-signed checkpoint for a sealed ledger",
    )
    checkpoint_commands = checkpoint.add_subparsers(
        dest="checkpoint_action",
        required=True,
    )
    create = checkpoint_commands.add_parser(
        "create",
        help="sign the current ledger tip and export the checkpoint",
    )
    create.add_argument("ledger_path", help="path to a fully sealed JSONL ledger")
    create.add_argument("--private-key", required=True, help="Ed25519 private key in PEM format")
    create.add_argument("--output", required=True, help="checkpoint output path")
    create.add_argument("--force", action="store_true", help="replace an existing checkpoint file")

    check = checkpoint_commands.add_parser(
        "verify",
        help="verify the signature and exact ledger snapshot against a public key",
    )
    check.add_argument("ledger_path", help="path to the current JSONL ledger")
    check.add_argument("--checkpoint", required=True, help="signed checkpoint JSON file")
    check.add_argument("--public-key", required=True, help="Ed25519 public key in PEM format")
    return parser


def _exit_code(status: str) -> int:
    if status == "invalid":
        return 1
    if status == "legacy_unsealed":
        return 2
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "checkpoint":
            if args.checkpoint_action == "create":
                result = create_checkpoint(
                    args.ledger_path,
                    private_key_path=args.private_key,
                    output_path=args.output,
                    overwrite=args.force,
                )
            else:
                result = verify_checkpoint(
                    args.ledger_path,
                    checkpoint_path=args.checkpoint,
                    public_key_path=args.public_key,
                )
            _emit({"checkpoint": result})
            return 0

        report = verify_jsonl(Path(args.path), expected_chain_tip=args.expected_chain_tip)
        if args.command == "verify":
            _emit({"verification": report.to_dict()})
            return _exit_code(report.status)

        if report.status == "invalid":
            _emit({
                "replay_type": "read_only_ledger_inspection",
                "motion_executed": False,
                "verification": report.to_dict(),
                "events": [],
            })
            return 1

        ledger = ExecutionLedger.load_jsonl(
            args.path,
            expected_chain_tip=args.expected_chain_tip,
        )
        events = ledger.query(execution_id=args.execution_id)
        _emit({
            "replay_type": "read_only_ledger_inspection",
            "motion_executed": False,
            "warning": (
                "legacy rows are not cryptographically sealed"
                if report.status == "legacy_unsealed" else None
            ),
            "verification": report.to_dict(),
            "execution_id": args.execution_id,
            "event_count": len(events),
            "events": [entry.to_dict() for entry in events],
        })
        return _exit_code(report.status)
    except (OSError, ValueError, TypeError) as exc:
        print(
            f"recovergraph-ledger: {type(exc).__name__}: {exc}",
            file=sys.stderr,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
