"""Read-only verification and forensic replay for execution-ledger JSONL files.

This command never loads robot adapters, opens hardware transports or submits
motion commands. Replay means chronological event inspection only.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .ledger import ExecutionLedger, verify_jsonl


def _emit(payload: dict) -> None:
    print(json.dumps(payload, indent=2, sort_keys=True, ensure_ascii=False, allow_nan=False))


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="recovergraph-ledger",
        description="Verify or inspect a RecoverGraph execution ledger (read-only).",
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
