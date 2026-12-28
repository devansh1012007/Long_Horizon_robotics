"""Command-line robot profile compatibility report."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .compatibility import build_compatibility_report
from .interfaces.robot_adapter import RobotCapabilities
from .profiles.robot_profile import RobotProfile


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="recovergraph-robot-compatibility",
        description="Validate a robot profile and produce an adapter compatibility report.",
    )
    parser.add_argument("profile", help="Path to a .yaml, .yml or .json robot profile")
    parser.add_argument(
        "--environment",
        choices=("hardware", "kinematic_simulation", "mujoco_simulation"),
        default="hardware",
    )
    parser.add_argument(
        "--capabilities-json",
        help="Optional JSON file containing a connected adapter RobotCapabilities manifest",
    )
    args = parser.parse_args(argv)

    profile_path = Path(args.profile).expanduser().resolve()
    try:
        profile = RobotProfile.from_file(profile_path)
        capabilities = None
        if args.capabilities_json:
            raw = json.loads(
                Path(args.capabilities_json).expanduser().read_text(encoding="utf-8"))
            if not isinstance(raw, dict):
                raise ValueError("capabilities JSON must be an object")
            capabilities = RobotCapabilities.from_dict(raw)
        report = build_compatibility_report(
            profile,
            capabilities,
            environment=args.environment,
            model_path_base=profile_path.parent,
        )
        print(json.dumps(report.to_dict(), indent=2, allow_nan=False))
        if report.status == "blocked":
            return 1
        if report.status == "unverified":
            return 2
        return 0
    except (OSError, ValueError, TypeError, KeyError) as exc:
        print(json.dumps({"status": "invalid_input", "error": str(exc)}, indent=2))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
