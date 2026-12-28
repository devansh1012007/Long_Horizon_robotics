"""Command-line entry point for the standalone RecoverGraph local runtime."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from rg_robot.adapters.esp32 import (
    Esp32RobotAdapter,
    PipeTransport,
    SerialTransport,
    SimulatedEsp32Device,
)
from rg_robot.kinematics.kinematics import Kinematics
from rg_robot.kinematics.urdf import load_chain
from rg_robot.profiles.robot_profile import RobotProfile
from rg_robot.trajectory.joint_trajectory import JointTrajectory
from rg_runtime.safety.articulated_supervisor import (
    ArticulatedSafetySupervisor,
    SceneSnapshot,
)

from .commissioning import CommissioningRecord
from .runtime import LocalRobotRuntime


def _load_profile(path: str) -> tuple[RobotProfile, Path]:
    source = Path(path).expanduser().resolve()
    return RobotProfile.from_yaml(source), source


def _make_adapter(profile: RobotProfile, *, simulate: bool, port: str | None):
    device = None
    if simulate:
        host_end, device_end = PipeTransport.pair()
        device = SimulatedEsp32Device(
            device_end,
            profile.robot.id,
            profile.joint_order,
            [a.min_position for a in profile.actuators],
            [a.max_position for a in profile.actuators],
            emergency_stop_input=False,
        )
        device.start()
        return Esp32RobotAdapter(
            host_end,
            device_id=profile.robot.id,
            environment="esp32_protocol_simulation",
        ), device

    serial_port = port or profile.communication.port
    if not serial_port:
        raise ValueError(
            "serial port is not set; use --port or profile.communication.port")
    return Esp32RobotAdapter(
        SerialTransport(serial_port, profile.communication.baud_rate),
        device_id=profile.robot.id,
    ), None


def _make_supervisor(profile: RobotProfile, profile_path: Path):
    kinematics = None
    model_path = profile.kinematics.model_path
    if profile.kinematics.model_type == "urdf" and model_path:
        resolved = Path(model_path)
        if not resolved.is_absolute():
            resolved = profile_path.parent / resolved
        chain = load_chain(
            resolved,
            profile.kinematics.base_frame,
            profile.kinematics.tool_frame,
        )
        kinematics = Kinematics(chain)
    return ArticulatedSafetySupervisor(profile, kinematics=kinematics)


def _load_trajectory(path: str) -> JointTrajectory:
    with Path(path).expanduser().open("r", encoding="utf-8") as handle:
        data = json.load(handle)
    return JointTrajectory(
        joint_names=list(data["joint_names"]),
        times=data["times"],
        positions=data["positions"],
        velocities=data.get("velocities"),
    )


def _load_scene(path: str | None) -> SceneSnapshot | None:
    if path is None:
        return None
    with Path(path).expanduser().open("r", encoding="utf-8") as handle:
        data = json.load(handle)
    objects = [
        (item["name"], item["position_m"], float(item["radius_m"]))
        for item in data.get("objects", [])
    ]
    return SceneSnapshot(
        objects=objects,
        last_observation=float(data["last_observation"]),
        calibration_version=int(data["calibration_version"]),
        held=data.get("held"),
    )


def _emit(data) -> None:
    print(json.dumps(data, indent=2, sort_keys=True, default=str))


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="recovergraph-runtime",
        description="Standalone local robot runtime and ESP32 diagnostics.",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("discover", help="list local USB serial devices")

    check = commands.add_parser("check-profile", help="validate a robot profile")
    check.add_argument("--profile", required=True)

    status = commands.add_parser("status", help="connect and inspect device status")
    status.add_argument("--profile", required=True)
    status.add_argument("--port")
    status.add_argument("--simulate", action="store_true")

    run = commands.add_parser(
        "run-trajectory",
        help="execute a prevalidated joint trajectory on the local adapter",
    )
    run.add_argument("--profile", required=True)
    run.add_argument("--trajectory", required=True)
    run.add_argument("--commissioning")
    run.add_argument("--scene")
    run.add_argument("--port")
    run.add_argument("--ledger", default="recovergraph-execution.jsonl")
    run.add_argument("--operator", default="local-operator")
    run.add_argument("--acknowledge-motion", action="store_true")
    run.add_argument("--simulate", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "discover":
            _emit({"serial_devices": SerialTransport.discover()})
            return 0

        profile, profile_path = _load_profile(args.profile)
        if args.command == "check-profile":
            _emit({
                "valid": True,
                "robot_id": profile.robot.id,
                "profile_version": profile.version,
                "joint_order": profile.joint_order,
                "note": "profile values remain illustrative until commissioned",
            })
            return 0

        if args.command == "status":
            adapter, simulated_device = _make_adapter(
                profile, simulate=args.simulate, port=args.port)
            runtime = LocalRobotRuntime(profile, adapter)
            try:
                _emit(runtime.connect())
            finally:
                runtime.disconnect()
                if simulated_device is not None:
                    simulated_device.stop()
            return 0

        if args.command == "run-trajectory":
            commissioning = (
                CommissioningRecord.from_yaml(args.commissioning)
                if args.commissioning else None
            )
            adapter, simulated_device = _make_adapter(
                profile, simulate=args.simulate, port=args.port)
            runtime = LocalRobotRuntime(
                profile,
                adapter,
                commissioning=commissioning,
                safety_supervisor=_make_supervisor(profile, profile_path),
                ledger_path=args.ledger,
            )
            try:
                status = runtime.connect()
                _emit({"connected": status})
                runtime.arm(
                    args.operator,
                    explicit_confirmation=args.acknowledge_motion,
                )
                result = runtime.execute_joint_trajectory(
                    _load_trajectory(args.trajectory),
                    operator_id=args.operator,
                    scene=_load_scene(args.scene),
                )
                _emit({
                    "execution_id": result.execution_id,
                    "environment": result.environment,
                    "acknowledged_segments": result.acknowledged_segments,
                    "final_ack": result.final_ack.to_dict()
                    if result.final_ack else None,
                    "safety_verdict": result.safety_verdict,
                    "ledger_path": args.ledger,
                })
            finally:
                runtime.disconnect()
                if simulated_device is not None:
                    simulated_device.stop()
            return 0

        parser.error(f"unknown command {args.command!r}")
    except Exception as exc:
        print(
            f"recovergraph-runtime: {type(exc).__name__}: {exc}",
            file=sys.stderr,
        )
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
