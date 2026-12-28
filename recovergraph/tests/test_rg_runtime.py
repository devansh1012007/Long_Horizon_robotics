"""Unit tests for rg_runtime and the extended belief state (platform spec
§8, §9.1-9.2, §11.2, §17.1: workspace/joint-limit/velocity violations,
stale scene, invalid calibration, lease lifecycle, ledger persistence)."""
import numpy as np
import pytest
from rg_core import BeliefState, GripperState, RobotTelemetry
from rg_motion.planner import MotionPlanner
from rg_robot.interfaces.robot_adapter import RobotState, TelemetrySample
from rg_robot.kinematics.kinematics import Kinematics
from rg_robot.kinematics.collision import (
    inspect_scene_clearance,
    inspect_self_collision,
)
from rg_robot.kinematics.urdf import build_chain, parse_urdf
from rg_robot.profiles.robot_profile import RobotProfile
from rg_robot.trajectory.joint_trajectory import JointTrajectory
from rg_runtime import (
    ArticulatedSafetySupervisor,
    ExecutionLedger,
    ExecutionState,
    HardwareLedgerEntry,
    InvalidTransition,
    LeaseError,
    LeaseManager,
    LedgerStage,
    RobotExecutionStateMachine,
    SceneSnapshot,
)
from rg_runtime.telemetry import TelemetryBuffer

THREE_LINK_URDF = """
<robot name="arm3">
  <link name="base"/><link name="a"/><link name="b"/><link name="c"/>
  <link name="tool"/>
  <joint name="base_joint" type="revolute">
    <parent link="base"/><child link="a"/><origin xyz="0 0 0.05"/>
    <axis xyz="0 0 1"/><limit lower="-1.2" upper="1.2" effort="1"
                           velocity="0.4"/>
  </joint>
  <joint name="shoulder_joint" type="revolute">
    <parent link="a"/><child link="b"/><origin xyz="0 0.14 0"/>
    <axis xyz="0 1 0"/><limit lower="-1.0" upper="1.0" effort="1"
                               velocity="0.4"/>
  </joint>
  <joint name="elbow_joint" type="revolute">
    <parent link="b"/><child link="c"/><origin xyz="0.16 0 0"/>
    <axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" effort="1"
                               velocity="0.4"/>
  </joint>
  <joint name="tool_fixed" type="fixed">
    <parent link="c"/><child link="tool"/><origin xyz="0.14 0 0"/>
  </joint>
</robot>
"""

SWEEP_COLLISION_URDF = """
<robot name="swept-collision-test">
  <link name="base">
    <collision><geometry><sphere radius="0.04"/></geometry></collision>
  </link>
  <link name="link1">
    <collision><geometry><sphere radius="0.04"/></geometry></collision>
  </link>
  <link name="link2">
    <collision><origin xyz="-0.3 0 0"/>
      <geometry><sphere radius="0.04"/></geometry></collision>
  </link>
  <link name="tool">
    <collision><origin xyz="0.3 0 0"/>
      <geometry><sphere radius="0.04"/></geometry></collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="link1"/>
    <origin xyz="0.3 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-2" upper="2" effort="1" velocity="10"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2" upper="2" effort="1" velocity="10"/>
  </joint>
  <joint name="tool_fixed" type="fixed">
    <parent link="link2"/><child link="tool"/>
  </joint>
</robot>
"""




def sweep_collision_profile() -> RobotProfile:
    return RobotProfile.from_dict({
        "robot": {"id": "swept-collision-arm", "name": "Swept collision arm",
                  "adapter": "kinematic_sim"},
        "kinematics": {"model_type": "none", "joint_order": ["j1", "j2"]},
        "actuators": [
            {"joint": "j1", "min_position": -2.0, "max_position": 2.0,
             "max_velocity": 10.0},
            {"joint": "j2", "min_position": -2.0, "max_position": 2.0,
             "max_velocity": 10.0},
        ],
        "workspace": {"min": [-0.6, -0.6, -0.1],
                      "max": [0.6, 0.6, 0.6]},
        "safety": {"require_calibration": False, "require_camera": False,
                   "max_joint_velocity": 10.0},
    })


def sweep_collision_kinematics() -> Kinematics:
    return Kinematics(build_chain(
        parse_urdf(SWEEP_COLLISION_URDF), "base", "tool"
    ))


def scene_collision_kinematics() -> Kinematics:
    source = SWEEP_COLLISION_URDF
    source = source.replace(
        '<collision><geometry><sphere radius="0.04"/></geometry></collision>',
        '<collision><origin xyz="10 0 0"/><geometry>'
        '<sphere radius="0.04"/></geometry></collision>',
        1,
    )
    source = source.replace(
        '<collision><geometry><sphere radius="0.04"/></geometry></collision>',
        '<collision><origin xyz="-0.3 0 0"/><geometry>'
        '<sphere radius="0.04"/></geometry></collision>',
        1,
    )
    source = source.replace(
        '<link name="link2">\n'
        '    <collision><origin xyz="-0.3 0 0"/>',
        '<link name="link2">\n'
        '    <collision>',
        1,
    )
    return Kinematics(build_chain(parse_urdf(source), "base", "tool"))


def arm_profile() -> RobotProfile:
    return RobotProfile.from_dict({
        "robot": {"id": "arm-001", "name": "Test Arm", "model": "3r",
                  "adapter": "kinematic_sim"},
        "version": 2,
        "calibration_version": 5,
        "kinematics": {"model_type": "none",
                       "joint_order": ["base_joint", "shoulder_joint",
                                       "elbow_joint"]},
        "actuators": [
            {"joint": "base_joint", "min_position": -1.2,
             "max_position": 1.2, "max_velocity": 0.4},
            {"joint": "shoulder_joint", "min_position": -1.0,
             "max_position": 1.0, "max_velocity": 0.4},
            {"joint": "elbow_joint", "min_position": -1.5,
             "max_position": 1.5, "max_velocity": 0.4}],
        "workspace": {"min": [-0.45, -0.45, -0.05],
                      "max": [0.45, 0.45, 0.45]},
        "safety": {"require_calibration": True, "require_camera": False,
                   "maximum_command_age_ms": 500},
    })


def arm_kinematics() -> Kinematics:
    return Kinematics(build_chain(parse_urdf(THREE_LINK_URDF),
                                  "base", "tool"))


def collision_arm_kinematics(
    radius: float = 0.02,
    *,
    include_tool: bool = True,
    mesh_tool: bool = False,
) -> Kinematics:
    source = THREE_LINK_URDF
    for link_name in ("base", "a", "b", "c", "tool"):
        if link_name == "tool" and not include_tool:
            continue
        if link_name == "tool" and mesh_tool:
            shape = '<mesh filename="package://test/tool.stl"/>'
        else:
            shape = f'<sphere radius="{radius}"/>'
        link = (
            f'<link name="{link_name}"><collision name="{link_name}-collision">'
            f'<geometry>{shape}</geometry></collision></link>'
        )
        source = source.replace(f'<link name="{link_name}"/>', link)
    return Kinematics(build_chain(parse_urdf(source), "base", "tool"))


def make_supervisor() -> ArticulatedSafetySupervisor:
    # This legacy fixture has no URDF collision geometry; tests that exercise
    # only workspace/scene checks opt out explicitly rather than hiding that gap.
    return ArticulatedSafetySupervisor(
        arm_profile(),
        kinematics=arm_kinematics(),
        require_collision_geometry=False,
    )


def plan_move(q0, q1):
    planner = MotionPlanner(arm_profile(), kinematics=arm_kinematics())
    return planner.plan_joint_move(q0, q1)


ZERO = {"base_joint": 0.0, "shoulder_joint": 0.0, "elbow_joint": 0.0}


# --------------------------------------------------------------------------- #
# Independent safety supervisor (§8.2-8.3, §17.1)
# --------------------------------------------------------------------------- #
class TestArticulatedSafetySupervisor:
    def test_clean_trajectory_accepted(self):
        traj = plan_move(ZERO, {"base_joint": 0.4, "shoulder_joint": -0.2,
                                "elbow_joint": -0.1})
        verdict = make_supervisor().review_trajectory(traj, now=10.0)
        assert verdict.accepted, verdict.violations
        assert verdict.checked_profile_version == 2
        assert verdict.checked_calibration_version == 5

    def test_joint_limit_violation_rejected(self):
        # Build a trajectory by hand that escapes the profile limits
        # (the planner refuses, so the supervisor is the second gate).
        from rg_robot.trajectory import JointLimits, plan_joint_trajectory
        limits = JointLimits.from_lists([-3, -3, -3], [3, 3, 3],
                                        [0.4] * 3, [2.0] * 3)
        traj = plan_joint_trajectory([0, 0, 0], [2.1, 0, 0], limits,
                                     ["base_joint", "shoulder_joint",
                                      "elbow_joint"])
        verdict = make_supervisor().review_trajectory(traj, now=10.0)
        assert not verdict.accepted
        assert verdict.reason == "joint_limit_violation"
        violation = verdict.violations[0]
        assert violation["joint"] == "base_joint"

    def test_stale_scene_rejected(self):
        traj = plan_move(ZERO, {**ZERO, "base_joint": 0.3})
        scene = SceneSnapshot(objects=[], last_observation=9.0,
                              calibration_version=5)
        verdict = make_supervisor().review_trajectory(
            traj, scene=scene, now=10.0)
        assert not verdict.accepted
        assert verdict.reason == "stale_perception"

    def test_calibration_version_mismatch_rejected(self):
        traj = plan_move(ZERO, {**ZERO, "base_joint": 0.3})
        scene = SceneSnapshot(objects=[], last_observation=9.9,
                              calibration_version=4)   # profile says 5
        verdict = make_supervisor().review_trajectory(
            traj, scene=scene, now=10.0)
        assert not verdict.accepted
        assert verdict.reason == "calibration_version_mismatch"

    def test_hardware_fault_rejected(self):
        traj = plan_move(ZERO, {**ZERO, "base_joint": 0.3})
        verdict = make_supervisor().review_trajectory(
            traj, now=10.0, hardware_fault=True)
        assert not verdict.accepted
        assert verdict.reason == "hardware_fault_state"

    def test_missing_model_fails_closed(self):
        supervisor = ArticulatedSafetySupervisor(
            arm_profile(), kinematics=None)
        traj = plan_move(ZERO, {**ZERO, "base_joint": 0.3})
        verdict = supervisor.review_trajectory(traj, now=10.0)
        assert not verdict.accepted            # workspace unverifiable

    def test_verdict_wire_shape(self):
        traj = plan_move(ZERO, {**ZERO, "base_joint": 0.3})
        verdict = make_supervisor().review_trajectory(traj, now=10.0)
        d = verdict.to_dict()
        for key in ("accepted", "reason", "violations",
                    "checked_profile_version", "checked_calibration_version"):
            assert key in d


    def test_no_collision_geometry_is_explicitly_not_evaluated(self):
        traj = plan_move(ZERO, {**ZERO, "base_joint": 0.3})
        verdict = make_supervisor().review_trajectory(traj, now=10.0)
        warning = next(
            item for item in verdict.violations
            if item["check"] == "self_collision"
        )
        assert "not_evaluated" in warning["detail"]
        assert verdict.accepted

    def test_required_collision_geometry_fails_closed_when_absent(self):
        traj = plan_move(ZERO, ZERO)
        supervisor = ArticulatedSafetySupervisor(
            arm_profile(), kinematics=arm_kinematics()
        )
        verdict = supervisor.review_trajectory(traj, now=10.0)
        assert not verdict.accepted
        assert verdict.reason == "self_collision_geometry_unavailable"

    def test_non_adjacent_link_self_collision_blocks_motion(self):
        traj = plan_move(ZERO, ZERO)
        supervisor = ArticulatedSafetySupervisor(
            arm_profile(),
            kinematics=collision_arm_kinematics(0.08),
            clearance_margin_m=0.01,
        )
        verdict = supervisor.review_trajectory(traj, now=10.0)
        assert not verdict.accepted
        assert verdict.reason == "self_collision"
        assert "link base" in verdict.violations[0]["detail"]

    def test_partial_collision_model_fails_closed(self):
        traj = plan_move(ZERO, ZERO)
        supervisor = ArticulatedSafetySupervisor(
            arm_profile(),
            kinematics=collision_arm_kinematics(0.02, include_tool=False),
            clearance_margin_m=0.01,
        )
        verdict = supervisor.review_trajectory(traj, now=10.0)
        assert not verdict.accepted
        assert verdict.reason == "self_collision_geometry_incomplete"
        assert "tool" in verdict.violations[0]["detail"]

    def test_sampling_budget_exhaustion_fails_closed(self):
        trajectory = JointTrajectory(
            ["j1", "j2"],
            [0.0, 1001.0],
            [[0.0, np.pi / 2.0], [0.0, -np.pi / 2.0]],
        )
        supervisor = ArticulatedSafetySupervisor(
            sweep_collision_profile(),
            kinematics=sweep_collision_kinematics(),
            clearance_margin_m=0.0,
            table_z=-0.1,
        )
        verdict = supervisor.review_trajectory(trajectory, now=10.0)
        assert not verdict.accepted
        assert verdict.reason == "trajectory_sampling_limit"
        assert "more than 50000 samples" in verdict.violations[0]["detail"]

    def test_mid_trajectory_self_collision_is_detected(self):
        trajectory = JointTrajectory(
            ["j1", "j2"],
            [0.0, 1.0],
            [[0.0, np.pi / 2.0], [0.0, -np.pi / 2.0]],
        )
        supervisor = ArticulatedSafetySupervisor(
            sweep_collision_profile(),
            kinematics=sweep_collision_kinematics(),
            clearance_margin_m=0.0,
            table_z=-0.1,
        )
        kinematics = sweep_collision_kinematics()
        start = inspect_self_collision(
            kinematics, trajectory.positions[0], margin_m=0.0
        )
        end = inspect_self_collision(
            kinematics, trajectory.positions[-1], margin_m=0.0
        )
        assert start.model_complete and not start.collisions
        assert end.model_complete and not end.collisions

        verdict = supervisor.review_trajectory(trajectory, now=10.0)
        assert not verdict.accepted
        assert verdict.reason == "self_collision"
        collision = next(
            item for item in verdict.violations
            if item["check"] == "self_collision"
        )
        assert {collision["link_a"], collision["link_b"]} == {
            "base", "link2"
        }
        # Bounding spheres first touch before their centers coincide at t=0.5.
        assert collision["sample_t"] == pytest.approx(0.42, abs=0.02)

    def test_scene_clearance_uses_link_volume_not_joint_frame_points(self):
        profile = sweep_collision_profile()
        trajectory = JointTrajectory(
            ["j1", "j2"],
            [0.0, 0.1],
            [[0.0, 0.0], [0.0, 0.0]],
        )
        supervisor = ArticulatedSafetySupervisor(
            profile,
            kinematics=scene_collision_kinematics(),
            clearance_margin_m=0.0,
            table_z=-0.1,
        )
        scene = SceneSnapshot(
            objects=[("crate", (0.0, 0.0, 0.0), 0.01)],
            last_observation=10.0,
            calibration_version=profile.calibration_version,
        )
        verdict = supervisor.review_trajectory(
            trajectory, scene=scene, now=10.0
        )
        assert not verdict.accepted
        assert verdict.reason == "object_clearance"
        violation = next(
            item for item in verdict.violations
            if item["check"] == "object_clearance"
        )
        assert violation["link"] == "link1"
        assert violation["object"] == "crate"

    def test_scene_collision_between_clear_trajectory_endpoints_is_detected(self):
        profile = sweep_collision_profile()
        kinematics = scene_collision_kinematics()
        trajectory = JointTrajectory(
            ["j1", "j2"],
            [0.0, 1.0],
            [[-np.pi / 2.0, 0.0], [np.pi / 2.0, 0.0]],
        )
        obstacle = [("crate", (0.0, 0.0, 0.0), 0.01)]
        start = inspect_scene_clearance(
            kinematics, trajectory.positions[0], obstacle, margin_m=0.0
        )
        middle = inspect_scene_clearance(
            kinematics, trajectory.sample(0.5), obstacle, margin_m=0.0
        )
        end = inspect_scene_clearance(
            kinematics, trajectory.positions[-1], obstacle, margin_m=0.0
        )
        assert start.model_complete and not start.collisions
        assert middle.model_complete and middle.collisions
        assert end.model_complete and not end.collisions

        supervisor = ArticulatedSafetySupervisor(
            profile,
            kinematics=kinematics,
            clearance_margin_m=0.0,
            table_z=-0.1,
        )
        scene = SceneSnapshot(
            objects=obstacle,
            last_observation=10.0,
            calibration_version=profile.calibration_version,
        )
        verdict = supervisor.review_trajectory(
            trajectory, scene=scene, now=10.0
        )
        assert not verdict.accepted
        assert verdict.reason == "object_clearance"
        collision = next(
            item for item in verdict.violations
            if item["check"] == "object_clearance"
        )
        assert 0.40 < collision["sample_t"] < 0.5

    def test_held_scene_object_is_not_treated_as_external_obstacle(self):
        profile = sweep_collision_profile()
        trajectory = JointTrajectory(
            ["j1", "j2"],
            [0.0, 0.1],
            [[0.0, 0.0], [0.0, 0.0]],
        )
        supervisor = ArticulatedSafetySupervisor(
            profile,
            kinematics=scene_collision_kinematics(),
            clearance_margin_m=0.0,
            table_z=-0.1,
        )
        scene = SceneSnapshot(
            objects=[("held-crate", (0.0, 0.0, 0.0), 0.01)],
            last_observation=10.0,
            calibration_version=profile.calibration_version,
            held="held-crate",
        )
        verdict = supervisor.review_trajectory(
            trajectory, scene=scene, now=10.0
        )
        assert verdict.accepted, verdict.violations

    def test_scene_clearance_fails_closed_without_link_geometry(self):
        profile = arm_profile()
        supervisor = ArticulatedSafetySupervisor(
            profile,
            kinematics=arm_kinematics(),
            require_collision_geometry=False,
        )
        scene = SceneSnapshot(
            objects=[("crate", (0.0, 0.0, 0.0), 0.05)],
            last_observation=10.0,
            calibration_version=profile.calibration_version,
        )
        verdict = supervisor.review_trajectory(
            plan_move(ZERO, ZERO), scene=scene, now=10.0
        )
        assert not verdict.accepted
        assert verdict.reason == "scene_collision_geometry_unavailable"

    def test_scene_clearance_fails_closed_for_unsupported_mesh(self):
        profile = arm_profile()
        supervisor = ArticulatedSafetySupervisor(
            profile,
            kinematics=collision_arm_kinematics(0.02, mesh_tool=True),
        )
        scene = SceneSnapshot(
            objects=[("crate", (0.0, 0.0, 0.0), 0.05)],
            last_observation=10.0,
            calibration_version=profile.calibration_version,
        )
        verdict = supervisor.review_trajectory(
            plan_move(ZERO, ZERO), scene=scene, now=10.0
        )
        assert not verdict.accepted
        assert verdict.reason == "scene_collision_geometry_incomplete"
        assert "tool/tool-collision:mesh" in verdict.violations[0]["detail"]

    def test_none_scene_object_name_is_not_treated_as_held(self):
        profile = sweep_collision_profile()
        supervisor = ArticulatedSafetySupervisor(
            profile,
            kinematics=scene_collision_kinematics(),
            table_z=-0.1,
        )
        scene = SceneSnapshot(
            objects=[(None, (0.0, 0.0, 0.0), 0.01)],
            last_observation=10.0,
            calibration_version=profile.calibration_version,
        )
        trajectory = JointTrajectory(
            ["j1", "j2"],
            [0.0, 0.1],
            [[0.0, 0.0], [0.0, 0.0]],
        )
        verdict = supervisor.review_trajectory(
            trajectory, scene=scene, now=10.0
        )
        assert not verdict.accepted
        assert verdict.reason == "invalid_scene_collision_geometry"

    def test_malformed_scene_object_record_fails_closed(self):
        profile = sweep_collision_profile()
        supervisor = ArticulatedSafetySupervisor(
            profile,
            kinematics=scene_collision_kinematics(),
            table_z=-0.1,
        )
        scene = SceneSnapshot(
            objects=[("crate", (0.0, 0.0, 0.0))],
            last_observation=10.0,
            calibration_version=profile.calibration_version,
        )
        trajectory = JointTrajectory(
            ["j1", "j2"],
            [0.0, 0.1],
            [[0.0, 0.0], [0.0, 0.0]],
        )
        verdict = supervisor.review_trajectory(
            trajectory, scene=scene, now=10.0
        )
        assert not verdict.accepted
        assert verdict.reason == "invalid_scene_collision_geometry"

    def test_mesh_collision_model_fails_closed(self):
        traj = plan_move(ZERO, ZERO)
        supervisor = ArticulatedSafetySupervisor(
            arm_profile(),
            kinematics=collision_arm_kinematics(0.02, mesh_tool=True),
            clearance_margin_m=0.01,
        )
        verdict = supervisor.review_trajectory(traj, now=10.0)
        assert not verdict.accepted
        assert verdict.reason == "self_collision_geometry_incomplete"
        assert "tool/tool-collision:mesh" in verdict.violations[0]["detail"]


# --------------------------------------------------------------------------- #
# Execution ledger (§9.2)
# --------------------------------------------------------------------------- #
class TestExecutionLedger:
    def test_stages_are_distinct_events(self):
        ledger = ExecutionLedger()
        execution = ledger.new_execution_id()
        for stage in (LedgerStage.PLANNED, LedgerStage.ACCEPTED,
                      LedgerStage.COMMAND_SENT, LedgerStage.DRIVER_ACKED,
                      LedgerStage.MEASURED, LedgerStage.EFFECT_VERIFIED):
            ledger.record(HardwareLedgerEntry(
                execution_id=execution, step_id="step-004",
                robot_id="arm-001", skill="pick_object",
                environment="hardware", stage=stage))
        assert len(ledger.query(execution_id=execution)) == 6

    def test_jsonl_round_trip(self, tmp_path):
        ledger = ExecutionLedger()
        execution = ledger.new_execution_id()
        ledger.record(HardwareLedgerEntry(
            execution_id=execution, step_id="s1", robot_id="arm-001",
            skill="pick_object", environment="hardware",
            stage=LedgerStage.PLANNED, trajectory_id="traj-009",
            safety_verdict={"accepted": True},
            failure_reason=None, effect_verified=False))
        path = tmp_path / "ledger.jsonl"
        ledger.persist_jsonl(path)
        loaded = ExecutionLedger.load_jsonl(path)
        entry = loaded.query(execution_id=execution)[0]
        assert entry.stage is LedgerStage.PLANNED
        assert entry.safety_verdict == {"accepted": True}
        assert entry.trajectory_id == "traj-009"


# --------------------------------------------------------------------------- #
# Safety state machine (§8.4)
# --------------------------------------------------------------------------- #
class TestStateMachine:
    def test_happy_path(self):
        sm = RobotExecutionStateMachine()
        for target in (ExecutionState.CONNECTED,
                       ExecutionState.CALIBRATION_REQUIRED,
                       ExecutionState.IDLE, ExecutionState.ARMED,
                       ExecutionState.EXECUTING, ExecutionState.IDLE):
            sm.transition(target)
        assert sm.history

    def test_emergency_stop_never_auto_resumes(self):
        sm = RobotExecutionStateMachine()
        sm.transition(ExecutionState.CONNECTED)
        sm.transition(ExecutionState.CALIBRATION_REQUIRED)
        sm.transition(ExecutionState.IDLE)
        sm.transition(ExecutionState.ARMED)
        sm.transition(ExecutionState.EMERGENCY_STOPPED)
        for illegal in (ExecutionState.IDLE, ExecutionState.EXECUTING,
                        ExecutionState.ARMED):
            with pytest.raises(InvalidTransition):
                sm.transition(illegal)
        # only explicit disconnect after an e-stop (§8.4 reset path)
        sm.transition(ExecutionState.DISCONNECTED)

    def test_motion_requires_armed(self):
        sm = RobotExecutionStateMachine()
        with pytest.raises(InvalidTransition):
            sm.assert_may_start_motion()


# --------------------------------------------------------------------------- #
# Control lease (§11.2)
# --------------------------------------------------------------------------- #
class TestControlLease:
    def test_single_operator_per_robot(self):
        manager = LeaseManager()
        manager.acquire("arm-001", "alice")
        with pytest.raises(LeaseError):
            manager.acquire("arm-001", "bob")
        assert manager.active("arm-001").user_id == "alice"

    def test_release_then_acquire(self):
        manager = LeaseManager()
        lease = manager.acquire("arm-001", "alice")
        manager.release(lease)
        assert manager.active("arm-001") is None
        manager.acquire("arm-001", "bob")

    def test_renew_extends_expiry(self):
        manager = LeaseManager(default_ttl_s=0.05)
        lease = manager.acquire("arm-001", "alice")
        manager.renew(lease, ttl_s=10.0)
        assert manager.active("arm-001") is lease

    def test_expired_lease_not_active(self):
        manager = LeaseManager(default_ttl_s=-0.1)     # already expired
        lease = manager.acquire("arm-001", "alice")
        assert manager.active("arm-001") is None
        with pytest.raises(LeaseError):
            manager.renew(lease)


# --------------------------------------------------------------------------- #
# Telemetry freshness (§15.2, §17.4)
# --------------------------------------------------------------------------- #
class TestTelemetryBuffer:
    def test_staleness_detected(self):
        buffer = TelemetryBuffer(stale_after_s=0.5)
        assert buffer.is_stale(now=0.0)                # empty buffer is stale
        sample = TelemetrySample(state=RobotState(timestamp=10.0))
        buffer.push(sample)
        assert not buffer.is_stale(now=10.2)
        assert buffer.is_stale(now=11.0)

    def test_future_dated_sample_is_stale(self):
        buffer = TelemetryBuffer(stale_after_s=0.5)
        buffer.push(TelemetrySample(state=RobotState(timestamp=10.3)))
        assert buffer.is_stale(now=10.2)


# --------------------------------------------------------------------------- #
# Extended belief state (§9.1) — backwards compatibility
# --------------------------------------------------------------------------- #
class TestExtendedBeliefState:
    def _belief(self, robot=None):
        return BeliefState(t=1.0, ee_pose=np.zeros(4),
                           ee_cov_diag=np.ones(4),
                           gripper=GripperState(), robot=robot)

    def test_legacy_payload_round_trips_without_robot(self):
        d = self._belief().to_dict()
        assert "robot" not in d
        again = BeliefState.from_dict(d)
        assert again.robot is None

    def test_extended_payload_round_trips(self):
        belief = self._belief(robot=RobotTelemetry(
            joint_names=["j1", "j2"], joint_positions=[0.1, -0.2],
            environment="hardware", measured=False,
            calibration_version=5, observation_age_s=0.1))
        d = belief.to_dict()
        assert d["robot"]["joint_names"] == ["j1", "j2"]
        again = BeliefState.from_dict(d)
        assert again.robot.environment == "hardware"
        assert again.robot.measured is False

    def test_legacy_dict_with_extra_robot_key_is_tolerant(self):
        # Old readers ignore the new key; new readers need it — both hold.
        d = self._belief(robot=RobotTelemetry(
            joint_names=["j1"], joint_positions=[0.5])).to_dict()
        assert BeliefState.from_dict(d).robot.joint_positions == [0.5]

    def test_copy_preserves_robot(self):
        belief = self._belief(robot=RobotTelemetry(
            joint_names=["j1"], joint_positions=[0.5]))
        copy = belief.copy()
        assert copy.robot is not None
        assert copy.robot.joint_positions == [0.5]
        copy.robot.joint_positions[0] = 9.9
        assert belief.robot.joint_positions == [0.5]   # deep copy
