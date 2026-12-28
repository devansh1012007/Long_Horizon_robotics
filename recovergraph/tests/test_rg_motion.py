"""Unit tests for rg_motion and the kinematics layer (platform spec §4.4,
§7.2-7.4, §17.1: FK/IK round-trip, unreachable poses, joint-limit
violations, velocity limits, timing, empty/malformed trajectories)."""
import math

import numpy as np
import pytest
from rg_motion.grasp import GraspNotFeasible, generate_top_down_grasp
from rg_motion.planner import MotionPlanner, MotionPlanningError
from rg_motion.skills import DEFAULT_LIBRARY, SkillLibrary
from rg_motion.validation import validate_trajectory
from rg_robot.interfaces.robot_adapter import RobotCapabilities
from rg_robot.kinematics.collision import (
    inspect_scene_clearance,
    inspect_self_collision,
    sampled_trajectory_waypoints,
)
from rg_robot.kinematics.kinematics import Kinematics
from rg_robot.kinematics.urdf import UrdfError, build_chain, parse_urdf
from rg_robot.profiles.robot_profile import (
    GripperSpec,
    RobotProfile,
    WorkspaceSpec,
)
from rg_robot.trajectory import (
    JointLimits,
    JointTrajectory,
    ProfileError,
    TrajectoryError,
    TrapezoidProfile,
    plan_joint_trajectory,
)

TWO_LINK_URDF = """
<robot name="planar2r">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="tool"/>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="l1"/>
    <origin xyz="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.0" upper="3.0" effort="1" velocity="2.0"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="l1"/><child link="l2"/>
    <origin xyz="0.3 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-2.5" upper="2.5" effort="1" velocity="2.0"/>
  </joint>
  <joint name="wrist_fixed" type="fixed">
    <parent link="l2"/><child link="tool"/><origin xyz="0.3 0 0"/>
  </joint>
</robot>
"""



COLLISION_URDF = """
<robot name="collision-test">
  <link name="base">
    <collision name="base-sphere"><geometry>
      <sphere radius="0.05"/>
    </geometry></collision>
  </link>
  <link name="link1">
    <collision name="link1-box"><origin xyz="0 0 0.01"/>
      <geometry><box size="0.1 0.1 0.1"/></geometry></collision>
  </link>
  <link name="link2">
    <collision name="link2-cylinder"><geometry>
      <cylinder radius="0.05" length="0.2"/>
    </geometry></collision>
  </link>
  <link name="tool">
    <collision name="tool-sphere"><geometry>
      <sphere radius="0.05"/>
    </geometry></collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="link1"/>
    <limit lower="-3" upper="3" effort="1" velocity="2"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0.3 0 0"/>
    <limit lower="-3" upper="3" effort="1" velocity="2"/>
  </joint>
  <joint name="tool_fixed" type="fixed">
    <parent link="link2"/><child link="tool"/>
    <origin xyz="0.3 0 0"/>
  </joint>
</robot>
"""


def two_link() -> Kinematics:
    return Kinematics(build_chain(parse_urdf(TWO_LINK_URDF), "base", "tool"))


def planar_profile() -> RobotProfile:
    return RobotProfile.from_dict({
        "robot": {"id": "planar-001", "name": "Planar", "model": "2r",
                  "adapter": "kinematic_sim"},
        "version": 1,
        "kinematics": {"model_type": "none", "joint_order": ["j1", "j2"]},
        "actuators": [
            {"joint": "j1", "min_position": -3.0, "max_position": 3.0,
             "max_velocity": 2.0},
            {"joint": "j2", "min_position": -2.5, "max_position": 2.5,
             "max_velocity": 2.0}],
        "workspace": {"min": [-0.7, -0.7, -0.01],
                      "max": [0.7, 0.7, 0.01]},
        "safety": {"require_calibration": False, "require_camera": False},
    })


# --------------------------------------------------------------------------- #
# URDF ingestion + FK/IK (§4.4, §17.1)
# --------------------------------------------------------------------------- #
class TestKinematics:
    def test_fk_zero_pose(self):
        k = two_link()
        assert np.allclose(k.fk([0, 0])[:3, 3], [0.6, 0.0, 0.0])

    def test_fk_quarter_turn(self):
        k = two_link()
        assert np.allclose(k.fk([math.pi / 2, 0])[:3, 3],
                           [0.0, 0.6, 0.0], atol=1e-9)

    def test_ik_position_round_trip(self):
        k = two_link()
        target = [0.36, 0.36, 0.0]
        result = k.ik_position(target)
        assert result.success
        assert np.allclose(k.fk(result.q)[:3, 3], target, atol=1e-3)

    def test_ik_full_pose_round_trip(self):
        k = two_link()
        for q_true in ([0.3, 0.2], [-0.5, 0.8], [1.1, -1.4]):
            result = k.ik(k.fk(q_true))
            assert result.success, f"failed for {q_true}: {result.status}"
            assert np.allclose(result.q, q_true, atol=1e-2)

    def test_ik_unreachable_reports_status(self):
        k = two_link()                       # reach = 0.6 m
        result = k.ik_position([0.9, 0.0, 0.0])
        assert not result.success
        assert result.status in ("unreachable", "max_iterations")
        assert np.all(np.isfinite(result.q))  # §4.4: never NaN

    def test_ik_respects_joint_limits(self):
        k = Kinematics(build_chain(parse_urdf(TWO_LINK_URDF.replace(
            'lower="-3.0" upper="3.0"', 'lower="0.0" upper="0.4"')),
            "base", "tool"))
        result = k.ik_position([-0.4, 0.0, 0.0])   # needs negative theta
        assert not result.success or np.all(result.q >= -1e-9)
        assert np.all(result.q <= 0.4 + 1e-9)

    def test_malformed_urdf_rejected(self):
        with pytest.raises((UrdfError, ValueError)):
            parse_urdf("<robot><joint/></robot>")

    def test_urdf_collision_geometry_rejects_non_finite_origin(self):
        source = COLLISION_URDF.replace(
            '<origin xyz="0 0 0.01"/>',
            '<origin xyz="nan 0 0.01"/>',
        )
        with pytest.raises(UrdfError, match="non-finite"):
            parse_urdf(source)

    def test_urdf_collision_geometry_rejects_unknown_primitive(self):
        source = COLLISION_URDF.replace(
            '<sphere radius="0.05"/>',
            '<capsule radius="0.05" length="0.1"/>',
            1,
        )
        with pytest.raises(UrdfError, match="supported geometry primitive"):
            parse_urdf(source)

    def test_urdf_collision_geometry_rejects_non_positive_dimensions(self):
        source = COLLISION_URDF.replace(
            '<sphere radius="0.05"/>',
            '<sphere radius="0"/>',
            1,
        )
        with pytest.raises(UrdfError, match="finite and positive"):
            parse_urdf(source)

    def test_urdf_collision_geometry_rejects_duplicate_geometry_elements(self):
        source = COLLISION_URDF.replace(
            '    <collision name="base-sphere"><geometry>\n'
            '      <sphere radius="0.05"/>\n'
            '    </geometry></collision>',
            '    <collision name="base-sphere"><geometry>\n'
            '      <sphere radius="0.05"/>\n'
            '    </geometry><geometry><sphere radius="0.02"/>'
            '</geometry></collision>',
            1,
        )
        with pytest.raises(UrdfError, match="exactly one geometry"):
            parse_urdf(source)

    def test_urdf_collision_geometry_rejects_duplicate_origins(self):
        source = COLLISION_URDF.replace(
            '<collision name="base-sphere"><geometry>',
            '<collision name="base-sphere"><origin xyz="0 0 0"/>'
            '<origin xyz="0 0 0.1"/><geometry>',
            1,
        )
        with pytest.raises(UrdfError, match="multiple origin"):
            parse_urdf(source)

    def test_disconnected_chain_rejected(self):
        joints = parse_urdf(TWO_LINK_URDF)
        with pytest.raises(UrdfError):
            build_chain(joints, "base", "nonexistent_tool")

    def test_link_positions_cover_chain(self):
        k = two_link()
        links = k.link_positions([0.0, 0.0])
        assert set(links) == {"j1", "j2", "wrist_fixed"}

    def test_link_transforms_cover_base_and_child_links(self):
        k = two_link()
        transforms = k.link_transforms([0.0, 0.0])
        assert set(transforms) == {"base", "l1", "l2", "tool"}
        assert np.allclose(transforms["base"], np.eye(4))
        assert np.allclose(transforms["tool"][:3, 3], [0.6, 0.0, 0.0])

    def test_urdf_collision_primitives_are_parsed_with_conservative_bounds(self):
        chain = build_chain(parse_urdf(COLLISION_URDF), "base", "tool")
        assert set(chain.link_collisions) == {"base", "link1", "link2", "tool"}
        assert chain.link_collisions["base"][0].geometry_type == "sphere"
        assert chain.link_collisions["base"][0].bounding_radius == pytest.approx(0.05)
        assert chain.link_collisions["link1"][0].bounding_radius == pytest.approx(
            math.sqrt(3) * 0.05
        )
        assert chain.link_collisions["link2"][0].bounding_radius == pytest.approx(
            math.hypot(0.05, 0.1)
        )

    def test_scene_clearance_uses_link_volume_not_joint_origin(self):
        source = COLLISION_URDF.replace(
            '<collision name="base-sphere"><geometry>',
            '<collision name="base-sphere"><origin xyz="10 0 0"/><geometry>',
            1,
        )
        source = source.replace(
            '<parent link="base"/><child link="link1"/>',
            '<parent link="base"/><child link="link1"/>'
            '<origin xyz="0.3 0 0"/>',
            1,
        )
        source = source.replace(
            '<collision name="link1-box"><origin xyz="0 0 0.01"/>',
            '<collision name="link1-box"><origin xyz="-0.3 0 0"/>',
            1,
        )
        kinematics = Kinematics(
            build_chain(parse_urdf(source), "base", "tool")
        )
        result = inspect_scene_clearance(
            kinematics,
            [0.0, 0.0],
            [("crate", (0.0, 0.0, 0.0), 0.01)],
            margin_m=0.0,
        )
        assert result.model_complete
        assert result.collisions
        pair = result.collisions[0]
        assert pair.link_name == "link1"
        assert pair.geometry_name == "link1-box"
        assert pair.object_name == "crate"
        assert pair.separation_m == pytest.approx(0.0)

    def test_scene_clearance_rejects_invalid_obstacle_geometry(self):
        kinematics = Kinematics(
            build_chain(parse_urdf(COLLISION_URDF), "base", "tool")
        )
        with pytest.raises(ValueError, match="three finite values"):
            inspect_scene_clearance(
                kinematics,
                [0.0, 0.0],
                [("crate", (0.0, float("nan"), 0.0), 0.01)],
            )
        with pytest.raises(ValueError, match="non-negative"):
            inspect_scene_clearance(
                kinematics,
                [0.0, 0.0],
                [("crate", (0.0, 0.0, 0.0), -0.01)],
            )

    def test_non_adjacent_self_collision_is_reported(self):
        source = COLLISION_URDF.replace('radius="0.05"', 'radius="0.2"')
        chain = build_chain(parse_urdf(source), "base", "tool")
        result = inspect_self_collision(Kinematics(chain), [0.0, 0.0])
        assert result.model_complete
        assert result.collisions
        assert any(
            {pair.link_a, pair.link_b} == {"base", "link2"}
            for pair in result.collisions
        )

    def test_adjacent_links_are_excluded_from_self_collision(self):
        source = COLLISION_URDF.replace('radius="0.05"', 'radius="0.01"')
        chain = build_chain(parse_urdf(source), "base", "tool")
        result = inspect_self_collision(Kinematics(chain), [0.0, 0.0])
        assert result.model_complete
        assert not result.collisions

    def test_mesh_collision_is_marked_unsupported(self):
        source = COLLISION_URDF.replace(
            '<sphere radius="0.05"/>',
            '<mesh filename="package://arm/meshes/base.stl"/>',
            1,
        )
        chain = build_chain(parse_urdf(source), "base", "tool")
        result = inspect_self_collision(Kinematics(chain), [0.0, 0.0])
        assert not result.model_complete
        assert result.unsupported_geometries == ("base/base-sphere:mesh",)

    def test_incomplete_collision_geometry_is_reported(self):
        source = COLLISION_URDF.replace(
            '    <collision name="tool-sphere"><geometry>\n'
            '      <sphere radius="0.05"/>\n'
            '    </geometry></collision>\n',
            "",
        )
        result = inspect_self_collision(
            Kinematics(build_chain(parse_urdf(source), "base", "tool")),
            [0.0, 0.0],
        )
        assert not result.model_complete
        assert result.missing_links == ("tool",)

    def test_trajectory_collision_sampling_densifies_segments(self):
        trajectory = JointTrajectory(
            ["j1"], [0.0, 1.0], [[0.0], [1.0]]
        )
        samples = sampled_trajectory_waypoints(
            trajectory, max_interval_s=0.25
        )
        assert len(samples) == 5
        assert samples[0][0] == 0.0
        assert samples[-1][0] == 1.0
        assert samples[2][1][0] == pytest.approx(0.5)

    def test_trajectory_collision_sampling_is_bounded(self):
        trajectory = JointTrajectory(
            ["j1"], [0.0, 1.0], [[0.0], [1.0]]
        )
        with pytest.raises(ValueError, match="more than 3 samples"):
            sampled_trajectory_waypoints(
                trajectory, max_interval_s=0.1, max_samples=3
            )

    def test_condition_number_grows_near_singularity(self):
        k = two_link()
        assert k.condition_number([0.0, 0.0]) > \
            k.condition_number([0.5, 1.0])


# --------------------------------------------------------------------------- #
# Trapezoidal profiles + trajectories (§7.4, §17.1)
# --------------------------------------------------------------------------- #
class TestTrapezoid:
    def test_trapezoid_shape(self):
        p = TrapezoidProfile.plan(0.0, 1.0, vmax=1.0, amax=2.0)
        assert p.t_accel == pytest.approx(0.5)
        assert p.t_flat == pytest.approx(0.5)
        assert p.duration == pytest.approx(1.5)
        assert p.position(0.0) == 0.0
        assert p.position(p.duration) == pytest.approx(1.0)
        assert p.velocity(0.75) == pytest.approx(1.0)

    def test_triangular_short_move(self):
        p = TrapezoidProfile.plan(0.0, 0.1, vmax=1.0, amax=2.0)
        assert p.t_flat == 0.0                       # never reaches vmax
        assert p.v_peak < 1.0
        assert p.position(p.duration) == pytest.approx(0.1)

    def test_invalid_limits_rejected(self):
        with pytest.raises(ProfileError):
            TrapezoidProfile.plan(0.0, 1.0, vmax=0.0, amax=1.0)

    def test_stretch_slows_but_preserves_endpoints(self):
        p = TrapezoidProfile.plan(0.0, 1.0, vmax=1.0, amax=2.0)
        s = p.stretch(2.0)
        assert s.duration == pytest.approx(2 * p.duration)
        assert s.position(s.duration) == pytest.approx(1.0)
        assert s.v_peak <= p.v_peak + 1e-12


class TestJointTrajectory:
    def test_synchronized_trajectory_respects_limits(self):
        limits = JointLimits.from_lists([-3, -3], [3, 3], [1.0, 0.25],
                                        [4.0, 4.0])
        traj = plan_joint_trajectory([0, 0], [1.0, 0.1], limits, ["a", "b"])
        v = traj.max_velocity()
        assert v[0] <= 1.0 + 1e-6
        assert v[1] <= 0.25 + 1e-6
        assert traj.sample(1e9).tolist() == [1.0, 0.1]   # clamped

    def test_empty_and_malformed_rejected(self):
        with pytest.raises(TrajectoryError):
            JointTrajectory(["a"], [], [])
        with pytest.raises(TrajectoryError):
            JointTrajectory(["a"], [0.0], [[float("nan")]])

    def test_non_finite_targets_rejected(self):
        limits = JointLimits.from_lists([-1], [1], [1], [1])
        with pytest.raises(TrajectoryError):
            plan_joint_trajectory([0.0], [float("nan")], limits, ["a"])

    def test_limit_violating_target_rejected(self):
        limits = JointLimits.from_lists([-1], [1], [1], [1])
        with pytest.raises(TrajectoryError):
            plan_joint_trajectory([0.0], [2.0], limits, ["a"])


# --------------------------------------------------------------------------- #
# Motion planner + validation (§7.1, §7.4)
# --------------------------------------------------------------------------- #
class TestMotionPlanner:
    def test_joint_move_validates_clean(self):
        profile = planar_profile()
        planner = MotionPlanner(profile, kinematics=two_link())
        traj = planner.plan_joint_move(
            {"j1": 0.0, "j2": 0.0}, {"j1": 0.5, "j2": 0.2})
        assert traj.joint_names == ["j1", "j2"]
        assert not validate_trajectory(profile, traj, kinematics=two_link())

    def test_joint_limit_violation_detected(self):
        profile = planar_profile()
        planner = MotionPlanner(profile)
        with pytest.raises(TrajectoryError):
            planner.plan_joint_move(
                {"j1": 0.0, "j2": 0.0}, {"j1": 9.0, "j2": 0.0})

    def test_cartesian_move_requires_kinematics(self):
        planner = MotionPlanner(planar_profile())
        with pytest.raises(MotionPlanningError):
            planner.plan_cartesian_move({"j1": 0.0, "j2": 0.0}, [0.3, 0, 0])

    def test_cartesian_move_via_ik(self):
        profile = planar_profile()
        planner = MotionPlanner(profile, kinematics=two_link())
        traj = planner.plan_cartesian_move({"j1": 0.0, "j2": 0.0},
                                           [0.36, 0.36, 0.0])
        tcp = two_link().fk(traj.positions[-1])[:3, 3]
        assert np.allclose(tcp, [0.36, 0.36, 0.0], atol=2e-3)

    def test_unreachable_cartesian_is_planning_failure(self):
        profile = planar_profile()
        planner = MotionPlanner(profile, kinematics=two_link())
        with pytest.raises(MotionPlanningError) as e:
            planner.plan_cartesian_move({"j1": 0.0, "j2": 0.0},
                                         [0.9, 0.0, 0.0])
        assert e.value.ik is not None and not e.value.ik.success

    def test_mismatched_joint_map_rejected(self):
        planner = MotionPlanner(planar_profile())
        with pytest.raises(MotionPlanningError):
            planner.plan_joint_move({"j1": 0.0}, {"j1": 0.5, "j2": 0.0})


# --------------------------------------------------------------------------- #
# Skill library (§7.2)
# --------------------------------------------------------------------------- #
class TestSkillLibrary:
    def test_initial_skills_present(self):
        names = DEFAULT_LIBRARY.names()
        for expected in ("observe_workspace", "move_to_home", "pick_object",
                         "place_object", "retreat", "probe_object",
                         "recover_from_failed_grasp"):
            assert expected in names

    def test_capability_gate(self):
        caps = RobotCapabilities(device_id="sim", adapter="kinematic_sim",
                                 joint_control=True, gripper=False)
        assert "move_to_home" in DEFAULT_LIBRARY.executable_with(caps)
        assert "pick_object" not in DEFAULT_LIBRARY.executable_with(caps)

    def test_validate_call_rejects_missing_capability(self):
        caps = RobotCapabilities(device_id="sim", adapter="x",
                                 joint_control=True)
        with pytest.raises(ValueError):
            DEFAULT_LIBRARY.validate_call("pick_object", caps)
        skill = DEFAULT_LIBRARY.validate_call("move_to_home", caps)
        assert skill.name == "move_to_home"

    def test_validate_call_rejects_unknown_parameters(self):
        caps = RobotCapabilities(device_id="sim", adapter="x",
                                 joint_control=True)
        with pytest.raises(ValueError):
            DEFAULT_LIBRARY.validate_call(
                "move_to_joint_configuration", caps,
                parameters={"target": 1.0})          # not a declared param

    def test_custom_library(self):
        lib = SkillLibrary(skills=())
        assert lib.names() == []
        with pytest.raises(KeyError):
            lib.get("pick_object")


# --------------------------------------------------------------------------- #
# Grasp synthesis (§7.3)
# --------------------------------------------------------------------------- #
class TestGraspSynthesis:
    def test_top_down_candidate(self):
        gripper = GripperSpec(max_width=0.08)
        workspace = WorkspaceSpec(min=(-0.3, -0.3, 0.0),
                                  max=(0.3, 0.3, 0.4))
        grasp = generate_top_down_grasp(
            "red_cube", (0.1, -0.05, 0.0), (0, 0, 0.3),
            (0.04, 0.04, 0.04), gripper, workspace)
        assert grasp.approach_pose[2] > grasp.target_pose[2] > 0
        assert grasp.gripper_width <= 0.08
        assert grasp.confidence > 0

    def test_oversize_object_rejected(self):
        gripper = GripperSpec(max_width=0.05)
        workspace = WorkspaceSpec(min=(-1, -1, 0), max=(1, 1, 1))
        with pytest.raises(GraspNotFeasible):
            generate_top_down_grasp("big", (0, 0, 0), (0, 0, 0),
                                    (0.1, 0.1, 0.1), gripper, workspace)

    def test_out_of_workspace_rejected(self):
        gripper = GripperSpec(max_width=0.08)
        workspace = WorkspaceSpec(min=(-0.1, -0.1, 0.0),
                                  max=(0.1, 0.1, 0.1))
        with pytest.raises(GraspNotFeasible):
            generate_top_down_grasp("far", (0.5, 0.5, 0.0), (0, 0, 0),
                                    (0.03, 0.03, 0.03), gripper, workspace)
