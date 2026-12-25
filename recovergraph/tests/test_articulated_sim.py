"""Milestone 1: profile-driven articulated MuJoCo model and animation tests."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from rg_robot.kinematics.kinematics import Kinematics
from rg_robot.kinematics.urdf import build_chain, load_chain, parse_urdf
from rg_robot.profiles.robot_profile import RobotProfile
from rgsim.articulated import (
    ArticulatedModelError,
    ArticulatedRobotWorld,
    generate_articulated_mjcf,
)


TWO_LINK_URDF = """\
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


def profile() -> RobotProfile:
    return RobotProfile.from_dict({
        "robot": {
            "id": "planar-001",
            "name": "Planar 2R",
            "adapter": "kinematic_sim",
        },
        "version": 1,
        "kinematics": {
            "model_type": "urdf",
            "model_path": "planar2r.urdf",
            "base_frame": "base",
            "tool_frame": "tool",
            "joint_order": ["j1", "j2"],
        },
        "actuators": [
            {
                "joint": "j1",
                "min_position": -3.0,
                "max_position": 3.0,
                "max_velocity": 2.0,
            },
            {
                "joint": "j2",
                "min_position": -2.5,
                "max_position": 2.5,
                "max_velocity": 2.0,
            },
        ],
        "workspace": {
            "min": [-0.7, -0.7, -0.01],
            "max": [0.7, 0.7, 0.01],
        },
        "safety": {
            "require_calibration": False,
            "require_camera": False,
        },
    })


@pytest.fixture
def model_files(tmp_path):
    urdf = tmp_path / "planar2r.urdf"
    urdf.write_text(TWO_LINK_URDF, encoding="utf-8")
    return urdf


def test_urdf_loader_accepts_path_objects_and_path_strings(model_files):
    from_path = load_chain(model_files, "base", "tool")
    from_string_path = load_chain(str(model_files), "base", "tool")
    assert from_path.joint_names == ["j1", "j2"]
    assert from_string_path.joint_names == ["j1", "j2"]


def test_generator_builds_articulated_joint_tree_and_profile_actuators(model_files):
    xml = generate_articulated_mjcf(profile(), model_files)
    root = ET.fromstring(xml)
    worldbody = root.find("worldbody")
    assert worldbody is not None
    joints = {
        el.attrib["name"]: el.attrib for el in worldbody.findall(".//joint")
    }
    actuators = {
        el.attrib["name"]: el.attrib for el in root.findall(".//position")
    }

    assert set(joints) == {"j1", "j2"}
    assert joints["j1"]["type"] == "hinge"
    assert joints["j2"]["range"] == "-2.5 2.5"
    assert set(actuators) == {"position_j1", "position_j2"}
    assert root.find(".//site[@name='tool_site']") is not None
    assert root.find(".//geom[@name='table']") is not None


def test_generator_rejects_joint_order_mismatch(model_files):
    data = profile().to_dict()
    data["kinematics"]["joint_order"] = ["j2", "j1"]
    with pytest.raises(ArticulatedModelError, match="joint_order"):
        generate_articulated_mjcf(RobotProfile.from_dict(data), model_files)


def test_generator_rejects_profile_limits_wider_than_urdf(model_files):
    data = profile().to_dict()
    data["actuators"][0]["min_position"] = -3.2
    with pytest.raises(ArticulatedModelError, match="exceed the URDF limits"):
        generate_articulated_mjcf(RobotProfile.from_dict(data), model_files)


def test_generator_rejects_missing_model(model_files):
    with pytest.raises(ArticulatedModelError, match="does not exist"):
        generate_articulated_mjcf(
            profile(), model_files.parent / "missing.urdf"
        )


def test_generator_rejects_zero_axis(model_files):
    bad = TWO_LINK_URDF.replace(
        'axis xyz="0 0 1"', 'axis xyz="0 0 0"', 1
    )
    model_files.write_text(bad, encoding="utf-8")
    with pytest.raises(ArticulatedModelError, match="zero-length axis"):
        generate_articulated_mjcf(profile(), model_files)


def test_articulated_world_matches_urdf_fk_and_emits_animation_frame(model_files):
    pytest.importorskip("mujoco")
    p = profile()
    world = ArticulatedRobotWorld(p, model_files, base_position=(0.0, 0.0, 0.0))
    q = {"j1": 0.3, "j2": 0.2}
    world.set_joint_positions(q)

    frame = world.frame()
    chain = build_chain(parse_urdf(TWO_LINK_URDF), "base", "tool")
    expected = Kinematics(chain).fk([q["j1"], q["j2"]])

    assert frame["environment"] == "mujoco_simulation"
    assert frame["joint_order"] == ["j1", "j2"]
    assert frame["joint_positions_rad"] == pytest.approx(q)
    assert np.asarray(frame["tool_pose_matrix"]) == pytest.approx(
        expected, abs=1e-6
    )
    assert set(frame["links"]) == {"base", "l1", "l2", "tool"}


def test_articulated_world_enforces_profile_joint_limits(model_files):
    pytest.importorskip("mujoco")
    world = ArticulatedRobotWorld(profile(), model_files)
    with pytest.raises(ValueError, match="outside"):
        world.set_joint_positions({"j1": 0.1, "j2": 2.6})


def test_articulated_world_runs_bounded_position_control(model_files):
    pytest.importorskip("mujoco")
    world = ArticulatedRobotWorld(profile(), model_files)
    target = {"j1": 0.2, "j2": -0.3}
    frame = world.move_to_joint_positions(target, duration_s=0.5)
    assert frame["simulation_time_s"] == pytest.approx(0.5, abs=0.01)
    assert all(
        np.isfinite(value)
        for value in frame["joint_positions_rad"].values()
    )
