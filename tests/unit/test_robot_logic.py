"""Pure robot-side logic: grasp geometry, frontiers, battery model and generated robot config."""

from math import pi
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from openaisle_gazebo.battery_sim import BatteryModel, on_charger
from openaisle_gazebo.description import bridge_config, controllers
from openaisle_manipulation.grasp_planning import flange_from_tcp, frame, shelf_grasp, tote_place
from openaisle_navigation.frontiers import explored_area, frontier_clusters

ROOT = Path(__file__).resolve().parents[2]
HARDWARE = yaml.safe_load((ROOT / "config" / "robots" / "husky_ur5_dual_gripper.yaml").read_text())
sys.path.insert(0, str(ROOT / "src" / "openaisle_bringup" / "launch"))


def test_shelf_grasp_approaches_horizontally_through_the_opening():
    poses = shelf_grasp([0.7, 0.1, 0.5], [1.0, 0.0, 0.0], "MECHANICAL_GRIP", item_depth=0.066)
    grasp, pre, retreat = poses["grasp"], poses["pre_grasp"], poses["retreat"]
    assert np.allclose(grasp[:3, 2], [1, 0, 0])            # TCP z along the approach
    assert np.allclose(abs(grasp[:3, 1] @ [0, 1, 0]), 1)   # jaw travel across the slot width
    assert np.allclose(grasp[:3, 3], [0.733, 0.1, 0.5])    # closes around the item centre
    assert np.isclose(pre[0, 3], grasp[0, 3] - 0.12) and retreat[0, 3] < grasp[0, 3]
    suction = shelf_grasp([0.7, 0.1, 0.5], [1.0, 0.0, 0.0], "PNEUMATIC_SUCTION", item_depth=0.066)["grasp"]
    assert np.isclose(suction[0, 3], 0.704)                # cups touch the front face
    for pose in poses.values():
        assert np.allclose(pose[:3, :3] @ pose[:3, :3].T, np.eye(3))


def test_tote_release_points_down_and_clears_the_rim():
    poses = tote_place([-0.355, 0.13, 0.43], rim_height=0.62, release_above_rim=0.06, item_height=0.2)
    assert np.allclose(poses["release"][:3, 2], [0, 0, -1])
    assert poses["release"][2, 3] >= 0.68 - 1e-9 and poses["approach"][2, 3] > poses["release"][2, 3]


def test_flange_pose_inverts_the_tool_offset():
    tcp = frame([1, 0, 0], [0, 1, 0], [0.8, 0.0, 0.6])
    offset = frame([0, np.sin(0.61), np.cos(0.61)], [0, 1, 0], [0.0, 0.04, 0.2])
    assert np.allclose(flange_from_tcp(tcp, offset) @ offset, tcp)


def test_frontiers_follow_the_free_unknown_boundary_with_rotated_origin():
    grid = -np.ones((40, 60), dtype=np.int16)
    grid[:, :30] = 0           # explored left half
    grid[:, 28:30] = 100       # a wall except for a doorway
    grid[15:25, 28:30] = 0
    clusters = frontier_clusters(grid, 0.05, (1.0, 2.0, pi / 2), min_cells=4)
    assert len(clusters) == 1 and clusters[0]["cells"] == 10
    # Grid x = 29.5 cells, y = 20 cells; rotated 90 degrees about the origin.
    assert clusters[0]["x"] == pytest.approx(1.0 - 20 * 0.05, abs=0.03)
    assert clusters[0]["y"] == pytest.approx(2.0 + 29.5 * 0.05, abs=0.03)
    assert explored_area(grid, 0.05) == pytest.approx(40 * 30 * 0.0025)


def test_battery_model_drains_with_activity_and_charges_on_contacts():
    model = BatteryModel(960, 60, 180, 150, 480, initial_pct=50)
    idle = model.step(3600, 0.0, False, False)
    assert idle == pytest.approx(50 - 100 * 60 / 960)
    busy = BatteryModel(960, 60, 180, 150, 480, initial_pct=50).step(3600, 1.0, True, False)
    assert busy < idle
    assert BatteryModel(960, 60, 180, 150, 480, initial_pct=99).step(3600, 0, False, True) == 100.0
    assert on_charger(1.0, 1.1, {"x": 1.0, "y": 1.0}) and not on_charger(1.0, 1.5, {"x": 1.0, "y": 1.0})


def test_generated_robot_configuration_is_namespaced():
    from openaisle_bringup_lib import ADJACENT_LINKS, srdf

    ctrl = controllers(HARDWARE, "goose_bot_3")
    joints = ctrl["/goose_bot_3/arm_controller"]["ros__parameters"]["joints"]
    assert joints[0] == "goose_bot_3/ur5_shoulder_pan_joint" and len(joints) == 6
    topics = {entry["ros_topic_name"] for entry in bridge_config("goose_bot_3")}
    assert {"/goose_bot_3/scan", "/goose_bot_3/joint_states", "/tf"} <= topics
    root = ET.fromstring(srdf("goose_bot_3", HARDWARE))
    chain = root.find("group/chain")
    assert chain.attrib == {"base_link": "goose_bot_3/ur5_base_link", "tip_link": "goose_bot_3/ur5_tool0"}
    assert len(root.findall("disable_collisions")) == len(ADJACENT_LINKS)
    assert {state.attrib["name"] for state in root.findall("group_state")} == {"stow", "observe"}


def test_xacro_model_has_both_tools_tote_and_prefixed_frames():
    xacro = pytest.importorskip("xacro")
    from openaisle_gazebo.description import robot_description

    urdf = ET.fromstring(robot_description(str(ROOT / "config" / "robots" / "husky_ur5_dual_gripper.yaml"),
                                           "goose_bot_2", "/tmp/controllers.yaml"))
    links = {link.attrib["name"] for link in urdf.findall("link")}
    assert {"goose_bot_2/mechanical_tcp", "goose_bot_2/suction_tcp", "goose_bot_2/ur5_tool0",
            "goose_bot_2/crate_slot_a", "goose_bot_2/crate_slot_d", "goose_bot_2/camera_optical_frame"} <= links
    assert all(name.startswith("goose_bot_2/") for name in links)
    collisions = {link.attrib["name"] for link in urdf.findall("link") if link.find("collision") is not None}
    assert {"goose_bot_2/mechanical_tool", "goose_bot_2/suction_tool", "goose_bot_2/suction_cups"} <= collisions
    del xacro
