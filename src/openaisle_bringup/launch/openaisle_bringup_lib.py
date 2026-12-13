"""Helpers shared by the OpenAisle launch files (installed next to them).

Everything a launch needs is derived from one generated run directory: the
resolved configuration, hardware profile, manifest and plan map.
"""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

import yaml

ADJACENT_LINKS = [
    ("base_link", "arm_riser"), ("arm_riser", "ur5_base_link_inertia"), ("base_link", "ur5_base_link_inertia"),
    ("ur5_base_link_inertia", "ur5_shoulder_link"), ("ur5_shoulder_link", "ur5_upper_arm_link"),
    ("ur5_upper_arm_link", "ur5_forearm_link"), ("ur5_forearm_link", "ur5_wrist_1_link"),
    ("ur5_wrist_1_link", "ur5_wrist_2_link"), ("ur5_wrist_2_link", "ur5_wrist_3_link"),
    ("ur5_wrist_3_link", "dual_tool_bracket"), ("ur5_wrist_3_link", "camera_link"), ("dual_tool_bracket", "camera_link"),
    ("dual_tool_bracket", "mechanical_tool"), ("dual_tool_bracket", "suction_tool"), ("mechanical_tool", "finger_left"),
    ("mechanical_tool", "finger_right"), ("finger_left", "finger_right"), ("suction_tool", "suction_cups"),
    ("base_link", "tote_link"), ("base_link", "lidar_link"), ("tote_link", "arm_riser"),
    *[("base_link", f"{wheel}_wheel") for wheel in ("front_left", "front_right", "rear_left", "rear_right")],
]


def ensure_run(config: Path, profile: str, run_dir: Path | None) -> Path:
    """Return a run directory for config+profile, generating it if needed.

    An existing directory is reused only if it was generated from the same
    resolved configuration; otherwise launching stops rather than silently
    mixing a new layout with an old world or database.
    """
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from openaisle_layout import generate, load_config  # noqa: PLC0415

    run_dir = run_dir or config.parent.parent / "generated" / profile
    loaded, _ = load_config(config, profile)
    manifest_path = run_dir / "manifest.json"
    if manifest_path.exists():
        existing = json.loads(manifest_path.read_text(encoding="utf-8"))
        if existing.get("config_sha256") != loaded.sha256:
            raise RuntimeError(
                f"{run_dir} was generated from a different configuration ({existing.get('config_sha256', '?')[:12]} vs "
                f"{loaded.sha256[:12]}). Pass run_dir:=<new directory> to generate a new run.")
        return run_dir
    generate(config, profile, run_dir)
    return run_dir


def init_database(run_dir: Path) -> None:
    subprocess.run([sys.executable, "-m", "openaisle_orchestrator", "init-db", "--run", str(run_dir)], check=True)


def load_run(run_dir: Path) -> tuple[dict, dict, dict]:
    manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
    resolved = yaml.safe_load((run_dir / "resolved.yaml").read_text(encoding="utf-8"))
    hardware = yaml.safe_load((run_dir / "hardware.yaml").read_text(encoding="utf-8"))
    return manifest, resolved, hardware


def srdf(robot_id: str, hardware: dict) -> str:
    p = f"{robot_id}/"
    arm = hardware["arm"]
    u = f"{p}{arm['link_prefix']}"
    joints = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")
    states = "".join(
        f'<group_state name="{name}" group="{arm["planning_group"]}">'
        + "".join(f'<joint name="{u}{joint}" value="{value}"/>' for joint, value in zip(joints, values))
        + "</group_state>" for name, values in (("stow", arm["stow_joint_positions"]),
                                                ("observe", arm["observe_joint_positions"])))
    disabled = "".join(f'<disable_collisions link1="{p}{a}" link2="{p}{b}" reason="Adjacent"/>' for a, b in ADJACENT_LINKS)
    return (f'<?xml version="1.0"?><robot name="goose_bot"><group name="{arm["planning_group"]}">'
            f'<chain base_link="{u}base_link" tip_link="{u}tool0"/></group>{states}'
            f'<virtual_joint name="{p}virtual_joint" type="planar" parent_frame="{p}odom" child_link="{p}base_footprint"/>'
            f'{disabled}</robot>')


def moveit_parameters(robot_id: str, hardware: dict, description: str, use_sim_time: bool) -> dict:
    arm = hardware["arm"]
    prefix = f"{robot_id}/{arm['link_prefix']}"
    joints = [f"{prefix}{name}" for name in ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                             "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")]
    limits = {name: {"has_velocity_limits": True, "max_velocity": v, "has_acceleration_limits": True,
                     "max_acceleration": 2.0} for name, v in zip(joints, arm["joint_limits"]["velocity_rps"])}
    return {
        "robot_description": description,
        "robot_description_semantic": srdf(robot_id, hardware),
        "robot_description_kinematics": {arm["planning_group"]: {
            "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
            "kinematics_solver_search_resolution": 0.005, "kinematics_solver_timeout": 0.05}},
        "robot_description_planning": {"joint_limits": limits},
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": {"planning_plugins": ["ompl_interface/OMPLPlanner"],
                 "request_adapters": ["default_planning_request_adapters/ResolveConstraintFrames",
                                      "default_planning_request_adapters/ValidateWorkspaceBounds",
                                      "default_planning_request_adapters/CheckStartStateBounds",
                                      "default_planning_request_adapters/CheckStartStateCollision"],
                 "response_adapters": ["default_planning_response_adapters/AddTimeOptimalParameterization",
                                       "default_planning_response_adapters/ValidateSolution"],
                 arm["planning_group"]: {"default_planner_config": "RRTConnectkConfigDefault",
                                         "planner_configs": ["RRTConnectkConfigDefault"]},
                 "planner_configs": {"RRTConnectkConfigDefault": {"type": "geometric::RRTConnect", "range": 0.0}}},
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {"controller_names": ["arm_controller"], "arm_controller": {
            "type": "FollowJointTrajectory", "action_ns": "follow_joint_trajectory", "default": True, "joints": joints}},
        "trajectory_execution": {"allowed_execution_duration_scaling": 1.5, "allowed_goal_duration_margin": 1.0},
        "publish_robot_description_semantic": True,
        "use_sim_time": use_sim_time,
    }


def nav2_parameters(robot_id: str, hardware: dict, use_sim_time: bool) -> dict:
    """Namespaced Nav2 parameters derived from the installed nav2_bringup defaults."""
    from ament_index_python.packages import get_package_share_directory  # noqa: PLC0415

    defaults = Path(get_package_share_directory("nav2_bringup")) / "params" / "nav2_params.yaml"
    params = yaml.safe_load(defaults.read_text(encoding="utf-8"))
    base = hardware["base"]
    half_l = base["length_m"] / 2 + base["footprint_margin_m"]
    half_w = base["width_m"] / 2 + base["footprint_margin_m"]
    footprint = f"[[{half_l}, {half_w}], [{half_l}, {-half_w}], [{-half_l}, {-half_w}], [{-half_l}, {half_w}]]"
    p = f"{robot_id}/"

    def patch(node: dict) -> None:
        if not isinstance(node, dict):
            return
        for key, value in list(node.items()):
            if key in ("robot_base_frame", "base_frame_id"):
                node[key] = f"{p}base_footprint"
            elif key in ("odom_frame_id", "odom_frame"):
                node[key] = f"{p}odom"
            elif key == "global_frame" and value == "odom":
                node[key] = f"{p}odom"
            elif key == "use_sim_time":
                node[key] = use_sim_time
            elif key in ("robot_radius",):
                node.pop(key)
                node["footprint"] = footprint
            elif key == "topic" and value == "/scan":
                node[key] = f"/{robot_id}/scan"
            elif key == "scan_topic":
                node[key] = f"/{robot_id}/scan"
            elif key == "odom_topic" and value in ("odom", "/odom"):
                node[key] = f"/{robot_id}/odom"
            elif key == "map_topic":
                node[key] = "/map"
            elif key == "yaml_filename":
                node.pop(key)
            else:
                patch(value)

    patch(params)
    for node in params.values():
        if isinstance(node, dict) and isinstance(node.get("ros__parameters"), dict):
            node["ros__parameters"]["use_sim_time"] = use_sim_time  # not every default node declares it
    amcl = params.get("amcl", {}).get("ros__parameters", {})
    amcl.update(tf_broadcast=True, global_frame_id="map", set_initial_pose=True, always_reset_initial_pose=False)
    return params


def write_yaml(path: Path, data) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return str(path)
