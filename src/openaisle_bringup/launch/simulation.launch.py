"""Launch an OpenAisle store from configuration.

    ros2 launch openaisle_bringup simulation.launch.py config:=config/openaisle.yaml profile:=small

The configuration and profile are resolved and validated; the run directory
(default generated/<profile>) is generated if it does not exist, reused if it
was generated from the same configuration, and refused otherwise. Then
Gazebo starts with the generated world and every GooseBot is spawned at its
dock with its own namespace, bridges, controllers, Nav2, MoveIt and nodes.

Arguments:
  config, profile, run_dir   configuration and run selection
  headless                   true runs gzserver without the GUI (default from simulation.gui)
  robots                     spawn only the first N robots (0 = all)
  map_source                 plan (map_server + AMCL on the generated plan map) or slam (slam_toolbox,
                             onboarding with robot 1 only)
  stack                      lite (default: one on-board process per robot) or full (Nav2 + MoveIt per robot)
  nav, moveit, autonomy      with stack:=full, toggle Nav2, MoveIt and the robot nodes for staged bring-up
  orchestrator, web, analytics  toggle the fleet-level processes
"""

from pathlib import Path
import os
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, str(Path(__file__).resolve().parent))
from openaisle_bringup_lib import ensure_run, init_database, load_run  # noqa: E402


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes")


def _venv_site_packages(config):
    """site-packages of the project's .venv (FastAPI, uvicorn), looked up next to the config and the cwd."""
    for root in (config.parent.parent, Path.cwd()):
        found = sorted((root / ".venv" / "lib").glob("python3*/site-packages"))
        if found:
            return str(found[-1])
    return None


def _setup(context):
    config = Path(LaunchConfiguration("config").perform(context)).resolve()
    profile = LaunchConfiguration("profile").perform(context)
    run_arg = LaunchConfiguration("run_dir").perform(context)
    run_dir = ensure_run(config, profile, Path(run_arg).resolve() if run_arg else None)
    init_database(run_dir)
    manifest, resolved, hardware = load_run(run_dir)
    sim = resolved["simulation"]
    headless_arg = LaunchConfiguration("headless").perform(context)
    headless = (not sim["gui"]) if headless_arg == "auto" else headless_arg.lower() == "true"
    use_sim_time = sim["use_sim_time"]
    robots = manifest["robots"]
    limit = int(LaunchConfiguration("robots").perform(context) or 0)
    if limit:
        robots = robots[:limit]
    map_source = LaunchConfiguration("map_source").perform(context)

    actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", f"{run_dir}:{os.environ.get('GZ_SIM_RESOURCE_PATH', '')}"),
        ExecuteProcess(cmd=["gz", "sim", "-r", *(["-s", "--headless-rendering"] if headless else []),
                            str(run_dir / "openaisle.sdf")], output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="clock_bridge", output="screen",
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]),
    ]
    if map_source == "plan":
        actions += [
            Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
                 parameters=[{"yaml_filename": str(run_dir / "plan_map.yaml"), "use_sim_time": use_sim_time,
                              "frame_id": "map"}]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="map_lifecycle", output="screen",
                 parameters=[{"autostart": True, "node_names": ["map_server"], "use_sim_time": use_sim_time}]),
        ]
    robot_launch = str(Path(__file__).resolve().parent / "robot.launch.py")
    for index, robot in enumerate(robots):
        include = IncludeLaunchDescription(PythonLaunchDescriptionSource(robot_launch), launch_arguments={
            "run_dir": str(run_dir), "robot_id": robot["id"], "map_source": map_source,
            "slam": "true" if map_source == "slam" and index == 0 else "false",
            "nav": LaunchConfiguration("nav"), "moveit": LaunchConfiguration("moveit"),
            "autonomy": LaunchConfiguration("autonomy"), "stack": LaunchConfiguration("stack")}.items())
        actions.append(TimerAction(period=4.0 + 3.0 * index, actions=[include]))  # stagger spawns
    params = {"run_dir": str(run_dir), "use_sim_time": use_sim_time}
    actions.append(Node(package="openaisle_gazebo", executable="sim_world", name="sim_world", output="screen",
                        parameters=[params]))
    if _flag(context, "orchestrator"):
        actions.append(Node(package="openaisle_orchestrator", executable="orchestrator_node", name="orchestrator",
                            output="screen", parameters=[params]))
    if _flag(context, "analytics") and resolved["analytics"]["enabled"]:
        actions.append(Node(package="openaisle_analytics", executable="collector_node", name="analytics_collector",
                            output="screen", parameters=[{**params, "map_source": "PLAN" if map_source == "plan" else "SLAM"}]))
    if map_source == "slam":
        actions.append(Node(package="openaisle_perception", executable="shelf_registrar", name="shelf_registrar",
                            output="screen", parameters=[{**params,
                                                          "min_observations": resolved["perception"]["min_marker_observations"],
                                                          "max_spread_m": resolved["perception"]["max_marker_position_spread_m"]}]))
    if _flag(context, "web") and resolved["web"]["enabled"]:
        site = _venv_site_packages(config)
        env = {"PYTHONPATH": os.pathsep.join(filter(None, [os.environ.get("PYTHONPATH"), site]))}
        actions.append(ExecuteProcess(cmd=[sys.executable, "-m", "openaisle_web", "--run", str(run_dir),
                                           "--config", str(config)], additional_env=env, output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="config/openaisle.yaml"),
        DeclareLaunchArgument("profile", default_value="default"),
        DeclareLaunchArgument("run_dir", default_value=""),
        DeclareLaunchArgument("headless", default_value="auto", choices=["auto", "true", "false"]),
        DeclareLaunchArgument("robots", default_value="0"),
        DeclareLaunchArgument("map_source", default_value="plan", choices=["plan", "slam"]),
        DeclareLaunchArgument("nav", default_value="true"),
        DeclareLaunchArgument("moveit", default_value="true"),
        DeclareLaunchArgument("autonomy", default_value="true"),
        DeclareLaunchArgument("stack", default_value="lite", choices=["lite", "full"]),
        DeclareLaunchArgument("orchestrator", default_value="true"),
        DeclareLaunchArgument("analytics", default_value="true"),
        DeclareLaunchArgument("web", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
