"""Spawn and bring up one GooseBot in its own namespace.

Started by simulation.launch.py once per robot. Frames are prefixed with
"<robot_id>/" and share the global map frame; topics, controllers, Nav2,
MoveIt and the OpenAisle nodes live under /<robot_id>.
"""

from pathlib import Path
import sys
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, str(Path(__file__).resolve().parent))
from openaisle_bringup_lib import load_run, moveit_parameters, nav2_parameters, write_yaml  # noqa: E402


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes")


def _robot(context):
    from openaisle_gazebo.description import bridge_config, robot_description, write_controllers

    run_dir = Path(LaunchConfiguration("run_dir").perform(context))
    robot_id = LaunchConfiguration("robot_id").perform(context)
    manifest, resolved, hardware = load_run(run_dir)
    robot = next(r for r in manifest["robots"] if r["id"] == robot_id)
    sim = resolved["simulation"]
    use_sim_time = sim["use_sim_time"]
    work = Path(tempfile.mkdtemp(prefix=f"openaisle-{robot_id}-"))
    controllers = write_controllers(hardware, robot_id, work / "controllers.yaml", use_sim_time=use_sim_time)
    description = robot_description(str(run_dir / "hardware.yaml"), robot_id, str(controllers),
                                    rates=sim["sensor_rates_hz"])
    spawn = robot["spawn_pose"]
    ns = robot_id
    common = {"use_sim_time": use_sim_time, "robot_id": robot_id, "run_dir": str(run_dir)}

    actions = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=ns, output="screen",
             parameters=[{"robot_description": description, "use_sim_time": use_sim_time}],
             remappings=[("/tf", "/tf"), ("/tf_static", "/tf_static")]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-name", robot_id, "-topic", f"/{ns}/robot_description", "-x", str(spawn["x"]),
                        "-y", str(spawn["y"]), "-z", "0.02", "-Y", str(spawn["yaw"])]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="bridge", namespace=ns, output="screen",
             parameters=[{"config_file": write_yaml(work / "bridge.yaml", bridge_config(robot_id)),
                          "use_sim_time": use_sim_time}]),
    ]
    # One spawner per robot with generous timeouts: under a heavily loaded simulation the
    # default 5 s switch timeout fails intermittently.
    spawner = Node(package="controller_manager", executable="spawner", namespace=ns, output="screen",
                   arguments=["joint_state_broadcaster", "arm_controller", "gripper_controller",
                              "--controller-manager", f"/{ns}/controller_manager",
                              "--controller-manager-timeout", "180", "--switch-timeout", "120",
                              "--service-call-timeout", "120"])
    actions.append(TimerAction(period=6.0, actions=[spawner]))

    if LaunchConfiguration("stack").perform(context) == "lite":
        # One on-board process per robot: localisation, corridor following, IK arm motion, perception.
        actions.append(TimerAction(period=8.0, actions=[Node(
            package="openaisle_robot", executable="goose_bot_node", name="goose_bot", namespace=ns, output="screen",
            parameters=[{**common, "sim": True}])]))
        return actions

    if LaunchConfiguration("map_source").perform(context) == "plan":
        nav_params = nav2_parameters(robot_id, hardware, use_sim_time)
        amcl = nav_params.setdefault("amcl", {}).setdefault("ros__parameters", {})
        amcl["initial_pose"] = {"x": spawn["x"], "y": spawn["y"], "z": 0.0, "yaw": spawn["yaw"]}
        actions.append(Node(package="nav2_amcl", executable="amcl", name="amcl", namespace=ns, output="screen",
                            parameters=[write_yaml(work / "amcl.yaml", {"amcl": nav_params["amcl"]})],
                            remappings=[("map", "/map"), ("scan", f"/{ns}/scan")]))
        actions.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="localization_lifecycle",
                            namespace=ns, parameters=[{"autostart": True, "node_names": ["amcl"],
                                                       "use_sim_time": use_sim_time}]))
    else:
        nav_params = nav2_parameters(robot_id, hardware, use_sim_time)
    if _flag(context, "slam"):
        actions.append(Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
                            namespace=ns, output="screen", remappings=[("/map", "/map"), ("map", "/map")],
                            parameters=[{"use_sim_time": use_sim_time, "odom_frame": f"{robot_id}/odom",
                                         "base_frame": f"{robot_id}/base_footprint", "map_frame": "map",
                                         "scan_topic": f"/{ns}/scan", "resolution": 0.05, "mode": "mapping"}]))

    if _flag(context, "nav"):
        from ament_index_python.packages import get_package_share_directory

        nav_launch = Path(get_package_share_directory("nav2_bringup")) / "launch" / "navigation_launch.py"
        actions.append(TimerAction(period=8.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav_launch)), launch_arguments={
                "namespace": ns, "use_sim_time": str(use_sim_time).lower(), "autostart": "true",
                "params_file": write_yaml(work / "nav2.yaml", nav_params), "use_composition": "False"}.items())]))

    if _flag(context, "moveit"):
        actions.append(TimerAction(period=10.0, actions=[Node(
            package="moveit_ros_move_group", executable="move_group", namespace=ns, output="screen",
            parameters=[moveit_parameters(robot_id, hardware, description, use_sim_time)])]))

    if _flag(context, "autonomy"):
        nodes = [("openaisle_perception", "slot_observer", {}), ("openaisle_manipulation", "manipulation_server", {}),
                 ("openaisle_navigation", "robot_status", {}), ("openaisle_navigation", "dock_server", {}),
                 ("openaisle_navigation", "frontier_explorer", {}), ("openaisle_gazebo", "battery_sim", {}),
                 ("openaisle_gazebo", "grasp_gate", {})]
        actions.append(TimerAction(period=12.0, actions=[
            Node(package=package, executable=executable, name=executable if executable != "grasp_gate" else "grasp_gate",
                 namespace=ns, output="screen", parameters=[{**common, **extra}])
            for package, executable, extra in nodes]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("run_dir"),
        DeclareLaunchArgument("robot_id"),
        DeclareLaunchArgument("map_source", default_value="plan"),
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument("nav", default_value="true"),
        DeclareLaunchArgument("moveit", default_value="true"),
        DeclareLaunchArgument("autonomy", default_value="true"),
        DeclareLaunchArgument("stack", default_value="lite", choices=["lite", "full"]),
        OpaqueFunction(function=_robot),
    ])
