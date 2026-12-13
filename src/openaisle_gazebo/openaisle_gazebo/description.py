"""Build per-robot descriptions and controller configuration from the hardware profile."""

from __future__ import annotations

from pathlib import Path

import yaml

PACKAGE_DIR = Path(__file__).resolve().parent


def xacro_path() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory  # noqa: PLC0415

        return Path(get_package_share_directory("openaisle_gazebo")) / "urdf" / "goose_bot.urdf.xacro"
    except Exception:  # noqa: BLE001 - fall back to the source tree
        return PACKAGE_DIR.parent / "urdf" / "goose_bot.urdf.xacro"


def robot_description(hardware_file: str, robot_id: str, controllers_file: str, *, sim: bool = True,
                      rates: dict | None = None) -> str:
    import xacro  # noqa: PLC0415

    rates = rates or {}
    document = xacro.process_file(str(xacro_path()), mappings={
        "hardware_file": str(Path(hardware_file).resolve()), "prefix": f"{robot_id}/", "namespace": robot_id,
        "sim": "true" if sim else "false", "controllers": str(controllers_file),
        "camera_hz": str(rates.get("camera", 10.0)), "lidar_hz": str(rates.get("lidar", 10.0)),
        "imu_hz": str(rates.get("imu", 100.0)), "mesh_dir": str(xacro_path().parent.parent / "meshes"),
    })
    return document.toxml()


def arm_joints(hardware: dict, robot_id: str) -> list[str]:
    prefix = f"{robot_id}/{hardware['arm']['link_prefix']}"
    return [f"{prefix}{name}" for name in ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint",
                                           "wrist_2_joint", "wrist_3_joint")]


def controllers(hardware: dict, robot_id: str, *, use_sim_time: bool = True) -> dict:
    """ros2_control controller_manager parameters for one namespaced robot."""
    fingers = [f"{robot_id}/finger_left_joint", f"{robot_id}/finger_right_joint"]
    return {
        f"/{robot_id}/controller_manager": {"ros__parameters": {
            "update_rate": 100, "use_sim_time": use_sim_time,
            "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"},
            "arm_controller": {"type": "joint_trajectory_controller/JointTrajectoryController"},
            "gripper_controller": {"type": "joint_trajectory_controller/JointTrajectoryController"},
        }},
        f"/{robot_id}/arm_controller": {"ros__parameters": {
            "joints": arm_joints(hardware, robot_id), "command_interfaces": ["position"],
            "state_interfaces": ["position", "velocity"], "allow_nonzero_velocity_at_trajectory_end": False,
            "constraints": {"goal_time": 1.0, "stopped_velocity_tolerance": 0.05}}},
        f"/{robot_id}/gripper_controller": {"ros__parameters": {
            "joints": fingers, "command_interfaces": ["position"], "state_interfaces": ["position", "velocity"],
            "allow_partial_joints_goal": False}},
    }


def write_controllers(hardware: dict, robot_id: str, path: Path, *, use_sim_time: bool = True) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(controllers(hardware, robot_id, use_sim_time=use_sim_time), sort_keys=False),
                    encoding="utf-8")
    return path


def bridge_config(robot_id: str) -> list[dict]:
    """ros_gz_bridge entries for one robot (topics are already namespaced in the model)."""
    ns = f"/{robot_id}"
    entries = [
        (f"{ns}/scan", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan", "GZ_TO_ROS"),
        (f"{ns}/imu", "sensor_msgs/msg/Imu", "gz.msgs.IMU", "GZ_TO_ROS"),
        (f"{ns}/odom", "nav_msgs/msg/Odometry", "gz.msgs.Odometry", "GZ_TO_ROS"),
        (f"{ns}/cmd_vel", "geometry_msgs/msg/Twist", "gz.msgs.Twist", "ROS_TO_GZ"),

        (f"{ns}/wrist_camera/image", "sensor_msgs/msg/Image", "gz.msgs.Image", "GZ_TO_ROS"),
        (f"{ns}/wrist_camera/depth_image", "sensor_msgs/msg/Image", "gz.msgs.Image", "GZ_TO_ROS"),
        (f"{ns}/wrist_camera/camera_info", "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo", "GZ_TO_ROS"),
        (f"{ns}/suction_contact", "ros_gz_interfaces/msg/Contacts", "gz.msgs.Contacts", "GZ_TO_ROS"),
        (f"{ns}/finger_left_contact", "ros_gz_interfaces/msg/Contacts", "gz.msgs.Contacts", "GZ_TO_ROS"),
        (f"{ns}/finger_right_contact", "ros_gz_interfaces/msg/Contacts", "gz.msgs.Contacts", "GZ_TO_ROS"),
    ]
    config = [{"ros_topic_name": ros, "gz_topic_name": ros, "ros_type_name": ros_type, "gz_type_name": gz_type,
               "direction": direction} for ros, ros_type, gz_type, direction in entries]
    # Wheel joint states join the arm states from joint_state_broadcaster on one topic.
    config.append({"ros_topic_name": f"{ns}/joint_states", "gz_topic_name": f"{ns}/wheel_joint_states",
                   "ros_type_name": "sensor_msgs/msg/JointState", "gz_type_name": "gz.msgs.Model",
                   "direction": "GZ_TO_ROS"})
    config.append({"ros_topic_name": "/tf", "gz_topic_name": f"{ns}/tf_odom", "ros_type_name": "tf2_msgs/msg/TFMessage",
                   "gz_type_name": "gz.msgs.Pose_V", "direction": "GZ_TO_ROS"})
    return config
