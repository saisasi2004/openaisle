"""SIMULATION ONLY: battery state estimate for a GooseBot.

Integrates a power model (idle draw, drive power proportional to speed, arm
power while any arm joint moves) from the robot's own odometry and joint
states, and charges while the robot sits on its dock's charging contacts.
Contact with the charger is decided from the robot model's pose in Gazebo,
standing in for the physical charging contacts. The message is labelled as
an estimate (``location = SIMULATED_ESTIMATE``); physical robots must publish
their battery-management data instead.
"""

from __future__ import annotations

from math import hypot


class BatteryModel:
    def __init__(self, capacity_wh: float, idle_w: float, drive_w_per_mps: float, arm_active_w: float,
                 charge_w: float, initial_pct: float = 90.0):
        self.capacity_wh = capacity_wh
        self.idle_w, self.drive_w_per_mps, self.arm_w, self.charge_w = idle_w, drive_w_per_mps, arm_active_w, charge_w
        self.energy_wh = capacity_wh * initial_pct / 100.0

    @property
    def pct(self) -> float:
        return 100.0 * self.energy_wh / self.capacity_wh

    def step(self, dt: float, speed_mps: float, arm_moving: bool, charging: bool) -> float:
        power = self.idle_w + self.drive_w_per_mps * abs(speed_mps) + (self.arm_w if arm_moving else 0.0)
        if charging:
            power -= self.charge_w
        self.energy_wh = min(self.capacity_wh, max(0.0, self.energy_wh - power * dt / 3600.0))
        return self.pct


def on_charger(x: float, y: float, dock: dict, tolerance_m: float = 0.25) -> bool:
    return hypot(x - dock["x"], y - dock["y"]) <= tolerance_m


def main() -> None:  # pragma: no cover - needs ROS 2 and Gazebo
    import json
    import threading

    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, JointState
    import yaml

    class BatterySim(Node):
        def __init__(self):
            super().__init__("battery_sim")
            self.robot = self.declare_parameter("robot_id", "goose_bot_1").value
            run_dir = self.declare_parameter("run_dir", "").value
            hardware = yaml.safe_load(open(f"{run_dir}/hardware.yaml", encoding="utf-8"))["battery"]
            manifest = json.load(open(f"{run_dir}/manifest.json", encoding="utf-8"))
            robot = next(r for r in manifest["robots"] if r["id"] == self.robot)
            self.dock = next((s["dock_pose"] for s in manifest["stations"] if s["id"] == robot["home_station"]
                              and s["kind"] == "dock"), None)
            self.model = BatteryModel(hardware["capacity_wh"], hardware["idle_w"], hardware["drive_w_per_mps"],
                                      hardware["arm_active_w"], hardware["charge_w"],
                                      self.declare_parameter("initial_pct", 90.0).value)
            self.speed = 0.0
            self.arm_moving = False
            self.world_pose = None
            self.lock = threading.Lock()
            self.create_subscription(Odometry, "odom", self._odom, 10)
            self.create_subscription(JointState, "joint_states", self._joints, 10)
            self.pub = self.create_publisher(BatteryState, "battery_state", 10)
            self.last = self.get_clock().now()
            self.create_timer(1.0, self._tick)
            self._start_pose_listener(self.declare_parameter("world", "openaisle").value)

        def _start_pose_listener(self, world: str) -> None:
            from gz.msgs10.pose_v_pb2 import Pose_V
            from gz.transport13 import Node as GzNode

            self.gz = GzNode()

            def poses(msg):
                for pose in msg.pose:
                    if pose.name == self.robot:
                        with self.lock:
                            self.world_pose = (pose.position.x, pose.position.y)

            self.gz.subscribe(Pose_V, f"/world/{world}/pose/info", poses)

        def _odom(self, msg):
            self.speed = hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

        def _joints(self, msg):
            arm = [abs(v) for n, v in zip(msg.name, msg.velocity) if "ur5_" in n]
            self.arm_moving = bool(arm) and max(arm) > 0.02

        def _tick(self):
            now = self.get_clock().now()
            dt = (now - self.last).nanoseconds / 1e9
            self.last = now
            if dt <= 0:
                return
            with self.lock:
                pose = self.world_pose
            charging = bool(self.dock and pose and on_charger(pose[0], pose[1], self.dock))
            pct = self.model.step(dt, self.speed, self.arm_moving, charging)
            msg = BatteryState()
            msg.header.stamp = now.to_msg()
            msg.percentage = pct / 100.0
            msg.present = True
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging else \
                BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            msg.location = "SIMULATED_ESTIMATE"
            self.pub.publish(msg)

    rclpy.init()
    node = BatterySim()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
