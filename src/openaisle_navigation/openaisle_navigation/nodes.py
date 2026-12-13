"""Per-robot navigation-side nodes.

robot_status        Publishes RobotStatus heartbeats: map-frame pose from TF
                    (with the time it was valid), Nav2 and manipulation
                    readiness from their action servers, battery from
                    sensor_msgs/BatteryState and the active tool.
dock_server         Dock action: Nav2 to the dock approach pose, then a slow
                    straight drive onto the charger until charging is
                    reported (or a distance limit). Undock reverses it.
frontier_explorer   ExploreStore action: repeatedly sends Nav2 to the largest
                    reachable frontier of the SLAM map until none remain or
                    time runs out; reports unreachable frontiers.
"""

from __future__ import annotations

import json
import math
import threading
import time

import numpy as np

from .frontiers import explored_area, frontier_clusters


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _pose_stamped(node, x, y, yaw, frame="map"):
    from geometry_msgs.msg import PoseStamped

    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x, pose.pose.position.y = float(x), float(y)
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


def robot_status_main() -> None:  # pragma: no cover - needs ROS 2
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.time import Time
    from nav2_msgs.action import NavigateThroughPoses
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import String
    import tf2_ros

    from openaisle_interfaces.action import PickItem
    from openaisle_interfaces.msg import RobotStatus

    class StatusNode(Node):
        def __init__(self):
            super().__init__("robot_status")
            self.robot = self.declare_parameter("robot_id", "goose_bot_1").value
            self.rate = self.declare_parameter("rate_hz", 2.0).value
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self.nav = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
            self.manip = ActionClient(self, PickItem, "pick_item")
            self.battery: BatteryState | None = None
            self.tool = ""
            self.create_subscription(BatteryState, "battery_state", lambda m: setattr(self, "battery", m), 10)
            self.create_subscription(String, "manipulation/active_tool", lambda m: setattr(self, "tool", m.data), 10)
            self.pub = self.create_publisher(RobotStatus, "status", 10)
            self.create_timer(1.0 / self.rate, self._tick)

        def _tick(self):
            msg = RobotStatus()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.robot_id = self.robot
            try:
                transform = self.tf_buffer.lookup_transform("map", f"{self.robot}/base_footprint", Time())
                t = transform.transform
                msg.pose.x, msg.pose.y, msg.pose.theta = t.translation.x, t.translation.y, _yaw(t.rotation)
                stamp = transform.header.stamp
                msg.pose_stamp = stamp.sec + stamp.nanosec * 1e-9
                now = self.get_clock().now().nanoseconds * 1e-9
                msg.localized = now - msg.pose_stamp < 2.0
            except tf2_ros.TransformException:
                msg.localized = False
            msg.nav_ready = self.nav.server_is_ready()
            msg.manip_ready = self.manip.server_is_ready()
            msg.active_tool = self.tool
            if self.battery is not None:
                msg.battery_pct = float(self.battery.percentage * 100.0)
                msg.battery_source = "SIMULATED_ESTIMATE" if self.battery.location == "SIMULATED_ESTIMATE" else "BMS"
                msg.charging = self.battery.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING
            else:
                msg.battery_pct = float("nan")
            self.pub.publish(msg)

    rclpy.init()
    node = StatusNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def dock_server_main() -> None:  # pragma: no cover - needs ROS 2
    import rclpy
    from rclpy.action import ActionClient, ActionServer
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from geometry_msgs.msg import Twist
    from nav2_msgs.action import NavigateToPose
    from sensor_msgs.msg import BatteryState
    import tf2_ros

    from openaisle_interfaces.action import Dock

    class DockServer(Node):
        def __init__(self):
            super().__init__("dock_server")
            self.robot = self.declare_parameter("robot_id", "goose_bot_1").value
            run_dir = self.declare_parameter("run_dir", "").value
            manifest = json.load(open(f"{run_dir}/manifest.json", encoding="utf-8"))
            self.stations = {s["id"]: s for s in manifest["stations"] if "dock_pose" in s}
            cb = ReentrantCallbackGroup()
            self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=cb)
            self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
            self.charging = False
            self.create_subscription(BatteryState, "battery_state", self._battery, 10, callback_group=cb)
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            ActionServer(self, Dock, "dock", self.execute, callback_group=cb)

        def _battery(self, msg):
            self.charging = msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING

        def _pose(self):
            t = self.tf_buffer.lookup_transform("map", f"{self.robot}/base_footprint", Time()).transform
            return t.translation.x, t.translation.y

        def _drive(self, speed, distance, stop_when_charging):
            start = self._pose()
            twist = Twist()
            twist.linear.x = speed
            deadline = time.monotonic() + abs(distance / speed) * 2 + 5
            while time.monotonic() < deadline:
                x, y = self._pose()
                if math.hypot(x - start[0], y - start[1]) >= abs(distance) or (stop_when_charging and self.charging):
                    break
                self.cmd.publish(twist)
                time.sleep(0.05)
            self.cmd.publish(Twist())

        def execute(self, goal_handle):
            request = goal_handle.request
            result = Dock.Result()
            station = self.stations.get(request.station)
            if station is None:
                result.failure_reason = f"unknown dock {request.station}"
                goal_handle.abort()
                return result
            approach, dock = station["approach_pose"], station["dock_pose"]
            distance = math.hypot(dock["x"] - approach["x"], dock["y"] - approach["y"])
            try:
                if request.undock:
                    self._drive(-0.15, distance, False)
                    result.success = True
                else:
                    if not self.nav.wait_for_server(timeout_sec=5.0):
                        result.failure_reason = "Nav2 unavailable"
                        goal_handle.succeed()
                        return result
                    goal = NavigateToPose.Goal(pose=_pose_stamped(self, approach["x"], approach["y"], approach["yaw"]))
                    handle = self.nav.send_goal_async(goal)
                    while not handle.done():
                        time.sleep(0.05)
                    outcome = handle.result().get_result_async()
                    while not outcome.done():
                        time.sleep(0.1)
                    if outcome.result().status != 4:  # GoalStatus.STATUS_SUCCEEDED
                        result.failure_reason = "could not reach the dock approach pose"
                        goal_handle.succeed()
                        return result
                    self._drive(0.12, distance + 0.05, True)
                    time.sleep(1.5)
                    result.charging = self.charging
                    result.success = self.charging
                    if not self.charging:
                        result.failure_reason = "no charging contact detected"
            except tf2_ros.TransformException as error:
                result.failure_reason = f"not localised: {error}"
            goal_handle.succeed()
            return result

    rclpy.init()
    node = DockServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def frontier_explorer_main() -> None:  # pragma: no cover - needs ROS 2
    import rclpy
    from rclpy.action import ActionClient, ActionServer
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid
    import tf2_ros

    from openaisle_interfaces.action import ExploreStore

    class Explorer(Node):
        def __init__(self):
            super().__init__("frontier_explorer")
            self.robot = self.declare_parameter("robot_id", "goose_bot_1").value
            self.map: OccupancyGrid | None = None
            self.lock = threading.Lock()
            cb = ReentrantCallbackGroup()
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, "/map", self._map, qos, callback_group=cb)
            self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=cb)
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            ActionServer(self, ExploreStore, "explore", self.execute, callback_group=cb)

        def _map(self, msg):
            with self.lock:
                self.map = msg

        def _grid(self):
            with self.lock:
                msg = self.map
            if msg is None:
                return None
            info = msg.info
            grid = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
            return grid, info.resolution, (info.origin.position.x, info.origin.position.y, _yaw(info.origin.orientation))

        def _navigate(self, x, y, timeout):
            goal = NavigateToPose.Goal(pose=_pose_stamped(self, x, y, 0.0))
            sent = self.nav.send_goal_async(goal)
            deadline = time.monotonic() + timeout
            while not sent.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if not sent.done() or not sent.result().accepted:
                return False
            outcome = sent.result().get_result_async()
            while not outcome.done() and time.monotonic() < deadline:
                time.sleep(0.2)
            if not outcome.done():
                sent.result().cancel_goal_async()
                return False
            return outcome.result().status == 4

        def execute(self, goal_handle):
            request = goal_handle.request
            result = ExploreStore.Result()
            deadline = time.monotonic() + (request.max_duration_s or 1800)
            min_cells = max(4, int((request.min_frontier_size_m or 0.4) / 0.05))
            failed: list[tuple[float, float]] = []
            if not self.nav.wait_for_server(timeout_sec=10.0):
                result.failure_reason = "Nav2 unavailable"
                goal_handle.succeed()
                return result
            while time.monotonic() < deadline:
                data = self._grid()
                if data is None:
                    time.sleep(1.0)
                    continue
                grid, resolution, origin = data
                clusters = [c for c in frontier_clusters(grid, resolution, origin, min_cells=min_cells)
                            if all(math.hypot(c["x"] - fx, c["y"] - fy) > 0.5 for fx, fy in failed)]
                feedback = ExploreStore.Feedback(explored_area_m2=explored_area(grid, resolution),
                                                 frontiers_remaining=len(clusters))
                goal_handle.publish_feedback(feedback)
                if not clusters:
                    break
                try:
                    t = self.tf_buffer.lookup_transform("map", f"{self.robot}/base_footprint", Time()).transform
                    here = (t.translation.x, t.translation.y)
                except tf2_ros.TransformException:
                    here = (0.0, 0.0)
                target = min(clusters, key=lambda c: math.hypot(c["x"] - here[0], c["y"] - here[1]) - 0.05 * c["cells"])
                if not self._navigate(target["x"], target["y"], 120.0):
                    failed.append((target["x"], target["y"]))
            data = self._grid()
            if data is not None:
                grid, resolution, origin = data
                remaining = frontier_clusters(grid, resolution, origin, min_cells=min_cells)
                result.explored_area_m2 = explored_area(grid, resolution)
                result.frontiers_remaining = len(remaining)
            result.unreachable_regions = [f"frontier near ({x:.2f}, {y:.2f})" for x, y in failed]
            if time.monotonic() >= deadline:
                result.failure_reason = "time limit reached"
            goal_handle.succeed()
            return result

    rclpy.init()
    node = Explorer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
