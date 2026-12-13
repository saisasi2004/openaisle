"""One GooseBot's on-board stack in a single process (the lightweight default).

Four full Nav2 + MoveIt stacks do not fit the reference laptop, so each robot
runs this node instead. It serves the same action interfaces the orchestrator
uses:

  navigate_through_poses  corridor following (pure pursuit, lidar safety stop)
  pick_item / place_item  arm motion by IK along straight tool paths, wrist
                          camera perception, contact-gated grasps
  observe_slot            ArUco + RGB-D slot analysis
  dock / explore          docking; exploration needs map_source:=slam (Nav2)

and publishes map -> odom (wheel odometry + IMU heading), RobotStatus
heartbeats and a simulated battery estimate. Item poses come only from the
wrist camera. Slot and bin sizes come from the generated store plan, and the
robot's own localised pose places them relative to the base.
"""

from __future__ import annotations

import json
import math
import threading
import time

import numpy as np

from openaisle_manipulation.grasp_planning import TCP_LINKS, frame, shelf_grasp, top_down
from openaisle_perception.aruco import detect_markers, pose_matrix
from openaisle_perception.slot_analysis import SlotGeometry, analyse

from .kinematics import ArmKinematics
from .motion import (Follower, FollowerSettings, Lane, Localizer, Pose2D, ScanMatcher, corridor_clearance, keep_right,
                     lane_path,
                     scan_points, wrap)

# Husky A200 footprint in base_footprint (bumpers included) and the lidar returns to ignore as the robot itself.
FOOTPRINT = (-0.50, 0.50, -0.34, 0.34)
SELF_BOX = (-0.62, 0.40, -0.40, 0.40)  # the lidar sits at x = 0.42 and sees only what is behind it

STATION_MARKER_BELOW_SHELF = 0.055


def yaw_matrix(x: float, y: float, yaw: float, z: float = 0.0) -> np.ndarray:
    matrix = np.eye(4)
    c, s = math.cos(yaw), math.sin(yaw)
    matrix[:2, :2] = [[c, -s], [s, c]]
    matrix[:3, 3] = [x, y, z]
    return matrix


def marker_frame(origin, across, up) -> np.ndarray:
    """Slot frame in analyse()'s marker convention: x across, y up, z out of the volume."""
    x = np.asarray(across, float) / np.linalg.norm(across)
    y = np.asarray(up, float) / np.linalg.norm(up)
    matrix = np.eye(4)
    matrix[:3, 0], matrix[:3, 1], matrix[:3, 2], matrix[:3, 3] = x, y, np.cross(x, y), origin
    return matrix


def held_item_points(size, tool: str, front_grasp: bool) -> list[np.ndarray]:
    """Sample points of a held item's box (homogeneous, in the tool's TCP frame) for collision checks.

    A shelf grasp holds the item by its front face: TCP z points into the item (its depth), x is the item's
    height and y its width. A top-down grasp (tote, bin) holds it from above with z pointing down its height.
    The jaw's TCP sits at the item's centre, the suction cup on its surface.
    """
    sx, sy, sz = size
    if front_grasp:
        along, half_x, half_y = sx, sz / 2, sy / 2
    else:
        along, half_x, half_y = sz, max(sx, sy) / 2, max(sx, sy) / 2
    near, far = (-along / 2, along / 2) if tool == "MECHANICAL_GRIP" else (-0.01, along)
    return [np.array([x, y, z, 1.0]) for x in np.linspace(-half_x, half_x, 3) for y in np.linspace(-half_y, half_y, 3)
            for z in (near, (near + far) / 2, far)]


def segment_distance(point, a, b) -> float:
    ab = b - a
    t = float(np.clip(np.dot(point - a, ab) / max(1e-9, float(np.dot(ab, ab))), 0.0, 1.0))
    return float(np.linalg.norm(point - (a + t * ab)))


def standoff_lanes(manifest: dict) -> list[Lane]:
    """One lane per cubby standoff: the line beside its rack face, its aisle centre and the rack's extent."""
    aisles = {a["id"]: a for a in manifest["aisles"]}
    racks = {r["id"]: r for r in manifest["racks"]}
    lanes = {}
    for cubby in manifest["cubbies"]:
        pose = cubby["standoff_pose"]
        if cubby["standoff_node"] in lanes:
            continue
        axis = pose["yaw"]
        normal = np.array([math.cos(cubby["normal_yaw"]), math.sin(cubby["normal_yaw"])])
        aisle = aisles[cubby["aisle_id"]]["rect"]
        centre = normal * (np.array([aisle["cx"] - pose["x"], aisle["cy"] - pose["y"]]) @ normal)
        rack = racks[cubby["rack_id"]]["rect"]
        ends = [np.array([rack["cx"], rack["cy"]]) + sign * np.array([math.cos(axis), math.sin(axis)])
                * (rack["sy"] if abs(math.sin(axis)) > 0.5 else rack["sx"]) / 2 for sign in (-1, 1)]
        along = sorted((end[0] - pose["x"]) * math.cos(axis) + (end[1] - pose["y"]) * math.sin(axis) for end in ends)
        lanes[cubby["standoff_node"]] = Lane(pose["x"], pose["y"], axis, float(centre[0]), float(centre[1]),
                                             along[0], along[1])
    # Station approach poses (bins, dispatch counters) also sit beside furniture, parallel to a cross aisle:
    # reach them along the station row, merging gently from the cross aisle's travel line.
    travel = {cross["id"].split("_", 1)[1]: cross["travel_y_m"] for cross in manifest["cross_aisles"]}
    half_length = manifest["dimensions_m"]["width"] / 2
    for station in manifest["stations"]:
        for pose in [station.get("approach_pose")] + [b.get("approach_pose") for b in station.get("bins", [])]:
            if not pose or abs(math.sin(pose["yaw"])) > 0.1 or station["row"] not in travel:
                continue
            offset = travel[station["row"]] - pose["y"]
            along = sorted(math.cos(pose["yaw"]) * (end - pose["x"]) for end in (-half_length, half_length))
            lanes[f"station_{pose['x']}_{pose['y']}"] = Lane(pose["x"], pose["y"], pose["yaw"], 0.0, offset,
                                                             along[0], along[1], merge=max(2.0, 2.6 * abs(offset)))
    return list(lanes.values())


def main() -> None:  # pragma: no cover - needs ROS 2 and the simulator
    import rclpy
    from rclpy.action import ActionClient, ActionServer, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from builtin_interfaces.msg import Duration as DurationMsg
    from control_msgs.action import FollowJointTrajectory
    from cv_bridge import CvBridge
    from geometry_msgs.msg import TransformStamped, Twist
    from nav2_msgs.action import NavigateThroughPoses
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, CameraInfo, Image, Imu, JointState, LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from tf2_ros import TransformBroadcaster
    from trajectory_msgs.msg import JointTrajectoryPoint
    import cv2
    import yaml

    from openaisle_gazebo.battery_sim import BatteryModel
    from openaisle_gazebo.description import robot_description
    from openaisle_interfaces.action import Dock, ExploreStore, ObserveSlot, PickItem, PlaceItem
    from openaisle_interfaces.msg import ObjectDetection, RobotStatus
    from openaisle_interfaces.srv import ActivateLocation

    class GooseBot(Node):
        def __init__(self):
            super().__init__("goose_bot")
            self.robot = self.declare_parameter("robot_id", "goose_bot_1").value
            run_dir = self.declare_parameter("run_dir", "").value
            self.sim = self.declare_parameter("sim", True).value
            self.hw = yaml.safe_load(open(f"{run_dir}/hardware.yaml", encoding="utf-8"))
            self.manifest = json.load(open(f"{run_dir}/manifest.json", encoding="utf-8"))
            seed = json.load(open(f"{run_dir}/inventory_seed.json", encoding="utf-8"))
            self.locations = {loc["location_id"]: loc for loc in seed["locations"]}
            self.products = {p["sku_id"]: p for p in seed["products"]}
            self.cubbies = {c["id"]: c for c in self.manifest["cubbies"]}
            self.bins = {b["id"]: b for s in self.manifest["stations"] for b in s.get("bins", [])}
            self.docks = {s["id"]: s for s in self.manifest["stations"] if "dock_pose" in s}
            me = next(r for r in self.manifest["robots"] if r["id"] == self.robot)
            self.home = me["home_station"]
            spawn = me["spawn_pose"]
            self.p = f"{self.robot}/"
            urdf = robot_description(f"{run_dir}/hardware.yaml", self.robot, "/dev/null")
            self.kin = ArmKinematics(urdf, f"{self.p}base_footprint", f"{self.p}{self.hw['arm']['link_prefix']}tool0")
            self.tcp = {tool: self.kin.fixed_offset(f"{self.p}{link}") for tool, link in TCP_LINKS.items()}
            self.camera_offset = self.kin.fixed_offset(f"{self.p}camera_optical_frame")
            self.arm_joints = self.kin.joint_names
            self.fingers = [f"{self.p}finger_left_joint", f"{self.p}finger_right_joint"]
            aruco = self.manifest["aruco"]
            self.dictionary, self.marker_size = aruco["dictionary"], aruco["marker_size_m"]
            gaps = yaml.safe_load(open(f"{run_dir}/resolved.yaml", encoding="utf-8"))["catalog"]["facing_gap_m"]
            self.gaps = gaps
            battery = self.hw["battery"]
            self.battery = BatteryModel(battery["capacity_wh"], battery["idle_w"], battery["drive_w_per_mps"],
                                        battery["arm_active_w"], battery["charge_w"],
                                        self.declare_parameter("initial_battery_pct", 90.0).value)
            self.localizer = Localizer(Pose2D(spawn["x"], spawn["y"], spawn["yaw"]))
            self.lanes = standoff_lanes(self.manifest)
            self.racks = [rack["rect"] for rack in self.manifest["racks"]]
            self.travel_ys = [cross["travel_y_m"] for cross in self.manifest["cross_aisles"]]
            # Half the free band, less half a robot width, leaves room for an oncoming robot.
            band = min(cross["free_band_m"] for cross in self.manifest["cross_aisles"])
            self.cross_offset = max(0.0, min(0.45, band / 2 - FOOTPRINT[3] - 0.08))
            self.matcher = self._load_map(run_dir)
            lidar = self.hw["sensors"]["lidar"]
            self.lidar_mount = (lidar["xyz_m"][0], lidar["xyz_m"][1], 0.0)
            self.match_score = 0.0
            self.lock = threading.Lock()
            self.joints: dict[str, tuple[float, float]] = {}
            self.scan = None
            self.clearance = (float("inf"), float("inf"))  # (gap ahead of the bumper, closest return beside)
            self.imu_yaw = None
            self.frames = {"image": None, "depth": None, "info": None}
            self.held = ""
            # Geometry of the item in the tool, for collision checks while carrying it: (tool, points in the
            # tool frame). Set on a verified grasp, cleared on release.
            self.held_item = None
            # What this robot's tote compartments hold within the current task: {compartment: (task, fill, top)}.
            # A task starts with an empty tote (the previous one was handed over).
            self.tote_state: dict[str, tuple[str, float, float]] = {}
            self.follower: Follower | None = None
            self.follow_state = "idle"
            self.follow_check_clearance = True
            self.speed = 0.0
            self.arm_busy = False
            self.docked = True
            self.active_tool = ""
            self.bridge = CvBridge()
            cb = ReentrantCallbackGroup()
            self.create_subscription(Odometry, "odom", self._odom, 20, callback_group=cb)
            self.create_subscription(Imu, "imu", self._imu, 20, callback_group=cb)
            self.create_subscription(LaserScan, "scan", self._scan, 5, callback_group=cb)
            self.create_subscription(JointState, "joint_states", self._joint_states, 20, callback_group=cb)
            self.create_subscription(Image, "wrist_camera/image", lambda m: self._frame("image", m), 2, callback_group=cb)
            self.create_subscription(Image, "wrist_camera/depth_image", lambda m: self._frame("depth", m), 2,
                                     callback_group=cb)
            self.create_subscription(CameraInfo, "wrist_camera/camera_info", lambda m: self._frame("info", m), 2,
                                     callback_group=cb)
            self.create_subscription(String, "grasp_gate/attached", lambda m: setattr(self, "held", m.data), 5,
                                     callback_group=cb)
            self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
            self.status_pub = self.create_publisher(RobotStatus, "status", 10)
            self.battery_pub = self.create_publisher(BatteryState, "battery_state", 10)
            self.tf = TransformBroadcaster(self)
            self.arm = ActionClient(self, FollowJointTrajectory, "arm_controller/follow_joint_trajectory", callback_group=cb)
            self.gripper = ActionClient(self, FollowJointTrajectory, "gripper_controller/follow_joint_trajectory",
                                        callback_group=cb)
            self.activate = self.create_client(ActivateLocation, "/sim/activate_location", callback_group=cb)
            self.attach = {"PNEUMATIC_SUCTION": self.create_client(SetBool, "grasp_gate/suction/attach", callback_group=cb),
                           "MECHANICAL_GRIP": self.create_client(SetBool, "grasp_gate/mechanical/attach", callback_group=cb)}
            ActionServer(self, NavigateThroughPoses, "navigate_through_poses", self._navigate, callback_group=cb,
                         cancel_callback=lambda _: CancelResponse.ACCEPT)
            ActionServer(self, PickItem, "pick_item", self._pick, callback_group=cb)
            ActionServer(self, PlaceItem, "place_item", self._place, callback_group=cb)
            ActionServer(self, ObserveSlot, "observe_slot", self._observe_action, callback_group=cb)
            ActionServer(self, Dock, "dock", self._dock, callback_group=cb)
            ActionServer(self, ExploreStore, "explore", self._explore, callback_group=cb)
            self.create_timer(0.05, self._control, callback_group=cb)
            self.create_timer(0.5, self._status, callback_group=cb)
            self.create_timer(1.0, self._battery_tick, callback_group=cb)
            self.last_battery = self.now()
            self.get_logger().info(f"{self.robot} lite stack ready (arm joints {len(self.arm_joints)})")

        # ------------------------------------------------------------ timing
        def now(self) -> float:
            """Seconds on the ROS clock (simulation time); all timeouts use it, not wall time."""
            return self.get_clock().now().nanoseconds * 1e-9

        def sleep_sim(self, seconds: float) -> None:
            end = self.now() + seconds
            while self.now() < end:
                time.sleep(0.01)

        # ------------------------------------------------------------ sensing
        def _odom(self, msg):
            q = msg.pose.pose.orientation
            odom = Pose2D(msg.pose.pose.position.x, msg.pose.pose.position.y,
                          math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            with self.lock:
                pose = self.localizer.update(odom, self.imu_yaw,
                                             msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
                tf = self.localizer.map_to_odom()
            self.speed = msg.twist.twist.linear.x
            transform = TransformStamped()
            transform.header.stamp = msg.header.stamp
            transform.header.frame_id = "map"
            transform.child_frame_id = f"{self.p}odom"
            transform.transform.translation.x, transform.transform.translation.y = tf.x, tf.y
            transform.transform.rotation.z, transform.transform.rotation.w = math.sin(tf.yaw / 2), math.cos(tf.yaw / 2)
            self.tf.sendTransform(transform)
            del pose

        @staticmethod
        def _load_map(run_dir: str) -> ScanMatcher:
            meta = yaml.safe_load(open(f"{run_dir}/plan_map.yaml", encoding="utf-8"))
            image = cv2.imread(f"{run_dir}/{meta['image']}", cv2.IMREAD_GRAYSCALE)
            occupied = (image < 255 * (1 - meta["occupied_thresh"]))[::-1]  # row 0 at the map origin
            return ScanMatcher(occupied, meta["resolution"], (meta["origin"][0], meta["origin"][1]))

        def _scan(self, msg):
            self.scan = msg
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, self.lidar_mount,
                                 range_min=msg.range_min, range_max=msg.range_max, body=SELF_BOX)
            dense = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, self.lidar_mount,
                                range_min=msg.range_min, range_max=msg.range_max, stride=1, body=SELF_BOX)
            # Routes are planned around the mapped racks and stations, so returns from mapped structure only
            # trigger a last-resort stop; anything not on the map (robots, people, dropped items) gets the full
            # stop and slow-down margins.
            with self.lock:
                now_pose = Pose2D(self.localizer.pose.x, self.localizer.pose.y, self.localizer.pose.yaw)
            mapped = self.matcher.mapped(now_pose, dense)
            gap, beside = corridor_clearance(dense[~mapped], front=FOOTPRINT[1], half_width=FOOTPRINT[3] + 0.02,
                                             body=FOOTPRINT)
            structure_gap, _ = corridor_clearance(dense[mapped], front=FOOTPRINT[1], half_width=FOOTPRINT[3] + 0.02)
            if structure_gap < 0.06:
                gap = 0.0
            self.clearance = (gap, beside)
            with self.lock:
                guess = self.localizer.pose_at(stamp)
            if guess is None or len(points) < 40:
                return
            matched, score = self.matcher.match(guess, points)
            self.match_score = score
            jump = math.hypot(matched.x - guess.x, matched.y - guess.y)
            # Accept only scans that fit the map well and agree roughly with the prediction.
            if score > 0.6 and jump < 0.6 and abs(wrap(matched.yaw - guess.yaw)) < 0.2:
                with self.lock:
                    self.localizer.correct(stamp, matched, gain=0.5)

        def _imu(self, msg):
            q = msg.orientation
            self.imu_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        def _joint_states(self, msg):
            with self.lock:
                for index, name in enumerate(msg.name):
                    self.joints[name] = (msg.position[index], msg.effort[index] if index < len(msg.effort) else 0.0)

        def _frame(self, key, msg):
            with self.lock:
                self.frames[key] = msg

        def pose(self) -> Pose2D:
            with self.lock:
                return Pose2D(self.localizer.pose.x, self.localizer.pose.y, self.localizer.pose.yaw)

        def q(self) -> np.ndarray:
            with self.lock:
                return np.array([self.joints.get(name, (0.0, 0.0))[0] for name in self.arm_joints])

        def base_from_map(self) -> np.ndarray:
            pose = self.pose()
            return np.linalg.inv(yaw_matrix(pose.x, pose.y, pose.yaw))

        # ------------------------------------------------------------ driving
        def _control(self):
            follower = self.follower
            if follower is None:
                return
            # The follower applies clearance only when driving forwards.
            gap, beside = self.clearance
            v, w, state = follower.command(self.pose(), gap if self.follow_check_clearance else None, near=beside < 0.35)
            self.follow_state = state
            twist = Twist()
            twist.linear.x, twist.angular.z = float(v), float(w)
            self.cmd.publish(twist)
            if state == "done":
                self.follower = None

        def _drive(self, path, goal_yaw, *, goal_handle=None, check_clearance=True, timeout=240.0,
                   settings: FollowerSettings | None = None, reverse_points: int = 1) -> str:
            if not self._ensure_stowed():
                return "ARM_NOT_STOWED"
            self.follow_check_clearance = check_clearance
            self.follower = Follower(path, goal_yaw, settings or FollowerSettings(), reverse_points=reverse_points)
            started, blocked_since = self.now(), None
            while self.follower is not None:
                if goal_handle is not None and goal_handle.is_cancel_requested:
                    self.follower = None
                    self.cmd.publish(Twist())
                    return "CANCELLED"
                if self.follow_state == "blocked":
                    blocked_since = blocked_since or self.now()
                    if self.now() - blocked_since > 25.0:
                        self.follower = None
                        self.cmd.publish(Twist())
                        return "BLOCKED"
                else:
                    blocked_since = None
                if self.now() - started > timeout:
                    self.follower = None
                    self.cmd.publish(Twist())
                    return "TIMEOUT"
                time.sleep(0.05)
            self.cmd.publish(Twist())
            return "SUCCESS"

        def _navigate(self, goal_handle):
            poses = goal_handle.request.poses
            path = [(p.pose.position.x, p.pose.position.y) for p in poses]
            q = poses[-1].pose.orientation
            goal_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            near_dock = any(math.hypot(path[-1][0] - s["dock_pose"]["x"], path[-1][1] - s["dock_pose"]["y"]) < 0.3
                            for s in self.docks.values())
            self.docked = False
            start = self.pose()
            goal_lane = next((lane for lane in self.lanes
                              if math.hypot(lane.x - path[-1][0], lane.y - path[-1][1]) < 0.05), None)
            start_lane = min((lane for lane in self.lanes
                              if abs(lane.lateral((start.x, start.y))) < 0.15 and lane.inside((start.x, start.y), 0.1)
                              and abs(math.sin(start.yaw - lane.axis)) < 0.3),
                             key=lambda lane: abs(lane.along((start.x, start.y))), default=None)
            path, goal_yaw, reverse_points = lane_path(start, path, goal_yaw, start_lane=start_lane,
                                                       goal_lane=goal_lane)
            # Cross aisles carry two-way traffic: keep right of the travel line.
            path = keep_right(path, start, self.travel_ys, self.cross_offset)
            outcome = self._drive(path, goal_yaw, goal_handle=goal_handle, check_clearance=not near_dock,
                                  reverse_points=reverse_points)
            result = NavigateThroughPoses.Result()
            if outcome == "SUCCESS":
                goal_handle.succeed()
            elif outcome == "CANCELLED":
                goal_handle.canceled()
            else:
                self.get_logger().warn(f"navigation ended: {outcome}")
                goal_handle.abort()
            return result

        def _dock(self, goal_handle):
            request = goal_handle.request
            result = Dock.Result()
            station = self.docks.get(request.station or self.home)
            if station is None:
                result.failure_reason = "unknown dock"
                goal_handle.succeed()
                return result
            approach, dock = station["approach_pose"], station["dock_pose"]
            slow = FollowerSettings(max_speed=0.35, reverse_distance=2.0)
            if request.undock:
                outcome = self._drive([(approach["x"], approach["y"])], approach["yaw"], check_clearance=False,
                                      settings=slow)
                self.docked = False
                result.success = outcome == "SUCCESS"
            else:
                outcome = self._drive([(dock["x"], dock["y"])], dock["yaw"], check_clearance=False, settings=slow)
                pose = self.pose()
                self.docked = outcome == "SUCCESS" and math.hypot(pose.x - dock["x"], pose.y - dock["y"]) < 0.25
                result.success = result.charging = self.docked
                if not self.docked:
                    result.failure_reason = f"dock approach {outcome}"
            goal_handle.succeed()
            return result

        def _explore(self, goal_handle):
            result = ExploreStore.Result(failure_reason="exploration needs map_source:=slam with the Nav2 stack")
            goal_handle.succeed()
            return result

        # ---------------------------------------------------------------- arm
        def _call_action(self, client, goal, timeout=60.0):
            if not client.wait_for_server(timeout_sec=3.0):
                return None
            future = client.send_goal_async(goal)
            deadline = time.monotonic() + 5.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            handle = future.result() if future.done() else None
            if handle is None or not handle.accepted:
                return None
            result = handle.get_result_async()
            deadline = self.now() + timeout
            while not result.done() and self.now() < deadline:
                time.sleep(0.02)
            return result.result().result if result.done() else None

        def _run(self, waypoints, *, speed=1.0) -> bool:
            """Send joint waypoints to the arm controller and wait."""
            if not waypoints:
                return True
            if self.held:
                speed = min(speed, 0.9)  # a held item swings and can catch on the robot during fast moves
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = self.arm_joints
            previous, t = self.q(), 0.0
            for q in waypoints:
                t += max(0.08, float(np.max(np.abs(np.asarray(q) - previous))) / speed)
                previous = np.asarray(q)
                goal.trajectory.points.append(JointTrajectoryPoint(
                    positions=[float(v) for v in q],
                    time_from_start=DurationMsg(sec=int(t), nanosec=int((t % 1) * 1e9))))
            self.arm_busy = True
            try:
                result = self._call_action(self.arm, goal, timeout=t + 20.0)
            finally:
                self.arm_busy = False
            if result is None or result.error_code != 0:
                self.get_logger().warn(f"arm trajectory failed: {'no result' if result is None else result.error_string}")
                return False
            # The controller reports success at the trajectory's end time; a loaded wrist can lag behind it.
            # Keep waiting while the arm is still closing in (up to 4 s); stop early once it stalls.
            deadline, best, best_at = self.now() + 4.0, math.inf, self.now()
            while self.now() < deadline:
                remaining = float(np.max(np.abs(self.q() - previous)))
                if remaining < 0.08:  # a loaded wrist holds a few hundredths of a radian off its goal
                    break
                if remaining < best - 0.01:
                    best, best_at = remaining, self.now()
                elif self.now() - best_at > 0.5:
                    break
                time.sleep(0.02)
            error = np.abs(self.q() - previous)
            if np.max(error) >= 0.08:
                self.get_logger().warn(f"arm stopped short of its goal: {self.arm_joints[int(np.argmax(error))]} "
                                       f"off by {np.max(error):.3f} rad (goal {np.round(previous, 2)}, "
                                       f"at {np.round(self.q(), 2)}, {len(waypoints)} waypoints, {t:.1f} s)")
                return False
            return True

        def _self_collides(self, q, map_from_base=None) -> str:
            """Whether the wrist or tools would hit the robot itself (the UR5 base column, the deck or the tote)
            or, given the robot's pose, a mapped rack.

            Only joint-space moves need this; Cartesian tool paths move in short straight steps from poses
            that are already clear. Points are the wrist joints, the flange and both tool tips.
            """
            joints, flange = self.kin.joint_origins(q), self.kin.fk(q)
            wrists = [joints[3], joints[4], joints[5], (joints[3] + joints[4]) / 2, flange[:3, 3]]
            tips = [(flange @ offset)[:3, 3] for offset in self.tcp.values()]
            mx, my, mz = self.hw["arm"]["mount_xyz_m"]
            base = self.hw["base"]
            tote_x, tote_y, tote_z = self.hw["tote"]["mount_xyz_m"]
            tote_sx, tote_sy, tote_sz = self.hw["tote"]["outer_size_m"]
            # Clearance from the shoulder axis: UR5 base and shoulder (0.075 m radius, up to about 0.24 m above
            # the mount) plus the wrist link (0.045 m), the flange with the tool bracket, or a tool tip.
            radii = [0.13, 0.13, 0.15, 0.13, 0.15] + [0.12] * len(tips)
            for (x, y, z), radius in zip(wrists + tips, radii):
                if z < mz + 0.24 and math.hypot(x - mx, y - my) < radius:
                    return "wrist or tool at the UR5 base"
            for x, y, z in wrists + tips:
                in_tote = abs(x - tote_x) < tote_sx / 2 and abs(y - tote_y) < tote_sy / 2  # placing reaches in
                if z < base["height_m"] + 0.06 and abs(x) < base["length_m"] / 2 and abs(y) < base["width_m"] / 2 \
                        and not in_tote:
                    return "wrist or tool at the deck"
            for x, y, z in wrists:
                if z < tote_z + tote_sz + 0.03 and abs(x - tote_x) < tote_sx / 2 + 0.03 and \
                        abs(y - tote_y) < tote_sy / 2 + 0.03:
                    return "wrist in the tote"
            if self.held_item is not None:
                tool, item = self.held_item
                frame_of_item = flange @ self.tcp[tool]
                held = [(frame_of_item @ point)[:3] for point in item]
                # The item must clear the arm's own links (it is rigid with the tool, so wrist turns swing it
                # into the forearm), the UR5 base column and the deck.
                links = [(joints[1], joints[2], 0.065), (joints[2], joints[3], 0.055), (joints[3], joints[4], 0.05)]
                for point in held:
                    if any(segment_distance(point, a, b) < radius + 0.02 for a, b, radius in links):
                        return "held item against the arm"
                    x, y, z = point
                    if z < mz + 0.24 and math.hypot(x - mx, y - my) < 0.11:
                        return "held item at the UR5 base"
                    in_tote = abs(x - tote_x) < tote_sx / 2 and abs(y - tote_y) < tote_sy / 2  # placing is allowed
                    if z < base["height_m"] + 0.03 and abs(x) < base["length_m"] / 2 and abs(y) < base["width_m"] / 2 \
                            and not in_tote:
                        return "held item at the deck"
                tips = tips + held
            if map_from_base is not None:
                # Against the racks the whole arm counts: the elbow and forearm can swing into a shelf too.
                links = [joints[1] + (joints[2] - joints[1]) * t for t in (0.5, 1.0)] + \
                    [joints[2] + (joints[3] - joints[2]) * t for t in (0.33, 0.67)]
                for index, point in enumerate(wrists + tips + links):
                    x, y, z = (map_from_base @ np.append(point, 1.0))[:3]
                    for rack in self.racks:
                        if abs(x - rack["cx"]) < rack["sx"] / 2 + 0.04 and abs(y - rack["cy"]) < rack["sy"] / 2 + 0.04:
                            self.last_rack_hit = (index, round(float(x), 2), round(float(y), 2), round(float(z), 2),
                                                  rack["cx"], rack["cy"])
                            return "rack"
            return ""

        def _joint_path_blocked(self, start, goal, samples: int = 24) -> str:
            """What a straight joint-space move from ``start`` to ``goal`` would hit ("" if nothing)."""
            start, goal = np.asarray(start, float), np.asarray(goal, float)
            map_from_base = np.linalg.inv(self.base_from_map())
            # A contact present at the start (the tool still at the shelf face) may persist while the arm backs
            # away, for the first quarter of the move; after that it is a new collision like any other.
            already = self._self_collides(start, map_from_base)
            for t in np.linspace(0.0, 1.0, samples)[1:]:
                hit = self._self_collides(start + (goal - start) * t, map_from_base)
                if hit and not (hit == already and t <= 0.25):
                    return hit
            return ""

        def _joint_move(self, target) -> bool:
            target = np.asarray(target, float)
            here = self.q()
            blocked = self._joint_path_blocked(here, target)
            if not blocked:
                return self._run([target], speed=1.4)
            # A straight joint-space move would sweep the arm through the robot itself or a shelf (a turn of the
            # shoulder with the arm stretched out swings the forearm over the rack). Try routes through the
            # compact observe pose: on either side, or tucked at the current and goal shoulder angles so the turn
            # happens folded up.
            observe = np.array(self.hw["arm"]["observe_joint_positions"])
            mirrored = observe.copy()
            mirrored[0] -= math.pi

            def tucked(pan):
                pose = observe.copy()
                pose[0] = pan
                return pose

            routes = [[via, target] for via in sorted((observe, mirrored), key=lambda v: abs(wrap(v[0] - target[0])))]
            routes += [[tucked(here[0]), target], [tucked(here[0]), tucked(target[0]), target]]
            for route in routes:
                legs = zip([here] + route[:-1], route)
                if not any(self._joint_path_blocked(a, b) for a, b in legs):
                    return self._run(route, speed=1.4)
            if blocked == "rack":
                # Sweeping the arm through a shelf knocks its items over: refuse, and let the caller fail or retry.
                pose = self.pose()
                self.get_logger().warn(f"no joint motion clear of the racks from {np.round(here, 2)} to "
                                       f"{np.round(target, 2)} at ({pose.x:.2f}, {pose.y:.2f}, {pose.yaw:.2f}); "
                                       f"first hit (point, x, y, z, rack) {getattr(self, 'last_rack_hit', None)}; not moving")
                return False
            self.get_logger().warn(f"no joint motion clear of the robot body ({blocked}) from {np.round(here, 2)} to "
                                   f"{np.round(target, 2)}; moving directly")
            return self._run([target], speed=1.4)

        def _stowed(self) -> bool:
            return bool(np.max(np.abs(self.q() - np.array(self.hw["arm"]["stow_joint_positions"]))) < 0.08)

        def _ensure_stowed(self) -> bool:
            if self._stowed() or self._joint_move(self.hw["arm"]["stow_joint_positions"]):
                return True
            # Something blocked the direct move (a shelf edge, the tote): back off through the raised observe
            # pose on the arm's current side, then stow from there.
            observe = np.array(self.hw["arm"]["observe_joint_positions"])
            if abs(wrap(self.q()[0] - observe[0])) > math.pi / 2:
                observe[0] -= math.pi
            self.get_logger().warn("stow blocked; retrying through the observe pose")
            return self._joint_move(observe) and self._joint_move(self.hw["arm"]["stow_joint_positions"])

        def _view_blocked(self, q, target: np.ndarray) -> bool:
            """Whether the arm's own links sit between the wrist camera and ``target`` in the image."""
            camera = self.kin.fk(q) @ self.camera_offset
            to_camera = np.linalg.inv(camera)
            distance = float(np.linalg.norm(target - camera[:3, 3]))
            joints = self.kin.joint_origins(q)[:4]  # shoulder, elbow, wrist 1, wrist 2
            samples = [a + (b - a) * t for a, b in zip(joints, joints[1:]) for t in np.linspace(0.0, 1.0, 8)]
            half_width, half_height = math.tan(0.75), math.tan(0.75) * 240 / 424
            for point in samples:
                x, y, z = (to_camera @ np.append(point, 1.0))[:3]
                if 0.03 < z < distance and abs(x / z) < half_width + 0.15 and abs(y / z) < half_height + 0.15:
                    return True
            return False

        def _reach_view(self, flange_target: np.ndarray, target: np.ndarray) -> bool:
            """Move the camera to a viewpoint with an arm configuration that does not block its own view."""
            path = self.kin.cartesian_path(self.q(), flange_target)
            if path is not None and not self._view_blocked(path[-1], target):
                return self._run(path, speed=1.4)
            observe = np.array(self.hw["arm"]["observe_joint_positions"])
            mirrored = observe.copy()
            mirrored[0] -= math.pi
            for seed in (self.q(), observe, mirrored, *self._reach_seeds()):
                q = self.kin.solve(flange_target, seed)
                if q is not None and not self._view_blocked(q, target):
                    return self._joint_move(q)
            return False

        def _over_robot(self, q) -> bool:
            """Whether the arm's links (shoulder to wrist 2) stay above the robot's own footprint."""
            return all(-0.65 <= p[0] <= 0.60 and abs(p[1]) <= 0.42 for p in self.kin.joint_origins(q)[1:5])

        def _tote_plan(self, flange_target: np.ndarray):
            """Arm motion to a pose above the robot (the tote): (waypoints, wrist turn, what blocks it) or None.

            Candidates are the straight tool path and joint-space moves to IK solutions from several seeds; all
            must keep the arm over the robot. Of those, a path on which neither the arm nor a held item hits the
            robot, a rack or (for the item) the arm's own links is preferred, then the least wrist turn: a held
            item swung through a large wrist turn is what jams the arm.
            """
            here = self.q()
            candidates = []
            path = self.kin.cartesian_path(here, flange_target)
            if path is not None and all(self._over_robot(q) for q in path):
                candidates.append(path)
            for seed in self._tote_seeds(here):
                q = self.kin.solve(flange_target, seed)
                if q is not None and all(self._over_robot(here + (q - here) * t) for t in np.linspace(0.0, 1.0, 12)):
                    candidates.append([q])
            if not candidates:
                return None
            map_from_base = np.linalg.inv(self.base_from_map())

            # A contact the arm is already in at the start (the tool still beside the shelf face) is not one
            # this motion causes: ignore it, or every candidate would look blocked.
            already = self._self_collides(here, map_from_base)

            def clear(waypoints) -> str:
                """Empty if clear, else what the first colliding configuration hits (a contact present at the
                start is tolerated for the first quarter of the motion only)."""
                samples = [here + (waypoints[0] - here) * t for t in np.linspace(0.0, 1.0, 25)[1:]] \
                    if len(waypoints) == 1 else waypoints
                for index, q in enumerate(samples):
                    hit = self._self_collides(q, map_from_base)
                    if hit and not (hit == already and index < len(samples) / 4):
                        return hit
                return ""

            scored = [(clear(c), float(np.max(np.abs(c[-1][3:] - here[3:]))), c) for c in candidates]
            blocked, turn, waypoints = min(scored, key=lambda item: (bool(item[0]), item[1]))
            return waypoints, turn, blocked

        def _wrist_turn(self, flange_target: np.ndarray) -> float:
            """Cost of reaching ``flange_target`` over the robot: the wrist turn, much worse if not clear."""
            plan = self._tote_plan(flange_target)
            if plan is None:
                return math.inf
            return plan[1] + (100.0 if plan[2] else 0.0)

        @staticmethod
        def _reach_seeds():
            """IK starting points with the arm stretched out sideways, near most shelf poses. Only used to seed
            the solver: the arm never moves to them (the tools would be inside the shelf)."""
            out = np.array([1.5708, -1.20, 1.60, -0.40, 1.5708, 0.0])
            mirrored = out.copy()
            mirrored[0] -= math.pi
            return [out, mirrored]

        def _tote_seeds(self, here):
            observe = np.array(self.hw["arm"]["observe_joint_positions"])
            mirrored = observe.copy()
            mirrored[0] -= math.pi
            return [here, np.array(self.hw["arm"]["stow_joint_positions"]), observe, mirrored]

        def _move_over_robot(self, flange_target: np.ndarray) -> bool:
            """Move to a pose above the robot (the tote) without swinging the arm out over the aisle or a rack."""
            plan = self._tote_plan(flange_target)
            if plan is not None and plan[2] == "rack":
                # Every route swings something through a shelf: first back the tool straight away from the
                # shelf and up, then plan again from there.
                here = self.kin.fk(self.q())
                backed = here.copy()
                backed[1, 3] -= math.copysign(0.10, here[1, 3])
                backed[2, 3] += 0.10
                path = self.kin.cartesian_path(self.q(), backed)
                if path is not None and self._run(path, speed=0.8):
                    plan = self._tote_plan(flange_target)
                if plan is not None and plan[2] == "rack":
                    self.get_logger().warn("every tote motion would sweep through a shelf; not moving")
                    return False
            if plan is None:
                self.get_logger().warn("no tote motion that keeps the arm over the robot")
                return False
            waypoints, turn, blocked = plan
            if blocked:
                self.get_logger().warn(f"no tote motion clear of the robot{' and the held item' if self.held_item else ''} "
                                       f"({blocked}); taking the smallest wrist turn ({turn:.2f} rad)")
            return self._run(waypoints, speed=1.4)

        def _move_tool(self, flange_target: np.ndarray, *, allow_joint_fallback=False) -> bool:
            path = self.kin.cartesian_path(self.q(), flange_target)
            if path is not None:
                return self._run(path, speed=0.8)
            if allow_joint_fallback:
                # The shelf may be on either side (the robot can arrive facing either way along the aisle).
                observe = np.array(self.hw["arm"]["observe_joint_positions"])
                mirrored = observe.copy()
                mirrored[0] -= math.pi
                q = self.kin.solve_many(flange_target, [self.q(), observe, mirrored, *self._reach_seeds()])
                return q is not None and self._joint_move(q)
            return False

        def _flange_for(self, tcp_pose: np.ndarray, tool: str) -> np.ndarray:
            return tcp_pose @ np.linalg.inv(self.tcp[tool])

        def _jaw(self, closure_each: float) -> None:
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = self.fingers
            goal.trajectory.points.append(JointTrajectoryPoint(positions=[closure_each, closure_each],
                                                               time_from_start=DurationMsg(nanosec=600_000_000)))
            self._call_action(self.gripper, goal, timeout=6.0)

        def _set_attach(self, tool: str, on: bool) -> tuple[bool, str]:
            client = self.attach[tool]
            if not client.wait_for_service(timeout_sec=2.0):
                return False, "grasp attachment service unavailable"
            future = client.call_async(SetBool.Request(data=on))
            deadline = time.monotonic() + 5.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            response = future.result() if future.done() else None
            return (bool(response and response.success), response.message if response else "no response")

        def _activate(self, location_id: str) -> None:
            if not self.sim or not self.activate.wait_for_service(timeout_sec=2.0):
                return
            future = self.activate.call_async(ActivateLocation.Request(location_id=location_id))
            deadline = time.monotonic() + 60.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            response = future.result() if future.done() else None
            if response is None or not response.success:
                self.get_logger().warn(f"item physics for {location_id} not enabled: "
                                       f"{response.message if response else 'no response'}")
            self.sleep_sim(0.3)  # let woken items settle before touching them

        # --------------------------------------------------------- perception
        def _capture(self, count=3, timeout=4.0):
            frames, last = [], None
            deadline = self.now() + timeout
            while len(frames) < count and self.now() < deadline:
                with self.lock:
                    image, depth, info = self.frames["image"], self.frames["depth"], self.frames["info"]
                if image is not None and depth is not None and info is not None and image.header.stamp != last:
                    last = image.header.stamp
                    frames.append((image, depth, info))
                time.sleep(0.05)
            return frames

        def _tote_fill(self, compartment: str) -> tuple[float, float] | None:
            """(fraction of a tote compartment's floor covered by something at least 2.5 cm tall, height of the
            contents' top) from the depth camera, or None if the compartment could not be seen."""
            spec = self.hw["tote"]["slots"][compartment]
            floor = np.array(spec["xyz_m"])
            sx, sy, _ = spec["size_m"]
            eye = floor + np.array([0.0, 0.0, 0.45])
            # The measurement uses the camera's actual pose, so a view the arm reached only approximately still
            # counts; a view without enough of the compartment in it is rejected below.
            self._reach_view(self._look_at(eye, floor), floor)
            self.sleep_sim(0.6)  # let the arm settle so every frame is taken from the same viewpoint
            frames = self._capture(count=3)
            if not frames:
                return None
            camera = self._camera_pose()
            # The tools hang below the camera and are partly in view: drop returns near the tool bodies.
            flange = self.kin.fk(self.q())
            tool_lines = [(flange[:3, 3], (flange @ offset)[:3, 3]) for offset in self.tcp.values()]
            fractions, tops = [], []
            for _, depth_msg, info in frames:
                depth = self.bridge.imgmsg_to_cv2(depth_msg, "32FC1")[::3, ::3]
                K = np.array(info.k).reshape(3, 3)
                v, u = np.mgrid[0:depth.shape[0], 0:depth.shape[1]] * 3
                z = depth.ravel()
                ok = np.isfinite(z) & (z > 0.05)
                points = np.stack([(u.ravel()[ok] - K[0, 2]) * z[ok] / K[0, 0],
                                   (v.ravel()[ok] - K[1, 2]) * z[ok] / K[1, 1], z[ok], np.ones(int(ok.sum()))])
                base = (camera @ points)[:3]
                tool = np.zeros(base.shape[1], bool)
                for a, b in tool_lines:
                    ab = b - a
                    t = np.clip(((base.T - a) @ ab) / float(ab @ ab), 0.0, 1.0)
                    tool |= np.linalg.norm(base.T - (a + np.outer(t, ab)), axis=1) < 0.06
                inside = (np.abs(base[0] - floor[0]) < sx / 2 - 0.015) & (np.abs(base[1] - floor[1]) < sy / 2 - 0.015) \
                    & (base[2] < floor[2] + 0.30) & ~tool
                if inside.sum() < 50:
                    continue
                heights = base[2][inside]
                fractions.append(float(np.mean(heights > floor[2] + 0.025)))
                tops.append(float(np.percentile(heights, 98)))
            if not fractions:
                self.get_logger().info(f"tote {compartment}: not measured")
                return None
            fill, top = float(np.median(fractions)), max(float(np.median(tops)), floor[2])
            self.get_logger().info(f"tote {compartment}: {fill:.0%} of the floor covered, contents up to "
                                   f"{(top - floor[2]) * 100:.0f} cm")
            return fill, top

        def _camera_pose(self) -> np.ndarray:
            return self.kin.fk(self.q()) @ self.camera_offset

        def _look_at(self, eye: np.ndarray, target: np.ndarray) -> np.ndarray:
            """tool0 pose that puts the camera at ``eye`` looking at ``target`` (image y towards the floor)."""
            z = target - eye
            optical = frame(z, [0.0, 0.0, -1.0] if abs(z[2]) < 0.9 * np.linalg.norm(z) else [1.0, 0.0, 0.0], eye)
            return optical @ np.linalg.inv(self.camera_offset)

        def _slot_view(self, location_id: str):
            """(camera eye, look target, slot frame in base, geometry, marker_id or None) for a source/target."""
            to_base = self.base_from_map()
            if location_id in self.cubbies:
                cubby = self.cubbies[location_id]
                normal = 1.0 if abs(cubby["normal_yaw"]) < 1e-6 else -1.0
                face = np.array([cubby["face_x_m"], cubby["center_y_m"], cubby["shelf_height_m"]])
                # Reachable for every tier from the standoff pose (checked offline with the same IK):
                # 0.35 m out from the face and 0.20 m above the shelf, looking down into the slot.
                eye_map = face + np.array([normal * 0.35, 0.0, 0.20])
                target_map = face + np.array([-normal * 0.10, 0.0, 0.03])
                # The rack uprights straddle the cubby's side boundaries: ignore them as structure.
                geometry = SlotGeometry(width_m=cubby["width_m"], depth_m=cubby["depth_m"],
                                        clear_height_m=cubby["clear_height_m"],
                                        edge_margin_m=self.manifest["rack_geometry"].get("post_m", 0.0) / 2 + 0.012)
                # Marker convention: z out of the shelf, x to the right as seen from the aisle, y up.
                marker_origin = face + np.array([normal * 0.003, 0.0, -STATION_MARKER_BELOW_SHELF])
                slot = marker_frame((to_base @ np.append(marker_origin, 1))[:3],
                                    to_base[:3, :3] @ [0.0, normal, 0.0], [0.0, 0.0, 1.0])
                return ((to_base @ np.append(eye_map, 1))[:3], (to_base @ np.append(target_map, 1))[:3], slot,
                        geometry, cubby["marker_id"])
            if location_id in self.bins:
                bin_ = self.bins[location_id]
                cx, cy, table = bin_["center_m"]
                sx, sy, _ = bin_["size_m"]
                centre = (to_base @ np.array([cx, cy, table, 1.0]))[:3]
                toward_robot = -centre[:2] / max(1e-6, np.linalg.norm(centre[:2]))
                eye, target = centre + np.array([0.1 * toward_robot[0], 0.1 * toward_robot[1], 0.45]), centre
                # Containers seen from above: x across, y up, z = -u where u runs across the depth.
                across = to_base[:3, :3] @ [1.0, 0.0, 0.0]
                depth_dir = np.cross([0.0, 0.0, 1.0], across)
                origin = centre - depth_dir * (sy / 2) + np.array([0.0, 0.0, 0.01])
                slot = marker_frame(origin, across, [0.0, 0.0, 1.0])
                return eye, target, slot, SlotGeometry(width_m=sx, depth_m=sy, clear_height_m=0.3,
                                                       marker_below_shelf_m=0.0), None
            compartment = location_id.split(":")[-1]
            spec = self.hw["tote"]["slots"][compartment]
            floor = np.array(spec["xyz_m"])
            sx, sy, sz = spec["size_m"]
            eye, target = floor + np.array([0.0, 0.0, 0.45]), floor
            across = np.array([0.0, 1.0, 0.0])
            depth_dir = np.cross([0.0, 0.0, 1.0], across)
            origin = floor - depth_dir * (sx / 2)
            slot = marker_frame(origin, across, [0.0, 0.0, 1.0])
            return eye, target, slot, SlotGeometry(width_m=sy, depth_m=sx, clear_height_m=sz, marker_below_shelf_m=0.0), None

        def _observe(self, location_id: str, *, product: dict | None = None, capacity: int | None = None,
                     skip=frozenset()) -> dict:
            eye, target, slot_frame, geometry, marker_id = self._slot_view(location_id)
            # The nominal viewpoint is chosen for the exact standoff pose. A robot that stopped a few
            # centimetres off it may not reach that point, so try nearby viewpoints looking at the same spot.
            out = eye - target
            out[2] = 0.0
            out = out / max(1e-6, np.linalg.norm(out))
            candidates = [eye + out * dh + np.array([0.0, 0.0, dz])
                          for dh in (0.0, -0.05, 0.05, -0.10, 0.10) for dz in (0.0, -0.05, 0.05)]
            def run_marker_check(frames) -> bool:
                for image, _, info in frames:
                    gray = self.bridge.imgmsg_to_cv2(image, "mono8")
                    K = np.array(info.k).reshape(3, 3)
                    if any(m["id"] == marker_id for m in detect_markers(gray, self.dictionary, self.marker_size, K,
                                                                       np.array(info.d))):
                        return True
                return False

            width = product["size_m"][1] if product else None
            depth_m = product["size_m"][0] if product and location_id in self.cubbies else None
            gap = self.gaps[product["grasp_type"]] if product else 0.02
            frames, camera, used, tried = [], None, None, 0
            fallback = None  # first clear view, used with the planned frame if no view shows the marker
            for index, view in enumerate(candidates):
                if index in skip or tried >= 3 or not self._reach_view(self._look_at(view, target), target):
                    continue
                tried += 1
                self.sleep_sim(0.25)
                frames = self._capture()
                if not frames:
                    continue
                camera = self._camera_pose()
                used = index
                if fallback is None:
                    fallback = (frames, camera, index)
                if marker_id is None or run_marker_check(frames):
                    break
            else:
                if fallback is not None:
                    frames, camera, used = fallback
            if used is None:
                pose = self.pose()
                self.get_logger().warn(f"no clear reachable viewpoint for {location_id} from ({pose.x:.2f}, "
                                       f"{pose.y:.2f}, {pose.yaw:.2f})")
                return {"outcome": "FAILURE", "failure_reason": "PLANNING_FAILED"}
            planned = np.linalg.inv(camera) @ slot_frame

            def run(frame_for):
                out = []
                for image, depth_msg, info in frames:
                    K = np.array(info.k).reshape(3, 3)
                    camera_from_slot = frame_for(image, info, K)
                    if camera_from_slot is None:
                        continue
                    depth = self.bridge.imgmsg_to_cv2(depth_msg, "32FC1")
                    out.append((analyse(depth, K, camera_from_slot, geometry, item_width_m=width, capacity=capacity,
                                        facing_gap_m=gap, item_depth_m=depth_m), camera_from_slot))
                return out

            def from_marker(image, info, K):
                gray = self.bridge.imgmsg_to_cv2(image, "mono8")
                found = [m for m in detect_markers(gray, self.dictionary, self.marker_size, K, np.array(info.d))
                         if m["id"] == marker_id]
                if not found:
                    return None
                # A small marker's orientation is the noisiest part of its pose: several degrees, more from an
                # oblique viewpoint. Shelves are level and their faces run along the mapped aisles, and the
                # scan-matched heading is good to under a degree, so keep only the marker's position and take
                # the face direction from the plan and "up" from the robot's base frame.
                base_from_marker = camera @ pose_matrix(found[0]["rvec"], found[0]["tvec"])
                out = slot_frame[:3, 2].copy()
                out[2] = 0.0
                levelled = marker_frame(base_from_marker[:3, 3], np.cross([0.0, 0.0, 1.0], out), [0.0, 0.0, 1.0])
                return np.linalg.inv(camera) @ levelled

            marker_found = marker_id is None
            results = run(from_marker) if marker_id is not None else []
            if results:
                marker_found = True
            else:
                # No marker sighting: locate the slot from the plan and the robot's localised pose instead.
                results = run(lambda image, info, K: planned)
                if marker_id is not None:
                    self.get_logger().warn(f"marker {marker_id} not seen at {location_id}; using the planned slot frame")
            if not results:
                return {"outcome": "FAILURE", "failure_reason": "MARKER_NOT_FOUND", "marker_found": False,
                        "classification": "UNCERTAIN"}
            classes = [r[0]["classification"] for r in results]
            consensus = max(set(classes), key=classes.count)
            best = max((r for r in results if r[0]["classification"] == consensus), key=lambda r: r[0]["confidence"])
            agreement = classes.count(consensus) / len(classes)
            base_from_slot = camera @ best[1]
            drift = np.linalg.norm(base_from_slot[:3, 3] - slot_frame[:3, 3])
            if marker_found and marker_id is not None and drift < 0.5:
                self._correct_from_marker(slot_frame, base_from_slot)
            tilt = math.degrees(math.acos(np.clip((np.trace(slot_frame[:3, :3].T @ base_from_slot[:3, :3]) - 1) / 2, -1, 1)))
            self.get_logger().info(
                f"observed {location_id}: marker {'seen' if marker_found else 'not seen'}, {consensus} "
                f"({agreement:.0%} of {len(results)} frames), slot frame {drift * 100:.1f} cm / {tilt:.1f} deg from plan, "
                f"objects {[(round(o['front_u'], 3), round(o['center_v'], 3), round(o['width'], 3), round(o['height'], 3)) for o in best[0]['objects']]}, "
                f"viewpoint {used}")
            return {"outcome": "SUCCESS", "marker_found": marker_found,
                    "classification": consensus if agreement >= 0.6 else "UNCERTAIN",
                    "confidence": best[0]["confidence"] * agreement, "objects": best[0]["objects"],
                    "free_positions": best[0]["free_positions"], "base_from_slot": base_from_slot,
                    "geometry": geometry, "viewpoint": used}

        def _correct_from_marker(self, planned: np.ndarray, measured: np.ndarray) -> None:
            """Use a sighted marker (a surveyed landmark) to correct the robot's pose estimate.

            ``planned`` is the marker frame predicted from the current estimate, ``measured`` the one seen.
            Along an aisle the lidar has little to lock on to, so this removes along-aisle drift.
            """
            map_from_base = np.linalg.inv(self.base_from_map())
            corrected = map_from_base @ planned @ np.linalg.inv(measured)
            yaw = math.atan2(corrected[1, 0], corrected[0, 0])
            with self.lock:
                self.localizer.correct(self.now(), Pose2D(float(corrected[0, 3]), float(corrected[1, 3]), yaw), gain=0.8)

        def _observe_action(self, goal_handle):
            request = goal_handle.request
            if request.location_id.startswith(f"TOTE:{self.robot}:"):
                # A tote compartment is checked by how much of its floor is covered, not segmented like a shelf.
                measured = self._tote_fill(request.location_id.split(":")[-1])
                fill = measured[0] if measured else None
                self._ensure_stowed()
                result = ObserveSlot.Result(outcome="SUCCESS" if fill is not None else "FAILURE",
                                            failure_reason="" if fill is not None else "POSE_UNCERTAIN",
                                            classification="UNCERTAIN" if fill is None else
                                            ("OCCUPIED" if fill >= 0.06 else "EMPTY"),
                                            confidence=0.0 if fill is None else 0.9, free_positions=-1)
                goal_handle.succeed()
                return result
            location = self.locations.get(request.location_id) or {}
            product = self.products.get(location.get("permitted_sku"))
            observation = self._observe(request.location_id, product=product, capacity=location.get("capacity") or None)
            self._ensure_stowed()
            result = ObserveSlot.Result(outcome=observation["outcome"],
                                        failure_reason=observation.get("failure_reason") or "",
                                        marker_found=bool(observation.get("marker_found")),
                                        classification=observation.get("classification", "UNCERTAIN"),
                                        confidence=float(observation.get("confidence") or 0.0),
                                        free_positions=int(observation["free_positions"])
                                        if observation.get("free_positions") is not None else -1)
            for obj in observation.get("objects", []):
                detection = ObjectDetection()
                detection.size.y, detection.size.z = obj["width"], obj["height"]
                detection.point_count = obj["points"]
                result.objects.append(detection)
            goal_handle.succeed()
            return result

        @staticmethod
        def _slot_point(observation: dict, u: float, v: float, h: float) -> np.ndarray:
            g = observation["geometry"]
            marker_point = np.array([v - g.width_m / 2, h + g.marker_below_shelf_m, -u, 1.0])
            return (observation["base_from_slot"] @ marker_point)[:3]

        # --------------------------------------------------------------- pick
        def _pick(self, goal_handle):
            g = goal_handle.request
            result = PickItem.Result(tool=g.tool, outcome="FAILURE")
            def feedback(phase):
                self.get_logger().info(f"pick {g.source}: {phase}")
                goal_handle.publish_feedback(PickItem.Feedback(phase=phase))
            self.active_tool = g.tool
            if self.held:
                result.failure_reason, result.verification = "GRASP_FAILED", f"already holding {self.held}"
                goal_handle.succeed()
                return result
            if g.source_kind != "TOTE":
                self._activate(g.source)
            feedback("OBSERVE")
            location = self.locations.get(g.source) or {}
            product = self.products.get(g.sku_id)
            size = list(g.size_m) or product["size_m"]
            sx, sy, sz = size
            gap = self.gaps.get(g.tool, 0.02)

            def candidates_in(observation):
                # Items packed closer than the depth segmentation can separate show up as one wide object:
                # split it into as many product widths as fit.
                objects = []
                for obj in observation["objects"]:
                    count = max(1, round((obj["width"] + gap) / (sy + gap)))
                    if count == 1:
                        objects.append(obj)
                        continue
                    left = obj["center_v"] - obj["width"] / 2
                    pitch = obj["width"] / count
                    objects += [{**obj, "center_v": left + pitch * (index + 0.5), "width": pitch, "split": True}
                                for index in range(count)]
                # Only item-sized objects are pick candidates: slivers of rack structure are narrower or taller.
                return [o for o in objects
                        if 0.5 * sy <= o["width"] <= 1.6 * sy + 0.02 and 0.4 * sz <= o["height"] <= sz + 0.025]

            # From an oblique viewpoint touching items can merge with what is behind them; if no item-sized
            # object is seen, look again from another viewpoint before giving up.
            skip, candidates = set(), []
            for _ in range(3):
                observation = self._observe(g.source, product=product, capacity=location.get("capacity") or None,
                                            skip=frozenset(skip))
                if observation["outcome"] != "SUCCESS" or observation["classification"] == "EMPTY" or \
                        not observation["objects"]:
                    break
                candidates = candidates_in(observation)
                if candidates or observation.get("viewpoint") is None:
                    break
                skip.add(observation["viewpoint"])
            if observation["outcome"] != "SUCCESS":
                result.failure_reason = observation.get("failure_reason", "POSE_UNCERTAIN")
                self._ensure_stowed()
                goal_handle.succeed()
                return result
            if observation["classification"] == "EMPTY" or not observation["objects"]:
                result.failure_reason = "EMPTY_SLOT" if observation["classification"] == "EMPTY" else "POSE_UNCERTAIN"
                result.confidence = float(observation["confidence"])
                self._ensure_stowed()
                goal_handle.succeed()
                return result
            if not candidates:
                result.failure_reason = "POSE_UNCERTAIN"
                result.verification = f"no {g.sku_id}-sized object among {len(observation['objects'])} seen"
                self._ensure_stowed()
                goal_handle.succeed()
                return result
            # Prefer an item seen on its own over a piece of a split blob, then one whose visible size matches
            # the product (a partly hidden item or a sliver of an upright is shorter or narrower), then the
            # front-most one.
            def misfit(o):
                return abs(o["width"] - sy) / sy + abs(o["height"] - sz) / sz > 0.3

            target = min(candidates, key=lambda o: (o.get("split", False), misfit(o), round(o["front_u"], 2),
                                                    abs(o["center_v"] - observation["geometry"].width_m / 2)))
            if g.source_kind == "SHELF":
                front = self._slot_point(observation, target["front_u"], target["center_v"], sz / 2)
                inward = observation["base_from_slot"][:3, :3] @ [0.0, 0.0, -1.0]
                poses = shelf_grasp(front, inward, g.tool, sx, pre_distance=0.12, lift=0.015, retreat=0.20)
                if g.tool == "PNEUMATIC_SUCTION":
                    poses["grasp"][:3, 3] += poses["grasp"][:3, 2] * 0.006
            else:
                top = self._slot_point(observation, target["front_u"] + sx / 2, target["center_v"], sz)
                heading = observation["base_from_slot"][:3, 0]
                poses = {"pre_grasp": top_down(top, heading, height=0.12),
                         "grasp": top_down(top, heading, height=-0.004 if g.tool == "PNEUMATIC_SUCTION" else -sz / 2),
                         "lift": top_down(top, heading, height=0.10), "retreat": top_down(top, heading, height=0.22)}
            result.confidence = float(observation["confidence"])
            feedback("APPROACH")
            if g.tool == "MECHANICAL_GRIP":
                self._jaw(0.0)
            stage = self._approach(poses, g.tool)
            if stage == "pre_grasp" and g.source_kind == "SHELF":
                # A robot that stopped close to the rack may not reach a pre-grasp 12 cm out from the item;
                # approach from closer instead.
                for pre_distance in (0.08, 0.05):
                    poses = shelf_grasp(front, inward, g.tool, sx, pre_distance=pre_distance, lift=0.015,
                                        retreat=pre_distance + 0.04)
                    if g.tool == "PNEUMATIC_SUCTION":
                        poses["grasp"][:3, 3] += poses["grasp"][:3, 2] * 0.006
                    stage = self._approach(poses, g.tool)
                    if stage != "pre_grasp":
                        break
            if stage is not None:
                self.get_logger().warn(f"{g.tool} {stage} at {np.round(poses[stage][:3, 3], 3)} (base frame) "
                                       f"tool axis {np.round(poses[stage][:3, 2], 2)}: no arm path")
                result.failure_reason, result.verification = "PLANNING_FAILED", f"no straight tool path to {stage}"
                if stage == "grasp":  # back out the way the tool came in before stowing
                    self._move_tool(self._flange_for(poses["pre_grasp"], g.tool))
                self._ensure_stowed()
                goal_handle.succeed()
                return result
            feedback("GRASP")
            result.grasp_attempted = True
            if g.tool == "MECHANICAL_GRIP":
                opening = self.hw["dual_gripper"]["mechanical"]["max_opening_m"]
                self._jaw(max(0.0, (opening - sy) / 2 + 0.006))
                self.sleep_sim(0.3)
            attached, note = self._set_attach(g.tool, True)
            if not attached and g.tool == "PNEUMATIC_SUCTION":
                nudge = poses["grasp"].copy()
                nudge[:3, 3] += nudge[:3, 2] * 0.012
                self._move_tool(self._flange_for(nudge, g.tool))
                self.sleep_sim(0.3)
                attached, note = self._set_attach(g.tool, True)
            result.verification = note
            if attached:
                self.held_item = (g.tool, held_item_points(size, g.tool, g.source_kind == "SHELF"))
            feedback("RETREAT")
            self._retreat_and_stow(poses, g.tool, carry=attached)
            self.sleep_sim(0.4)
            verified = attached and bool(self.held)
            result.grasp_verified = verified
            result.outcome = "SUCCESS" if verified else "FAILURE"
            if not verified:
                result.failure_reason = "DROPPED" if attached else "GRASP_FAILED"
                self._set_attach(g.tool, False)
                self.held_item = None
                self._ensure_stowed()
                if g.tool == "MECHANICAL_GRIP":
                    self._jaw(0.0)
            goal_handle.succeed()
            return result

        def _approach(self, poses, tool) -> str | None:
            """Reach pre-grasp, then go straight in to the grasp; returns the stage that failed, if any.

            The arm configuration at the pre-grasp decides whether a straight path into the slot exists, so
            several configurations are tried and the first with a straight path in is used.
            """
            pre, grasp = self._flange_for(poses["pre_grasp"], tool), self._flange_for(poses["grasp"], tool)
            observe = np.array(self.hw["arm"]["observe_joint_positions"])
            mirrored = observe.copy()
            mirrored[0] -= math.pi
            here = self.q()
            options = []
            direct = self.kin.cartesian_path(here, pre)
            if direct is not None:
                options.append((direct[-1], direct))
            for seed in (here, observe, mirrored, *self._reach_seeds(), np.array(self.hw["arm"]["stow_joint_positions"])):
                q = self.kin.solve(pre, seed)
                if q is not None:
                    options.append((q, None))
            if not options:
                return "pre_grasp"
            for q_pre, path_there in options:
                path_in = self.kin.cartesian_path(q_pre, grasp)
                if path_in is None:
                    continue
                moved = self._run(path_there, speed=1.4) if path_there is not None else self._joint_move(q_pre)
                if not moved:
                    return "pre_grasp"
                return None if self._run(path_in, speed=0.8) else "grasp"
            self.get_logger().warn(f"{len(options)} pre-grasp configurations, none with a straight path in "
                                   f"(pre-grasp {np.round(pre[:3, 3], 3)}, from q {np.round(here, 2)})")
            return "grasp"

        def _retreat_and_stow(self, poses, tool, carry=False):
            for stage in ("lift", "retreat"):
                self._move_tool(self._flange_for(poses[stage], tool))
            if carry:
                return  # the place goes straight from here to the tote; stowing would fold the item over the robot
            if not self._joint_move(self.hw["arm"]["stow_joint_positions"]):
                self.get_logger().warn("stow after manipulation failed")

        # -------------------------------------------------------------- place
        def _place(self, goal_handle):
            g = goal_handle.request
            result = PlaceItem.Result(outcome="FAILURE")
            if not self.held:
                result.failure_reason = "NOTHING_HELD"
                goal_handle.succeed()
                return result
            product = self.products.get(g.sku_id) or {"size_m": [0.07, 0.07, 0.15], "grasp_type": g.tool}
            sx, sy, sz = product["size_m"]
            if g.target_kind == "TOTE":
                spec = self.hw["tote"]["slots"][g.compartment]
                floor = np.array(spec["xyz_m"])
                # Lower the item into the compartment until it is just above what is already there (measured
                # after the previous place in this task): dropped from above the rim, a box landing on a can
                # bounces out. ``below`` is how far the held item hangs below the TCP when the tool points down.
                prior = self.tote_state.get(g.compartment)
                prior = prior if prior and prior[0] == g.task_id else None
                contents = prior[2] if prior else floor[2]
                below = max(float(p[2]) for p in self.held_item[1]) if self.held_item else sz
                drop = max(contents, floor[2]) + 0.02 + below
                # Arrive with the item's underside clear above the rim, then go straight down: swinging in low
                # would drag the item through the tote wall.
                rim = self.hw["tote"]["mount_xyz_m"][2] + self.hw["tote"]["outer_size_m"][2]
                hover = max(drop + 0.12, rim + 0.05 + below)
                # The compartment is symmetric, so the tool may face either way along the robot. Choose the
                # heading that needs the least wrist rotation: a held item swung through a large wrist turn
                # hits the arm's own forearm and jams it.
                heading = min(([1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]), key=lambda h: self._wrist_turn(
                    self._flange_for(top_down(floor, h, height=hover - floor[2]), g.tool)))
                above = top_down(floor, heading, height=hover - floor[2])
                release = top_down(floor, heading, height=drop - floor[2])
                if g.tool == "MECHANICAL_GRIP":
                    release[:3, 3] -= release[:3, 2] * 0.0  # TCP sits at the finger centre already
                sequence = [above, release]
            else:
                self._activate(g.target)
                location = self.locations.get(g.target) or {}
                observation = self._observe(g.target, product=product, capacity=location.get("capacity") or None)
                if observation["outcome"] != "SUCCESS" or not observation.get("free_positions"):
                    result.failure_reason, result.item_in_gripper = "NO_FREE_POSITION", True
                    self._ensure_stowed()
                    goal_handle.succeed()
                    return result
                geometry = observation["geometry"]
                pitch = sy + self.gaps[product["grasp_type"]]
                capacity = location.get("capacity") or 1
                taken = observation["objects"]
                centres = [geometry.width_m / 2 + (i - (capacity - 1) / 2) * pitch for i in range(capacity)]
                free = [c for c in centres if not any(abs(o["center_v"] - c) < (o["width"] + sy) / 2 for o in taken)]
                v = free[0] if free else geometry.width_m / 2
                front = self._slot_point(observation, 0.03, v, sz / 2 + 0.01)
                inward = observation["base_from_slot"][:3, :3] @ [0.0, 0.0, -1.0]
                poses = shelf_grasp(front, inward, g.tool, sx, pre_distance=0.12, lift=0.0, retreat=0.20)
                sequence = [poses["pre_grasp"], poses["grasp"]]
            for pose in sequence:
                flange = self._flange_for(pose, g.tool)
                moved = self._move_over_robot(flange) if g.target_kind == "TOTE" else \
                    self._move_tool(flange, allow_joint_fallback=pose is sequence[0])
                if not moved:
                    result.failure_reason, result.item_in_gripper = "PLANNING_FAILED", bool(self.held)
                    self._ensure_stowed()
                    goal_handle.succeed()
                    return result
            released, note = self._set_attach(g.tool, False)
            if released:
                self.held_item = None
            if g.tool == "MECHANICAL_GRIP":
                self._jaw(0.0)
            self.sleep_sim(0.5)
            self._move_tool(self._flange_for(sequence[0], g.tool))
            if released:
                # Lifted clear of the drop point, the tool should touch nothing; an item still on it is wedged.
                self.sleep_sim(0.3)
                clear, detail = self._set_attach(g.tool, False)
                if not clear:
                    released, note = False, f"{note}; {detail}"
                    self.get_logger().warn(f"release not confirmed: {detail}")
            check = "not checked"
            occupied = True
            if g.target_kind == "TOTE":
                # The item lies in the compartment: at least part of its footprint must now stand above the floor.
                measured = self._tote_fill(g.compartment)
                spec = self.hw["tote"]["slots"][g.compartment]["size_m"]
                footprint = min(sx * sy, sy * sz, sx * sz) / (spec[0] * spec[1])
                before = prior[1] if prior else 0.02  # an empty compartment reads about 2%
                fill = measured[0] if measured else None
                # The new item must add coverage of its own; an item that bounced out adds none.
                occupied = fill is not None and fill - before >= max(0.04, 0.3 * footprint)
                check = "not measured" if fill is None else f"{before:.0%} -> {fill:.0%} covered"
                if measured:
                    self.tote_state[g.compartment] = (g.task_id, measured[0], measured[1])
            self._ensure_stowed()
            result.verified = bool(released and not self.held and occupied)
            result.item_in_gripper = bool(self.held) or not released
            result.outcome = "SUCCESS" if result.verified else "FAILURE"
            result.verification = f"{note}; compartment {check}"
            if not result.verified:
                result.failure_reason = "ITEM_STILL_HELD" if self.held or not released else "PLACEMENT_UNVERIFIED"
            goal_handle.succeed()
            return result

        # ------------------------------------------------------------- status
        def _battery_tick(self):
            now = self.now()
            dt, self.last_battery = max(0.0, now - self.last_battery), now
            pct = self.battery.step(dt, self.speed, self.arm_busy, self.docked)
            msg = BatteryState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.percentage = pct / 100.0
            msg.present = True
            msg.location = "SIMULATED_ESTIMATE"
            msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if self.docked
                                       else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
            self.battery_pub.publish(msg)

        def _status(self):
            pose = self.pose()
            msg = RobotStatus()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.robot_id = self.robot
            msg.pose.x, msg.pose.y, msg.pose.theta = pose.x, pose.y, pose.yaw
            msg.pose_stamp = self.get_clock().now().nanoseconds * 1e-9
            msg.localized = self.imu_yaw is not None
            msg.nav_ready = self.scan is not None
            msg.manip_ready = self.arm.server_is_ready() and bool(self.joints)
            msg.active_tool = self.active_tool
            msg.battery_pct = float(self.battery.pct)
            msg.battery_source = "SIMULATED_ESTIMATE"
            msg.charging = self.docked
            self.status_pub.publish(msg)

    rclpy.init()
    node = GooseBot()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
