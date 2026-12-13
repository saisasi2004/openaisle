"""ROS 2 perception nodes.

slot_observer    ObserveSlot action server for one robot. It detects the
                 slot's ArUco marker in the wrist camera, analyses the depth
                 image inside the slot volume and reports the classification,
                 visible objects (as poses in the robot base frame) and free
                 facing positions. Tote compartments have no marker; their
                 frame comes from the robot's TF tree. Every detection is also
                 published as a MarkerObservation with its map pose.
shelf_registrar  Aggregates MarkerObservations from all robots during
                 mapping. Once a marker has enough consistent observations,
                 its median map pose is stored as an OBSERVED shelf record
                 awaiting operator approval.

Slot sizes come from the generated store plan (design data). Item poses come
only from the camera.
"""

from __future__ import annotations

import json
import threading
import time

import numpy as np

from .aruco import detect_markers, pose_matrix, quaternion_from_matrix
from .slot_analysis import SlotGeometry, analyse


def _transform_matrix(transform) -> np.ndarray:
    t, q = transform.transform.translation, transform.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    matrix = np.eye(4)
    matrix[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    matrix[:3, 3] = [t.x, t.y, t.z]
    return matrix


def slot_geometry(location: dict, manifest: dict) -> SlotGeometry:
    """Slot volume relative to its marker, from the generated plan."""
    if location["location_type"] == "SHELF_SLOT":
        cubby = next(c for c in manifest["cubbies"] if c["id"] == location["location_id"])
        return SlotGeometry(width_m=cubby["width_m"], depth_m=cubby["depth_m"], clear_height_m=cubby["clear_height_m"])
    size = location["size_m"]
    # Bin markers sit 7 cm below the 0.55 m table top; bins start 2 cm behind the face.
    return SlotGeometry(width_m=size[0], depth_m=size[1] + 0.02, clear_height_m=0.30, marker_below_shelf_m=0.08)


def slot_observer_main() -> None:  # pragma: no cover - needs ROS 2
    import rclpy
    from rclpy.action import ActionServer
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import CameraInfo, Image
    import tf2_ros

    from openaisle_interfaces.action import ObserveSlot
    from openaisle_interfaces.msg import MarkerObservation, ObjectDetection

    class SlotObserver(Node):
        def __init__(self):
            super().__init__("slot_observer")
            self.robot = self.declare_parameter("robot_id", "goose_bot_1").value
            run_dir = self.declare_parameter("run_dir", "").value
            self.frames = self.declare_parameter("frames_per_observation", 5).value
            self.manifest = json.load(open(f"{run_dir}/manifest.json", encoding="utf-8"))
            seed = json.load(open(f"{run_dir}/inventory_seed.json", encoding="utf-8"))
            self.locations = {loc["location_id"]: loc for loc in seed["locations"]}
            self.products = {p["sku_id"]: p for p in seed["products"]}
            self.gaps = {"MECHANICAL_GRIP": 0.05, "PNEUMATIC_SUCTION": 0.02}
            aruco = self.manifest["aruco"]
            self.dictionary, self.marker_size = aruco["dictionary"], aruco["marker_size_m"]
            self.bridge = CvBridge()
            self.lock = threading.Lock()
            self.latest = {"image": None, "depth": None, "info": None}
            group = ReentrantCallbackGroup()
            self.create_subscription(Image, "wrist_camera/image", lambda m: self._store("image", m), 5, callback_group=group)
            self.create_subscription(Image, "wrist_camera/depth_image", lambda m: self._store("depth", m), 5,
                                     callback_group=group)
            self.create_subscription(CameraInfo, "wrist_camera/camera_info", lambda m: self._store("info", m), 5,
                                     callback_group=group)
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self.observations = self.create_publisher(MarkerObservation, "/openaisle/marker_observations", 20)
            ActionServer(self, ObserveSlot, "observe_slot", self.execute, callback_group=group)
            self.base_frame = f"{self.robot}/base_footprint"

        def _store(self, key, msg):
            with self.lock:
                self.latest[key] = msg

        def _frames(self, count: int, timeout: float = 4.0):
            frames, last_stamp = [], None
            deadline = time.monotonic() + timeout
            while len(frames) < count and time.monotonic() < deadline:
                with self.lock:
                    image, depth, info = self.latest["image"], self.latest["depth"], self.latest["info"]
                if image is not None and depth is not None and info is not None and image.header.stamp != last_stamp:
                    last_stamp = image.header.stamp
                    frames.append((image, depth, info))
                time.sleep(0.05)
            return frames

        def _publish_observation(self, marker, image, camera_from_marker):
            msg = MarkerObservation()
            msg.header = image.header
            msg.aruco_id = marker["id"]
            msg.camera_pose = self._pose_stamped(camera_from_marker, image.header)
            msg.reprojection_error_px = marker["reprojection_error_px"]
            msg.distance_m = marker["distance_m"]
            try:
                transform = self.tf_buffer.lookup_transform("map", image.header.frame_id, Time.from_msg(image.header.stamp))
                map_from_marker = _transform_matrix(transform) @ camera_from_marker
                msg.map_pose = self._pose_stamped(map_from_marker, image.header, "map")
                msg.map_pose_valid = True
            except tf2_ros.TransformException:
                msg.map_pose_valid = False
            self.observations.publish(msg)

        @staticmethod
        def _pose_stamped(matrix, header, frame=None):
            pose = PoseStamped()
            pose.header.stamp = header.stamp
            pose.header.frame_id = frame or header.frame_id
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in matrix[:3, 3])
            q = quaternion_from_matrix(matrix)
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
            return pose

        def execute(self, goal_handle):
            request = goal_handle.request
            result = ObserveSlot.Result()
            location = self.locations.get(request.location_id)
            if location is None and not request.location_id.startswith("TOTE:"):
                goal_handle.abort()
                result.outcome, result.failure_reason = "FAILURE", "UNKNOWN_LOCATION"
                return result
            goal_handle.publish_feedback(ObserveSlot.Feedback(phase="CAPTURE"))
            frames = self._frames(self.frames)
            if not frames:
                result.outcome, result.failure_reason, result.classification = "FAILURE", "NO_CAMERA_DATA", "SENSOR_FAILURE"
                goal_handle.succeed()
                return result
            analyses = []
            for image, depth_msg, info in frames:
                K = np.array(info.k).reshape(3, 3)
                gray = self.bridge.imgmsg_to_cv2(image, "mono8")
                depth = self.bridge.imgmsg_to_cv2(depth_msg, "32FC1")
                if request.location_id.startswith("TOTE:"):
                    camera_from_slot, geometry = self._tote_frame(request.location_id, image)
                    if camera_from_slot is None:
                        continue
                else:
                    markers = detect_markers(gray, self.dictionary, self.marker_size, K, np.array(info.d))
                    for marker in markers:
                        self._publish_observation(marker, image, pose_matrix(marker["rvec"], marker["tvec"]))
                    target = next((m for m in markers if m["id"] == request.marker_id), None)
                    if target is None:
                        continue
                    result.marker_found = True
                    camera_from_slot = pose_matrix(target["rvec"], target["tvec"])
                    geometry = slot_geometry(location, self.manifest)
                product = self.products.get((location or {}).get("permitted_sku"))
                analysis = analyse(depth, K, camera_from_slot, geometry,
                                   item_width_m=product["size_m"][1] if product else None,
                                   capacity=(location or {}).get("capacity") or None,
                                   facing_gap_m=self.gaps[product["grasp_type"]] if product else 0.02)
                analyses.append((analysis, camera_from_slot, image.header))
            if not analyses:
                result.outcome = "FAILURE"
                result.failure_reason = "MARKER_NOT_FOUND" if not request.location_id.startswith("TOTE:") else "TF_UNAVAILABLE"
                result.classification = "UNCERTAIN"
                goal_handle.succeed()
                return result
            classes = [a[0]["classification"] for a in analyses]
            consensus = max(set(classes), key=classes.count)
            agreement = classes.count(consensus) / len(classes)
            best = max((a for a in analyses if a[0]["classification"] == consensus), key=lambda a: a[0]["confidence"])
            result.outcome = "SUCCESS"
            result.classification = consensus if agreement >= 0.8 else "UNCERTAIN"
            result.confidence = float(best[0]["confidence"] * agreement)
            result.free_positions = int(best[0]["free_positions"]) if best[0]["free_positions"] is not None else -1
            result.objects = [self._object_in_base(obj, best[1], best[2], geometry) for obj in best[0]["objects"]]
            goal_handle.succeed()
            return result

        def _tote_frame(self, location_id: str, image):
            compartment = location_id.split(":")[2].lower()
            try:
                transform = self.tf_buffer.lookup_transform(image.header.frame_id, f"{self.robot}/{compartment}",
                                                            Time.from_msg(image.header.stamp))
            except tf2_ros.TransformException:
                return None, None
            # Compartment frame: origin at the floor centre, x towards the base front. Express it in the
            # marker-like convention analyse() expects (u into the volume = -z, v across = x, h up = y).
            camera_from_floor = _transform_matrix(transform)
            to_marker_convention = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
            size = 0.19
            offset = np.eye(4)
            offset[:3, 3] = [0.0, 0.0, size / 2]
            return camera_from_floor @ offset @ to_marker_convention, SlotGeometry(
                width_m=0.25, depth_m=size, clear_height_m=0.19, marker_below_shelf_m=0.0)

        def _object_in_base(self, obj, camera_from_slot, header, geometry):
            detection = ObjectDetection()
            slot_point = np.array([obj["front_u"], obj["center_v"], obj["height"] / 2, 1.0])
            marker_point = np.array([slot_point[1] - geometry.width_m / 2, slot_point[2] + geometry.marker_below_shelf_m,
                                     -slot_point[0], 1.0])
            camera_point = camera_from_slot @ marker_point
            pose = PoseStamped()
            pose.header.frame_id, pose.header.stamp = header.frame_id, header.stamp
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in camera_point[:3])
            q = quaternion_from_matrix(camera_from_slot)
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
            try:
                detection.pose = self.tf_buffer.transform(pose, self.base_frame)
            except Exception:  # noqa: BLE001 - leave in the camera frame if TF is missing
                detection.pose = pose
            detection.size.y, detection.size.z = obj["width"], obj["height"]
            detection.confidence = 1.0
            detection.point_count = obj["points"]
            return detection

    rclpy.init()
    node = SlotObserver()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def shelf_registrar_main() -> None:  # pragma: no cover - needs ROS 2
    import rclpy
    from rclpy.node import Node

    from openaisle_interfaces.msg import MarkerObservation
    from openaisle_orchestrator.database import connect, transaction, utc_now

    class ShelfRegistrar(Node):
        def __init__(self):
            super().__init__("shelf_registrar")
            run_dir = self.declare_parameter("run_dir", "").value
            self.min_obs = self.declare_parameter("min_observations", 5).value
            self.max_spread = self.declare_parameter("max_spread_m", 0.05).value
            self.max_distance = self.declare_parameter("max_distance_m", 1.6).value
            self.conn = connect(f"{run_dir}/openaisle.sqlite3")
            self.samples: dict[int, list] = {}
            self.create_subscription(MarkerObservation, "/openaisle/marker_observations", self._observe, 50)
            self.create_timer(5.0, self._commit)

        def _observe(self, msg):
            if not msg.map_pose_valid or msg.distance_m > self.max_distance or msg.reprojection_error_px > 2.0:
                return
            p, q = msg.map_pose.pose.position, msg.map_pose.pose.orientation
            # Outward normal is the marker z axis; its heading in the map plane is the shelf face direction.
            nx = 2 * (q.x * q.z + q.y * q.w)
            ny = 2 * (q.y * q.z - q.x * q.w)
            self.samples.setdefault(msg.aruco_id, []).append((p.x, p.y, p.z, float(np.arctan2(ny, nx))))

        def _commit(self):
            map_version = self.conn.execute("SELECT map_version FROM system_state WHERE id = 1").fetchone()[0]
            with transaction(self.conn):
                for aruco_id, samples in self.samples.items():
                    if len(samples) < self.min_obs:
                        continue
                    data = np.array(samples)
                    median = np.median(data, axis=0)
                    spread = float(np.max(np.linalg.norm(data[:, :2] - median[:2], axis=1)))
                    if spread > self.max_spread:
                        continue
                    self.conn.execute(
                        "UPDATE shelf_markers SET map_x = ?, map_y = ?, map_z = ?, map_yaw = ?, observations = ?, "
                        "spread_m = ?, source = 'OBSERVED', approved = 0, map_version = ?, updated_at = ? "
                        "WHERE aruco_id = ?", (*map(float, median), len(samples), spread, map_version, utc_now(), aruco_id))

    rclpy.init()
    node = ShelfRegistrar()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
