"""ROS 2 telemetry collector: occupancy grids and robot poses for analytics.

Poses are looked up in TF as map <- <robot>/base_footprint at sampling time;
a sample is valid only if that transform is younger than max_pose_gap_s, so
stale or missing localisation is recorded as an invalid sample rather than a
repeated position. Writes are batched and never block robot control.
"""

from __future__ import annotations

import math


def main() -> None:  # pragma: no cover - needs ROS 2
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from nav_msgs.msg import OccupancyGrid
    import tf2_ros
    import yaml

    from openaisle_orchestrator.database import connect

    from .collector import TelemetryCollector

    class CollectorNode(Node):
        def __init__(self):
            super().__init__("analytics_collector")
            run_dir = self.declare_parameter("run_dir", "").value
            resolved = yaml.safe_load(open(f"{run_dir}/resolved.yaml", encoding="utf-8"))
            analytics = resolved["analytics"]
            self.enabled = analytics["enabled"]
            self.max_gap = analytics["max_pose_gap_s"]
            self.map_source = self.declare_parameter("map_source", "SLAM").value
            self.conn = connect(f"{run_dir}/openaisle.sqlite3")
            self.collector = TelemetryCollector(self.conn, pose_sample_hz=analytics["pose_sample_hz"])
            self.robots = [row[0] for row in self.conn.execute("SELECT robot_id FROM robots ORDER BY robot_id")]
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, "/map", self._map, qos)
            self.last_map_t = -1e9
            self.create_timer(1.0 / analytics["pose_sample_hz"], self._sample)
            self.create_timer(1.0, self.collector.flush)
            self.create_timer(3600.0, lambda: self.collector.apply_retention(analytics["raw_retention_days"]))

        def run_id(self):
            row = self.conn.execute("SELECT current_run_id FROM system_state WHERE id = 1").fetchone()
            return row[0] if row else None

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _map(self, msg: OccupancyGrid):
            run = self.run_id()
            t = self.now()
            if not self.enabled or run is None or t - self.last_map_t < 5.0:
                return  # bounded update rate for large grids
            self.last_map_t = t
            q = msg.info.origin.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            data = bytes(value & 0xFF for value in msg.data)
            self.collector.map_update(run_id=run, frame_id=msg.header.frame_id, resolution=msg.info.resolution,
                                      width=msg.info.width, height=msg.info.height,
                                      origin_x=msg.info.origin.position.x, origin_y=msg.info.origin.position.y,
                                      origin_yaw=yaw, data=data, t=t, source=self.map_source)

        def _sample(self):
            run = self.run_id()
            if not self.enabled or run is None:
                return
            t = self.now()
            states = {row[0]: row[1] for row in self.conn.execute("SELECT robot_id, status FROM robots")}
            version = self.collector.current_map(run)
            for robot in self.robots:
                try:
                    transform = self.tf_buffer.lookup_transform("map", f"{robot}/base_footprint", Time())
                    stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
                    tr = transform.transform
                    valid = t - stamp <= self.max_gap
                    yaw = math.atan2(2 * (tr.rotation.w * tr.rotation.z + tr.rotation.x * tr.rotation.y),
                                     1 - 2 * (tr.rotation.y ** 2 + tr.rotation.z ** 2))
                    self.collector.pose(run_id=run, map_version=version, robot_id=robot, t=t, x=tr.translation.x,
                                        y=tr.translation.y, yaw=yaw, valid=valid, state=states.get(robot))
                except tf2_ros.TransformException:
                    self.collector.pose(run_id=run, map_version=version, robot_id=robot, t=t, x=None, y=None, yaw=None,
                                        valid=False, state=states.get(robot))

    rclpy.init()
    node = CollectorNode()
    try:
        rclpy.spin(node)
    finally:
        node.collector.flush()
        node.destroy_node()
        rclpy.shutdown()
