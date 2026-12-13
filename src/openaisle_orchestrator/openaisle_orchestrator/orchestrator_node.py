"""ROS 2 node running the authoritative TaskEngine.

Robots are reached through per-namespace action servers:
  navigate_through_poses (Nav2), pick_item, place_item, observe_slot,
  dock (also undock) and explore.
Heartbeats arrive on /<robot>/status. Everything runs in one single-threaded
executor, so engine calls, action callbacks and the SQLite connection are
never used concurrently. The run clock is the ROS clock (simulation time
with use_sim_time); a backwards jump starts a new analytics run.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path


def main() -> None:  # pragma: no cover - needs ROS 2
    import rclpy
    from rclpy.action import ActionClient, ActionServer
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import NavigateThroughPoses
    import yaml

    from openaisle_interfaces.action import Dock, ExploreStore, ObserveSlot, PickItem, PlaceItem, RestockSlot
    from openaisle_interfaces.msg import AisleReservation, RobotStatus
    from openaisle_interfaces.srv import AcquireAisle, ReleaseAisle, SetOperatingMode

    from .database import open_run_database
    from .events import EventSink, start_run
    from .task_engine import TaskEngine, set_mode

    class RosRobotAdapter:
        """Maps engine actions to ROS 2 action goals and results back to engine results."""

        def __init__(self, node: Node, robots: list[str]):
            self.node = node
            self.engine: TaskEngine | None = None
            self.clients = {}
            self.handles: dict[str, object] = {}
            # Goals whose robot-side server is not up yet (robot still starting, or relaunched mid-task):
            # held and resent instead of burning a task attempt.
            self.waiting: dict[str, tuple] = {}
            self.cmd_vel = {}
            for robot in robots:
                ns = f"/{robot}"
                self.clients[robot] = {
                    "navigate": ActionClient(node, NavigateThroughPoses, f"{ns}/navigate_through_poses"),
                    "pick": ActionClient(node, PickItem, f"{ns}/pick_item"),
                    "place": ActionClient(node, PlaceItem, f"{ns}/place_item"),
                    "observe": ActionClient(node, ObserveSlot, f"{ns}/observe_slot"),
                    "dock": ActionClient(node, Dock, f"{ns}/dock"),
                    "undock": ActionClient(node, Dock, f"{ns}/dock"),
                    "explore": ActionClient(node, ExploreStore, f"{ns}/explore"),
                }
                self.cmd_vel[robot] = node.create_publisher(Twist, f"{ns}/cmd_vel", 10)

        def _pose(self, pose: dict) -> PoseStamped:
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = float(pose["x"]), float(pose["y"])
            msg.pose.orientation.z, msg.pose.orientation.w = math.sin(pose["yaw"] / 2), math.cos(pose["yaw"] / 2)
            return msg

        def _goal(self, action: str, request: dict):
            if action == "navigate":
                goal = NavigateThroughPoses.Goal()
                goal.poses = [self._pose(p) for p in [*request["waypoints"], request["goal"]]]
                return goal
            if action == "pick":
                return PickItem.Goal(task_id=request["task_id"], pick_id=request["pick_id"], source=request["source"],
                                     source_kind=request["source_kind"], marker_id=int(request.get("marker_id") or -1),
                                     sku_id=request["sku_id"], tool=request["tool"], grip_force=request["grip_force"] or "MEDIUM",
                                     shape=request["shape"], size_m=[float(v) for v in request["size_m"]],
                                     mass_kg=float(request["mass_kg"]), attempt_no=int(request["attempt_no"]))
            if action == "place":
                return PlaceItem.Goal(task_id=request["task_id"], pick_id=request["pick_id"],
                                      target_kind=request["target_kind"], target=request["target"],
                                      compartment=request.get("compartment") or "",
                                      marker_id=int(request.get("marker_id") or -1), sku_id=request["sku_id"],
                                      tool=request["tool"])
            if action == "observe":
                return ObserveSlot.Goal(location_id=request["location_id"], marker_id=int(request["marker_id"] or -1),
                                        mode=request["mode"])
            if action in ("dock", "undock"):
                return Dock.Goal(station=request.get("station") or "", undock=action == "undock")
            if action == "explore":
                return ExploreStore.Goal(max_duration_s=float(request["max_duration_s"]), min_frontier_size_m=0.4)
            raise ValueError(action)

        SERVER_WAIT_S = 120.0

        def start(self, robot_id: str, action: str, request: dict, action_id: str) -> None:
            client = self.clients[robot_id][action]
            if not client.server_is_ready():
                waited_since = self.waiting.get(action_id, (None,) * 4 + (time.monotonic(),))[4]
                if time.monotonic() - waited_since > self.SERVER_WAIT_S:
                    self.waiting.pop(action_id, None)
                    self.engine.submit_result(action_id, {"outcome": "FAILURE",
                                                          "failure_reason": f"{action} server not ready"})
                else:
                    self.waiting[action_id] = (robot_id, action, request, action_id, waited_since)
                return
            self.waiting.pop(action_id, None)
            future = client.send_goal_async(self._goal(action, request))
            future.add_done_callback(lambda f: self._accepted(f, robot_id, action, action_id, request))

        def resend_waiting(self) -> None:
            for robot_id, action, request, action_id, _ in list(self.waiting.values()):
                self.start(robot_id, action, request, action_id)

        def _accepted(self, future, robot_id, action, action_id, request):
            handle = future.result()
            if not handle.accepted:
                self.engine.submit_result(action_id, {"outcome": "FAILURE", "failure_reason": "goal rejected"})
                return
            self.handles[action_id] = handle
            handle.get_result_async().add_done_callback(lambda f: self._done(f, action, action_id, request))

        def _done(self, future, action, action_id, request):
            self.handles.pop(action_id, None)
            response = future.result()
            status, result = response.status, response.result
            if status == 5:  # CANCELED
                self.engine.submit_result(action_id, {"outcome": "CANCELLED"})
                return
            if action == "navigate":
                waypoints = [*request["waypoints"], request["goal"]]
                distance = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(waypoints, waypoints[1:]))
                outcome = {"outcome": "SUCCESS" if status == 4 else "FAILURE", "distance_m": distance,
                           "failure_reason": None if status == 4 else f"nav2 status {status}"}
            elif action == "pick":
                outcome = {"outcome": result.outcome, "failure_reason": result.failure_reason or None,
                           "grasp_attempted": result.grasp_attempted, "grasp_verified": result.grasp_verified,
                           "tool": result.tool, "verification": result.verification, "confidence": result.confidence}
            elif action == "place":
                outcome = {"outcome": result.outcome, "verified": result.verified,
                           "item_in_gripper": result.item_in_gripper, "failure_reason": result.failure_reason or None,
                           "verification": result.verification}
            elif action == "observe":
                outcome = {"outcome": result.outcome, "classification": result.classification,
                           "confidence": result.confidence, "free_positions": result.free_positions
                           if result.free_positions >= 0 else None, "failure_reason": result.failure_reason or None}
            elif action in ("dock", "undock"):
                outcome = {"outcome": "SUCCESS" if result.success else "FAILURE", "failure_reason": result.failure_reason}
            else:
                outcome = {"outcome": "SUCCESS", "coverage_m2": result.explored_area_m2,
                           "frontiers_remaining": result.frontiers_remaining,
                           "unreachable_regions": list(result.unreachable_regions), "failure_reason": result.failure_reason}
            self.engine.submit_result(action_id, outcome)

        def cancel(self, robot_id: str, action_id: str) -> None:
            handle = self.handles.get(action_id)
            if handle is not None:
                handle.cancel_goal_async()
            elif self.waiting.pop(action_id, None):
                self.engine.submit_result(action_id, {"outcome": "CANCELLED"})

        def stop_all(self) -> None:
            for handle in list(self.handles.values()):
                handle.cancel_goal_async()
            for action_id in list(self.waiting):
                self.waiting.pop(action_id)
                self.engine.submit_result(action_id, {"outcome": "CANCELLED"})
            for publisher in self.cmd_vel.values():
                publisher.publish(Twist())

    class Orchestrator(Node):
        def __init__(self):
            super().__init__("orchestrator")
            run_dir = Path(self.declare_parameter("run_dir", "").value)
            tick_hz = self.declare_parameter("tick_hz", 2.0).value
            self.conn = open_run_database(run_dir, create=True)
            manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
            resolved = yaml.safe_load((run_dir / "resolved.yaml").read_text(encoding="utf-8"))
            hardware = yaml.safe_load((run_dir / "hardware.yaml").read_text(encoding="utf-8"))
            self.clock_source = "sim" if self.get_parameter("use_sim_time").value else "wall"
            self.last_t = self.now()
            self.events = EventSink(self.conn, start_run(self.conn, clock_source=self.clock_source, t=self.last_t))
            robots = [robot["id"] for robot in manifest["robots"]]
            self.adapter = RosRobotAdapter(self, robots)
            self.engine = TaskEngine(self.conn, manifest, resolved, hardware, self.adapter, events=self.events)
            self.adapter.engine = self.engine
            for robot in robots:
                self.create_subscription(RobotStatus, f"/{robot}/status", lambda m, r=robot: self._status(r, m), 10)
            self.reservations = self.create_publisher(AisleReservation, "/openaisle/aisle_reservations", 10)
            self.create_service(SetOperatingMode, "/openaisle/set_operating_mode", self._set_mode)
            self.create_service(AcquireAisle, "/openaisle/acquire_aisle", self._acquire)
            self.create_service(ReleaseAisle, "/openaisle/release_aisle", self._release)
            ActionServer(self, RestockSlot, "/openaisle/restock_slot", self._restock)
            self.create_timer(1.0 / tick_hz, self._tick)
            self.create_timer(1.0, self._publish_reservations)
            self.get_logger().info(f"orchestrating {len(robots)} robots from {run_dir}")

        def now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _tick(self):
            t = self.now()
            if t + 1.0 < self.last_t:
                self.get_logger().warn("clock moved backwards; starting a new analytics run")
                self.events.flush()
                self.events.run_id = start_run(self.conn, clock_source=self.clock_source, t=t, note="clock reset")
            self.last_t = t
            self.adapter.resend_waiting()
            self.engine.tick(t)

        def _status(self, robot: str, msg: RobotStatus):
            report = {"pose": {"x": msg.pose.x, "y": msg.pose.y, "yaw": msg.pose.theta, "frame": msg.header.frame_id,
                               "t": msg.pose_stamp} if msg.localized else {},
                      "localized": msg.localized, "nav_ready": msg.nav_ready, "manip_ready": msg.manip_ready,
                      "active_tool": msg.active_tool or None, "charging": msg.charging, "estopped": msg.estopped,
                      "battery_pct": None if math.isnan(msg.battery_pct) else round(msg.battery_pct, 2),
                      "battery_source": msg.battery_source or None, "fault": msg.fault or None,
                      "aisle_id": self.engine.locks.aisle_at(msg.pose.x, msg.pose.y) if msg.localized else None}
            self.engine.on_robot_status(robot, report, self.now())

        def _set_mode(self, request, response):
            try:
                set_mode(self.conn, request.mode, actor=request.actor or "ros", reason=request.reason)
                response.accepted, response.message = True, f"mode {request.mode}"
            except ValueError as error:
                response.accepted, response.message = False, str(error)
            return response

        def _acquire(self, request, response):
            result = self.engine.locks.acquire(request.aisle_id, request.robot_id, self.now())
            response.granted, response.reason = result["granted"], result["reason"]
            response.token, response.lease_expires = result.get("token") or "", result.get("lease_expires_t") or 0.0
            return response

        def _release(self, request, response):
            response.released = self.engine.locks.release(request.aisle_id, request.robot_id, request.token or None,
                                                          self.now())
            return response

        def _publish_reservations(self):
            for row in self.engine.locks.snapshot():
                if not row["lockable"]:
                    continue
                self.reservations.publish(AisleReservation(aisle_id=row["aisle_id"], state=row["state"] or "FREE",
                                                           robot_id=row["locked_by_robot_id"] or "",
                                                           lease_expires=row["lease_expires_t"] or 0.0))

        def _restock(self, goal_handle):
            goal = goal_handle.request
            result = RestockSlot.Result()
            created = self.engine.replenishment.create(goal.destination, trigger=goal.priority or "MANUAL",
                                                       t=self.now(), requested_by="ros")
            task = created.get("task") or ({"task_id": created["task_id"]} if created.get("created") else None)
            if task is None:
                result.final_state, result.failure_reason = "NOT_SCHEDULED", created.get("reason", "")
                goal_handle.succeed()
                return result
            # The engine advances the task on its own timer; report the state it reached.
            row = self.conn.execute("SELECT * FROM replenishment_tasks WHERE task_id = ?", (task["task_id"],)).fetchone()
            goal_handle.publish_feedback(RestockSlot.Feedback(phase=row["state"], verified_count=row["completed_qty"]))
            result.final_state = row["state"]
            result.completed_quantity = row["completed_qty"]
            result.failure_reason = "accepted; track progress with GET /api/replenishment/tasks" if row["state"] not in (
                "COMPLETED", "FAILED", "CANCELLED") else (row["failure_reason"] or "")
            goal_handle.succeed()
            return result

    rclpy.init()
    node = Orchestrator()
    try:
        rclpy.spin(node)
    finally:
        node.engine.events.flush()
        node.destroy_node()
        rclpy.shutdown()
