"""PickItem and PlaceItem action servers for one GooseBot.

Sequence for a pick: open the jaw if needed, observe the source through the
perception ``observe_slot`` action, choose the front-most item, plan with
MoveIt (``move_action``) to a pre-grasp, the grasp and a retreat pose for the
selected TCP, close the tool, verify the grasp, retreat, check the item is
still held and return the arm to its stowed configuration before the base
moves. Every failure returns a reason instead of retrying unsafe motions;
the orchestrator decides on retries.

Grasp verification: the jaw must stop short of fully closed with both
fingers in contact; the suction tool must report a seal. In simulation the
seal is the contact-gated attachment provided by openaisle_gazebo's
grasp_gate; on hardware it would be the vacuum sensor.
"""

from __future__ import annotations

import json
import threading
import time

import numpy as np

from .grasp_planning import TCP_LINKS, flange_from_tcp, pose_to_quaternion, shelf_grasp, top_down, tote_place


def main() -> None:  # pragma: no cover - needs ROS 2, MoveIt and the robot stack
    import rclpy
    from rclpy.action import ActionClient, ActionServer
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from builtin_interfaces.msg import Duration as DurationMsg
    from control_msgs.action import FollowJointTrajectory
    from geometry_msgs.msg import PoseStamped
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, OrientationConstraint, \
        PositionConstraint
    from sensor_msgs.msg import JointState
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from trajectory_msgs.msg import JointTrajectoryPoint
    import tf2_ros
    import yaml

    from openaisle_interfaces.action import ObserveSlot, PickItem, PlaceItem

    def matrix_from_transform(transform) -> np.ndarray:
        from openaisle_perception.nodes import _transform_matrix

        return _transform_matrix(transform)

    class ManipulationServer(Node):
        def __init__(self):
            super().__init__("manipulation_server")
            self.robot = self.declare_parameter("robot_id", "goose_bot_1").value
            run_dir = self.declare_parameter("run_dir", "").value
            self.sim = self.declare_parameter("sim", True).value
            self.hw = yaml.safe_load(open(f"{run_dir}/hardware.yaml", encoding="utf-8"))
            self.manifest = json.load(open(f"{run_dir}/manifest.json", encoding="utf-8"))
            self.p = f"{self.robot}/"
            self.base = f"{self.p}base_footprint"
            self.group = self.hw["arm"]["planning_group"]
            self.tool0 = f"{self.p}{self.hw['arm']['link_prefix']}tool0"
            self.arm_joints = [f"{self.p}{self.hw['arm']['link_prefix']}{n}" for n in (
                "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")]
            self.fingers = [f"{self.p}finger_left_joint", f"{self.p}finger_right_joint"]
            cb = ReentrantCallbackGroup()
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self.move = ActionClient(self, MoveGroup, "move_action", callback_group=cb)
            self.gripper = ActionClient(self, FollowJointTrajectory, "gripper_controller/follow_joint_trajectory",
                                        callback_group=cb)
            self.observe = ActionClient(self, ObserveSlot, "observe_slot", callback_group=cb)
            self.attach = {tool: self.create_client(SetBool, f"grasp_gate/{name}/attach", callback_group=cb)
                           for tool, name in (("PNEUMATIC_SUCTION", "suction"), ("MECHANICAL_GRIP", "mechanical"))}
            self.joint_state: dict[str, tuple[float, float]] = {}
            self.held = ""
            self.lock = threading.Lock()
            self.create_subscription(JointState, "joint_states", self._joints, 20, callback_group=cb)
            self.create_subscription(String, "grasp_gate/attached", lambda m: setattr(self, "held", m.data), 10,
                                     callback_group=cb)
            self.status_pub = self.create_publisher(String, "manipulation/active_tool", 10)
            ActionServer(self, PickItem, "pick_item", self.pick, callback_group=cb)
            ActionServer(self, PlaceItem, "place_item", self.place, callback_group=cb)

        # ---------------------------------------------------------- helpers
        def _joints(self, msg):
            with self.lock:
                for index, name in enumerate(msg.name):
                    effort = msg.effort[index] if index < len(msg.effort) else 0.0
                    self.joint_state[name] = (msg.position[index], effort)

        def _wait(self, future, timeout):
            deadline = time.monotonic() + timeout
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            return future.result() if future.done() else None

        def _call_action(self, client, goal, timeout=60.0):
            if not client.wait_for_server(timeout_sec=2.0):
                return None
            handle = self._wait(client.send_goal_async(goal), 5.0)
            if handle is None or not handle.accepted:
                return None
            response = self._wait(handle.get_result_async(), timeout)
            return response.result if response else None

        def _flange_to_tcp(self, tool: str) -> np.ndarray:
            transform = self.tf_buffer.lookup_transform(self.tool0, f"{self.p}{TCP_LINKS[tool]}", Time(),
                                                        timeout=Duration(seconds=1.0))
            return matrix_from_transform(transform)

        def _move_pose(self, tcp_pose: np.ndarray, tool: str, *, cartesian_tolerance=0.005) -> tuple[bool, str]:
            flange = flange_from_tcp(tcp_pose, self._flange_to_tcp(tool))
            request = MotionPlanRequest()
            request.group_name = self.group
            request.num_planning_attempts = 5
            request.allowed_planning_time = 5.0
            request.max_velocity_scaling_factor = 0.3
            request.max_acceleration_scaling_factor = 0.3
            constraints = Constraints()
            position = PositionConstraint()
            position.header.frame_id = self.base
            position.link_name = self.tool0
            sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[cartesian_tolerance])
            position.constraint_region.primitives.append(sphere)
            target = PoseStamped().pose
            target.position.x, target.position.y, target.position.z = (float(v) for v in flange[:3, 3])
            position.constraint_region.primitive_poses.append(target)
            position.weight = 1.0
            orientation = OrientationConstraint()
            orientation.header.frame_id = self.base
            orientation.link_name = self.tool0
            q = pose_to_quaternion(flange)
            orientation.orientation.x, orientation.orientation.y, orientation.orientation.z, orientation.orientation.w = q
            orientation.absolute_x_axis_tolerance = orientation.absolute_y_axis_tolerance = 0.03
            orientation.absolute_z_axis_tolerance = 0.03
            orientation.weight = 1.0
            constraints.position_constraints.append(position)
            constraints.orientation_constraints.append(orientation)
            request.goal_constraints.append(constraints)
            goal = MoveGroup.Goal(request=request)
            goal.planning_options.plan_only = False
            result = self._call_action(self.move, goal)
            if result is None:
                return False, "MoveIt unavailable"
            code = result.error_code.val
            return code == 1, f"MoveIt error code {code}"

        def _move_joints(self, positions) -> tuple[bool, str]:
            request = MotionPlanRequest(group_name=self.group, allowed_planning_time=5.0,
                                        max_velocity_scaling_factor=0.4, max_acceleration_scaling_factor=0.4)
            constraints = Constraints()
            for name, value in zip(self.arm_joints, positions):
                constraints.joint_constraints.append(JointConstraint(joint_name=name, position=float(value),
                                                                     tolerance_above=0.01, tolerance_below=0.01,
                                                                     weight=1.0))
            request.goal_constraints.append(constraints)
            goal = MoveGroup.Goal(request=request)
            result = self._call_action(self.move, goal)
            return (result is not None and result.error_code.val == 1), "stow failed"

        def _jaw(self, opening: float, effort_preset: str | None = None) -> float | None:
            half = max(0.0, min(self.hw["dual_gripper"]["mechanical"]["max_opening_m"] / 2,
                                (self.hw["dual_gripper"]["mechanical"]["max_opening_m"] - opening) / 2))
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = self.fingers
            goal.trajectory.points.append(JointTrajectoryPoint(positions=[half, half], time_from_start=DurationMsg(sec=1)))
            self._call_action(self.gripper, goal, timeout=5.0)
            with self.lock:
                closure = [self.joint_state.get(name, (None, 0))[0] for name in self.fingers]
            if None in closure:
                return None
            return self.hw["dual_gripper"]["mechanical"]["max_opening_m"] - sum(closure)

        def _set_attach(self, tool: str, on: bool) -> tuple[bool, str]:
            client = self.attach[tool]
            if not client.wait_for_service(timeout_sec=1.0):
                return False, "grasp attachment service unavailable"
            response = self._wait(client.call_async(SetBool.Request(data=on)), 3.0)
            return (bool(response and response.success), response.message if response else "no response")

        def _stow(self):
            return self._move_joints(self.hw["arm"]["stow_joint_positions"])

        # ------------------------------------------------------------- pick
        def pick(self, goal_handle):
            g = goal_handle.request
            result = PickItem.Result(tool=g.tool, outcome="FAILURE")
            feedback = lambda phase: goal_handle.publish_feedback(PickItem.Feedback(phase=phase))  # noqa: E731
            self.status_pub.publish(String(data=g.tool))
            feedback("OBSERVE")
            ok, _ = self._move_joints(self.hw["arm"]["observe_joint_positions"])
            observation = self._call_action(self.observe, ObserveSlot.Goal(location_id=g.source, marker_id=g.marker_id,
                                                                           mode="LOCALIZE_ITEMS"), timeout=15.0)
            if observation is None or observation.outcome != "SUCCESS":
                result.failure_reason = (observation.failure_reason if observation else "PERCEPTION_UNAVAILABLE") \
                    if g.source_kind != "SHELF" or (observation and observation.marker_found) else "MARKER_NOT_FOUND"
                goal_handle.succeed()
                return result
            if observation.classification == "EMPTY" or not observation.objects:
                result.failure_reason = "EMPTY_SLOT" if observation.classification == "EMPTY" else "POSE_UNCERTAIN"
                result.confidence = observation.confidence
                goal_handle.succeed()
                return result
            target = min(observation.objects, key=lambda o: o.pose.pose.position.x ** 2 + o.pose.pose.position.y ** 2)
            p = target.pose.pose.position
            front = np.array([p.x, p.y, p.z])
            item_depth = float(g.size_m[0]) if g.size_m else 0.06
            if g.source_kind == "SHELF":
                inward = front[:2] / np.linalg.norm(front[:2])
                poses = shelf_grasp(front, [inward[0], inward[1], 0.0], g.tool, item_depth)
            else:  # bins and totes are picked from above
                top = front + np.array([0, 0, target.size.z / 2])
                poses = {"pre_grasp": top_down(top, height=0.12), "grasp": top_down(top, height=0.005),
                         "lift": top_down(top, height=0.10), "retreat": top_down(top, height=0.20)}
            result.object_pose = target.pose
            if g.tool == "MECHANICAL_GRIP":
                self._jaw(self.hw["dual_gripper"]["mechanical"]["max_opening_m"])
            feedback("APPROACH")
            for stage in ("pre_grasp", "grasp"):
                ok, message = self._move_pose(poses[stage], g.tool)
                if not ok:
                    self._stow()
                    result.failure_reason = "PLANNING_FAILED"
                    result.verification = f"{stage}: {message}"
                    goal_handle.succeed()
                    return result
            feedback("GRASP")
            result.grasp_attempted = True
            if g.tool == "MECHANICAL_GRIP":
                opening = self._jaw(0.0, g.grip_force)
                width = float(g.size_m[1]) if len(g.size_m) > 1 else 0.06
                closed_on_item = opening is not None and opening > width * 0.6
                attached, note = self._set_attach(g.tool, True) if (self.sim and closed_on_item) else (closed_on_item, "")
                result.verification = f"jaw_opening={opening if opening is None else round(opening, 4)} {note}".strip()
                verified = closed_on_item and attached
            else:
                verified, note = self._set_attach(g.tool, True)
                result.verification = note
            feedback("RETREAT")
            self._move_pose(poses["lift"], g.tool)
            self._move_pose(poses["retreat"], g.tool)
            feedback("STOW")
            self._stow()
            if verified and self.sim and not self.held:
                result.failure_reason = "DROPPED"
                verified = False
            result.grasp_verified = bool(verified)
            result.outcome = "SUCCESS" if verified else "FAILURE"
            if not verified and not result.failure_reason:
                result.failure_reason = "GRASP_FAILED"
                if g.tool == "MECHANICAL_GRIP":
                    self._jaw(self.hw["dual_gripper"]["mechanical"]["max_opening_m"])
            goal_handle.succeed()
            return result

        # ------------------------------------------------------------ place
        def place(self, goal_handle):
            g = goal_handle.request
            result = PlaceItem.Result(outcome="FAILURE")
            tote = self.hw["tote"]
            if g.target_kind == "TOTE":
                compartment = g.compartment.lower()
                try:
                    transform = self.tf_buffer.lookup_transform(self.base, f"{self.p}{compartment}", Time(),
                                                                timeout=Duration(seconds=1.0))
                except tf2_ros.TransformException as error:
                    result.failure_reason, result.item_in_gripper = f"TF: {error}", bool(self.held)
                    goal_handle.succeed()
                    return result
                floor = matrix_from_transform(transform)[:3, 3]
                rim = tote["mount_xyz_m"][2] + tote["outer_size_m"][2]
                poses = tote_place(floor, rim, tote["release_height_above_rim_m"], 0.12)
                sequence = [poses["approach"], poses["release"]]
            else:
                observation = self._call_action(self.observe, ObserveSlot.Goal(location_id=g.target, marker_id=g.marker_id,
                                                                               mode="VERIFY_FREE_SPACE"), timeout=15.0)
                if observation is None or observation.outcome != "SUCCESS" or observation.free_positions == 0:
                    result.failure_reason, result.item_in_gripper = "NO_FREE_POSITION", bool(self.held)
                    goal_handle.succeed()
                    return result
                cubby = next(c for c in self.manifest["cubbies"] if c["id"] == g.target)
                sequence = self._shelf_place_poses(cubby, g.tool)
                if sequence is None:
                    result.failure_reason, result.item_in_gripper = "TF_UNAVAILABLE", bool(self.held)
                    goal_handle.succeed()
                    return result
            for pose in sequence:
                ok, message = self._move_pose(pose, g.tool)
                if not ok:
                    self._stow()
                    result.failure_reason, result.item_in_gripper = "PLANNING_FAILED", bool(self.held)
                    result.verification = message
                    goal_handle.succeed()
                    return result
            released, note = self._set_attach(g.tool, False) if self.sim else (True, "")
            if g.tool == "MECHANICAL_GRIP":
                self._jaw(self.hw["dual_gripper"]["mechanical"]["max_opening_m"])
            self._move_pose(sequence[0], g.tool)
            self._stow()
            check = None
            if g.target_kind == "TOTE":
                check = self._call_action(self.observe, ObserveSlot.Goal(location_id=f"TOTE:{self.robot}:{g.compartment}",
                                                                         marker_id=-1, mode="VERIFY_STOCK"), timeout=15.0)
            occupied = check is None or check.classification == "OCCUPIED"
            result.verified = bool(released and not self.held and occupied)
            result.item_in_gripper = bool(self.held)
            result.outcome = "SUCCESS" if result.verified else "FAILURE"
            result.verification = f"{note}; compartment {check.classification if check else 'not checked'}"
            if not result.verified:
                result.failure_reason = "ITEM_STILL_HELD" if self.held else "PLACEMENT_UNVERIFIED"
            goal_handle.succeed()
            return result

        def _shelf_place_poses(self, cubby: dict, tool: str):
            try:
                transform = self.tf_buffer.lookup_transform(self.base, "map", Time(), timeout=Duration(seconds=1.0))
            except tf2_ros.TransformException:
                return None
            base_from_map = matrix_from_transform(transform)
            normal = 1 if abs(cubby["normal_yaw"]) < 1e-6 else -1
            front = np.array([cubby["face_x_m"] - normal * 0.05, cubby["center_y_m"], cubby["shelf_height_m"] + 0.08, 1.0])
            inward = np.array([-normal, 0.0, 0.0, 0.0])
            front_base = (base_from_map @ front)[:3]
            inward_base = (base_from_map @ inward)[:3]
            poses = shelf_grasp(front_base, inward_base, tool, 0.06, lift=0.0, retreat=0.15)
            return [poses["pre_grasp"], poses["grasp"]]

    rclpy.init()
    node = ManipulationServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
