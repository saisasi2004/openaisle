"""SIMULATION ONLY: contact-gated grasp attachment for Gazebo.

Gazebo's contact physics cannot hold a suction seal, and friction grasps of
small rigid bodies are unreliable, so the simulated grippers hold items with a
fixed joint. This node creates that joint only when the gripper's contact
sensor currently reports touching a specific item model (an ``item_*`` model
from the generated world), and removes it on command. It never moves an
object to the gripper: with no verified contact, the attach request fails.

ROS interface (namespaced per robot):
  ~/attach  std_srvs/SetBool   data=true attaches the touched item for tool
                               ``tool`` parameter (suction or mechanical);
                               data=false releases it
  ~/attached std_msgs/String   model currently held ("" when none)

Gazebo interface: listens to the contact topics directly and adds a
DetachableJoint system to the robot model through the world's
``entity/system/add`` service, then detaches through its topic.
"""

from __future__ import annotations

import threading
import time


def touched_items(contacts, robot_model: str) -> set[str]:
    """Item models touching the given contact message (gz.msgs.Contacts)."""
    names = set()
    for contact in contacts.contact:
        for collision in (contact.collision1.name, contact.collision2.name):
            model = collision.split("::")[0]
            if model.startswith("item_") and model != robot_model:
                names.add(model)
    return names


def main() -> None:  # pragma: no cover - needs ROS 2 and Gazebo
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_pb2 import Entity
    from gz.transport13 import Node as GzNode

    class GraspGate(Node):
        def __init__(self):
            super().__init__("grasp_gate")
            self.robot = self.declare_parameter("robot_id", "goose_bot_1").value
            self.world = self.declare_parameter("world", "openaisle").value
            self.contact_window_s = self.declare_parameter("contact_window_s", 0.3).value
            self.gz = GzNode()
            self.lock = threading.Lock()
            self.touching: dict[str, dict[str, float]] = {"suction": {}, "mechanical": {}}
            self.attached: tuple[str, str] | None = None
            self.count = 0
            ns = f"/{self.robot}"
            self.gz.subscribe(Contacts, f"{ns}/suction_contact", lambda msg: self._contact("suction", msg))
            for side in ("left", "right"):
                self.gz.subscribe(Contacts, f"{ns}/finger_{side}_contact", lambda msg, s=side: self._contact(f"mechanical_{s}", msg))
            self.pub = self.create_publisher(String, "attached", 10)
            for tool in ("suction", "mechanical"):
                self.create_service(SetBool, f"{tool}/attach", lambda req, res, t=tool: self._attach(t, req, res))
            self.create_timer(0.5, lambda: self.pub.publish(String(data=self.attached[1] if self.attached else "")))

        def _contact(self, source: str, msg) -> None:
            now = time.monotonic()
            with self.lock:
                for model in touched_items(msg, self.robot):
                    self.touching.setdefault(source, {})[model] = now

        def _candidates(self, tool: str) -> set[str]:
            now = time.monotonic()
            fresh = lambda source: {m for m, t in self.touching.get(source, {}).items() if now - t <= self.contact_window_s}  # noqa: E731
            if tool == "suction":
                return fresh("suction")
            return fresh("mechanical_left") & fresh("mechanical_right")  # both jaws must touch the same item

        def _attach(self, tool: str, request, response):
            ns = f"/{self.robot}"
            if not request.data:
                if self.attached:
                    self.gz.advertise(f"{ns}/grasp/detach_{self.count}", Empty).publish(Empty())
                    response.message = f"released {self.attached[1]}"
                    self.attached = None
                else:
                    response.message = "nothing attached"
                response.success = True
                return response
            with self.lock:
                candidates = self._candidates(tool)
            if self.attached:
                response.success, response.message = False, f"already holding {self.attached[1]}"
            elif len(candidates) != 1:
                response.success = False
                response.message = "no verified contact with an item" if not candidates else \
                    f"contact with several items {sorted(candidates)}; refusing to attach"
            else:
                model = candidates.pop()
                self.count += 1
                parent = f"{self.robot}/suction_cups" if tool == "suction" else f"{self.robot}/finger_left"
                request_msg = EntityPlugin_V()
                request_msg.entity.CopyFrom(Entity(name=self.robot, type=Entity.MODEL))
                plugin = request_msg.plugins.add()
                plugin.name = "gz::sim::systems::DetachableJoint"
                plugin.filename = "gz-sim-detachable-joint-system"
                plugin.innerxml = (f"<parent_link>{parent}</parent_link><child_model>{model}</child_model>"
                                   f"<child_link>body</child_link><detach_topic>{ns}/grasp/detach_{self.count}</detach_topic>")
                ok, reply = self.gz.request(f"/world/{self.world}/entity/system/add", request_msg, EntityPlugin_V,
                                            Boolean, 2000)
                response.success = bool(ok and reply.data)
                response.message = f"attached {model}" if response.success else "Gazebo refused the attachment"
                if response.success:
                    self.attached = (tool, model)
            return response

    rclpy.init()
    node = GraspGate()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
