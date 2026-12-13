"""SIMULATION ONLY: Gazebo plumbing shared by the fleet.

1. On-demand item physics. Shelf items rest as static bodies so hundreds of
   products do not slow the simulation. ``/sim/activate_location`` replaces
   the static items stored at a location with identical dynamic models at the
   same poses (remove + create), so a robot can grasp them. Items are never
   moved by this; they only start obeying physics.
2. Contact-gated grasps. Gazebo cannot hold a suction seal and friction grasps
   of small rigid bodies are unreliable, so a held item is fixed to the tool
   with a runtime DetachableJoint. ``/<robot>/grasp_gate/<tool>/attach`` with
   data=true attaches only if the tool's contact sensor currently touches
   exactly one item (both fingers for the jaw); data=false detaches.

Contact data come from Gazebo's default per-sensor topics; the joint is
added with the robot model's entity id (name lookups attach to the world).
"""

from __future__ import annotations

import json
import threading
import time


def _request_worker(connection) -> None:  # pragma: no cover - needs Gazebo
    """Serve Gazebo service requests from a process that has no subscriptions of its own.

    Requests made from the node process occasionally time out while its contact-sensor
    callbacks are busy, so world edits (create, remove, add system) are made here.
    """
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
    from gz.transport13 import Node as GzNode

    types = {"Entity": Entity, "EntityFactory": EntityFactory, "EntityPlugin_V": EntityPlugin_V}
    node = GzNode()
    while True:
        job = connection.recv()
        if job is None:
            return
        service, type_name, payload, timeout = job
        request = types[type_name]()
        request.ParseFromString(payload)
        ok, reply = node.request(service, request, types[type_name], Boolean, timeout)
        connection.send((bool(ok), bool(reply.data)))


class GzRequester:  # pragma: no cover - needs Gazebo
    """Blocking Gazebo service calls through the helper process, one at a time."""

    def __init__(self):
        import multiprocessing

        context = multiprocessing.get_context("spawn")
        self.connection, child = context.Pipe()
        self.process = context.Process(target=_request_worker, args=(child,), daemon=True)
        self.process.start()
        self.lock = threading.Lock()

    def request(self, service: str, message, timeout_ms: int) -> tuple[bool, bool]:
        with self.lock:
            self.connection.send((service, type(message).__name__, message.SerializeToString(), timeout_ms))
            return self.connection.recv()

    def close(self) -> None:
        self.connection.send(None)
        self.process.join(timeout=2.0)


def touched_items(contacts, robot: str) -> set[str]:
    names = set()
    for contact in contacts.contact:
        for collision in (contact.collision1.name, contact.collision2.name):
            model = collision.split("::")[0]
            if model.startswith("item_") and model != robot:
                names.add(model)
    return names


def main() -> None:  # pragma: no cover - needs ROS 2 and Gazebo
    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode

    from openaisle_interfaces.srv import ActivateLocation

    class SimWorld(Node):
        def __init__(self):
            super().__init__("sim_world")
            run_dir = self.declare_parameter("run_dir", "").value
            self.world = self.declare_parameter("world", "openaisle").value
            self.window = self.declare_parameter("contact_window_s", 0.4).value
            attachables = json.load(open(f"{run_dir}/sim_attachables.json", encoding="utf-8"))
            manifest = json.load(open(f"{run_dir}/manifest.json", encoding="utf-8"))
            self.items = {item["model"]: item for item in attachables["items"]}
            self.static = set(self.items) if attachables.get("item_physics") == "on_demand" else set()
            self.displays: dict[str, list[str]] = {}
            for model in sorted(self.static):
                self.displays.setdefault(self.items[model]["display"], []).append(model)
            # Rebuilt displays get a fresh entity name so a removal still in progress cannot clash with it.
            self.display_names = {display: display for display in self.displays}
            self.rebuilds = 0
            self.robots = [robot["id"] for robot in manifest["robots"]]
            self.gz = GzNode()
            self.requests = GzRequester()
            self.lock = threading.Lock()
            self.activate_lock = threading.Lock()  # one display rebuild at a time across robots
            self.ids: dict[str, int] = {}
            self.touching: dict[tuple[str, str], dict[str, float]] = {}
            self.attached: dict[str, tuple[str, int] | None] = {robot: None for robot in self.robots}
            self.joint_count = 0
            self.detachers = {}
            self.subscribed: set[str] = set()
            # Robot entity ids come from the dynamic-pose stream (moving models only). The full
            # pose/info stream carries every static shelf part and would swamp this process.
            self.pose_topic = f"/world/{self.world}/dynamic_pose/info"
            self.gz.subscribe(Pose_V, self.pose_topic, self._poses)
            cb = ReentrantCallbackGroup()
            self.create_service(ActivateLocation, "/sim/activate_location", self._activate, callback_group=cb)
            self.publishers_ = {}
            for robot in self.robots:
                self.publishers_[robot] = self.create_publisher(String, f"/{robot}/grasp_gate/attached", 10)
                for tool in ("suction", "mechanical"):
                    self.create_service(SetBool, f"/{robot}/grasp_gate/{tool}/attach",
                                        lambda req, res, r=robot, t=tool: self._attach(r, t, req, res), callback_group=cb)
            self.create_timer(2.0, self._discover_contacts, callback_group=cb)
            self.create_timer(0.5, self._publish_attached, callback_group=cb)

        def _poses(self, msg):
            with self.lock:
                if len(self.ids) == len(self.robots):
                    return
                for pose in msg.pose:
                    if pose.name in self.robots:
                        self.ids[pose.name] = pose.id

        def _discover_contacts(self):
            with self.lock:
                known = len(self.ids) == len(self.robots)
            if known and self.pose_topic:
                self.gz.unsubscribe(self.pose_topic)
                self.pose_topic = ""
                self.get_logger().info(f"robot entity ids {self.ids}")
            if len(self.subscribed) == 3 * len(self.robots):
                return
            for topic in self.gz.topic_list():
                if not topic.endswith("/contact") or topic in self.subscribed:
                    continue
                for robot in self.robots:
                    for source in ("suction_contact", "finger_left_contact", "finger_right_contact"):
                        if f"{robot}_{source}" in topic:
                            self.gz.subscribe(Contacts, topic, lambda m, r=robot, s=source: self._contact(r, s, m))
                            self.subscribed.add(topic)
                            self.get_logger().info(f"contact sensor {robot}/{source} on {topic}")

        def _contact(self, robot, source, msg):
            now = time.monotonic()
            with self.lock:
                bucket = self.touching.setdefault((robot, source), {})
                for model in touched_items(msg, robot):
                    bucket[model] = now

        def _fresh(self, robot, source):
            now = time.monotonic()
            with self.lock:
                return {m for m, t in self.touching.get((robot, source), {}).items() if now - t <= self.window}

        def _publish_attached(self):
            for robot, held in self.attached.items():
                self.publishers_[robot].publish(String(data=held[0] if held else ""))

        def _call(self, service, message, what, attempts=3, timeout=5000) -> bool:
            for attempt in range(attempts):
                started = time.monotonic()
                ok, data = self.requests.request(f"/world/{self.world}/{service}", message, timeout)
                if ok and (data or service == "remove"):  # removing an entity that is already gone is fine
                    return True
                self.get_logger().warn(f"{service} {what}: attempt {attempt + 1} failed (ok={ok}, data={data}, "
                                       f"{time.monotonic() - started:.2f} s)")
                time.sleep(0.5)
            return False

        def _activate(self, request, response):
            from openaisle_layout.world import display_model_sdf

            with self.activate_lock:
                with self.lock:
                    models = sorted(m for m in self.static if self.items[m]["location_id"] == request.location_id)
                    displays = sorted({self.items[m]["display"] for m in models})
                for display in displays:
                    remaining = [m for m in self.displays[display] if m not in models]
                    old = self.display_names[display]
                    if not self._call("remove", Entity(name=old, type=Entity.MODEL), old):
                        response.message = f"could not remove display {old}"
                        return response
                    if remaining:
                        self.rebuilds += 1
                        name = f"{display}__{self.rebuilds}"
                        sdf = display_model_sdf(name, [self.items[m]["visual_sdf"] for m in remaining])
                        if not self._call("create", EntityFactory(sdf=sdf), name):
                            response.message = f"could not rebuild display {display}"
                            return response
                        self.display_names[display] = name
                    with self.lock:
                        self.displays[display] = remaining
                for model in models:
                    if not self._call("create", EntityFactory(sdf=self.items[model]["dynamic_sdf"]), model):
                        response.message = f"could not create dynamic {model}"
                        return response
                    with self.lock:
                        self.static.discard(model)
            response.success, response.activated = True, len(models)
            response.message = f"{len(models)} items at {request.location_id} now dynamic"
            return response

        def _attach(self, robot, tool, request, response):
            topic = f"/{robot}/grasp_gate/detach"
            if not request.data:
                held = self.attached[robot]
                if held:
                    # The publisher was advertised at attach time so Gazebo is already connected to it; a
                    # message on a just-advertised topic is lost before discovery completes. Repeats are harmless.
                    publisher = self.detachers.pop(robot)
                    for _ in range(5):
                        publisher.publish(Empty())
                        time.sleep(0.1)
                    response.message = f"released {held[0]}"
                    self.attached[robot] = None
                    response.success = True
                    return response
                # Nothing attached: a release request now verifies the release. The caller has moved the tool
                # away, so a tool that still touches an item has it wedged on it.
                sensors = ["suction_contact"] if tool == "suction" else ["finger_left_contact", "finger_right_contact"]
                touching = set().union(*(self._fresh(robot, sensor) for sensor in sensors))
                response.success = not touching
                response.message = f"tool still touching {sorted(touching)}" if touching else "nothing attached"
                return response
            if self.attached[robot]:
                response.success, response.message = False, f"already holding {self.attached[robot][0]}"
                return response
            if tool == "suction":
                candidates = self._fresh(robot, "suction_contact")
                parent = f"{robot}/suction_cups"
            else:
                candidates = self._fresh(robot, "finger_left_contact") & self._fresh(robot, "finger_right_contact")
                parent = f"{robot}/finger_left"
            if len(candidates) != 1:
                response.success = False
                response.message = "no verified contact with an item" if not candidates else \
                    f"touching several items {sorted(candidates)}; refusing to attach"
                return response
            model = candidates.pop()
            with self.lock:
                entity = self.ids.get(robot)
            if entity is None:
                response.success, response.message = False, f"no Gazebo entity id for {robot} yet"
                return response
            self.joint_count += 1
            request_msg = EntityPlugin_V()
            request_msg.entity.CopyFrom(Entity(id=entity, name=robot, type=Entity.MODEL))
            plugin = request_msg.plugins.add()
            plugin.name = "gz::sim::systems::DetachableJoint"
            plugin.filename = "gz-sim-detachable-joint-system"
            plugin.innerxml = (f"<parent_link>{parent}</parent_link><child_model>{model}</child_model>"
                               f"<child_link>body</child_link><detach_topic>{topic}_{self.joint_count}</detach_topic>"
                               f"<attach_topic>{topic}_attach_{self.joint_count}</attach_topic>")
            attacher = self.gz.advertise(f"{topic}_attach_{self.joint_count}", Empty)
            self.detachers[robot] = self.gz.advertise(f"{topic}_{self.joint_count}", Empty)
            if self._call("entity/system/add", request_msg, f"{robot} -> {model}", attempts=1):
                for _ in range(5):  # see the note on detaching: the joint's subscriber connects asynchronously
                    time.sleep(0.1)
                    attacher.publish(Empty())
                self.attached[robot] = (model, self.joint_count)
                with self.lock:
                    self.static.discard(model)
                response.success, response.message = True, f"attached {model}"
            else:
                response.success, response.message = False, "Gazebo refused the attachment"
            return response

    rclpy.init()
    node = SimWorld()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.requests.close()
        node.destroy_node()
        rclpy.shutdown()
