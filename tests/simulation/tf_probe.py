"""Wait on simulation time for TF transforms and print them (helper for the simulation tests)."""
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
import tf2_ros
rclpy.init()
node = Node("tf_probe", parameter_overrides=[Parameter("use_sim_time", value=True)])
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, node)
pairs = [a.split(":") for a in sys.argv[1:]]
deadline = time.monotonic() + 20
done = {}
while time.monotonic() < deadline and len(done) < len(pairs):
    rclpy.spin_once(node, timeout_sec=0.1)
    for parent, child in pairs:
        if (parent, child) in done: continue
        try:
            t = buf.lookup_transform(parent, child, Time()).transform
            done[(parent, child)] = (round(t.translation.x, 3), round(t.translation.y, 3), round(t.translation.z, 3))
        except tf2_ros.TransformException: pass
for parent, child in pairs:
    print(f"{parent} -> {child}: {done.get((parent, child), 'NOT AVAILABLE')}")
