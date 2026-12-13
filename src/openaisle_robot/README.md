# openaisle_robot

The default on-board stack (`stack:=lite`): one `goose_bot_node` process per robot runs localisation,
navigation, perception and manipulation, light enough for four robots on a laptop.

## Modules

| Module | Purpose |
| --- | --- |
| `goose_bot_node.py` | The node: action servers for navigation, pick, place, observe, dock and explore; status publishing |
| `motion.py` | Localisation (IMU, odometry, scan matching against the plan map), lanes, path following, clearance checks (pure Python) |
| `kinematics.py` | Forward and inverse kinematics and straight-line tool paths, read from the robot's URDF |

## What it does

- **Navigation**: pure pursuit on the corridor graph, lane-aware standoff approaches, keep-right in cross
  aisles, a map-aware lidar bumper, acceleration-friendly speed ramps.
- **Perception**: finds the cubby's ArUco marker with the wrist camera and segments items in the depth image
  (via `openaisle_perception`).
- **Manipulation**: chooses a grasp the arm can reach in a straight line, checks joint moves against the robot
  body, the tote, the racks and a held item, carries items straight to the tote, and verifies each place with
  the depth camera.

Details: [docs/simulation.md](../../docs/simulation.md). Action and topic names:
[docs/interfaces.md](../../docs/interfaces.md).

## Run it

The launch starts one node per robot. To run one by hand in an already running simulation:

```bash
ros2 run openaisle_robot goose_bot_node --ros-args -r __ns:=/goose_bot_1 -p robot_id:=goose_bot_1 -p run_dir:=$PWD/generated/default -p use_sim_time:=true
```

`motion.py` and `kinematics.py` are covered by `tests/unit/test_robot_motion.py`.
