# openaisle_gazebo

The GooseBot model and everything specific to Gazebo.

## Contents

| Path | Purpose |
| --- | --- |
| `urdf/goose_bot.urdf.xacro` | The robot: Husky A200 base, riser, UR5, angled dual tool, tote, lidar, IMU, wrist RGB-D and forward cameras, Gazebo plugins. Every dimension comes from the hardware profile. |
| `meshes/` | Husky and UR5 meshes copied unmodified from the ROS 2 Jazzy packages (BSD-3-Clause); see `meshes/README.md` and [NOTICE](../../NOTICE) |
| `openaisle_gazebo/description.py` | Builds each robot's description, controller configuration and ROS-Gazebo bridge |
| `openaisle_gazebo/sim_world.py` | **Simulation only**: on-demand item physics, contact-gated grasp attachment and release verification |
| `openaisle_gazebo/grasp_gate.py` | **Simulation only**: the grasp gate as a standalone node |
| `openaisle_gazebo/battery_sim.py` | **Simulation only**: battery estimate |

## Why there is simulation-only code

Gazebo can't hold a suction seal, and friction grasps of small rigid bodies are unreliable. So a grasp is a
runtime fixed joint, created only when the tool's contact sensors touch exactly one item. Products are static
until a robot works on their cubby, which keeps a 600-cubby store fast. None of this gives the robots
information they couldn't sense themselves.

## Render the robot

```bash
xacro src/openaisle_gazebo/urdf/goose_bot.urdf.xacro hardware_file:=$PWD/config/robots/husky_ur5_dual_gripper.yaml > /tmp/goose_bot.urdf
```
