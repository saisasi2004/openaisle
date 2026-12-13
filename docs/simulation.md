# Simulation

OpenAisle runs in Gazebo Harmonic (gz-sim 8) with ROS 2 Jazzy. See
[getting-started.md](getting-started.md) for installation.

## Launching

```bash
ros2 launch openaisle_bringup simulation.launch.py config:=$PWD/config/openaisle.yaml profile:=default run_dir:=$PWD/generated/default web:=true
```

### Launch arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `config` | `config/openaisle.yaml` | canonical configuration file |
| `profile` | `default` | profile in `config/profiles/` |
| `run_dir` | `generated/<profile>` | where the store is generated; a changed configuration needs a new one |
| `headless` | `auto` | `true` runs Gazebo without its window (`auto` follows `simulation.gui`) |
| `robots` | `0` (all) | spawn only the first N robots |
| `stack` | `lite` | `lite`: one on-board process per robot; `full`: Nav2 and MoveIt per robot |
| `map_source` | `plan` | `plan`: localise against the generated map; `slam`: build a map with slam_toolbox |
| `web` | `false` | start the web server on `web.host:web.port` |
| `orchestrator`, `analytics` | `true` | start the fleet-level nodes |
| `nav`, `moveit`, `autonomy` | `true` | with `stack:=full`, staged bring-up of each layer |

### Performance

Four robots run at roughly 0.5–0.65× real time on a laptop, one robot at about 0.75×. Shelf products
are static until a robot works on their cubby (`simulation.item_physics: on_demand`); with every
product dynamic the default store runs at about 0.06×. For faster iteration use `robots:=1` or
`profile:=small`, and `headless:=true`.

## The GooseBot

- **Base**: Clearpath Husky A200, differential drive, 1.0 m/s top speed, 2 rad/s turning, acceleration
  limited to 1 m/s² and 2.5 rad/s².
- **Sensors**: 2D lidar (270°), IMU, wrist RGB-D camera on the tool bracket, forward camera for the
  operator view.
- **Arm**: Universal Robots UR5 on a riser.
- **Dual tool**: a fixed angled bracket carrying a parallel jaw gripper and a two-cup suction tool, 70°
  apart, so the arm turns the wrist to choose a tool.
- **Tote**: four compartments, one per order.

## What the lite robot stack does

`openaisle_robot/goose_bot_node` runs one process per robot.

**Localisation.** IMU heading and wheel odometry, corrected at the lidar rate by aligning each scan with
the plan occupancy map (robust Gauss-Newton on a distance field). Against Gazebo ground truth on a 60 m
route it stays within 2–5 cm and under 1°. Along an aisle the lidar has little to lock on to; every
sighted cubby marker corrects the estimate.

**Navigation.** Pure pursuit along the corridor graph's segments. Robots enter and leave pick standoffs
travelling along the aisle, turn only where there is room, keep right in cross aisles, brake for sharp
corners and slow to 0.5 m/s beside racks. A lidar bumper stops for anything in the footprint corridor
that isn't on the map.

**Perception.** The wrist camera finds the cubby's ArUco marker (its position; the face direction comes
from the map), then segments items in the depth image: rack uprights are excluded, the front row is
segmented, touching items are split by the product's width, and only item-sized objects are pick
candidates. If no item-sized object is visible the robot looks again from another viewpoint.

**Manipulation.** URDF forward kinematics and damped-least-squares IK, straight-line tool paths, and
collision checks of every joint-space move against the robot body, the tote, the mapped racks and a
held item. Moves that would sweep through a shelf are routed through a compact pose or refused.

**Placing.** The item is carried straight to its compartment, lowered to just above the contents and
released. The simulator then confirms the tool is clear, and the depth camera must see the
compartment's covered area grow before the place counts.

## Simulation-only parts

Some things can't be simulated faithfully, and are handled by `openaisle_gazebo/sim_world`, clearly
separated from the robot's software:

- **Item physics on demand**: products become dynamic only when a robot works on their cubby
  (`/sim/activate_location`).
- **Grasping**: a runtime fixed joint, created only when the tool's contact sensors touch exactly one
  item (both fingers for the jaw). `/<robot>/grasp_gate/<tool>/attach` attaches or releases; a second
  release request confirms the tool is no longer touching anything.
- **Battery**: a simple energy model.

## Running without the GUI

```bash
ros2 launch openaisle_bringup simulation.launch.py config:=$PWD/config/openaisle.yaml profile:=small run_dir:=$PWD/generated/small_headless headless:=true web:=true
```

Watch the robots from the dashboard's **Fleet & map** and **Cameras** tabs instead.
