# OpenAisle

[![tests](https://github.com/saisasi2004/openaisle/actions/workflows/tests.yml/badge.svg)](https://github.com/saisasi2004/openaisle/actions/workflows/tests.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)

OpenAisle is an open-source ROS 2 platform for autonomous dark-store fulfilment in simulation. GooseBots
(a Husky-class base with a UR5 arm and a fixed angled jaw-and-suction wrist) pick customer orders into a
four-compartment tote and deliver them to handover bays, while a fleet orchestrator reserves single-lane
aisles and keeps inventory consistent.

**Documentation:** [Getting started](docs/getting-started.md) · [Architecture](docs/architecture.md) ·
[Configuration](docs/configuration.md) · [Simulation](docs/simulation.md) ·
[Web dashboard and API](docs/web-dashboard.md) · [ROS interfaces](docs/interfaces.md) ·
[Known issues](docs/known-issues.md) · [Troubleshooting](docs/troubleshooting.md)

One YAML file (`config/openaisle.yaml`) defines the store, fleet, catalogue, perception and analytics. The
AisleBuilder generator turns it into a Gazebo world with real ArUco markers and dynamic products, a plan
map, a corridor graph and an inventory database. The same run directory feeds the orchestrator, the robot
stacks and the web dashboards.

![Default store: ten double-sided racks, docks, dispatch and replenishment stations](docs/images/store_overview.jpg)

![GooseBots (Husky A200 + UR5) working in the aisles](docs/images/robots_working.jpg)

This is a simulation and research project. Nothing here is validated on physical hardware or safety
certified. See [docs/known-issues.md](docs/known-issues.md) for what is verified and what is still open.

## Quick start (no ROS needed)

Python 3.10+ on Linux. OpenCV with the ArUco module is required for marker generation
(`python3-opencv` on Ubuntu 24.04), and the robot stack uses SciPy (`python3-scipy`).

```bash
python3 -m venv --system-site-packages .venv
```

```bash
.venv/bin/pip install -e ".[web,test]"
```

Generate a store, create its database and run the tests:

```bash
.venv/bin/python -m openaisle_layout generate --profile small
```

```bash
.venv/bin/python -m openaisle_orchestrator init-db --run generated/small
```

```bash
.venv/bin/python -m pytest
```

Start the web server (storefront at `/`, operations dashboard at `/admin`, API docs at `/docs`):

```bash
.venv/bin/python -m openaisle_web --run generated/small
```

The admin token comes from `OPENAISLE_ADMIN_TOKEN`, or is generated once per user in
`~/.config/openaisle/admin_token` (mode 0600) and reused for every store, so a saved token keeps working
after you generate a new run; each run also gets a copy in `<run>/admin_token`. Without the orchestrator and robots running, the dashboard shows
the store, inventory and configuration and labels the fleet as offline; it never invents robot data.

## Simulation (ROS 2 Jazzy, Gazebo Harmonic)

Tested on Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8.15), Nav2, MoveIt 2, slam_toolbox,
ros_gz and gz_ros2_control from the Jazzy binaries. Build the workspace from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
```

```bash
colcon build --base-paths src --symlink-install
```

```bash
source install/local_setup.bash
```

Launch a store from configuration. The run directory (default `generated/<profile>`) is generated if
missing, reused if it matches the configuration, and refused if it was generated from a different
configuration; pass `run_dir:=...` for a fresh one:

```bash
ros2 launch openaisle_bringup simulation.launch.py config:=$PWD/config/openaisle.yaml profile:=default web:=true
```

The launch needs the virtual environment's packages on `PYTHONPATH` for FastAPI and the other
pure-Python dependencies:

```bash
export PYTHONPATH=$PWD/.venv/lib/python3.12/site-packages:$PYTHONPATH
```

Useful arguments: `headless:=true`, `robots:=N` (spawn only the first N), `map_source:=plan|slam`,
`stack:=lite|full` and, with `stack:=full`, `nav:=false moveit:=false autonomy:=false` for staged
bring-up. A new store starts in `fleet.initial_mode` (default `FULFILLMENT_ACTIVE`), so an order placed in
the storefront is dispatched straight away; with `IDLE`, start fulfilment from `/admin`.

The default configuration stocks every product on the racks only: restocking tables stay empty
(`inventory.replenishment_bin_units: 0`) and robots are not sent to refill shelves
(`facilities.restocking.automatic_replenishment: false`). Turn both back on to exercise restocking.

The **Cameras** tab in `/admin` shows live frames from every robot's forward camera and wrist RGB-D
camera, read from the simulator over Gazebo transport (about 4 frames per second per feed in the browser).

### What runs on each GooseBot

The default `stack:=lite` runs one on-board process per robot (`openaisle_robot/goose_bot_node`) instead
of Nav2 and MoveIt, so four robots fit on a laptop:

- **Localisation**: IMU heading plus wheel-odometry distance, corrected at the lidar rate by aligning each
  scan with the plan occupancy map (robust Gauss-Newton on a distance field). Measured against Gazebo
  ground truth on a 60 m route: 2 to 5 cm and under 1 degree across aisles. Along an aisle the rack faces
  give the lidar little to lock on to and the error can reach about 10 cm; every sighted cubby marker
  (a surveyed landmark) then corrects the estimate.
- **Navigation**: segment-tracking pure pursuit on the corridor graph. Robots enter and leave shelf
  standoffs travelling along the aisle (a standoff is 0.6 m from the rack, about the radius a Husky sweeps
  when it turns), turn only on aisle centrelines or in cross aisles, keep right in cross aisles so
  oncoming robots pass, and brake for sharp corners. Top speed is 1.0 m/s, 0.5 m/s beside racks, turning at up to 2 rad/s. The
  bumper check stops for anything in the footprint corridor that is not on the map (robots, people,
  dropped items); mapped racks and stations, which the routes already avoid, only trigger a last-resort
  stop at 6 cm.
- **Manipulation**: forward kinematics and damped-least-squares IK read from the URDF, straight-line
  Cartesian tool paths, and pick, place and observe action servers. Before moving, the pick chooses a
  pre-grasp arm configuration that has a straight path into the slot.
- **Perception**: the wrist RGB-D camera locates the cubby from its ArUco marker (position and heading
  from the marker, "up" from the level robot), then segments items in the depth image. Rack uprights are
  excluded as structure, items are segmented in the front-row band one product deep, touching items are
  split by the product's width, and only item-sized objects are pick candidates. The camera viewpoint is chosen among nearby candidates with an arm configuration
  that keeps the UR5's own links out of the image; if the marker is still not seen, further viewpoints
  are tried before falling back to the planned slot frame.
- **Grasping (simulation only)**: Gazebo cannot hold a suction seal and friction grasps of small rigid
  bodies are unreliable, so a grasp is a runtime fixed joint that `sim_world` creates only when the tool's
  contact sensors touch exactly one item (both fingers for the jaw).

`stack:=full` starts Nav2 and MoveIt per robot instead. It is heavier and less tested; its Nav2 controller
configuration currently fails to load (`No critics defined for FollowPath`).

### Simulation performance

Shelf products rest as static, visual-only bodies and become dynamic only when a robot works on their
cubby (`simulation.item_physics: on_demand`). With all 1,800 products dynamic the default store runs at
about 0.06× real time; with on-demand physics, one robot runs at about 0.75× and four robots at about
0.5–0.65× on the reference laptop (load average about 9).

Run the opt-in simulation test (spawns one robot headless and checks sensors, controllers and TF):

```bash
OPENAISLE_SIM_TESTS=1 .venv/bin/python -m pytest tests/simulation -m simulation
```

## Robot models

The Husky A200 base meshes come from `clearpath_platform_description` 2.9.19 and the UR5 meshes from
`ur_description` 3.6.1, both BSD-3-Clause; licences and provenance are in
`src/openaisle_gazebo/meshes/`. Collision geometry uses the official UR5 collision meshes and simple
shapes for the base. The dual-tool bracket, tote and sensor mounts are modelled from the hardware profile:
the end effector is drawn in detail (a 30 mm tool-changer spacer that keeps both tools clear of the wrist, angled bracket, jaw module with rubber pads, suction
tool with ejector, hose fitting and bellows cups, and a depth camera on the bracket's open side, out of both tools' way) while its collision shapes stay simple.

![Fixed angled dual tool: suction (front) and jaw gripper on the UR5 flange](docs/images/dual_tool.jpg)

## Profiles

Profiles in `config/profiles/` deep-merge over the base file (lists replace). Counts below come from the
generator.

| Profile | GooseBots | Racks | Internal aisles | Cubbies | Robot-reachable | Floor (m) |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| default | 4 | 10 | 9 | 600 | 600 | 40.1 × 19.0 |
| small | 1 | 2 | 1 | 48 | 48 | 19.7 × 14.4 |
| medium | 2 | 4 | 3 | 96 | 96 | 21.6 × 14.4 |
| large | 9 | 12 | 11 | 288 | 288 | 46.9 × 14.4 |
| warehouse | 4 | 11 | 10 | 1232 | 616 | 57.8 × 29.5 |

```bash
.venv/bin/python -m openaisle_layout validate --profile large
```

`validate --json` prints derived counts, warnings and errors. Every validation error names the setting and
what to change. Runs are never overwritten; pass `--output` for a new directory.

## Repository layout

Every folder has a `README.md` explaining how to use it.

| Path | Contents |
| --- | --- |
| [`config/`](config/README.md) | canonical YAML, profiles, hardware profile `robots/husky_ur5_dual_gripper.yaml` |
| [`src/`](src/README.md) | the ROS 2 packages, each with its own guide |
| [`src/openaisle_layout`](src/openaisle_layout/README.md) | config loader and validator, layout generator, ArUco textures, SDF world, nav graph, seed |
| [`src/openaisle_orchestrator`](src/openaisle_orchestrator/README.md) | SQLite schema and migrations, inventory, orders, aisle locks, replenishment, task engine, ROS node |
| [`src/openaisle_robot`](src/openaisle_robot/README.md) | lite on-board stack: localisation, path following, kinematics, pick/place/observe servers |
| [`src/openaisle_perception`](src/openaisle_perception/README.md) | ArUco pose estimation, RGB-D slot analysis, ObserveSlot server, shelf registrar |
| [`src/openaisle_manipulation`](src/openaisle_manipulation/README.md) | grasp geometry, PickItem and PlaceItem servers using MoveIt |
| [`src/openaisle_navigation`](src/openaisle_navigation/README.md) | robot heartbeats, docking, frontier exploration |
| [`src/openaisle_gazebo`](src/openaisle_gazebo/README.md) | GooseBot Xacro and meshes, controller and bridge generation, simulation-only battery, item physics and grasp gate |
| [`src/openaisle_bringup`](src/openaisle_bringup/README.md) | simulation and per-robot launch files |
| [`src/openaisle_analytics`](src/openaisle_analytics/README.md) | metrics, heatmaps, recommendations, exports, ROS telemetry collector |
| [`src/openaisle_web`](src/openaisle_web/README.md) | FastAPI app, storefront, admin dashboard, Cameras, AisleBuilder and Analytics tabs |
| [`src/openaisle_interfaces`](src/openaisle_interfaces/README.md) | messages, services and actions (RestockSlot, PickItem, ObserveSlot, ...) |
| [`tests/`](tests/README.md) | unit, integration (web API, engine flows) and opt-in simulation tests |
| [`docker/`](docker/README.md) | development image and compose file |
| [`docs/`](docs/README.md) | guides and screenshots |

## Contributing

Contributions are welcome: bug reports, docs, store profiles, perception and motion improvements, tests and
dashboard work. Start with [CONTRIBUTING.md](CONTRIBUTING.md), and see [docs/known-issues.md](docs/known-issues.md)
for where help is most useful. Everyone taking part follows the [Code of Conduct](CODE_OF_CONDUCT.md).
Report vulnerabilities privately as described in [SECURITY.md](SECURITY.md). Changes are recorded in
[CHANGELOG.md](CHANGELOG.md).

## Licence

OpenAisle is released under the [Apache License 2.0](LICENSE). The Husky and UR5 meshes (BSD-3-Clause) and
Chart.js (MIT) keep their own licences; see [NOTICE](NOTICE).

## Citing

If you use OpenAisle in research, please cite it using [CITATION.cff](CITATION.cff) (GitHub shows a "Cite
this repository" button).

## Acknowledgements

Built on [ROS 2](https://www.ros.org/), [Gazebo](https://gazebosim.org/), [OpenCV](https://opencv.org/) and
[FastAPI](https://fastapi.tiangolo.com/), with robot models from
[Clearpath Robotics](https://github.com/clearpathrobotics/clearpath_common) and
[Universal Robots](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description).
