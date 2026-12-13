# Architecture

OpenAisle is a set of ROS 2 packages around one idea: **a single YAML file describes the store**, and
every other part (the Gazebo world, the maps, the robots, the database, the dashboards) is derived from
the run directory that file generates.

```
config/openaisle.yaml ──► AisleBuilder ──► generated/<run>/
 + profile                (openaisle_layout)     openaisle.sdf      Gazebo world (racks, ArUco markers, products)
 + hardware profile                              manifest.json      every location, pose and standoff
                                                 plan_map.pgm/.yaml occupancy map for localisation
                                                 inventory_seed.json initial stock
                                                 openaisle.sqlite3  store database (created at launch)
                                                         │
          ┌──────────────────────────────────────────────┼─────────────────────────────┐
          ▼                                              ▼                             ▼
   Gazebo + sim_world                         orchestrator (TaskEngine)        web server (FastAPI)
   (openaisle_gazebo)                         (openaisle_orchestrator)         (openaisle_web)
   physics, sensors, grasp gate               orders → batches → tasks         storefront, dashboard,
          ▲                                   aisle reservations               REST + WebSocket API
          │ sensors / cmd_vel / joints              │ ROS actions ▲ status           ▲
          ▼                                         ▼             │                  │
   goose_bot_node × N  ◄─────────────────────── navigate / pick / place / observe   │
   (openaisle_robot)                                                                 │
   localisation, path following, arm IK,      analytics collector ─── SQLite ───────┘
   perception, pick/place                     (openaisle_analytics)
```

## Packages

| Package | Role |
| --- | --- |
| [`openaisle_layout`](../src/openaisle_layout/README.md) | Loads and validates the configuration, generates the store (AisleBuilder), the Gazebo world, ArUco markers, plan map, navigation graph and inventory seed |
| [`openaisle_orchestrator`](../src/openaisle_orchestrator/README.md) | The authoritative task engine: orders, batching, aisle locks, inventory, replenishment, battery policy; the ROS node that dispatches robot actions |
| [`openaisle_robot`](../src/openaisle_robot/README.md) | The default on-board stack, one process per robot: localisation, navigation, kinematics, perception, pick and place |
| [`openaisle_perception`](../src/openaisle_perception/README.md) | ArUco pose estimation and RGB-D slot analysis (used by the robot stack and the full stack) |
| [`openaisle_manipulation`](../src/openaisle_manipulation/README.md) | Grasp geometry for the dual tool; MoveIt-based pick and place servers for the full stack |
| [`openaisle_navigation`](../src/openaisle_navigation/README.md) | Robot status, docking and frontier exploration nodes for the full stack |
| [`openaisle_gazebo`](../src/openaisle_gazebo/README.md) | Robot model (Xacro, meshes), controllers, and simulation-only plumbing: item physics, grasp attachment, battery |
| [`openaisle_bringup`](../src/openaisle_bringup/README.md) | Launch files for a whole store and for one robot |
| [`openaisle_analytics`](../src/openaisle_analytics/README.md) | Telemetry collection, metrics, heatmaps, recommendations, exports |
| [`openaisle_web`](../src/openaisle_web/README.md) | Storefront, operations dashboard, AisleBuilder editor, analytics UI and API |
| [`openaisle_interfaces`](../src/openaisle_interfaces/README.md) | ROS 2 messages, services and actions |

## How an order is fulfilled

1. **Order.** A customer checks out in the storefront. `POST /api/orders` allocates stock atomically in
   SQLite and returns an access code (for tracking) and a pickup code.
2. **Batching.** The orchestrator's `TaskEngine` groups up to four orders (one per tote compartment)
   for an idle robot and orders the shelf visits to keep the route short.
3. **Navigation.** For each shelf the engine reserves the aisle (single-lane aisles are locked to one
   robot) and sends `navigate_through_poses` to the robot with waypoints from the corridor graph.
   The robot localises by matching its lidar scan to the plan map and drives along lane-aware paths.
4. **Observation.** At the standoff the wrist RGB-D camera looks at the cubby, finds its ArUco marker
   and segments the items in the depth image.
5. **Pick.** The robot chooses an item-sized object, plans a straight tool path in, grasps with the jaw
   or suction tool, and backs out. In simulation the grasp is a contact-gated runtime joint (see
   below).
6. **Place.** The arm carries the item over the robot to its tote compartment, lowers it to just above
   the contents, releases it, and verifies with the depth camera that the compartment's covered area
   grew.
7. **Delivery.** With every item placed, the robot drives to a dispatch counter. The order becomes
   **Ready at counter**; the customer collects it with the pickup code.

Failures are explicit: a pick that fails twice is skipped and the order marked partial; an item that
can't be verified in the tote is treated as dropped; a task that can't continue waits for an operator,
with an alert in the dashboard.

## The two robot stacks

- **Lite (default, `stack:=lite`)**: `openaisle_robot/goose_bot_node`, one process per robot, with its
  own localisation, path following and URDF-based inverse kinematics. Light enough for four robots on a
  laptop.
- **Full (`stack:=full`)**: Nav2 and MoveIt per robot, with the nodes in `openaisle_navigation`,
  `openaisle_manipulation` and `openaisle_perception`. Heavier and currently not stable (see
  [known issues](known-issues.md)).

Both stacks expose the same action names, so the orchestrator doesn't care which one runs.

## What is simulated, and what isn't

OpenAisle keeps a strict line between the robot's software and the simulator:

- **Robots don't read ground truth.** They localise from lidar, IMU, odometry and markers, and find items
  from their camera.
- **Simulation-only helpers** live in `openaisle_gazebo` and are labelled `SIMULATION ONLY`:
  - *On-demand item physics*: products are static display models until a robot works on their cubby,
    when they become dynamic bodies.
  - *Grasp gate*: Gazebo can't hold a suction seal and friction grasps of small rigid bodies are
    unreliable, so a grasp is a fixed joint created only when the tool's contact sensors touch exactly one
    item.
  - *Battery*: a simple energy model, since there is no battery management system.
- **The dashboards show only what robots report.** When the fleet is offline the dashboard says so.

## Data

The run directory's SQLite database is the single source of truth for orders, inventory, tasks,
aisle locks, alerts and telemetry. The orchestrator writes it; the web server reads it and writes
operator commands into a `commands` table the orchestrator consumes; the analytics collector writes
pose samples and occupancy grids.
