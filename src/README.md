# src

The ROS 2 packages that make up OpenAisle. Build them all from the repository root:

```bash
colcon build --base-paths src --symlink-install
```

The pure-Python parts of most packages also install without ROS through the root `pyproject.toml`
(`pip install -e ".[web,test]"` on top of Ubuntu's NumPy, SciPy and OpenCV), which is how the tests run.

| Package | What it does | Guide |
| --- | --- | --- |
| `openaisle_layout` | Configuration, store generator (AisleBuilder), Gazebo world, markers, maps | [README](openaisle_layout/README.md) |
| `openaisle_orchestrator` | Task engine, orders, inventory, aisle locks, fleet; the orchestrator node | [README](openaisle_orchestrator/README.md) |
| `openaisle_robot` | The default on-board robot stack (one process per robot) | [README](openaisle_robot/README.md) |
| `openaisle_perception` | ArUco detection and RGB-D slot analysis | [README](openaisle_perception/README.md) |
| `openaisle_manipulation` | Dual-tool grasp geometry; MoveIt pick and place servers (full stack) | [README](openaisle_manipulation/README.md) |
| `openaisle_navigation` | Robot status, docking and exploration nodes (full stack) | [README](openaisle_navigation/README.md) |
| `openaisle_gazebo` | Robot model, meshes, controllers, simulation-only plumbing | [README](openaisle_gazebo/README.md) |
| `openaisle_bringup` | Launch files | [README](openaisle_bringup/README.md) |
| `openaisle_analytics` | Telemetry, metrics, heatmaps, recommendations, exports | [README](openaisle_analytics/README.md) |
| `openaisle_web` | Storefront, operations dashboard and REST API | [README](openaisle_web/README.md) |
| `openaisle_interfaces` | Messages, services and actions | [README](openaisle_interfaces/README.md) |

How they fit together: [docs/architecture.md](../docs/architecture.md).

## Conventions

- Each Python package has the usual ROS 2 `ament_python` layout: `package.xml`, `setup.py`, `setup.cfg`,
  `resource/<name>` and the module folder.
- ROS nodes import `rclpy` inside `main()`, so the rest of the module can be imported and tested without
  ROS.
- Anything that exists only because of the simulator is labelled `SIMULATION ONLY` and lives in
  `openaisle_gazebo`.
