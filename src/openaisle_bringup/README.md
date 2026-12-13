# openaisle_bringup

Launch files.

| File | Purpose |
| --- | --- |
| `launch/simulation.launch.py` | A whole store: generates or reuses the run directory, starts Gazebo, sim_world, the orchestrator, analytics, the web server and one robot launch per GooseBot |
| `launch/robot.launch.py` | One GooseBot in its namespace: robot description, spawn, controllers, bridge, and the lite or full stack |
| `launch/openaisle_bringup_lib.py` | Shared helpers: run-directory handling, database initialisation, loading a run |

## Use it

```bash
ros2 launch openaisle_bringup simulation.launch.py config:=$PWD/config/openaisle.yaml profile:=default run_dir:=$PWD/generated/default web:=true
```

All arguments: [docs/simulation.md](../../docs/simulation.md#launch-arguments).
