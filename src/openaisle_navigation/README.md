# openaisle_navigation

Per-robot nodes for the full stack (`stack:=full`).

| Executable | Purpose |
| --- | --- |
| `robot_status` | Publishes `RobotStatus` from TF, Nav2 and controller state |
| `dock_server` | `Dock` action: drive onto or off a charging dock |
| `frontier_explorer` | `ExploreStore` action: frontier exploration for SLAM mapping (`frontiers.py`, pure Python and NumPy) |

The lite stack implements the same actions inside `openaisle_robot`.

The full stack doesn't start cleanly yet; see [docs/known-issues.md](../../docs/known-issues.md).
