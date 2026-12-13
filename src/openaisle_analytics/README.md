# openaisle_analytics

Telemetry and the numbers behind the dashboard's Analytics tab.

| Module | Purpose |
| --- | --- |
| `collector_node.py` | ROS 2 node (`collector_node`): records occupancy grids and robot poses |
| `collector.py` | Telemetry persistence |
| `metrics.py` | Fulfilment time, grasp success, fleet utilisation, inventory metrics |
| `heatmap.py` | Traffic heatmaps aligned with a recorded occupancy grid |
| `recommendations.py` | Slot-swap and grasp-tool recommendations |
| `export.py` | CSV and JSON exports that honour the dashboard's filters |

Metrics are computed only from recorded telemetry; with nothing recorded the dashboard says so. Settings:
the `analytics` section of `config/openaisle.yaml`. Tests: `tests/unit/test_analytics.py`.
