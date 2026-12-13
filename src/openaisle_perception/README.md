# openaisle_perception

Camera processing for shelves, bins and tote compartments.

## Modules

| Module | Purpose |
| --- | --- |
| `aruco.py` | ArUco detection and marker pose estimation (OpenCV 4.6+ APIs) |
| `slot_analysis.py` | RGB-D analysis of one slot located from its marker: segments the front row of items, excludes rack uprights, classifies the slot and counts free positions |
| `nodes.py` | ROS 2 nodes for the full stack: `slot_observer` (ObserveSlot server) and `shelf_registrar` (registers shelves seen during SLAM mapping) |

The lite robot stack (`openaisle_robot`) imports `aruco.py` and `slot_analysis.py` directly.

## Use it

```python
from openaisle_perception.slot_analysis import SlotGeometry, analyse
```

Tests: `tests/unit/test_perception.py` renders synthetic depth images of shelves and checks the analysis.
