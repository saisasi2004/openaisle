# openaisle_manipulation

Grasping for the fixed angled dual tool.

## Modules

| Module | Purpose |
| --- | --- |
| `grasp_planning.py` | TCP links of both tools, shelf grasps (approach through the cubby opening), top-down grasps for totes and bins |
| `manipulation_server.py` | `manipulation_server`: PickItem and PlaceItem action servers that use MoveIt (full stack only) |

The lite stack (`openaisle_robot`) uses `grasp_planning.py` for its grasp poses.

The jaw closes across the slot's width around the item's centre; the suction cups touch the item's front
face. Each product's tool is set in the catalogue (`grasp_type`, `compatible_tools`).
