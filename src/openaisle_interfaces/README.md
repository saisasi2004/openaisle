# openaisle_interfaces

ROS 2 interface definitions (`ament_cmake` / `rosidl`).

| Folder | Definitions |
| --- | --- |
| `action/` | `PickItem`, `PlaceItem`, `ObserveSlot`, `Dock`, `ExploreStore`, `RestockSlot` |
| `msg/` | `RobotStatus`, `AisleReservation`, `MarkerObservation`, `ObjectDetection`, `GripperState`, `TelemetryEvent` |
| `srv/` | `SetOperatingMode`, `AcquireAisle`, `ReleaseAisle`, `ActivateLocation`, `SelectTool`, `SetGripper` |

What each one is for and who serves it: [docs/interfaces.md](../../docs/interfaces.md).

Inspect one after building:

```bash
ros2 interface show openaisle_interfaces/action/PickItem
```
