# ROS interfaces

Definitions live in [`src/openaisle_interfaces`](../src/openaisle_interfaces/). Robot names are
`goose_bot_1`, `goose_bot_2`, ...; per-robot names below are relative to `/<robot>/`.

## Actions

| Action | Server | Purpose |
| --- | --- | --- |
| `nav2_msgs/NavigateThroughPoses` at `navigate_through_poses` | robot | drive through waypoints to a goal pose |
| `PickItem` at `pick_item` | robot | observe a source (shelf cubby, bin or tote compartment) and pick one unit of a SKU with a given tool |
| `PlaceItem` at `place_item` | robot | place the held item into a tote compartment, shelf or bin and verify it |
| `ObserveSlot` at `observe_slot` | robot | look at a location and classify it (`EMPTY`, `OCCUPIED`, ...), counting free positions |
| `Dock` at `dock` | robot | dock at a charging station or undock |
| `ExploreStore` at `explore` | robot | frontier exploration for SLAM mapping |
| `RestockSlot` at `/openaisle/restock_slot` | orchestrator | request a shelf replenishment |

`PickItem`, `PlaceItem` and `ObserveSlot` return an `outcome` and a `failure_reason` (for example
`PLANNING_FAILED`, `GRASP_FAILED`, `POSE_UNCERTAIN`, `EMPTY_SLOT`, `ITEM_STILL_HELD`,
`PLACEMENT_UNVERIFIED`); pick and place also return a human-readable `verification` string.

## Services

| Service | Server | Purpose |
| --- | --- | --- |
| `SetOperatingMode` at `/openaisle/set_operating_mode` | orchestrator | change the store mode |
| `AcquireAisle` at `/openaisle/acquire_aisle` | orchestrator | reserve a single-lane aisle (returns a lease token) |
| `ReleaseAisle` at `/openaisle/release_aisle` | orchestrator | release an aisle reservation |
| `ActivateLocation` at `/sim/activate_location` | sim_world (simulation only) | make a cubby's products dynamic bodies |
| `std_srvs/SetBool` at `/<robot>/grasp_gate/{suction,mechanical}/attach` | sim_world (simulation only) | attach (`true`) or release (`false`) the touched item |
| `SelectTool`, `SetGripper` | full stack | choose a tool and command it |

## Topics

| Topic | Type | Publisher |
| --- | --- | --- |
| `/<robot>/status` | `RobotStatus` | robot: pose, localisation, readiness, tool, battery, faults |
| `/<robot>/battery_state` | `sensor_msgs/BatteryState` | robot |
| `/<robot>/grasp_gate/attached` | `std_msgs/String` | sim_world: the item currently held |
| `/openaisle/aisle_reservations` | `AisleReservation` | orchestrator |
| `/<robot>/scan`, `/<robot>/imu`, `/<robot>/odom` | sensor messages | Gazebo bridge |
| `/<robot>/wrist_camera/{image,depth_image,camera_info}` | `sensor_msgs` | Gazebo bridge |
| `/<robot>/cmd_vel` | `geometry_msgs/Twist` | robot (drive commands) |
| `/<robot>/arm_controller/follow_joint_trajectory`, `/<robot>/gripper_controller/follow_joint_trajectory` | actions | ros2_control |

The forward camera (`/<robot>/front_camera/image`) is a Gazebo topic read by the web server; it is not
bridged to ROS.

## Messages

| Message | Holds |
| --- | --- |
| `RobotStatus` | robot id, pose in the map frame and its timestamp, localised / nav-ready / manipulation-ready flags, active tool, charging, e-stop, battery, fault |
| `AisleReservation` | aisle id, state (`FREE`, `HELD`, `EXPIRED_PENDING_CLEARANCE`, `OVERRIDE`), holder, lease expiry |
| `MarkerObservation` | ArUco id, pose in camera and map frames, reprojection error, distance |
| `ObjectDetection` | estimated object pose, size, confidence, point count |
| `GripperState` | active tool, jaw opening and effort, vacuum state, detected or attached object |
| `TelemetryEvent` | one analytics event (task, order, SKU, location, aisle, grasp attempt, outcome, timing) |
