cmake_minimum_required(VERSION 3.8)
project(openaisle_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotStatus.msg"
  "msg/TelemetryEvent.msg"
  "msg/AisleReservation.msg"
  "msg/MarkerObservation.msg"
  "msg/ObjectDetection.msg"
  "msg/GripperState.msg"
  "srv/AcquireAisle.srv"
  "srv/ReleaseAisle.srv"
  "srv/SetOperatingMode.srv"
  "srv/SelectTool.srv"
  "srv/SetGripper.srv"
  "srv/ActivateLocation.srv"
  "action/PickItem.action"
  "action/PlaceItem.action"
  "action/ObserveSlot.action"
  "action/RestockSlot.action"
  "action/Dock.action"
  "action/ExploreStore.action"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
