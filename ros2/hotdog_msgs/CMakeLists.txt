cmake_minimum_required(VERSION 3.16)
project(hotdog_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Detection.msg"
  "msg/DetectionArray.msg"
  "msg/CannonCommand.msg"
  "msg/MissionObject.msg"
  "msg/MissionStatus.msg"
  "msg/MissionEvent.msg"
  "msg/FloorMap.msg"
  "msg/Building.msg"
  "msg/Person.msg"
  "msg/PersonArray.msg"
  "msg/PeerState.msg"
  "msg/TeamPlan.msg"
  "msg/DroneGoal.msg"
  "msg/ScoutSighting.msg"
  "msg/ScoutStatus.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
