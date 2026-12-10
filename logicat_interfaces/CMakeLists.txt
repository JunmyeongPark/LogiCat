cmake_minimum_required(VERSION 3.8)
project(logicat_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FaultCode.msg"
  "msg/HwState.msg"
  "msg/MissionState.msg"
  "msg/MissionEvent.msg"
  "msg/FloorObject.msg"
  "msg/FloorObjectArray.msg"
  "msg/RecycleBin.msg"
  "msg/RecycleBinArray.msg"
  "msg/Detection.msg"
  "msg/TrackGoal.msg"
  "msg/TrackStatus.msg"
  "msg/ArmGoal.msg"
  "msg/ArmStatus.msg"
  "action/Search.action"
  "action/Detect.action"
  "action/ExecutePick.action"
  "action/ExecutePlace.action"
  "srv/ClassifyCrops.srv"
  "srv/PredictChunk.srv"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs nav_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
