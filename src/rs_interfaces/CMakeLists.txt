cmake_minimum_required(VERSION 3.8)
project(rs_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MissionState.msg" "msg/ChassisState.msg" "msg/LocalizationStatus.msg"
  "srv/MissionCommand.srv"
  "srv/CalibrateVoxel.srv"
  "srv/GetScanPoints.srv"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs)
ament_package()
