cmake_minimum_required(VERSION 3.8)
project(lidar_tilt_correction)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(lidar_tilt_correction
  src/lidar_tilt_correction_node.cpp
)
target_include_directories(lidar_tilt_correction PRIVATE src)
target_compile_options(lidar_tilt_correction PRIVATE -O3)

ament_target_dependencies(lidar_tilt_correction
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  livox_ros_driver2
)

install(TARGETS lidar_tilt_correction
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
