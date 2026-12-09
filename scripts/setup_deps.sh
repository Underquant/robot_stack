#!/usr/bin/env bash
# Ubuntu 22.04 + ROS 2 Humble 依赖安装（一次性）
set -e
cd "$(dirname "$0")/.."
sudo apt update
sudo apt install -y python3-rosdep python3-colcon-common-extensions git cmake build-essential \
  libpcl-dev libpython3-dev libeigen3-dev libflann-dev liblz4-dev libtbb-dev libyaml-cpp-dev python3-numpy python3-yaml \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-tf2-eigen \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-pointcloud-to-laserscan \
  ros-humble-twist-mux ros-humble-xacro ros-humble-ros-gz ignition-fortress python3-serial ros-humble-rosbag2-storage-mcap
# App 接口服务 rs_app_bridge（FastAPI；Ubuntu 22.04 的 apt 版本过旧，用 pip）
sudo apt install -y python3-pip python3-pil
pip3 install --user 'fastapi>=0.100' 'uvicorn[standard]>=0.23'
# Livox-SDK2（livox_ros_driver2 依赖，安装到 /usr/local）
if [ ! -f /usr/local/lib/liblivox_lidar_sdk_shared.so ]; then
  rm -rf /tmp/Livox-SDK2 && mv ../src/third_party/Livox-SDK2 /tmp/
  cmake -S /tmp/Livox-SDK2 -B /tmp/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release
  sudo cmake --build /tmp/Livox-SDK2/build -j"$(nproc)" --target install
  sudo ldconfig
fi
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
echo "done. next: colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"
