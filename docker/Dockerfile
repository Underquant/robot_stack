FROM ros:humble
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /ws
COPY . /ws
RUN apt-get update && apt-get install -y sudo git cmake && ./scripts/setup_deps.sh && rm -rf /var/lib/apt/lists/*
RUN . /opt/ros/humble/setup.sh && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
CMD ["bash","-lc","source /ws/install/setup.bash && ros2 launch rs_bringup system.launch.py pcd_path:=/ws/maps/site/map.pcd"]
