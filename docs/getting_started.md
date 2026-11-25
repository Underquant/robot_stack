# 上手

## 编译
```bash
./scripts/setup_deps.sh
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```
首次建议先单独验证定位链：`colcon build --packages-up-to rs_localization fast_lio`

## 实车
1. 网络：改 `src/rs_bringup/config/mid360s_config.json`（host_ip / 雷达 ip）
2. 外参：`config/mount.yaml`（底盘原点在雷达系下的位置）+ FAST-LIO `mid360_real.yaml` 的 extrinsic
3. 建图：
```bash
ros2 launch rs_bringup mapping.launch.py rviz:=true
ros2 service call /save_map std_srvs/srv/Trigger      # → maps/map_xxx/
```
4. 仅定位+导航（与原 slam_bringup 用法一致）：
```bash
ros2 launch rs_bringup navigation.launch.py pcd_path:=$PWD/maps/map_xxx/map_xxx.pcd rviz:=true
```
5. 整机（底盘 + 安全 + 任务 + 云端）：
```bash
MQTT_HOST=<broker> ROBOT_ID=robot001 ros2 launch rs_bringup system.launch.py pcd_path:=$PWD/maps/map_xxx/map_xxx.pcd
```

## 控制器切换
`controller:=mppi`（默认 rpp），适用于 navigation.launch.py 与 system.launch.py。

## 仿真（Gazebo Fortress 厂房）
见 `docs/simulation.md`。最快的验证方式：
```bash
ros2 launch rs_bringup system.launch.py mode:=sim pcd_path:=$PWD/maps/factory/factory.pcd x:=-2 y:=-7 yaw:=1.57 rviz:=true
```

## 回放
```bash
ros2 launch rs_bringup navigation.launch.py pcd_path:=... start_lidar:=false use_sim_time:=true start_nav2:=false
ros2 bag play <bag> --clock
```

## 云端
```bash
docker run -d -p 1883:1883 eclipse-mosquitto:2 mosquitto -c /mosquitto-no-auth.conf
python3 tools/mqtt_client_demo.py goto 2 1 0
```
