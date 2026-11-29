# 仿真：Gazebo Fortress 厂房

## 依赖
```bash
sudo apt install ros-humble-ros-gz ignition-fortress     # setup_deps.sh 已包含
```

## 场景（`src/rs_simulation/worlds/factory.sdf`）
20×20 m 厂房，墙高 6 m，无屋顶，原点在中心，x 向东，y 向北。
| 区域 | 内容 | 用途 |
|---|---|---|
| 西侧 | 两排共 10 组 3 m 高货架，随机放货箱，通道 2 m | 长走廊、重复结构，测试定位退化 |
| 中部 | 6 根立柱、托盘、工作台（细腿和台面）、防撞柱 | 测试 3D 避障：工作台面 2D 激光扫不到 |
| 东侧 | 10 m 输送线、3 台设备、电控柜 | 窄通道、绕障 |
| 东北角 | 3 m 高办公室隔墙，1 m 门洞 | 过门 |
| 南墙 | 4 m 卷帘门（关闭） | 不同材质的平面 |

场景由 `scripts/generate_factory.py` 生成，同时输出**真值先验地图** `maps/factory/factory.{pcd,pgm,yaml}`。world 和地图来自同一份几何定义，保证一致。
修改场景后重新生成：
```bash
python3 src/rs_simulation/scripts/generate_factory.py   # 默认写回 worlds/ 与 maps/factory/
colcon build --packages-select rs_simulation
```

## 机器人（`rs_description/urdf/diff_mid360.urdf.xacro`，`sim:=true`）
| 部件 | Fortress 插件 | Gazebo 话题 | ROS 话题（与实车一致） |
|---|---|---|---|
| 差速底盘 | DiffDrive | /model/robot/cmd_vel | **/cmd_vel_out**（ROS→GZ，来自 safety_guard） |
| 轮速里程计 | DiffDrive | /model/robot/wheel_odom | **/wheel/odom** |
| Mid-360 点云 | gpu_lidar 360°×(-7.22°~55.22°)，900×24 点/帧，10 Hz，0.1–40 m，σ=0.01 m | /livox/points/points | **/livox/lidar**（PointCloud2，frame: livox_frame） |
| Mid-360 IMU | imu 200 Hz | /livox/imu | **/livox/imu**（frame: imu_link） |
| 真值位姿 | OdometryPublisher | /model/robot/odometry_gt | /ground_truth/odom（仅评估，算法不用） |
| 时钟 | — | /clock | /clock |

仿真和实车都跑**真实的 FAST-LIO**，只是输入格式不同：
| | 话题 | 消息 | FAST-LIO 配置 | 解析 |
|---|---|---|---|---|
| 实车 | /livox/lidar | livox_ros_driver2/CustomMsg | mid360_real.yaml，`lidar_type: 1` | 逐点 offset_time（ns→ms），逐点去畸变 |
| 仿真 | /livox/lidar | sensor_msgs/PointCloud2 | mid360_sim.yaml，`lidar_type: 5` | `default_handler()`，PointXYZI，帧内偏移=0 |

**局限**：仿真帧内时间偏移全为 0，FAST-LIO 把整帧视为同一时刻采样。可以验证建图、定位、导航全链路，但**不能验证 Mid-360 非重复扫描下的逐点运动去畸变**。

## 运行
```bash
# 1) 直接用真值地图跑整机（FAST-LIO + 重定位 + 导航 + 安全 + 任务）
ros2 launch rs_bringup system.launch.py mode:=sim pcd_path:=$PWD/maps/factory/factory.pcd x:=-2 y:=-7 yaw:=1.57 rviz:=true

# 2) 或者自己建图
ros2 launch rs_bringup sim_mapping.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_out
ros2 service call /save_map std_srvs/srv/Trigger

# 无界面
ros2 launch rs_simulation sim.launch.py headless:=true
```
在 RViz 里用 “Nav2 Goal” 下发目标点，或 `ros2 action send_goal /navigate_to_pose ...`。

## 建议的测试
| 测试 | 做法 | 预期 |
|---|---|---|
| 全局重定位 | 换不同的 `x/y/yaw` 起点 | `/localization/ready` 变为 true，`map→odom` 正确 |
| 定位精度 | 对比 `/global_pose` 与 `/ground_truth/odom` | 误差 < 0.1 m |
| 绑架 | 在 Gazebo 里拖动机器人 | 跟踪失败，全局配准后恢复 |
| 3D 避障 | 目标点设在工作台另一侧 | 绕开台面，不从台下钻过 |
| 动态障碍 | 在 Gazebo GUI 里放一个箱子到路径上 | 减速或停车，然后重新规划 |
| 窄通道 | 在货架通道和输送线旁导航 | RPP 能通过，碰撞监控不误停 |

## 启动顺序（自动）
仿真下 `system.launch.py` / `sim_mapping.launch.py` 先启动 Gazebo，`wait_for_sim_ready.py` 等到下面三项都满足并持续 `sim_settle_time`（默认 3 s）后，才启动 FAST-LIO、定位、Nav2 和 RViz：
1. `/clock` 在走
2. `/livox/lidar` 有点云
3. IMU 静止：|a|≈9.81，波动 < 0.08，角速度 < 0.05 rad/s

原因：FAST-LIO 用最开始的 IMU 数据估计重力方向和零偏。车还在下落或弹跳时就启动，重力方向会估错，之后 z 会持续漂（`Sensor origin ... -3.28 out of map bounds`）。
机器人生成高度改为 3 mm（原 2 cm），基本不再下落。
