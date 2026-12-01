# 架构

## 数据流
```
Mid-360s ─/livox/lidar,/livox/imu─> FAST-LIO ─/Odometry,/cloud_registered (camera_init)─> lio_bridge
(仿真: Gazebo ─/livox/lidar(PointCloud2),/livox/imu─> FAST-LIO(lidar_type 5) ─同上─┘)

lio_bridge ─ TF odom→base_footprint、/odom、/registered_scan (odom 系)
          └ 建图: TF map→odom=I、/global_pose、/map、/global_map_cloud、/save_map 服务
relocalization ─ TF map→odom、/global_pose (PoseStamped)、/localization/ready (Bool, latched)
              └ 速度门控: cmd_vel_localized → (ready 才放行) → cmd_vel_gated
Nav2 代价地图 / collision_monitor ─ 直接订阅 /registered_scan（3D 体素层，sensor_frame=livox_frame）

速度链: controller/behavior → cmd_vel_nav → velocity_smoother → collision_monitor → cmd_vel_localized → [relocalization 门控] → cmd_vel_gated
        cmd_vel_joy(100) / cmd_vel_gated(10) → twist_mux → cmd_vel_mux
        → safety_guard(看门狗/限速/ready/急停) → cmd_vel_out → chassis | Gazebo
mission_manager ─NavigateToPose─> Nav2；订阅 /localization/ready，失定位暂停、恢复后继续
```

## TF
见 `tf_tree.md`（第 10 节为当前行为）：
`map ─(relocalization)→ odom ─(lio_bridge)→ base_footprint ─(mount.yaml static)→ livox_frame ─(static)→ imu_link`
- 实车外参唯一来源：`rs_bringup/config/mount.yaml` + FAST-LIO `extrinsic_R/T`。URDF 只在仿真时定义雷达 link（实车 URDF 只有车体/轮子）。
- 失定位：map→odom 保持最后有效值（LIO 递推），`/global_pose` 停发，ready=false。

## 定位算法（rs_localization/relocalization，原 slam_bringup 已验证逻辑）
未定位：缓存最近 global_scan_count 帧 → KISS-Matcher 全局初值 → small_gicp 精配准 → 重叠率 ≥ min_overlap 才接受
跟踪：最近 tracking_scan_count 帧以上次 map→odom 为初值 small_gicp，限制单次修正量；连续失败 max_tracking_failures 次或超时 → 重新全局配准

## 包
| 包 | 内容 |
|---|---|
| third_party/FAST_LIO | 原版 hku-mars FAST_LIO(ROS2)，3 处最小补丁 |
| third_party/livox_ros_driver2 | 官方驱动（ROS2 布局） |
| rs_localization | lio_bridge、relocalization，内置 KISS-Matcher/ROBIN/PMC/small_gicp |
| rs_bringup | mapping / navigation / system / sim_mapping launch，配置 |
| rs_navigation | Nav2 参数与行为树；洗地覆盖规划、S 型轨迹 + 双闭环段控制（见 coverage.md） |
| rs_description | URDF（车体；sim 时含雷达/IMU 与 Gazebo 插件） |
| rs_drivers | 底盘抽象（serial_v1 / mock），/wheel/odom（预留融合） |
| rs_safety | twist_mux 配置 + safety_guard |
| rs_mission | 任务状态机 + Nav2 执行器 |
| rs_simulation | Gazebo Fortress 厂房、ros_gz 桥接；新增 ground_truth_localizer（仿真直通真值定位，用于 App 接口联调） |
| rs_interfaces | MissionState / ChassisState / MissionCommand / LocalizationStatus（新增，定位置信度） |
| rs_app_bridge | 新增：FastAPI + rclpy 的 App 接口桥接层，对接《App接口联调清单》里"驱动ROS"的条目，详见 [`rs_app_bridge.md`](rs_app_bridge.md) |

## 可替换点
- LIO：任何发布 `/Odometry`(camera_init→body) + `/cloud_registered`(camera_init) 的实现
- 底盘：`rs_drivers.ChassisBackend` + `@register`
- 导航执行：`rs_mission.NavigatorPort`
- 轮速/GNSS 融合：预留，`/wheel/odom` 已发布；后续可在 lio_bridge 与 relocalization 之间插入 EKF 发布 odom→base_footprint


## 导航规划控制（rs_navigation）
| 层 | 实现 | 低速差速要点 |
|---|---|---|
| 全局规划 | SmacPlanner2D | 0.05 m 栅格 A*，cost_travel_multiplier=2 走通道中间，1 Hz 重规划 |
| 局部控制（默认） | Regulated Pure Pursuit | 0.5 m/s 巡航，弯道/近障/近目标自动减速，起终点原地转向，不倒车 |
| 局部控制（可选） | MPPI `controller:=mppi` | 动态障碍多、窄通道绕障更好，CPU 开销更大 |
| 局部代价地图 | VoxelLayer 5×5 m @ 0.05 | 直接用 3D 点云，0.10–1.5 m 高度带，射线清除 |
| 全局代价地图 | 静态栅格 + ObstacleLayer + 膨胀 | 地图外临时障碍也参与规划 |
| 平滑 | velocity_smoother | 加速 0.5 m/s²，减速 0.8 m/s² |
| 碰撞监控 | collision_monitor | 停车多边形（车体外扩 8 cm）+ 减速多边形（前方 0.6 m，40 %），直接读点云，不依赖代价地图 |
| 恢复 | 行为树 | 清图 → 等 3 s → 后退 0.15 m → 转 90°，最多 6 轮 |
| 定位门控 | relocalization | ready=false 时速度清零，Nav2 在首次定位成功后才启动 |
| 硬件安全 | safety_guard | 0.25 s 看门狗、0.6 m/s 硬限速、急停/故障/雷达掉线停车 |

仿真与实车的差异只有：`use_sim_time`、FAST-LIO 输入格式（PointCloud2 / CustomMsg）、外参来源（URDF / mount.yaml）、底盘（Gazebo diff_drive / rs_drivers）。导航参数完全相同（仿真额外叠加 `sim_overrides.yaml`）。

### 需按实车修改
- `nav2_lowspeed.yaml`：`footprint`（当前 0.42×0.39 m，沿用原 nav2_params）、collision_monitor 多边形、速度上限
- `rs_drivers/config/chassis.yaml`：轮距、轮半径
- `rs_description` URDF：仿真车体尺寸与上面保持一致
