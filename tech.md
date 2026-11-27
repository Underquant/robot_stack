# robot_stack 系统技术文档

> 版本：v0.3（rs_navigation 合并、运动控制 v4、低占用定位）
> 适用：Ubuntu 22.04 + ROS 2 Humble；Livox Mid-360s；三轮差速洗地机（前置两驱动轮 + 后置万向轮）
> 平台：x86 开发机 / Gazebo Fortress 仿真 / RK3588（8 GB / 64 GB）实车

---

## 目录
1. 系统概述
2. 软件架构与包结构
3. 坐标系与 TF
4. 数据流与话题总表
5. 模块详解
   - 5.1 传感器与驱动
   - 5.2 FAST-LIO 里程计
   - 5.3 lio_bridge
   - 5.4 relocalization 全局定位
   - 5.5 地图生成与管理
   - 5.6 Nav2 导航配置
   - 5.7 覆盖规划（Boustrophedon）
   - 5.8 运动控制（轨迹 + 双闭环）
   - 5.9 覆盖任务执行（Runner）
   - 5.10 安全链路与调速
   - 5.11 仿真
6. 接口参考（服务 / 话题 / 消息）
7. 理论基础
8. 使用教程
9. 测试方法
10. 调参指南
11. 部署到 RK3588
12. 故障排查
13. 已知局限与后续工作

---

## 1. 系统概述

### 1.1 功能
| 功能 | 说明 |
|---|---|
| 建图 | FAST-LIO 激光惯性里程计 + 体素地图累积，一键导出 PCD / PGM / YAML |
| 定位 | 先验点云上 KISS-Matcher 全局初值 + small_gicp 精配准；失定位 LIO 递推；低占用调度 |
| 全覆盖清扫 | RViz 框选区域 → 弓字形规划（行末原地直角转弯）→ 高精度直线 / 原地转向执行 |
| 点到点导航 | Nav2（SmacPlanner2D + RPP/MPPI），可用于非清扫任务 |
| 安全 | 定位门控、collision_monitor（点云停车 / 减速区）、twist_mux 优先级、safety_guard 看门狗与硬限速 |
| 仿真 | Gazebo Fortress 20×20 m 厂房，与实车同一套话题与算法 |

### 1.2 设计原则
- **仿真与实车只差输入格式与底盘**：话题名、TF、算法完全一致。
- **单一数据源**：外参只在 `mount.yaml`（实车）/ URDF（仿真）定义；world 与真值地图由同一脚本生成。
- **算法与 ROS 接线分离**：`rs_navigation/control`、`coverage`、`geometry`、`fusion` 为纯 Python，可离线单测。
- **找根因，不掩盖**：例如 z 漂移通过启动时机与平地先验解决，而不是在下游抹平。

---

## 2. 软件架构与包结构

### 2.1 分层
```
┌───────────────────── 任务层 ─────────────────────┐
│ coverage_node（框选/规划/执行）  mission_manager（航点任务）│
├───────────────────── 规划控制层 ──────────────────┤
│ Boustrophedon 规划 · CoverageRunner · SegmentController │
│ Nav2：planner_server / controller_server / collision_monitor │
├───────────────────── 定位层 ──────────────────────┤
│ FAST-LIO → lio_bridge → relocalization（KISS-Matcher + small_gicp）│
├───────────────────── 安全层 ──────────────────────┤
│ 定位门控 → twist_mux → safety_guard ← speed_manager / goal_hold │
├───────────────────── 驱动层 ──────────────────────┤
│ livox_ros_driver2 · rs_drivers(chassis) │ Gazebo + ros_gz_bridge │
└──────────────────────────────────────────────────┘
```

### 2.2 包列表
| 包 | 类型 | 内容 |
|---|---|---|
| `third_party/FAST_LIO` | C++ | 原版 hku-mars FAST-LIO（ROS2）+ 补丁（见 ROBOT_STACK_PATCHES.md） |
| `third_party/livox_ros_driver2` | C++ | Livox 官方驱动（已切 ROS2 布局，直接 colcon） |
| `rs_localization` | C++ | `lio_bridge`、`relocalization`、`local_registration.hpp`；内置 KISS-Matcher / ROBIN / PMC / small_gicp |
| `rs_navigation` | Python | Nav2 配置与行为树；覆盖规划；运动控制；coverage_node |
| `rs_bringup` | CMake | launch、定位/安装/Livox 配置、RViz |
| `rs_description` | CMake | URDF（车体；仿真时含雷达、IMU 与 Fortress 插件） |
| `rs_simulation` | Python | 厂房 world、生成脚本、ros_gz_bridge 配置、`wait_for_sim_ready.py` |
| `rs_safety` | Python | safety_guard、goal_hold、speed_manager、twist_mux 配置 |
| `rs_drivers` | Python | 底盘驱动抽象（serial_v1 / mock），发布 `/wheel/odom` |
| `rs_mission` | Python | 航点任务状态机 + Nav2 执行器 |
| `rs_interfaces` | msg/srv | MissionState、ChassisState、MissionCommand |

### 2.3 rs_navigation 内部结构
```
rs_navigation/
├── control/                    纯 Python
│   ├── profile.py              MotionProfile：S 型 / 梯形（静止→静止）
│   ├── pid.py                  PI：积分限幅 + 条件积分防饱和
│   ├── friction.py             FrictionFF：库仑·tanh + 粘滞
│   └── segment_controller.py   SegmentController：直线 / 原地旋转段控制
├── coverage/
│   ├── boustrophedon.py        CoveragePlanner
│   ├── runner.py               CoverageRunner：步骤 → 动作状态机
│   └── preview.py              离线预览（plan_preview）
├── geometry.py                 GridView / simplify_path / find_rejoin
├── fusion.py                   PoseFusion：全局位姿 ⊕ 轮速增量
└── ros/
    ├── coverage_node.py        ROS 接线 + 50 Hz 控制循环
    ├── region_box.py           RViz 可拖拽矩形框
    └── viz.py                  MarkerArray / Path 构造
```

---

## 3. 坐标系与 TF

### 3.1 TF 树
```
map ─(relocalization, 动态)→ odom ─(lio_bridge, 动态)→ base_footprint
                                         └─(static)→ livox_frame ─(static)→ imu_link
```
| 变换 | 发布者 | 来源 |
|---|---|---|
| `base_footprint→livox_frame` | 实车 `mid360_mount.launch.py`；仿真 robot_state_publisher | `mount.yaml` / URDF |
| `livox_frame→imu_link` | 同上 | FAST-LIO `extrinsic_R/T` 的逆 |
| `odom→base_footprint` | lio_bridge | FAST-LIO `/Odometry` |
| `map→odom` | relocalization（建图时 lio_bridge 发单位阵） | 配准结果 |
| `camera_init→body` | **不发布**（`publish.tf_en: false`） | — |

### 3.2 odom 原点定义
odom = **首帧 base_footprint**（REP-105）。设 FAST-LIO 输出 ᶜT_imu（camera_init 为首帧 IMU），外参 ᵇT_imu：

```
ᵒT_c   = ᵇT_imu                         （首帧时 base 与 odom 重合）
ᵒT_base = ᵒT_c · ᶜT_imu · (ᵇT_imu)⁻¹
p_odom  = ᵒT_c · p_camera_init          （/registered_scan 逐点变换）
```
效果：静止启动时 `odom→base_footprint` 为单位阵，odom 系 z 以地面为基准。`odom_at_imu:=true` 可恢复旧行为。

### 3.3 车体几何
| 项 | 值 |
|---|---|
| base_footprint 原点 | 驱动轮轴中点（差速旋转中心） |
| 车体轮廓（x 向前） | x ∈ [-0.32, +0.10]，y ∈ [-0.195, +0.195] |
| 内切 / 外接半径 | 0.10 m / 0.375 m |
| 轮距 / 轮半径 | 0.34 m / 0.08 m（按实车标定） |
| 万向轮 | 车尾，半径 0.035 m |

非对称轮廓的后果：原地旋转扫过半径 0.375 m 的圆，覆盖规划与全局规划都要按外接圆留余量（见 5.6、5.7）。

---

## 4. 数据流与话题总表

### 4.1 主数据流
```
Mid-360 ─/livox/lidar,/livox/imu─▶ FAST-LIO ─/Odometry,/cloud_registered(camera_init)─▶ lio_bridge
(仿真: Gazebo gpu_lidar ─ros_gz_bridge─▶ /livox/lidar(PointCloud2) ─▶ FAST-LIO lidar_type 5)

lio_bridge ─▶ TF odom→base_footprint · /odom · /registered_scan(odom 系)
relocalization ◀─ /registered_scan, /odom, 先验 PCD
               ─▶ TF map→odom · /global_pose · /localization/ready · /localization/state

coverage_node ◀─ /map, /global_pose, /wheel/odom, /global_costmap/costmap, /speed/current
              ─▶ /cmd_vel_smoothed · /coverage/path · /coverage/markers · /coverage/state
              ─▶ compute_path_to_pose（Nav2 全局规划，仅转移/绕障）
```

### 4.2 速度链
```
coverage_node ──────────────────────────────▶ cmd_vel_smoothed
Nav2 controller/behavior ─▶ cmd_vel_nav ─▶ velocity_smoother ─▶ cmd_vel_smoothed
cmd_vel_smoothed ─▶ collision_monitor ─▶ cmd_vel_localized ─▶ relocalization 门控(ready) ─▶ cmd_vel_gated
cmd_vel_joy(100) / cmd_vel_gated(10) ─▶ twist_mux（locks: pause 255, nav_hold 50）─▶ cmd_vel_mux
cmd_vel_mux ─▶ safety_guard（看门狗/限速/急停/雷达/定位）─▶ cmd_vel_out ─▶ 底盘 | Gazebo DiffDrive
```
coverage_node 绕过 velocity_smoother，原因是平滑器会扭曲 S 型曲线；collision_monitor、定位门控、safety_guard 仍全部生效。

### 4.3 话题总表
| 话题 | 类型 | 发布者 | QoS | 说明 |
|---|---|---|---|---|
| `/livox/lidar` | CustomMsg（实车）/ PointCloud2（仿真） | 驱动 / bridge | SensorData | 10 Hz |
| `/livox/imu` | Imu | 驱动 / bridge | SensorData | 200 Hz |
| `/Odometry` | Odometry | FAST-LIO | — | camera_init→body |
| `/cloud_registered` | PointCloud2 | FAST-LIO | — | camera_init 系 |
| `/odom` | Odometry | lio_bridge | — | odom→base_footprint |
| `/registered_scan` | PointCloud2 | lio_bridge | SensorData | odom 系去畸变点云 |
| `/global_pose` | PoseStamped | relocalization | — | map 系，随 /odom 频率 |
| `/localization/ready` | Bool | relocalization | latched | 导航门控 |
| `/localization/state` | String | relocalization | latched | INITIALIZING / TRACKING / DEAD_RECKONING / LOST |
| `/global_map_cloud` | PointCloud2 | relocalization | latched | 先验地图显示 |
| `/map` | OccupancyGrid | map_server / lio_bridge(建图) | latched | 栅格地图 |
| `/wheel/odom` | Odometry | chassis / bridge | — | 50 Hz，速度环反馈 |
| `/ground_truth/odom` | Odometry | bridge（仿真） | — | 仅评估 |
| `/coverage/path` | Path | coverage_node | latched | 完整规划路线 |
| `/coverage/markers` | MarkerArray | coverage_node | latched | 行/横移/转移/已完成/起终点/框 |
| `/coverage/state` | String | coverage_node | latched | IDLE / PLANNED / RUNNING / PAUSED / DONE / FAILED |
| `/coverage/active` | Bool | coverage_node | latched | goal_hold 用 |
| `/speed/current` | String(JSON) | speed_manager | latched | `{"level","linear","angular"}` |
| `/safety/state` | String | safety_guard | latched | OK / ESTOP / FAULT / NO_LOCALIZATION / NO_LIDAR |
| `/chassis/state` | ChassisState | chassis | — | 电池、急停、故障 |

---

## 5. 模块详解

### 5.1 传感器与驱动
- **Livox**：`livox_ros_driver2`，`xfer_format: 1`（CustomMsg），网络配置 `rs_bringup/config/mid360s_config.json`（`host_ip` 本机、`lidar_configs.ip` 雷达）。
- **底盘**：`rs_drivers/chassis_node`，抽象类 `ChassisBackend`，实现 `open / write_wheel_speed / read`，用 `@register('name')` 注册。
  - 订阅 `/cmd_vel_out`，差速逆解为左右轮速（含轮速饱和等比缩放），0.3 s 无指令输出 0；
  - 轮速积分发布 `/wheel/odom`（50 Hz）与 `/chassis/state`；
  - `serial_v1` 为示例协议，**需按实际底盘协议修改**。

### 5.2 FAST-LIO 里程计
原版 hku-mars FAST-LIO（ROS2 分支），补丁列表：

| # | 补丁 | 参数 |
|---|---|---|
| 1 | 原生 TF 开关 | `publish.tf_en`（launch 设 false） |
| 2 | 时间日志数组越界保护 | — |
| 3 | 析构 `if (fp) fclose(fp)` | — |
| 4 | `default_handler()` 跳过 NaN/Inf | 仿真 `lidar_type: 5` |
| 5 | **平地先验**（3 行伪观测） | `ground.enable / height_sigma / tilt_sigma / init_delay` |
| 6 | 输入队列上限 | `buffer.max_lidar / max_imu` |
| 7 | 降采样点数上限 90000 | — |
| 8 | 运行日志写满停止 | — |
| 9 | 退化告警（有效点 < 10 %） | — |
| 10 | aarch64 开启 OpenMP（3 线程） | CMake |

配置文件：
| 文件 | 用途 | 关键差异 |
|---|---|---|
| `mid360_real.yaml` | 实车 PC | `lidar_type: 1`，固定外参，体素 0.5 |
| `mid360_sim.yaml` | 仿真 | `lidar_type: 5`，`point_filter_num: 1`，`blind: 0.3` |
| `mid360_rk3588.yaml` | 实车 RK3588 | 体素 0.4，`cube_side_length: 200`，`det_range: 40`，`point_filter_num: 4` |

### 5.3 lio_bridge
- 输入：`/Odometry`（camera_init→body）、`/cloud_registered`（camera_init）
- 输出：TF `odom→base_footprint`、`/odom`、`/registered_scan`
- 建图模式（`mapping:=true`）：额外发布 `map→odom = I`、`/global_pose`、`/map`、`/global_map_cloud`；八叉树体素质心累积全局点云；服务 `/save_map`（PCD + PGM + YAML，目录 `maps/map_<时间戳>/`）、`/save_pcd`。
- 栅格投影算法见 5.5。

### 5.4 relocalization 全局定位

#### 5.4.1 状态机
```
INITIALIZING ──全局配准/提示配准成功──▶ TRACKING
TRACKING ──连续失败 ≥ max_tracking_failures 或超过有效期──▶ DEAD_RECKONING
DEAD_RECKONING ──局部重匹配成功──▶ TRACKING
DEAD_RECKONING ──超过 60 s 或 15 m──▶ LOST ──全局配准──▶ TRACKING
```
| 状态 | map→odom | /global_pose | ready |
|---|---|---|---|
| INITIALIZING | 不发布 | 不发布 | false |
| TRACKING | 当前估计 | 发布 | true |
| DEAD_RECKONING | 保持最后有效值 | 发布（LIO 递推） | true |
| LOST | 保持（`hold_tf_when_lost`） | 不发布 | false |

#### 5.4.2 配准流程
- **全局初始化**：缓存 `global_scan_count` 帧拼接 → KISS-Matcher（FPFH + ROBIN 最大团 + GNC）得初值 → small_gicp 6 自由度精配准（整张地图）→ 重叠率 ≥ `min_overlap` 才接受。
- **提示初始化**（仿真出生点、`/initialpose`、递推重匹配）：以提示为中心，yaw 偏差 `[0, ±0.35, ±0.7]` 多假设 GICP，取重叠率最高者。
- **跟踪**：最近 `tracking_scan_count` 帧，以上次 map→odom 为初值；局部子图 + 平地 4 自由度；单次修正超过 `max_tracking_translation / rotation` 拒绝；接受时低通 `tf_smoothing`。

#### 5.4.3 低占用模式（`mode`）
| 模式 | 配准触发 | 用途 |
|---|---|---|
| `continuous` | 每 250 ms | 原行为，PC 调试 |
| `scheduled`（默认） | 走过 0.8 m / 转过 20° / 静止 3 s；最高 2 Hz；失败 0.5 s 重试 | 实车、RK3588 |
| `init_only` | 仅初始化；`/relocalization/correct` 手动 | 短任务、调试 |

组件（`local_registration.hpp`）：
- `RegistrationScheduler`：触发判定与失败重试；
- `LocalSubmap`：15 m 半径子图，KD 树缓存，移动 > 3 m 才重建；
- `align_gicp(planar)`：`RestrictDoFFactor` 锁定 roll / pitch / z。

### 5.5 地图生成与管理
- **在线导出**：lio_bridge `/save_map`。
- **离线重投影**：`tools/pcd2pgm_clean.py`，与在线同一算法，支持 `--crop` 等参数。
- **仿真真值地图**：`generate_factory.py` 同时生成 world 与地图。

**栅格投影算法**：
1. 局部地面：0.5 m 粗格取第 3 低点，再取 `ground_window` 邻域最小值；
2. 障碍：相对局部地面高度 ∈ [`min_z`, `max_z`]，每格点数 ≥ `min_points`；
3. 去孤立：8 邻域连通块 < `min_cluster_cells` 删除；
4. 自由区：观测到地面的格为 free，可膨胀 `free_dilation` 格；其余 unknown。

### 5.6 Nav2 导航配置（`nav2_lowspeed.yaml`）
| 组件 | 配置 |
|---|---|
| 全局规划 | SmacPlanner2D，`cost_travel_multiplier: 3.0` |
| 全局代价地图 | `robot_radius: 0.40`（≥ 外接圆），膨胀 0.90 m，静态层 + 点云障碍层 |
| 局部代价地图 | 真实轮廓，VoxelLayer 5×5 m，点云 `/registered_scan`，`sensor_frame: livox_frame` |
| 控制器 | RPP（默认）/ MPPI（`controller:=mppi`），`use_collision_detection: false` |
| collision_monitor | 停车多边形（车体外扩约 5 cm）、减速多边形（前方 0.5 m，40 %） |
| goal checker | `general_goal_checker`（0.15 m）、`precise_goal_checker`（0.05 m） |
| 行为树 | 1 Hz 重规划，恢复：清图 → 等待 → 后退 → 旋转 |

覆盖清扫中，Nav2 只用于**全局规划**（转移与绕障路径），执行由 coverage_node 的段控制器完成。

### 5.7 覆盖规划（Boustrophedon）
输入：栅格地图、机器人位置、矩形区域、起点角。输出：`Step` 序列（`sweep / lateral / transit / turn`）。

流程：
1. **可行域**：地图原始分辨率上腐蚀两次
   - 行驶区：半宽 + `drive_margin`；
   - 旋转区：外接圆半径 + `turn_margin`；
   - 起点区：≥ `start_clearance`；
   - 再降采样到 `plan_resolution`，与矩形区域求交，只保留与起点连通部分。
2. **清扫方向**：`sweep_angle` 指定，或在 0–180° 搜索使行段数最少的方向。
3. **单元分解**：扫描线区间分裂 / 合并处切分单元。
4. **行距自适应**：每单元行数 = ⌈宽度 / 最大行距⌉ + 1，均分，首末行贴边；最大行距 = `clean_width·(1−overlap)`。
5. **行端点**：起点、终点、直角转弯点都必须在旋转区内；转弯不可行处改为平滑转移。
6. **单元排序**：从起点角开始，贪心选入口最近的单元；最远角所在单元最后。
7. **首行**：首单元中第一条有起点安全点的行作为首行，贴墙行移到单元最后补扫。

### 5.8 运动控制（轨迹 + 双闭环）
每段都是"静止→静止"：直线 `Line(a→b)` 或原地旋转 `Turn(→heading)`。

**上层：轨迹**
- `MotionProfile(D, v_max, a_max, j_max)`：j_max > 0 为 7 段 S 型，≤ 0 为梯形；距离不足时二分求峰值速度；`sample(t) → (s, v, a)`。
- 前馈：`u_ff = v_ref + τ·a_ref + FrictionFF(v_ref)`。

**下层：双闭环**
- 位置环
  - 纵向：`v_ref = v_ff + clamp(kp_s·(s_ref − s))`
  - 横向（过阻尼）：`w = −k1·ψ − (k1/2ζ)²·e / v`
  - 旋转：`w_ref = w_ff + clamp(kp_yaw·(θ_ref − θ))`
- 速度环：`PI(v_ref − v_meas)`，积分限幅 + 条件积分（输出饱和且误差同向时不累积）；轮速超时退化为纯前馈。

**辅助机制**
| 机制 | 作用 |
|---|---|
| 时延外推 | 位姿按实测速度外推 `pose_latency` |
| 执行器前馈 | `actuator_tau · a_ref` 抵消一阶滞后 |
| 时间缩放 | 落后参考 > `track_err_max` 时冻结曲线时间；累计 > `stall_time` → BLOCKED |
| 完成判定 | 曲线结束 + 误差 < 容差 + 实测静止持续 `settle_time` |
| 融合位姿 | 全局位姿 ⊕ 轮速增量（50 Hz） |

### 5.9 覆盖任务执行（CoverageRunner）
| Step | 展开动作 |
|---|---|
| sweep / lateral | `turn(heading)` → `line(a, b)` |
| turn | `turn(heading)` |
| transit | `plan(goal)` → Nav2 全局路径 → `simplify_path` 拉直 → 每段 `turn + line` → 末端 `turn(下一行方向)` |

失败处理：
- 清扫行 BLOCKED → `find_rejoin` 找障碍后方连续 0.8 m 空闲点 → `plan(rejoin)` 绕行 → 对正 → 继续本行剩余；
- 转移段 BLOCKED → 从当前位置重新规划同一目标；
- 同一步重试 `max_retries` 次后跳过；连续跳过 `max_skips` 次 → FAILED。

### 5.10 安全链路与调速
| 组件 | 功能 |
|---|---|
| 定位门控 | relocalization 在 `ready=false` 时拦截导航速度 |
| collision_monitor | 直接读点云：停车区立即停，减速区 40 % |
| twist_mux | 遥控（100）> 导航（10）；锁：`safety/pause`（255）、`nav_hold`（50） |
| goal_hold | 无任务时锁导航；`/coverage/active=true` 时解锁 |
| safety_guard | 0.25 s 看门狗；硬限速；急停/故障/雷达掉线/无定位停车；参数可在线改 |
| speed_manager | 一次设置同时下发 RPP、velocity_smoother、Nav2 speed_limit、旋转速度、safety_guard、coverage |

调速档位：slow 0.20 / normal 0.35 / fast 0.50 m/s；`speed:=auto` 时仿真 0.8、实车 normal。

### 5.11 仿真
| 部件 | Fortress 插件 | ROS 话题 |
|---|---|---|
| 差速底盘 | DiffDrive | `/cmd_vel_out` → `/model/robot/cmd_vel` |
| 轮速 | DiffDrive | `/wheel/odom` |
| Mid-360 | gpu_lidar 900×24，-7.22°~55.22° | `/livox/lidar`（PointCloud2） |
| IMU | imu 200 Hz | `/livox/imu` |
| 真值 | OdometryPublisher | `/ground_truth/odom` |

启动顺序：Gazebo → `wait_for_sim_ready.py`（时钟、点云、IMU 静止 3 s）→ FAST-LIO / 定位 / Nav2 / RViz。

---

## 6. 接口参考

### 6.1 服务
| 服务 | 类型 | 说明 |
|---|---|---|
| `/coverage/confirm_region` | Trigger | 按当前框规划 |
| `/coverage/start` | Trigger | 开始 / 继续 |
| `/coverage/pause` | Trigger | 暂停（当前动作恢复后重做） |
| `/coverage/stop` | Trigger | 停止 |
| `/coverage/next_start_corner` | Trigger | 轮换起点角 |
| `/coverage/clear_region` | Trigger | 清除规划 |
| `/relocalization/correct` | Trigger | 下个周期做一次局部配准 |
| `/save_map` | Trigger | 导出地图（建图模式） |
| `/mission/command` | rs_interfaces/MissionCommand | 航点任务 start / pause / resume / cancel / goto |

### 6.2 自定义消息
```
MissionState:  header, state, mission_id, current_index, total, message
ChassisState:  header, battery_percent, battery_voltage, estop_pressed, motor_fault, error_code
MissionCommand.srv:  command, payload(JSON) → success, message
```

### 6.3 命令行工具
| 工具 | 用途 |
|---|---|
| `tools/cov` | `plan / start / pause / resume / stop / corner / clear / state / speed <slow|normal|fast|m/s>` |
| `tools/pcd2pgm_clean.py` | PCD → 干净栅格地图 |
| `tools/check_ros_graph.sh` | 检查重复节点、rosbag 播放器、话题发布者 |
| `ros2 run rs_navigation plan_preview` | 离线覆盖规划预览 |

---

## 7. 理论基础

### 7.1 FAST-LIO：迭代误差状态卡尔曼滤波（IEKF）
- 状态：位置、姿态、外参、速度、陀螺/加计零偏、重力（S²）。
- 预测：IMU 积分；更新：每个激光点到 ikd-tree 局部平面的距离作为观测，`r = nᵀ(R·p + t) + d`。
- 姿态采用右扰动 `R·Exp(δθ)`，雅可比 `∂r/∂δθ = ([p]× Rᵀ n)ᵀ`。

### 7.2 平地先验伪观测
启动静止时记录上方向 `u = −g/|g|`、高度 `c₀ = uᵀp`、车体系上方向 `b = R₀ᵀu`。每次更新追加：

| 行 | 残差 | 雅可比 |
|---|---|---|
| 高度 | `r_h = uᵀp − c₀` | `∂/∂p = uᵀ` |
| 倾角 k=1,2 | `r_k = e_kᵀ R b`（e₁, e₂ ⊥ u） | `∂/∂δθ = ([b]× Rᵀ e_k)ᵀ` |

按 `√R_laser / σ` 缩放，使信息量为 `1/σ²`。雅可比已数值验证（误差 4e-10）。

### 7.3 GICP 与 4 自由度约束
GICP 代价：`Σ dᵢᵀ (C_tᵢ + R C_sᵢ Rᵀ)⁻¹ dᵢ`，`dᵢ = q_i − (R p_i + t)`。
4 自由度：在 Hessian 上对 rx、ry、tz 加大权重（`RestrictDoFFactor`，λ=1e9），等效只优化 x、y、yaw。前提是 odom 系 z 轴与重力对齐（由 7.2 保证）。

### 7.4 KISS-Matcher 全局配准
体素降采样 → Faster-PFH 特征 → 对应点 → ROBIN 图论最大团剔除外点 → GNC 鲁棒求解，无需初值。

### 7.5 Boustrophedon 单元分解
沿清扫方向扫描线，自由区间数变化（障碍出现 / 消失）时切分单元，每单元内往返覆盖，单元间连接构成整体路径。

### 7.6 S 型速度曲线
7 段：加加速 → 匀加速 → 减加速 → 匀速 → 加减速 → 匀减速 → 减减速，加加速度 ±j_max。峰值加速度 `a = min(a_max, √(v·j))`，加速段距离 `v·t_a/2`。距离不足时二分峰值速度。

### 7.7 横向过阻尼控制
小误差线性化：`ė = v·ψ`，`ψ̇ = ω`。令 `ω = −k₁ψ − k₂·e/v`，代入得 `ë = v·ψ̇ = −k₁·ė − k₂·e`，即二阶系统 `s² + k₁s + k₂ = 0`（与速度无关，增益随速度自动调度）。取 `k₂ = (k₁/2ζ)²`，ζ > 1 时为两个负实根，无振荡收敛。

### 7.8 PI 防饱和
积分限幅 `|I| ≤ I_max`；条件积分：输出饱和且误差与饱和方向一致时本周期不累积积分，避免饱和解除后超调。

### 7.9 时延与执行器补偿
- 位姿延迟 L：`x̂ = x + v·cos(θ+½ωL)·L`，`θ̂ = θ + ωL`；
- 执行器一阶滞后 τ：`u = v_ref + τ·a_ref`，使实际速度跟上参考。

---

## 8. 使用教程

### 8.1 环境与编译
```zsh
cd ~/robot_stack                     # 路径只用英文，无空格无括号
./scripts/setup_deps.sh              # apt 依赖、Livox-SDK2、rosdep、ros-gz、ignition-fortress
source /opt/ros/humble/setup.zsh
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.zsh
```
建议写入 `~/.zshrc`：
```zsh
source ~/robot_stack/install/setup.zsh
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=wen_robot IGN_IP=127.0.0.1
alias cov=~/robot_stack/tools/cov
```

### 8.2 仿真
```zsh
# 真值地图直接跑整机
ros2 launch rs_bringup system.launch.py mode:=sim \
  pcd_path:=$PWD/maps/factory/factory.pcd x:=-2 y:=-7 yaw:=1.57 rviz:=true   # gui:=true 显示 Gazebo
# 仿真建图
ros2 launch rs_bringup sim_mapping.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_out
ros2 service call /save_map std_srvs/srv/Trigger
# 修改场景
python3 src/rs_simulation/scripts/generate_factory.py
```

### 8.3 实车建图
```zsh
ros2 launch rs_bringup mapping.launch.py rviz:=true
# 遥控走完场地，尽量回到起点；人不要跟在机器人旁边
ros2 service call /save_map std_srvs/srv/Trigger          # → maps/map_<时间戳>/
python3 tools/pcd2pgm_clean.py maps/map_xxx/map_xxx.pcd   # 地图脏时离线重投影
```

### 8.4 实车整机
```zsh
ros2 launch rs_bringup system.launch.py pcd_path:=$PWD/maps/map_xxx/map_xxx.pcd \
  platform:=rk3588 speed:=normal rviz:=true
```
等待 `/localization/state` = TRACKING。

### 8.5 清扫操作
1. RViz 工具栏选 **Interact**，拖动白框（角点缩放、中心平移），绿色角为起点；
2. `cov plan` → 框变青色、显示路线；
3. `cov corner` 换起点角（可选）；
4. `cov start`；运行中 `cov pause / start / stop`；
5. `cov speed 0.3` 调速；`cov state` 查看状态。

RViz 图例：蓝 = 清扫行，红 = 行末横移，黄点 = 原地旋转点，橙虚线 = 转移，绿粗线 = 已完成，品红 = 当前执行段。

### 8.6 点到点导航 / 航点任务
```zsh
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 6.0, y: 8.5}, orientation: {w: 1.0}}}}"
ros2 service call /mission/command rs_interfaces/srv/MissionCommand \
  "{command: goto, payload: '{\"x\": 6.0, \"y\": 8.5, \"yaw\": 0.0}'}"
```

### 8.7 rosbag 回放
```zsh
ros2 launch rs_bringup navigation.launch.py pcd_path:=... start_lidar:=false use_sim_time:=true start_nav2:=false
ros2 bag play <bag> --clock
```

---

## 9. 测试方法

### 9.1 离线单元测试
```zsh
colcon test --packages-select rs_navigation rs_safety rs_mission && colcon test-result --verbose
```
| 测试 | 内容 |
|---|---|
| `test_control.py` | 曲线静止→静止；5 m 直线过冲 < 3 cm；90°/179° 转弯过冲 < 1.5°；被挡判定 BLOCKED |
| `test_boustrophedon.py` | 行末转弯直角；行距 ≤ 最大行距；起点角正确 |
| `test_guard_logic.py` | 加速度限幅、门控逻辑 |
| `test_state_machine.py` | 航点任务失定位暂停/恢复、重试/失败 |

### 9.2 离线基准（已完成）
| 项 | 条件 | 结果 |
|---|---|---|
| 直线 5 m | τ=0.12 s，延迟 0.1 s，0.8 m/s | 过冲 < 1 mm，横向误差 < 1 mm |
| 原地 90° / 179° | 同上 | 过冲 0.02° |
| 整轮清扫 7.5×6 m | 同上 | 79 步全完成，6.4 min |
| 参数失配 | 实际 0.2 s / 0.2 s | 行末过冲 4 cm，转弯 4.7° |
| 4 vs 6 自由度 | 厂房地图 | 迭代均 7 次，精度一致 |
| 4 自由度对 odom 倾斜 | 0.5° / 1.0° | xy 误差 1.2 / 2.1 cm |
| 调度 vs 连续 | 10 min 清扫 | 2000 → 332 次配准 |

### 9.3 集成测试清单（仿真 / 实车）
| 测试 | 方法 | 通过标准 |
|---|---|---|
| TF 完整性 | `ros2 run tf2_tools view_frames` | map→odom→base_footprint→livox_frame→imu_link |
| 静止原点 | `tf2_echo odom base_footprint` | 接近单位阵 |
| 全局重定位 | `global_init:=true`，换不同起点 | 进入 TRACKING |
| 定位精度 | 对比 `/global_pose` 与 `/ground_truth/odom` | < 5 cm |
| 失定位恢复 | 遮挡雷达数秒 | DEAD_RECKONING → TRACKING，`/global_pose` 不中断 |
| 绑架 | Gazebo 拖动机器人 | 超限后 LOST → 全局恢复 |
| 长时 z 稳定 | 往返 30 min | `/Odometry` z ±3 cm |
| 行末停车 | 清扫观察 | 无冲出，原地直角转弯 |
| 3D 避障 | 目标在工作台另一侧 | 绕开台面 |
| 动态障碍 | 路径上放箱子 | 停车 → 绕行 → 回到本行 |
| CPU | `top -H` | 对比 continuous / scheduled |

---

## 10. 调参指南

### 10.1 实车标定顺序
1. **轮距 / 轮半径**：`rs_drivers/config/chassis.yaml`，原地转 10 圈对比轮速里程计与实际；
2. **`actuator_tau`**：阶跃速度指令，`/wheel/odom` 到 63 % 的时间；
3. **`pose_latency`**：`/global_pose` 时间戳与当前时间之差的典型值；
4. **摩擦 `fc_v / fc_w`**：缓慢增大指令直到刚好起步；
5. **速度环 `kp_v / ki_v`**：由小到大，跟随无振荡；
6. **横向 `k_heading / zeta`**：直线摆动加大 zeta，纠偏慢加大 k_heading。

### 10.2 运动控制（`coverage.yaml` → `motion.*`，在线修改从下一段生效）
| 现象 | 调整 |
|---|---|
| 行末冲出 | 校准 `pose_latency`、`actuator_tau`；减小 `a_max` |
| 转弯过冲 | 减小 `alpha_max` / `jerk_ang`；校准 `actuator_tau` |
| 直线摆动 | 增大 `zeta`（1.3 → 1.6），减小 `k_heading` |
| 纠偏慢 | 增大 `k_heading` |
| 低速爬行 / 起步顿 | 增大 `fc_v / fc_w` |
| 频繁误判被挡 | 增大 `track_err_max`、`stall_time` |
| 启停冲击大 | 减小 `j_max`（更柔的 S 型） |

### 10.3 覆盖规划（`plan.*`）
| 需求 | 调整 |
|---|---|
| 行距 | `clean_width`、`overlap` |
| 更贴墙 | 减小 `drive_margin`（≥ 0.05）、`turn_margin` |
| 起点离墙 | `start_clearance` |
| 方向 | `sweep_angle`（度）或 `.nan` 自动 |

### 10.4 定位
| 现象 | 调整 |
|---|---|
| 全局匹配失败 | 减小 `kiss_voxel_size`、`kiss_min_inliers`；增大 `global_scan_count`；或给 `/initialpose` |
| 重叠率不足 | 减小 `min_overlap`；检查地图与场景一致性 |
| CPU 高 | `mode: scheduled`，增大 `schedule.distance / min_interval`，`gicp_threads: 2` |
| 修正跳变 | 减小 `schedule.tf_smoothing` |
| 长走廊退化 | 增大 `ground.height_sigma` 不变；关注 `LIO weak constraint` 告警，必要时融合轮速 |

### 10.5 地图投影（`map_export.yaml` / `pcd2pgm_clean.py`）
| 现象 | 调整 |
|---|---|
| 噪点 / 拖影 | `min_points 6`，`min_cluster 8` |
| 窗外点 | `--crop` |
| 门槛被当障碍 | `min_z 0.25` |
| 大设备下灰色 | `ground_window 4` |

---

## 11. 部署到 RK3588

| 项 | 建议 |
|---|---|
| 系统 | Ubuntu 22.04 aarch64 + ROS 2 Humble |
| 编译 | `-DCMAKE_BUILD_TYPE=Release`；FAST-LIO aarch64 自动开 OpenMP 3 线程 |
| FAST-LIO | `platform:=rk3588` → `mid360_rk3588.yaml` |
| 定位 | `mode: scheduled`，`gicp_threads: 2`，`submap.enabled: true` |
| 仿真 / RViz | 不在机载运行，RViz 放远端 PC（同 `ROS_DOMAIN_ID`，关闭 `ROS_LOCALHOST_ONLY`） |
| 内存 | 先验地图体素 0.25；FAST-LIO 局部立方体 200 m |
| CPU 绑核 | 可将 fastlio_mapping 绑 A76 大核（`taskset -c 4-7`） |
| DDS | 建议 CycloneDDS + 加大接收缓冲（`net.core.rmem_max`） |
| 自启动 | systemd 服务调用 `ros2 launch rs_bringup system.launch.py ...` |

验收：`top -H` 记录各进程 CPU；往返 30 min z 漂移；`/localization/state` 长时间 TRACKING；无 `LIO falling behind`。

---

## 12. 故障排查

| 现象 | 原因 | 处理 |
|---|---|---|
| `/bin/sh: "(" unexpected` | 路径含括号 | 换纯英文路径，清 build/install/log |
| xacro `redefining global symbol` | 属性名与 Python 内置冲突 | 改名 |
| `executable ... not found` | 脚本无执行权限 | 已改为 python3 调用；重新编译 |
| Node `AttributeError: __enter__` | 属性名覆盖 Node 内部属性 | 避免 handle/clients 等名字 |
| `Logger severity cannot be changed` | 同一调用点不同日志级别 | 拆成两个调用 |
| `Transform data too old` | use_sim_time 未生效 / LIO 落后 | 检查 `ros2 param get <node> use_sim_time`；清残留进程 |
| `Sensor origin out of map bounds` | LIO z 漂移 | 确认启动等待生效；检查 IMU 静止读数 |
| Gazebo 两辆车 | 残留服务端 / 局域网冲突 | 杀 ruby/ign 进程；设 `IGN_PARTITION` |
| 突然出现旧地图 | 残留 `ros2 bag play` / 局域网 | `check_ros_graph.sh`；隔离 DOMAIN |
| `Waiting for valid global alignment` | 全局匹配失败 | 看 `rejected` 日志；给 `/initialpose` |
| Nav2 面板 Localization inactive | 生命周期管理器命名 | 已改 `lifecycle_manager_localization` |
| 去起点转圈不走 | goal checker 未指定 | 行为树已指定 |
| collision ahead 卡住 | 贴墙 / RPP 自检 | 已关 RPP 自检，增大余量 |
| 行末超调 | 延迟 / 滞后参数失配 | 按 10.1 标定 |
| `/wheel/odom` 无数据 | 桥接未通 / 驱动未启动 | `ros2 topic hz /wheel/odom`；速度环会退化为前馈 |

日志查看：
```zsh
ros2 launch ... 2>&1 | tee ~/run_$(date +%H%M).log
grep -E "ERROR|WARN" ~/run_xxxx.log
ros2 run rqt_console rqt_console
ls -t ~/.ros/log | head
```

---

## 13. 已知局限与后续工作
| 项 | 说明 | 方向 |
|---|---|---|
| 仿真去畸变 | 帧内时间偏移 = 0，无法验证逐点去畸变 | Fortress 自定义传感器插件读取 mid360.csv |
| Livox 非重复扫描 | 仿真为规则网格 | 同上 |
| LIO 无回环 | 大场地长距离累积误差依赖重定位 | 分区建图或引入回环 |
| 轮速 / GNSS 融合 | `/wheel/odom` 已发布，未进 LIO | EKF 或 LIO 紧耦合轮速 |
| 沿边清扫 | 墙边约 0.3 m 未覆盖 | 增加沿边模式 |
| 底盘协议 | `serial_v1` 为示例 | 按实际协议实现 |
| 离线测试覆盖 | ROS 构造与接线问题只能实机暴露 | 增加 launch_testing 冒烟测试 |
| RK3588 实测 | 低占用数据为离线估算 | 上车记录 CPU / 内存基线 |
