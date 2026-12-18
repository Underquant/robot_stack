# robot_stack 系统技术文档

> 版本：v0.5（2026-12-01：进入交付/App联调阶段——默认开启安全层，新增仿真直通真值定位，新增 rs_app_bridge 接口桥接层；运动控制沿用 2026-11-29 架构调整版 + 原地摆动修复）
> 适用：Ubuntu 22.04 + ROS 2 Humble；Livox Mid-360；三轮差速研磨/清扫机器人（前置两驱动轮 + 后置万向轮）
> 平台：x86 开发机（调试）/ RK3588（8 GB，实车机载）

---

## 目录
1. 系统概述
2. 软件架构与包结构
3. 坐标系与 TF
4. 数据流与话题总表
5. 定位模块详解（FAST-LIO → lio_bridge → relocalization）
6. 导航 / 运动控制模块详解（coverage_node 控制循环）
7. 覆盖规划（Boustrophedon）
8. 安全链路与调速
9. 接口参考
10. 使用教程
11. 测试方法
12. 调参指南
13. 部署到 RK3588
14. 故障排查
15. 变更记录（2026-11-29 架构调整与原地摆动修复）
16. 变更记录（2026-12-01 交付/App联调准备：安全层默认开启、仿真直通定位、rs_app_bridge、定位置信度）

---

## 1. 系统概述

### 1.1 功能
| 功能 | 说明 |
|---|---|
| 建图 | FAST-LIO 激光惯性里程计 + 体素地图累积，一键导出 PCD / PGM / YAML |
| 定位 | 先验点云上 KISS-Matcher 全局初值 + small_gicp 精配准；失定位 LIO 递推；低占用调度 |
| 全覆盖清扫 | RViz 框选区域 → 弓字形规划（行末原地直角转弯）→ 恒速直行 + 原地转向执行 |
| 点到点导航 | Nav2（SmacPlanner2D + RPP/MPPI），可用于非清扫任务；覆盖作业中仅用于转移/绕障的全局规划 |
| 安全 | 定位门控、collision_monitor（点云停车/减速区，当前临时关闭）、twist_mux 优先级、safety_guard 看门狗与硬限速（当前临时关闭，见第 15 节） |

### 1.2 设计原则
- **单一数据源**：外参只在 `rs_bringup/config/mount.yaml` 定义，由 `static_transform_publisher` 发布；URDF 不再携带传感器外参（2026-11-29 移除仿真模块后，URDF 只描述车体几何）。
- **算法与 ROS 接线分离**：`rs_navigation/control`、`coverage`、`geometry`、`fusion` 为纯 Python，可离线单测，不依赖 rclpy。
- **电机自带速度闭环，上层不再做底层闭环**（2026-11-29 架构调整）：直行恒速阶跃给定，原地旋转恒定角速度（或 P 控制）给定，上层只做"贴线"的横向微调和到位判断，不再有 S 型/梯形轨迹规划、不再有速度环 PI、不再有摩擦前馈。
- **找根因，不掩盖**：例如这次"原地摆动不收敛"问题，没有简单加大容差掩盖，而是追到 `_line_step` 对准分支缺执行延迟补偿的根因（详见第 15 节）。

> 2026-12-01 起恢复仿真支持：`rs_simulation` 包（Gazebo Fortress 工厂场景、ros_gz 桥接）、`system.sh`/`system.launch.py` 的 `mode:=sim` 分支均保留并继续维护，用于和 App 的接口联调（不用去厂房对接真实硬件）。新增 `ground_truth_localizer`（仿真直通真值定位，见第 16 节）：跳过 FAST-LIO/KISS-Matcher/small_gicp 整条链路，直接用 Gazebo 真值当 `/global_pose`，只在 `mode:=sim` 且显式 `ground_truth_localization:=true` 时启用，默认关闭；实车路径不受影响。详见 [`simulation.md`](simulation.md)。

---

## 2. 软件架构与包结构

### 2.1 分层

```mermaid
flowchart TB
    subgraph task["任务层"]
        cov["coverage_node<br/>(框选/规划/执行)"]
        mission["mission_manager<br/>(航点任务)"]
    end
    subgraph plan["规划控制层"]
        bou["Boustrophedon 规划"]
        runner["CoverageRunner"]
        seg["SegmentController"]
        nav2["Nav2: planner_server /<br/>controller_server /<br/>collision_monitor(可选)"]
    end
    subgraph loc["定位层"]
        lio["FAST-LIO"]
        bridge["lio_bridge"]
        reloc["relocalization<br/>(KISS-Matcher + small_gicp)"]
    end
    subgraph safe["安全层（enable_safety=true 时）"]
        gate["定位门控"]
        mux["twist_mux"]
        guard["safety_guard"]
        speedmgr["speed_manager / goal_hold"]
    end
    subgraph drv["驱动层"]
        livox["livox_ros_driver2"]
        chassis["grinder_remote /<br/>rs_drivers(chassis)"]
    end

    task --> plan --> loc
    plan --> safe --> drv
    loc --> drv
```

2026-12-01 起默认配置为 `enable_safety=true`（见第 16 节变更记录），`coverage_node` 的 `cmd_topic` 已改回 `cmd_vel_smoothed`，走完整安全链路。`enable_collision_monitor` 仍默认 `false`（点云延迟根因未查清，第 8 节有状态表）。

### 2.2 包列表
| 包 | 类型 | 内容 |
|---|---|---|
| `third_party/FAST_LIO` | C++ | 原版 hku-mars FAST-LIO（ROS2）+ 补丁（见 `ROBOT_STACK_PATCHES.md`） |
| `third_party/livox_ros_driver2` | C++ | Livox 官方驱动（ROS2 布局，直接 colcon） |
| `rs_localization` | C++ | `lio_bridge`、`relocalization`、`local_registration.hpp`；内置 KISS-Matcher / ROBIN / PMC / small_gicp |
| `rs_navigation` | Python | Nav2 配置与行为树；覆盖规划；运动控制；`coverage_node` |
| `rs_bringup` | CMake | launch、定位/安装/Livox 配置、RViz |
| `rs_description` | CMake | URDF（车体几何；外参由 `mount.yaml` 的 static TF 发布，不再内置于 URDF） |
| `rs_safety` | Python | `safety_guard`、`goal_hold`、`speed_manager`、`twist_mux` 配置 |
| `rs_drivers` | Python | 底盘驱动抽象（`serial_v1` / `mock`），发布 `/wheel/odom`（当前控制链路已不使用它做反馈，见第 6 节） |
| `grinder_remote` | Python | 实际在用的底盘驱动（Modbus RTU 串口），发布 `/wheel_rpm`、`/grinder/*`、`/chassis/state` |
| `rs_mission` | Python | 航点任务状态机 + Nav2 执行器 |
| `rs_interfaces` | msg/srv | `MissionState`、`ChassisState`、`MissionCommand` |

### 2.3 rs_navigation 内部结构（2026-11-29 架构调整后）
```
rs_navigation/
├── control/                    纯 Python，无 ROS 依赖，可离线单测
│   ├── lateral.py              LateralController：直行段"贴线"横向微调（pid/lqr/mpc 可切换）
│   └── segment_controller.py   SegmentController：
│                                  _line_step()  恒速直行 + 横向微调 + 原地对准子状态
│                                  _turn_step()  原地旋转（延迟预测 P 控制）
│                                  _delayed_turn_p()  两者共用的延迟补偿核心（本次修复新增）
│                                  _osc_stuck()       振荡卡住检测（本次修复新增）
├── coverage/
│   ├── boustrophedon.py        CoveragePlanner：弓字形规划
│   ├── runner.py                CoverageRunner：步骤 → 动作状态机，失败重试/绕障/跳过
│   └── preview.py               离线预览（plan_preview）
├── geometry.py                  GridView / simplify_path / find_rejoin
├── fusion.py                    PoseFusion：全局位姿 ⊕ IMU 角速度积分航向（2026-11-29 起不再用轮速）
└── ros/
    ├── coverage_node.py         ROS 接线 + 50 Hz 控制循环
    ├── twist_relay.py           安全层关闭时的最小话题转发（替代 topic_tools，避免额外系统依赖）
    ├── region_box.py            RViz 可拖拽矩形框
    └── viz.py                   MarkerArray / Path 构造
```

> 已删除的旧文件（11-29 架构调整的产物，之前残留在仓库里未清理，这次一并移除）：`control/profile.py`（S 型/梯形轨迹）、`control/pid.py`（速度环 PI）、`control/friction.py`（摩擦前馈）——新架构假设电机自带速度闭环，不再需要这三者。

---

## 3. 坐标系与 TF

### 3.1 TF 树
```
map ─(relocalization, 动态)→ odom ─(lio_bridge, 动态)→ base_footprint
                                         └─(static, mount.yaml)→ livox_frame ─(static)→ imu_link
```
| 变换 | 发布者 | 来源 |
|---|---|---|
| `base_footprint→livox_frame` | `mid360_mount.launch.py`（static_transform_publisher） | `rs_bringup/config/mount.yaml` |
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

非对称轮廓的后果：原地旋转扫过半径 0.375 m 的圆，覆盖规划与全局规划都要按外接圆留余量（见第 7 节）。

---

## 4. 数据流与话题总表

### 4.1 主数据流

```mermaid
flowchart LR
    lidar["Mid-360 雷达<br/>/livox/lidar (10Hz)"] --> lio["FAST-LIO"]
    imu["Mid-360 IMU<br/>/livox/imu (200Hz)"] --> lio
    lio -->|"/Odometry,<br/>/cloud_registered<br/>(camera_init系, ~10Hz)"| bridge["lio_bridge"]
    bridge -->|"TF odom→base_footprint<br/>/odom, /registered_scan<br/>(odom系, ~10Hz)"| reloc["relocalization"]
    reloc -->|"TF map→odom<br/>/global_pose (~10Hz，scheduled模式降到1~2Hz)<br/>/localization/ready, /localization/state"| cov["coverage_node"]
    imu -->|"高频航向积分<br/>(替代/wheel/odom)"| cov
    cov -->|"cmd_vel_out<br/>(默认直连，跳过安全层)"| chassis["grinder_remote<br/>(Modbus RTU)"]
    chassis -->|"写指令10Hz<br/>轮速反馈8Hz"| motor["底盘电机<br/>(自带速度PID)"]
```

### 4.2 速度链

**2026-12-01 起默认（`enable_safety=true`，完整安全链路）：**
```
coverage_node ──cmd_vel_smoothed──▶
  [enable_collision_monitor=true] collision_monitor ──cmd_vel_localized──▶
  [否则，默认] twist_relay（绕过 collision_monitor）──cmd_vel_localized──▶
relocalization 门控(ready) ──cmd_vel_gated──▶
twist_mux(优先级：遥控100 > 导航10) ──cmd_vel_mux──▶
safety_guard(急停/限速/看门狗) ──cmd_vel_out──▶
grinder_remote ──串口──▶ 底盘
```

**旧的调参模式（`enable_safety:=false` 时，跳过安全层，仅用于调试）：**
```
coverage_node ──cmd_vel_out──▶ grinder_remote ──串口──▶ 底盘
```
切回这个旧模式需要同时做两件事：① 启动参数显式加 `enable_safety:=false`；
② 把 `coverage.yaml` 的 `cmd_topic` 改回 `cmd_vel_out`。只改第①项、不改第②项，
coverage 仍会走 `cmd_vel_smoothed`，但安全层的几个节点不会被启动，`twist_mux`/
`safety_guard` 等于空转。

### 4.3 关键频率/延迟一览
| 话题 | 期望频率 | 允许延迟 | 由谁判定超时 |
|---|---|---|---|
| `/livox/lidar` | 10 Hz | — | — |
| `/livox/imu` | 200 Hz | — | — |
| `/Odometry`、`/cloud_registered` | ~10 Hz | FAST-LIO 单帧处理应 < 0.1s | FAST-LIO 自身日志报 `falling behind` |
| `/odom`、`/registered_scan` | ~10 Hz | lio_bridge 几乎不增加延迟（实测 <0.06s） | `safety_guard` 的 `lidar_timeout`（若 enable_safety） |
| `/global_pose` | 10 Hz（`continuous`）或降频到 1~2 Hz（`scheduled`，默认） | 配准耗时 0.06~0.2s | coverage_node 的 `pose_timeout`（0.3s） |
| `cmd_vel_out` | 50 Hz | — | `grinder_remote` 的 `cmd_timeout`（1.0s） |
| `/wheel_rpm`、`/grinder/*_speed` | 8 Hz（硬件上限） | — | 仅供人工查看，不用于控制闭环 |

**判断"正常"的经验法则**：`/global_pose` 用 `scheduled` 模式时本来就不是每帧都更新，低频率不代表故障，看 `/localization/state` 是否为 `TRACKING` 才是关键；串口每帧 ~20ms 是实测的硬件限制（见第 6.4 节），`poll_rate`/`write_rate` 调参前先确认预算公式。

### 4.4 话题总表
| 话题 | 类型 | 发布者 | QoS | 说明 |
|---|---|---|---|---|
| `/livox/lidar` | CustomMsg | livox_ros_driver2 | SensorData | 10 Hz |
| `/livox/imu` | Imu | livox_ros_driver2 | SensorData | 200 Hz，也是 coverage_node 高频航向积分源 |
| `/Odometry` | Odometry | FAST-LIO | — | camera_init→body |
| `/cloud_registered` | PointCloud2 | FAST-LIO | — | camera_init 系 |
| `/odom` | Odometry | lio_bridge | — | odom→base_footprint |
| `/registered_scan` | PointCloud2 | lio_bridge | SensorData | odom 系去畸变点云 |
| `/global_pose` | PoseStamped | relocalization | — | map 系 |
| `/localization/ready` | Bool | relocalization | latched | 导航门控 |
| `/localization/state` | String | relocalization | latched | INITIALIZING / TRACKING / DEAD_RECKONING / LOST |
| `/localization/status` | rs_interfaces/LocalizationStatus | relocalization | latched | 聚合 state/ready/confidence(90~100,DR衰减到60,其余0)/overlap/source，2026-12-01 新增，供 App 展示置信度用 |
| `/map` | OccupancyGrid | map_server / lio_bridge(建图) | latched | 栅格地图 |
| `/coverage/path` | Path | coverage_node | latched | 完整规划路线 |
| `/coverage/markers` | MarkerArray | coverage_node | latched | 行/横移/转移/已完成/起终点/框 |
| `/coverage/state` | String | coverage_node | latched | IDLE / PLANNED / RUNNING / PAUSED / DONE / FAILED |
| `/coverage/active` | Bool | coverage_node | latched | goal_hold 用 |
| `cmd_vel_out` | Twist | coverage_node（默认直连）/ safety_guard | — | 底盘最终收到的指令 |
| `/wheel_rpm`、`/grinder/*_speed` | — | grinder_remote | — | 降频 ~2Hz/~8Hz，人工查看用，不参与闭环 |
| `/speed/current` | String(JSON) | speed_manager | latched | `{"level","linear","angular"}` |
| `/safety/state` | String | safety_guard | latched | OK / ESTOP / FAULT / NO_LOCALIZATION / NO_LIDAR |
| `/chassis/state` | ChassisState | grinder_remote | — | 电池、急停、故障 |

---

## 5. 定位模块详解（FAST-LIO → lio_bridge → relocalization）

### 5.1 FAST-LIO：激光惯性里程计

- **输入**：`/livox/lidar`（10Hz）、`/livox/imu`（200Hz）
- **输出**：`/Odometry`（camera_init→body，~10Hz）、`/cloud_registered`（camera_init 系点云）
- **算法**：迭代误差状态卡尔曼滤波（IEKF）。状态：位置、姿态、外参、速度、陀螺/加计零偏、重力（S²）。预测用 IMU 积分；更新用每个激光点到 ikd-tree 局部平面的距离作为观测，`r = nᵀ(R·p + t) + d`，姿态用右扰动 `R·Exp(δθ)`。
- **平地先验伪观测**（关键补丁）：启动静止时记录上方向 `u = −g/|g|`、高度 `c₀ = uᵀp`、车体系上方向 `b = R₀ᵀu`，每次更新追加高度残差 `r_h = uᵀp − c₀` 和两个倾角残差，抑制 z 方向漂移。**依赖车辆启动时真正静止 ≥ 2 秒**（`ground.init_delay`）。
- **健康标准**：输出频率贴近输入雷达帧率（10Hz）；日志不出现 `falling behind`、退化告警；z 在静止/慢速移动时应稳定（波动 < 几厘米）。
- **异常排查**：频率低 → 检查是否用了 `mid360_rk3588.yaml`（而不是 PC 版配置）；z 持续漂移 → 检查启动时车是否真正静止了 2 秒以上；完全没输出 → 先查 `/livox/lidar`、`/livox/imu` 本身有没有数据。

配置文件：
| 文件 | 平台 | 关键差异 |
|---|---|---|
| `mid360_real.yaml` | 实车 PC | 固定外参，体素 0.5 |
| `mid360_rk3588.yaml` | 实车 RK3588 | 体素 0.4，`cube_side_length: 200`，`det_range: 40`，`point_filter_num: 4`（低算力裁剪） |

### 5.2 lio_bridge

- **输入**：`/Odometry`、`/cloud_registered`
- **输出**：TF `odom→base_footprint`、`/odom`、`/registered_scan`（odom 系）
- **健康标准**：延迟很小（实测 <0.06s），输出频率应与输入基本一致。如果 `/registered_scan` 比 `/cloud_registered` 晚很多，先怀疑是两个订阅取样时机不同步（帧间隔误差），而不是代码延迟。
- 建图模式（`mapping:=true`）：额外发布 `map→odom = I`、`/map`、`/global_map_cloud`；服务 `/save_map`（PCD + PGM + YAML）。

### 5.3 relocalization 全局定位

#### 5.3.1 状态机

```mermaid
stateDiagram-v2
    [*] --> INITIALIZING
    INITIALIZING --> TRACKING: 全局配准成功<br/>(KISS-Matcher + small_gicp 验证通过)
    TRACKING --> DEAD_RECKONING: 连续失败 ≥ max_tracking_failures(3)<br/>或超过 tracking_timeout(2.0s)
    DEAD_RECKONING --> TRACKING: 局部重匹配成功
    DEAD_RECKONING --> LOST: FAST-LIO odom 停流(崩溃/卡死)<br/>2026-12-18 起无 60s/15m 截止
    LOST --> TRACKING: 全局重定位成功
```

| 状态 | map→odom | /global_pose | /localization/ready |
|---|---|---|---|
| INITIALIZING | 不发布 | 不发布 | false |
| TRACKING | 当前估计 | 发布 | true |
| DEAD_RECKONING | 保持最后有效值（LIO 递推） | 发布 | true |
| LOST | 保持（`hold_tf_when_lost: true`） | 不发布 | false |

#### 5.3.2 配准流程

```mermaid
flowchart TD
    start(["relocalization 启动"]) --> init["INITIALIZING:<br/>缓存 global_scan_count(8) 帧拼接"]
    init --> kiss["KISS-Matcher 全局配准<br/>(FPFH特征 + ROBIN最大团剔除外点 + GNC鲁棒求解)"]
    kiss -->|"inliers < kiss_min_inliers(12)"| reject["拒绝，日志打印 rejected 原因<br/>等待下一批 scan 重试"]
    reject --> kiss
    kiss -->|"inliers ≥ 12"| gicp["small_gicp 精配准<br/>(4自由度：锁定 roll/pitch/z)"]
    gicp -->|"重叠率 < min_overlap(0.45)"| reject
    gicp -->|"重叠率 ≥ 0.45"| tracking["进入 TRACKING<br/>发布 map→odom, /global_pose, ready=true"]
    tracking --> sched{"mode=scheduled?<br/>(默认)"}
    sched -->|是| trigger["按距离(0.8m)/角度(20°)/<br/>最长间隔(3s)触发配准<br/>最高2Hz，失败0.5s重试"]
    sched -->|continuous| cont["每 250ms 配准一次"]
    trigger --> track_gicp["局部子图(15m半径) + 平地4DOF GICP<br/>以上次 map→odom 为初值"]
    cont --> track_gicp
    track_gicp -->|"单次修正超过<br/>max_tracking_translation/rotation"| fail_cnt["判定失败，累计计数"]
    track_gicp -->|"修正量正常"| smooth["低通 tf_smoothing(0.3/0.7)<br/>更新 map→odom"]
    smooth --> tracking
    fail_cnt -->|"连续失败 ≥ 3<br/>或超时 2.0s"| dr["DEAD_RECKONING<br/>LIO递推 + 0.5s周期重匹配"]
    dr -->|"重匹配成功"| tracking
    dr -->|"FAST-LIO odom 停流"| lost["LOST<br/>ready=false, 保持最后TF<br/>触发 App 桥 LIO 看门狗恢复"]
    lost --> kiss
```

- **全局初始化**（INITIALIZING / LOST 后重新定位）：缓存 `global_scan_count` 帧拼接 → KISS-Matcher 得初值 → small_gicp 6 自由度精配准（整张地图）→ 重叠率 ≥ `min_overlap` 才接受。
- **提示初始化**（`/initialpose`、递推重匹配）：以提示为中心，yaw 偏差 `yaw_search`（默认 `[0, ±0.35, ±0.7]`）多假设 GICP，取重叠率最高者。
- **跟踪**（TRACKING / DEAD_RECKONING 中）：最近 `tracking_scan_count`（3）帧，以上次 map→odom 为初值；局部子图（`submap.radius=15m`）+ 平地 4 自由度；单次修正超过 `max_tracking_translation`(0.75m) / `max_tracking_rotation`(0.26rad) 拒绝；接受时低通 `tf_smoothing`。

#### 5.3.3 低占用模式（`mode`）
| 模式 | 配准触发 | 用途 |
|---|---|---|
| `continuous` | 每 250 ms | PC 调试 |
| `scheduled`（默认） | 走过 0.8 m / 转过 20° / 静止超过 3s；最高 2 Hz；失败 0.5 s 重试 | 实车、RK3588 |
| `init_only` | 仅初始化；`/relocalization/correct` 手动触发 | 短任务、调试 |

组件（`local_registration.hpp`）：`RegistrationScheduler`（触发判定与失败重试）、`LocalSubmap`（15m 半径子图，KD 树缓存，移动 > 3m 才重建）、`align_gicp(planar)`（`RestrictDoFFactor` 锁定 roll/pitch/z）。

---

## 6. 导航 / 运动控制模块详解（coverage_node 控制循环）

> 本节是 2026-11-29 架构调整后改动最大、也是这次"原地摆动不收敛"问题的核心模块。架构要点：**电机自带速度 PID，上层不再做底层闭环**——直行段恒速阶跃给定，原地旋转恒定角速度（或 P 控制）给定，只做"贴线"的横向微调和到位判断；原地旋转独立成状态（"先转圈再直行"，不再是连续轨迹跟踪）。

### 6.1 位姿融合（fusion.py）

不再用 `/wheel/odom` 做高频位姿外推（电机控制协议优先保证 `cmd_vel` 执行，轮速反馈这条支路让不出更多串口带宽），改为只用 IMU 角速度积分航向（高频、不占串口带宽），位置仍锚定在最近一次 `/global_pose`（~10Hz）不做外推。

```mermaid
flowchart LR
    imu["/livox/imu<br/>角速度 (50Hz 订阅)"] -->|"add_imu()"| acc["累积 yaw_acc<br/>(从上次 /global_pose 时刻起)"]
    gp["/global_pose<br/>(~10Hz 或 scheduled 降频)"] -->|"add_global()"| fuse["融合：<br/>fused_yaw = imu_yaw + global_weight·(global_yaw - imu_yaw)<br/>(global_weight=0.15，低通，见 6.1.1)"]
    acc --> fuse
    fuse --> pose["pose() 返回 (x, y, fused_yaw)<br/>x,y 直接用最近 /global_pose，不外推"]
```

#### 6.1.1 `fusion_global_weight` 低通融合（2026-11-29 修复"只旋转不前进"）

旧版每次收到 `/global_pose` 都无条件把累积 yaw 重置成本次配准的 yaw。`relocalization` 在 `scheduled` 模式下配准不是恒定节奏，车快速旋转时配准结果本身滞后/带噪声，于是每次新 `/global_pose` 一来，刚刚转过的角度就被"报告的 yaw"覆盖掉重新开始积分，`_turn_step` 算出来的误差在"真实转了多少"和"配准报告转了多少"之间来回跳，永远收不到 `yaw_tol` 容差内。

修复：全局位姿到达时做加权融合（低通），而不是直接覆盖：
```python
imu_yaw = wrap(anchor_yaw + yaw_acc)                       # IMU 积分认为现在的 yaw
fused_yaw = wrap(imu_yaw + global_weight * wrap(global_yaw - imu_yaw))
```
`global_weight=0.15` 表示每次全局配准只纠正 15% 偏差，主要信任 IMU 积分；旧版等效 `global_weight=1.0`。

### 6.2 SegmentController 状态机

每段都是"静止→静止"：`Line(a→b)` 直行段，或 `Turn(→heading)` 原地旋转段。上层 `coverage_node`/`CoverageRunner` 按 `('turn', heading)` / `('line', a, b, kind)` / `('plan', goal, heading)` 驱动。

```mermaid
stateDiagram-v2
    [*] --> IDLE: kind=None
    IDLE --> TURN_RUNNING: start_turn(yaw_now, target)
    IDLE --> LINE_RUNNING: start_line(a, b)
    TURN_RUNNING --> TURN_RUNNING: update() 未到位，继续
    LINE_RUNNING --> LINE_RUNNING: update() 未到位，继续
    TURN_RUNNING --> DONE: |err|<yaw_tol 且实测静止<br/>持续 settle_time(0.25s)
    LINE_RUNNING --> DONE: remain<goal_tol 且实测静止<br/>持续 settle_time(0.25s)
    TURN_RUNNING --> BLOCKED: 单步lag 或 振荡卡住(_osc_stuck)<br/>累计超过 stall_time(4s)
    LINE_RUNNING --> BLOCKED: 同上（drive子状态）或<br/>对准子状态振荡卡住
    DONE --> IDLE: stop() / 上层取下一动作
    BLOCKED --> IDLE: stop() / CoverageRunner 触发绕障重试
```

### 6.3 `_line_step`：直行段内部双子状态

直行段内部还分两个子状态：**对准**（航向偏差过大时原地修航向，不前进）和 **drive**（恒速前进 + 横向微调）。这正是这次 bug 所在的分支。

```mermaid
flowchart TD
    enter(["_line_step() 每次 update 调用"]) --> calc["计算 psi(航向误差) = yaw - heading<br/>e(横向误差，左正)<br/>remain(剩余距离)"]
    calc --> hold{"_align_hold ≥<br/>align_min_hold(0.8s)?<br/>(防抖，2026-11-29再次修正新增)"}
    hold -->|否，冷却期内| keep["维持当前 _aligned 状态不变"]
    hold -->|是| check{"|psi| 与阈值比较"}
    check -->|"|psi| > align_tol(0.35rad≈20°)<br/>且当前_aligned=True"| toalign["_aligned = False<br/>重置 _align_hold=0"]
    check -->|"|psi| < align_release(0.20rad≈11.5°)<br/>且当前_aligned=False"| todrive["_aligned = True<br/>重置 _align_hold=0"]
    check -->|否则| keep
    toalign --> drive_check
    todrive --> drive_check
    keep --> drive_check
    drive_check{"_aligned 且<br/>remain>goal_tol?"}
    drive_check -->|是 drive子状态| driving["v_cmd = ±v_cmd(恒速)<br/>w_corr = LateralController.update(e, psi, v, dt)<br/>(pid/lqr/mpc 贴线微调)"]
    drive_check -->|否 对准子状态| aligning["v_cmd = 0<br/>w_corr = _delayed_turn_p(-psi, w_meas, meas_ok, align_release)<br/>(2026-11-29本次修复：复用turn_step同款延迟补偿，<br/>注意符号取反——见6.4)"]
    driving --> lag_check1["lag_drive = 推进速度不足 start_grace 后仍 < 期望30%"]
    aligning --> lag_check2["lag_align = _osc_stuck(seg_t, psi, align_release)<br/>(本次修复新增，见6.5)"]
    lag_check1 --> ret(["返回 (v_cmd, w_corr, remain, lag)"])
    lag_check2 --> ret
```

**这次问题的根因**：修复前，`aligning` 分支用的是裸比例控制 `w_corr = clamp(-kp_psi·psi, ±w_cmd)`，没有执行延迟补偿。真实电机响应延迟 0.3~0.5s 下，指令翻转后车还要晚 0.3~0.5s 才真正响应，于是 `psi` 在 `align_tol`/`align_release` 两个阈值之间来回踏空，车反复横跳在"该不该进入 drive"的判定边界上——摆动 ±5~6°、持续近 80 秒不收敛，也不会被判堵转（旧卡住检测的漏洞，见 6.5）。

### 6.4 `_delayed_turn_p`：带执行延迟预测的 P 控制（`_turn_step` 与对准子状态共用）

```mermaid
flowchart TD
    enter(["_delayed_turn_p(err, w_meas, meas_ok, tol)"]) --> pred["e_pred = err - w_meas·turn_delay(0.4s)<br/>(按'现在刹车'一个延迟后会停在哪里预测)"]
    pred --> doneband{"|err|<tol 且<br/>|w_meas|<stop_w_turn(0.03) ?"}
    doneband -->|是| zero["w_cmd = 0"]
    doneband -->|否| kpcheck{"kp_turn > 0 ?<br/>(=1.2，P模式；0=旧bang-bang仅供对比)"}
    kpcheck -->|是| pctrl["w_cmd = clamp(kp_turn·e_pred, ±w_cmd)"]
    pctrl --> deadzone{"|w_cmd| < w_min(0.04)<br/>且 |err|>tol ?"}
    deadzone -->|是，死区内| lift["抬到 w_min，方向取 e_pred 符号<br/>(避免电机响应不到的死区)"]
    deadzone -->|否| pctrl_out["直接用 w_cmd"]
    kpcheck -->|否| bangbang["w_cmd = ±w_cmd (恒速阶跃，旧逻辑)"]
    zero --> ret(["return w_cmd"])
    lift --> ret
    pctrl_out --> ret
    bangbang --> ret
```

**误差符号约定（本次修复中实际踩过的坑）**：此函数的 `err` 语义是"目标 − 当前"（为正时应往正方向转去追目标），与 `_turn_step` 的 `err = wrap(target - yaw)` 天然吻合；但 `_line_step` 对准分支里的 `psi = wrap(yaw - heading)` 是"当前 − 目标"，符号相反，调用时必须取 `-psi` 传入，否则会转向误差增大的方向（闭环仿真复现过：不取负号时车会一直饱和转到 90°+ 收不回来）。

### 6.5 `_osc_stuck`：振荡卡住检测（本次修复新增，双保险）

```mermaid
flowchart TD
    enter(["_osc_stuck(t_now, err, tol)<br/>每次 update 调用"]) --> push["窗口追加 (t_now, |err|)<br/>丢弃超过 osc_window(2.5s) 的旧样本"]
    push --> tolcheck{"|err| < tol ?"}
    tolcheck -->|是，已在容差内| clear["清空窗口<br/>return False(不卡住)"]
    tolcheck -->|否| full{"窗口已覆盖<br/>≥ osc_window×0.8 时长?"}
    full -->|否，样本不够| notyet["return False<br/>(暂不判定)"]
    full -->|是| progress["actual_progress = 窗口起点|err| - 当前|err|<br/>expected_progress = w_cmd × 窗口时长 × osc_min_progress(0.3)<br/>(绝对收敛量阈值，不是相对百分比！)"]
    progress --> cmp{"actual_progress <<br/>expected_progress ?"}
    cmp -->|是，净收敛不足| stuck["return True (判定振荡卡住)"]
    cmp -->|否，收敛正常| ok["return False"]
```

旧卡住检测只比较"这一步 `|err|` 是否比上一步小"：车在目标附近来回摆动时，`|err|` 本来就会一会儿变大一会儿变小，偶然某一步比上一步略小就会让判断为 `False`，`frozen` 计时器被清零，`stall_time`（4秒）永远攒不满——这正是"持续在容差外摆动、却近 80 秒都不报堵转"的直接原因。

**为什么用绝对收敛量、不用相对百分比**（本次修复中发现并修正的第二个坑）：如果改成"相对初始误差的收敛百分比"，179° 这种大角度目标的正常匀速转向会被误判——`w_cmd=0.2rad/s` 恒速转向，2.5s 窗口只能走 0.5rad，相对 179°≈3.12rad 的初始误差只有 16% 收敛比例，若用相对百分比阈值（30%）判断会被误判为卡住。改为绝对量（`w_cmd × 窗口时长 × osc_min_progress`，按恒速应该走完的绝对角度）后，大小目标都能正确判断。

### 6.6 控制循环总览（coverage_node._control_tick，50Hz）

```mermaid
sequenceDiagram
    participant Timer as 定时器(50Hz)
    participant Node as coverage_node
    participant Fusion as PoseFusion
    participant Runner as CoverageRunner
    participant Ctrl as SegmentController
    participant Chassis as grinder_remote

    Timer->>Node: _control_tick()
    Node->>Fusion: pose()
    alt 位姿过期(pose_timeout=0.3s)
        Node->>Chassis: cmd_vel_out = 0 (原地等)
    else 位姿有效
        alt ctrl.kind is None (当前无段在跑)
            Node->>Runner: next_action(yaw_now)
            Runner-->>Node: ('turn',h) / ('line',a,b,kind) / ('plan',goal,h)
            Node->>Ctrl: start_turn() / start_line()
        else 有段在跑
            Node->>Fusion: velocity (IMU角速度)
            Node->>Ctrl: update(pose, v_meas, w_meas, dt=1/50, meas_ok)
            Ctrl-->>Node: (v, w, status)
            Node->>Chassis: cmd_vel_out = (v, w)
            alt status in (DONE, BLOCKED)
                Node->>Runner: on_result(status==DONE)
                Note over Runner: BLOCKED时触发绕障/重试/跳过逻辑(见第7.4节)
            end
        end
    end
```

---

## 7. 覆盖规划（Boustrophedon）

### 7.0 规划引擎与配置选择（2026-12-18）

`coverage.yaml` → `plan.planner_engine` 选择覆盖规划内核（**App 接口、srv、话题、Plan/Step
结构完全不变**，只换算法内核）：

| 引擎 | 实现 | 方案支持 | 位置 |
|---|---|---|---|
| `full`（默认） | 车机完整算法：弓字/螺旋/错位光栅 + 栅格 A* 绕障 + 自交叉修复 + 直线/轴向台阶/A* 进段 | **24 方案全部真正实现**，无降级 | `rs_navigation/planning/full_core/`（从 `coverage_planner_ws.zip` 原样移植）+ `full_coverage.py`（适配层） |
| `lite`（回退对照） | 轻量几何：框选边框起线、局部矩形侧移 + 有界 A* 绕障 | 仅 0~7 弓字；8~23 降级到 `v%8` 弓字并标 `stats.degraded_from` | `rs_navigation/planning/variant_planner.py` |

- 依赖：`full` 内核的可选 `cv2`（`python3-opencv`）用于区域连通域过滤与连接软掩码；
  缺失时路径仍不越界/不穿核心障碍，但个别方案可能贴边出现自交叉（与车机原行为一致）。
- 坐标口径：本栈 `block_mask[row,col]` 的 row 沿世界 +y，内核 `occ_map` 的 row 0 是图像顶部，
  适配层 `full_coverage.py` 用 `np.flipud` 对齐；本栈已膨胀的掩码经 `preinflated_mask` 复用，
  避免内核二次膨胀。
- `plan.variant`（0~23）与 `plan.edge_sweep` 对两个引擎语义一致；`full` 下贴边为
  「首末行贴框、全程一条路径」，不追加独立闭合环（2026-12-15 用户口径）。
- 切换引擎会使断点签名失效（`_plan_signature_for` 纳入 `planner_engine`），避免跨引擎续作。
- App 的 `/path/variants` 元数据 `implemented` 字段随引擎变化：`full` 下 24 项全 `true`，
  `lite` 下仅 0~7 为 `true`。

在线切换（无需重启，下次规划生效）：

```bash
ros2 param set /coverage plan.planner_engine full    # 或 lite
```

### 7.1 规划流程（`use_variant_planner=false` 时的旧 Boustrophedon 内核）
输入：栅格地图、机器人位置、矩形区域、起点角。输出：`Step` 序列（`sweep / lateral / transit / turn`）。

```mermaid
flowchart TD
    a["可行域计算：<br/>行驶区=半宽+drive_margin腐蚀<br/>旋转区=外接圆半径+turn_margin腐蚀<br/>起点区≥start_clearance"] --> b["降采样到 plan_resolution<br/>与矩形区域求交，只保留与起点连通部分"]
    b --> c["清扫方向：sweep_angle 指定，<br/>或 0~180° 搜索使行段数最少的方向"]
    c --> d["单元分解：扫描线区间分裂/合并处切分单元"]
    d --> e["行距自适应：每单元行数=⌈宽度/最大行距⌉+1<br/>最大行距=clean_width·(1-overlap)"]
    e --> f["行端点：起点/终点/直角转弯点必须在旋转区内<br/>不可行处改为平滑转移"]
    f --> g["单元排序：从起点角贪心选入口最近单元<br/>最远角所在单元最后"]
    g --> h["首行选取：首单元中第一条有起点安全点的行作首行<br/>贴墙行移到单元最后补扫"]
    h --> out(["输出 Step 序列"])
```

### 7.2 覆盖任务执行（CoverageRunner）
| Step | 展开动作 |
|---|---|
| sweep / lateral | `turn(heading)` → `line(a, b)` |
| turn | `turn(heading)` |
| transit | `plan(goal)` → Nav2 全局路径 → `simplify_path` 拉直 → 每段 `turn + line` → 末端 `turn(下一行方向)` |

### 7.3 失败处理

```mermaid
flowchart TD
    seg["line 段 BLOCKED"] --> findr["find_rejoin(a, b)<br/>找障碍后方连续 rejoin_clear(0.8m) 空闲点"]
    findr -->|找到| detour["plan(rejoin) 绕行 → 对正 → 继续本行剩余"]
    findr -->|没找到| skip1["本步跳过(skip)"]
    transit["transit 段 BLOCKED"] --> replan["从当前位置重新规划同一目标"]
    anyact["任意动作失败"] --> retrycheck{"重试次数 > max_retries(2)?"}
    retrycheck -->|是| skip2["跳过本步(skip)，skips+1"]
    retrycheck -->|否| retry["原地重试"]
    skip1 --> skipcheck
    skip2 --> skipcheck
    skipcheck{"连续跳过 > max_skips(3)?"}
    skipcheck -->|是| failed(["整体任务 FAILED"])
    skipcheck -->|否| cont(["继续下一步"])
```

---

## 8. 安全链路与调速

| 组件 | 功能 | 当前默认状态 |
|---|---|---|
| 定位门控 | relocalization 在 `ready=false` 时拦截导航速度 | 随安全层一起开启 |
| collision_monitor | 直接读点云：停车区立即停，减速区 40% | **关闭**（`enable_collision_monitor=false`，2026-11-28 点云延迟根因未查清，待排查后再开） |
| twist_mux | 遥控（100）> 导航（10）；锁：`safety/pause`（255）、`nav_hold`（50） | **默认启动**（`enable_safety=true`，2026-12-01 起） |
| goal_hold | 无任务时锁导航；`/coverage/active=true` 时解锁 | 默认启动 |
| safety_guard | 0.25s 看门狗；硬限速；急停/故障/雷达掉线/无定位停车 | 默认启动 |
| speed_manager | 统一下发 RPP、Nav2 speed_limit、旋转速度、safety_guard、coverage 的速度档位 | 默认启动 |

> **2026-12-01 起默认状态**：`enable_safety:=true` 已经是默认值，`coverage.yaml` 的 `cmd_topic`
> 已同步改回 `cmd_vel_smoothed`，走完整安全链路。仍需手动确认的只有
> `enable_collision_monitor:=true`（点云避障，待延迟根因排查清楚后再开，默认关闭）。
> 如果要临时回到"只调参数、无安全保护"的旧行为，显式传 `enable_safety:=false`
> 并把 `coverage.yaml` 的 `cmd_topic` 改回 `cmd_vel_out`。

调速档位：`slow` 0.20 / `normal` 0.35 / `fast` 0.50 m/s；`speed:=auto` 默认 `normal`。

---

## 9. 接口参考

### 9.1 服务
| 服务 | 类型 | 说明 |
|---|---|---|
| `/coverage/confirm_region` | Trigger | 按当前框规划 |
| `/coverage/start` | Trigger | 开始 / 继续 |
| `/coverage/pause` | Trigger | 暂停（当前动作恢复后重做） |
| `/coverage/stop` | Trigger | 停止 |
| `/coverage/next_start_corner` | Trigger | 轮换起点角 |
| `/coverage/clear_region` | Trigger | 清除规划 |
| `/coverage/plan_from_pose` | Trigger | 以当前 `/global_pose` 为起点、按 `box_size` 画正方形区域直接规划（跨机无法在 RViz 拖框时的替代方案，预览图渲染到磁盘） |
| `/relocalization/correct` | Trigger | 下个周期做一次局部配准 |
| `/save_map` | Trigger | 导出地图（建图模式） |
| `/mission/command` | rs_interfaces/MissionCommand | 航点任务 start / pause / resume / cancel / goto |

### 9.2 自定义消息
```
MissionState:  header, state, mission_id, current_index, total, message
ChassisState:  header, battery_percent, battery_voltage, estop_pressed, motor_fault, error_code
MissionCommand.srv:  command, payload(JSON) → success, message
```

### 9.3 命令行工具
| 工具 | 用途 |
|---|---|
| `tools/cov` | `plan / start / pause / resume / stop / corner / clear / state / speed <slow\|normal\|fast\|m/s>` |
| `tools/pcd2pgm_clean.py` | PCD → 干净栅格地图 |
| `tools/check_ros_graph.sh` | 检查重复节点、rosbag 播放器、话题发布者 |
| `tools/diagnose.sh` | 一键诊断：节点存活、话题频率、速度链逐层输出、定位/安全/底盘状态 |
| `tools/diag_cmd_vel_gap.sh` / `diag_lidar_lag.sh` / `diag_cmd.sh` | 单项诊断脚本 |
| `tools/calib/serial_timing.py` | 串口 Modbus 事务耗时实测 |
| `ros2 run rs_navigation plan_preview` | 离线覆盖规划预览 |

---

## 10. 使用教程

### 10.1 环境与编译
```zsh
cd ~/robot_stack                     # 路径只用英文，无空格无括号
./scripts/setup_deps.sh              # apt 依赖、Livox-SDK2、rosdep
source /opt/ros/humble/setup.zsh
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.zsh
```
建议写入 `~/.zshrc`：
```zsh
source ~/robot_stack/install/setup.zsh
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
alias cov=~/robot_stack/tools/cov
```

### 10.2 实车建图
```zsh
ros2 launch rs_bringup mapping.launch.py rviz:=true
# 遥控走完场地，尽量回到起点；人不要跟在机器人旁边
ros2 service call /save_map std_srvs/srv/Trigger          # → maps/map_<时间戳>/
python3 tools/pcd2pgm_clean.py maps/map_xxx/map_xxx.pcd   # 地图脏时离线重投影
```

### 10.3 实车整机启动
```zsh
src/rs_bringup/scripts/system.sh pcd_path:=$PWD/maps/map_xxx/map_xxx.pcd \
  platform:=rk3588 speed:=normal rviz:=true
# enable_safety 默认已是 true（急停/限速/定位门控生效）。
# 避障（enable_collision_monitor）默认仍关闭，待点云延迟根因排查清楚后手动加
#   enable_collision_monitor:=true 再开。
```
等待 `/localization/state` = `TRACKING`。

或用 `ros2 launch rs_bringup system.launch.py ...`（launch 版本，参数同名）。

### 10.4 清扫操作
1. RViz 工具栏选 **Interact**，拖动白框（角点缩放、中心平移），绿色角为起点；
2. `cov plan` → 框变青色、显示路线；
3. `cov corner` 换起点角（可选）；
4. `cov start`；运行中 `cov pause / start / stop`；
5. `cov speed 0.3` 调速；`cov state` 查看状态。

RViz 图例：蓝 = 清扫行，红 = 行末横移，黄点 = 原地旋转点，橙虚线 = 转移，绿粗线 = 已完成，品红 = 当前执行段。

> 用户偏好：不要在 RViz 3D 视图里叠加 start/stop/pause 这类操作按钮（interactive marker），这些操作走命令行（`cov` 工具）或专门的 RViz 控制面板；3D 视图里的拖框/框选交互（`region_box.py`）保留。

### 10.5 点到点导航 / 航点任务
```zsh
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 6.0, y: 8.5}, orientation: {w: 1.0}}}}"
ros2 service call /mission/command rs_interfaces/srv/MissionCommand \
  "{command: goto, payload: '{\"x\": 6.0, \"y\": 8.5, \"yaw\": 0.0}'}"
```

### 10.6 rosbag 回放
```zsh
ros2 launch rs_bringup navigation.launch.py pcd_path:=... start_lidar:=false use_sim_time:=true start_nav2:=false
ros2 bag play <bag> --clock
```

---

## 11. 测试方法

### 11.1 离线单元测试
```zsh
colcon test --packages-select rs_navigation rs_safety rs_mission && colcon test-result --verbose
```
| 测试文件 | 内容 |
|---|---|
| `test_control.py` | 直行恒速收敛；原地旋转 bang-bang/P 模式收敛；堵转检测；执行延迟下的收敛（本次修复新增 4 项，见 11.2） |
| `test_boustrophedon.py` | 行末转弯直角；行距 ≤ 最大行距；起点角正确 |

### 11.2 本次修复新增的回归测试（`test_control.py`）
| 测试 | 覆盖点 |
|---|---|
| `test_line_align_converges_under_actuator_delay` | `_line_step` 原地对准分支在 0.3~0.5s 真实执行延迟下能收敛，不再反复横跳 |
| `test_osc_stuck_detects_persistent_oscillation` | 持续在容差外摆动的情况能在有限时间（< osc_window）内被识别为卡住 |
| `test_osc_stuck_does_not_false_positive_on_large_target` | 179° 这类大角度目标的正常匀速转向不会被误判为卡住（绝对收敛量 vs 相对百分比的坑） |
| `test_turn_and_line_align_share_delay_compensation` | `_turn_step` 与 `_line_step` 对准分支现在共用同一套延迟补偿，收敛行为一致 |

全部 10 项（含原有 6 项）当前均通过。详见 `debug.md`。

### 11.3 集成测试清单（实车）
| 测试 | 方法 | 通过标准 |
|---|---|---|
| TF 完整性 | `ros2 run tf2_tools view_frames` | map→odom→base_footprint→livox_frame→imu_link |
| 静止原点 | `tf2_echo odom base_footprint` | 接近单位阵 |
| 全局重定位 | 不同起点启动 | 进入 TRACKING |
| 失定位恢复 | 遮挡雷达数秒 | DEAD_RECKONING → TRACKING，`/global_pose` 不中断 |
| 长时 z 稳定 | 往返 30 min | `/Odometry` z ±3 cm |
| 行末停车 | 清扫观察 | 无冲出，原地直角转弯，**不应出现本次修复前的"轻微摆动不收敛"现象** |
| CPU | `top -H` | 关注 `relocalization`、`fastlio_mapping` |

---

## 12. 调参指南

### 12.1 运动控制（`coverage.yaml` → `motion.*`，在线修改从下一段生效）
| 现象 | 优先检查的参数 |
|---|---|
| 直行左右摆动 | `motion.lateral_kind` 切换到 `lqr`；或降低当前控制器增益（PID 的 `kp_e`/`kp_psi`，LQR 的 `lqr_q_e`，MPC 的 `mpc_q_e`） |
| 转弯转不到位/转太久 | `motion.yaw_tol`、`motion.w_cmd`；P 模式下调 `motion.kp_turn` |
| **原地对准反复摆动不收敛**（本次问题的现象） | 确认用的是修复后的代码（`_line_step` 对准分支已接入 `_delayed_turn_p`）；仍摆动则调 `motion.turn_delay`（应接近实测执行延迟）、`motion.align_min_hold` |
| 频繁误判"被挡"(`BLOCKED`) | `motion.stall_time`；振荡检测相关 `motion.osc_window`、`motion.osc_min_progress` |
| 底盘反馈频率上不去 | 先看 12.4 节的硬件预算公式，确认不是在做徒劳的调参 |
| `NO_LIDAR`/`NO_LOCALIZATION` 抖动 | `safety.yaml` 的 `lidar_timeout`；先确认是真延迟还是瞬时抖动 |

`motion.*` 完整参数见 `coverage.yaml`：`v_cmd`、`w_cmd`、`kp_turn`、`turn_delay`、`w_min`、`stop_w_turn`、`yaw_tol`、`align_tol`、`align_release`、`align_min_hold`、`osc_window`、`osc_min_progress`、`stall_time`、`start_grace` 等，每项在 yaml 里都有行内注释说明来源（哪次 bag 分析得出）。

### 12.2 覆盖规划（`plan.*`）
| 需求 | 调整 |
|---|---|
| 行距 | `clean_width`、`overlap` |
| 更贴墙 | 减小 `drive_margin`（≥ 0.05）、`turn_margin` |
| 起点离墙 | `start_clearance` |
| 方向 | `sweep_angle`（度）或 `.nan` 自动 |

### 12.3 定位
| 现象 | 调整 |
|---|---|
| 全局匹配失败（日志报 `KISS-Matcher rejected`） | 减小 `kiss_voxel_size`、`kiss_min_inliers`；增大 `global_scan_count`；或给 `/initialpose` |
| 重叠率不足 | 减小 `min_overlap`；检查地图与场景一致性 |
| CPU 高 | `mode: scheduled`，增大 `schedule.distance`/`min_interval`，`gicp_threads: 2` |
| 修正跳变 | 减小 `schedule.tf_smoothing` |

### 12.4 串口（grinder_remote）硬件预算
每个 Modbus 事务（无论读写）约 20ms（驱动器处理延迟，不是传输耗时，无法通过改读取方式压缩）；该驱动器不支持一帧读多寄存器，轮速反馈固定左右轮各一帧，约 40ms。预算公式：
```
write_rate × 0.04 + poll_rate × 0.04 < 0.8   （留 20% 余量给故障码/诊断量的独立 ~2Hz 读取）
```
当前 `write_rate=10, poll_rate=8` 正好对应这个预算，调这两个参数前先确认这一点。

---

## 13. 部署到 RK3588

| 项 | 建议 |
|---|---|
| 系统 | Ubuntu 22.04 aarch64 + ROS 2 Humble |
| 编译 | `-DCMAKE_BUILD_TYPE=Release`；FAST-LIO aarch64 自动开 OpenMP 3 线程 |
| FAST-LIO | `platform:=rk3588` → `mid360_rk3588.yaml` |
| 定位 | `mode: scheduled`，`gicp_threads: 2`，`submap.enabled: true` |
| RViz | 不在机载运行，放远端 PC（同 `ROS_DOMAIN_ID`，关闭 `ROS_LOCALHOST_ONLY`） |
| 内存 | 先验地图体素 0.25；FAST-LIO 局部立方体 200 m |
| CPU 绑核 | 可将 `fastlio_mapping` 绑 A76 大核（`taskset -c 4-7`） |
| 自启动 | 建议用 systemd 调用 `src/rs_bringup/scripts/system.sh ...`；已提供 `deploy/robot-stack-bridge.service`（只拉起 `bridge`，其余由 App 调接口起），安装步骤见 `deploy/README.md`；**未在真机验证** |

验收：`top -H` 记录各进程 CPU；往返 30 min z 漂移；`/localization/state` 长时间 `TRACKING`；无 `LIO falling behind`；无"原地摆动不收敛"现象。

---

## 14. 故障排查

先按"分层速度链"定位到哪一层出问题，再查对应模块详表（这部分内容更完整的版本见 `诊断.md`）：

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动导航后原地摆动、最后只剩轻微摆动不执行 | **本次已修复**：`_line_step` 对准分支缺执行延迟补偿 + 旧卡住检测对持续振荡失效 | 确认用的是修复后代码；仍复现则录 bag 按 `debug.md` 的方法重新分析 |
| `/bin/sh: "(" unexpected` | 路径含括号 | 换纯英文路径，清 build/install/log |
| xacro `redefining global symbol` | 属性名与 Python 内置冲突 | 改名 |
| `executable ... not found` | 脚本无执行权限 | 用 python3 调用；重新编译 |
| `Transform data too old` | LIO 落后 / 节点残留 | 清残留进程；检查 FAST-LIO 是否 `falling behind` |
| `Sensor origin out of map bounds` | LIO z 漂移 | 确认启动静止等待生效；检查 IMU 静止读数 |
| `Waiting for valid global alignment` | 全局匹配失败 | 看 `rejected` 日志；给 `/initialpose` |
| 转向/直行一直不收敛 | 现场重调 `motion.lateral.*` 或 `motion.kp_turn`/`turn_delay` 对应增益 | 见第 12.1 节 |
| `cmd_vel 超时 Xs`（grinder_remote 看门狗） | 先排除"上游真的没发"（查 `cmd_vel_out` 频率），再怀疑执行器被某回调阻塞 | 串口写入在独立线程（`_write_loop`），不阻塞 ROS 执行器 |
| 故障码非零但车能正常走 | `fault_mask` 残留码误报 | 检查该驱动器型号的已知误报清单 |
| `collision_monitor` 报点云延迟 1~2s | 2026-11-28 尚未查清根因 | 当前临时关闭（见第 8 节），重新启用前先用诊断脚本复测确认 |

日志查看：
```zsh
ros2 launch ... 2>&1 | tee ~/run_$(date +%H%M).log
grep -E "ERROR|WARN" ~/run_xxxx.log
ros2 run rqt_console rqt_console
tools/diagnose.sh
```

---

## 15. 变更记录（2026-11-29 架构调整与原地摆动修复）

### 15.1 架构调整（研磨机电机自带速度 PID，不再做纵向/底层闭环）
- 删除 `control/profile.py`（S 型/梯形轨迹）、`control/pid.py`（速度环 PI）、`control/friction.py`（摩擦前馈）；
- 新建 `control/lateral.py`（直行段贴线横向微调，pid/lqr/mpc 可切换）；
- 重写 `control/segment_controller.py`：直行恒速阶跃，原地旋转独立成状态（"先转圈再直行"）；
- 重写 `fusion.py`：不再用 `/wheel/odom`，改用 IMU 角速度积分航向 + 最近一次 `/global_pose`；
- `coverage.yaml` 的 `cmd_topic` 默认改为 `cmd_vel_out`，暂时跳过安全层（调参用，上车前必须改回）。

### 15.2 原地摆动不收敛问题修复（见 `debug.md` 完整过程）
根因：11-29 架构调整后针对"原地摇摆"做过一轮修复（`_turn_step` 引入 `kp_turn`+`turn_delay` 延迟预测），但 `_line_step` 内部的"原地对准"子分支用的是裸比例控制，没有同步接入延迟补偿，在真实执行延迟下重犯同样的毛病。

代码改动（`control/segment_controller.py`）：
1. 新增 `_delayed_turn_p()`，`_turn_step` 与 `_line_step` 对准分支共用；
2. 新增 `align_min_hold` 参数，给 `_aligned` 状态切换加最小保持时间防抖；
3. 新增 `_osc_stuck()` 振荡卡住检测（滑动窗口 + 绝对收敛量阈值），作为堵转判定的双保险。

新增参数（`coverage.yaml` → `motion.*`）：`align_min_hold=0.8`、`osc_window=2.5`、`osc_min_progress=0.3`。

### 15.3 仿真模块移除（准备部署，2026-11-29；**已于 2026-12-01 撤销，见第 16.3 节**）
> 以下是 2026-11-29 当天的原始记录，保留作历史存档。2026-12-01 起因为需要和 App 在仿真环境
> 联调接口，`rs_simulation` 包和 `mode:=sim` 分支已经恢复并继续维护，不要再按本节操作删除它们。

为专注实车部署，移除了全部仿真（Gazebo/Ignition）相关代码与配置（**此状态已被撤销**）：

**删除的文件/目录**：
- `src/rs_simulation/`（整个包：Gazebo 世界、`ros_gz_bridge` 配置、仿真专用脚本）
- `src/rs_bringup/launch/sim_mapping.launch.py`
- `src/rs_bringup/config/mount_sim.yaml`
- `src/third_party/FAST_LIO/config/mid360_sim.yaml`
- `src/rs_navigation/config/sim_overrides.yaml`
- `src/rs_navigation/rs_navigation/control/{pid,profile,friction}.py`（架构调整后已废弃但未清理的死代码，顺手一并移除）

**修改的文件**：
- `src/rs_bringup/package.xml`：去掉 `rs_simulation` 依赖
- `src/rs_bringup/scripts/system.sh`、`src/rs_bringup/launch/system.launch.py`：去掉 `mode:=real|sim` 分支，固定走实车路径，去掉 `gui`/`sim_settle_time`/`x`/`y`/`yaw`/`global_init` 等仿真专属参数
- `src/rs_description/launch/description.launch.py`、`src/rs_description/urdf/diff_mid360.urdf.xacro`：去掉 `sim` launch 参数和整个 Gazebo 传感器插件 `xacro:if` 块
- `src/rs_navigation/launch/nav2.launch.py`：去掉 `sim_overrides.yaml` 加载分支（`use_sim_time` 作为 Nav2 标准参数接口保留，默认 `false`）
- `scripts/robot.sh`：去掉对已不存在的 `sim` launch 参数的调用
- `scripts/setup_deps.sh`：去掉 `ros-humble-ros-gz`/`ignition-fortress` 依赖安装
- `src/rs_bringup/rviz/slam.rviz`：显示名称更新（不再提及 Gazebo）

**不受影响**：`use_sim_time` 作为 ROS2/Nav2 生态标准参数接口被保留（删除它会让 launch 文件偏离 Nav2 标准用法），但代码中已没有任何路径会把它设为 `true`。

---


---

## 16. 变更记录（2026-12-01 交付/App联调准备）

### 16.1 安全层默认开启
`enable_safety` 的默认值从 `false` 改为 `true`（`system.sh`、`system.launch.py`、
`scripts/robot.env` 三处同步），`coverage.yaml` 的 `cmd_topic` 同步改回
`cmd_vel_smoothed`。急停/看门狗/硬限速/定位门控默认生效。避障
（`enable_collision_monitor`）仍默认关闭，待第 14 节记录的点云延迟根因排查
清楚后再开——这一项没有变。

### 16.2 定位置信度（`/localization/status`）
新增 `rs_interfaces/msg/LocalizationStatus.msg`，relocalization.cpp 发布
`/localization/status`（聚合 state/ready/confidence/overlap/source）。
置信度换算规则：
- `TRACKING`：按点云匹配重叠率（`overlap`，relocalization.cpp 内部已有
  `last_overlap_`）线性映射到 90~100——刚达到 `min_overlap`（刚通过验证）
  时为 90，`overlap=1.0` 时为 100。**没有"默认 100%"这种状态**，产品层面
  只要在 TRACKING 就展示这个区间里的一个数。
- `DEAD_RECKONING`：以进入推退时刻冷冻的 confidence 为基准，按推退时间
  向 60 线性衰减。
- `INITIALIZING` / `LOST`：confidence = 0。

### 16.3 仿真直通真值定位（`ground_truth_localizer`）
新增 `rs_simulation/ground_truth_localizer.py`：跳过 FAST-LIO + KISS-Matcher +
small_gicp 整条定位链路，直接用 Gazebo 的 `/ground_truth/odom` 当
`/global_pose`（可选叠加高斯噪声），对外接口（`/global_pose`、map→odom TF、
`/localization/ready`、`/localization/state`、`/localization/status`）与
真实定位链路完全一致，下游 `coverage_node`、`mission_manager` 不用改。

仅在 `mode:=sim` 且显式 `ground_truth_localization:=true` 时启用，`navigation.launch.py`
新增同名参数负责切换；默认仍走真实定位链路。背景：仿真里 Gazebo 点云噪声特性和
真实 Livox 点云差异大，KISS-Matcher 全局初始化经常收不到足够内点，这一轮的目标
是把 App 接口跑通，不是验证定位算法鲁棒性，没必要被这个拖慢。

### 16.4 新增 `rs_app_bridge`：App 接口服务
独立 ROS2 包：FastAPI（HTTP + WebSocket）+ 内部 rclpy 节点常驻进程，参考
`lk_Ros2grinder/robot-controller`，但对接 robot_stack 自己的话题/服务/action，不复用旧的
`0x1301~0x1509` 协议。包含：
- **登录**（`routes/auth.py`，SQLite 账户库，默认 admin/admin123，命令行 `user_admin` 管理账号）；
- **地图库**（`routes/maps.py`，读 `$WS/maps/<name>/<name>.{pcd,pgm,yaml}`：列表/详情/缩略图/选择/改名/删除）；
- **进程管理**（`routes/system.py`，包装 `scripts/robot.sh`：一键启动建图/导航、停止、状态、日志；
  建图与导航互斥）；
- 驱动 ROS 的各路由：定位、导航、区域作业、底盘/磨盘、雷达标定（包装 `tools/calib`）、状态、WS。

`robot.sh` 的 `app` 模块拆成 `app`（mission_manager + coverage_node）与 `bridge`（本服务），
这样接口可以启停 `app` 而不会把自己停掉。完整接口、操作流程、环境变量与排障见
[`rs_app_bridge.md`](rs_app_bridge.md)。

**验证状态**：地图库/进程管理/建图启停这批接口只做了语法和路由冲突检查，
**尚未在带 ROS 的真机或仿真环境里运行验证**。

### 16.5 本次没有动的已知缺口
- 建图/导航互斥：**只在通过 App 接口启停时有检查**（`system.py` 返回 409）；
  直接手敲 `ros2 launch` 或 `robot.sh` 仍无保护；
- 地图的标记点/作业区域/擦除/自动生成（`/map/landmarks`、`/map/areas`、`erase` 等）——
  robot_stack 没有这层数据，接口返回 501；
- 除登录外，其它接口没有 token / 角色校验。

---

> 本文档对应代码仓库当前状态（2026-12-01，App 接口联调准备阶段）。更早版本的
> 技术文档（含仿真部署教程、S 型轨迹/PI 速度环说明）已在 2026-11-29 那次改写
> 中废弃；2026-11-29 版本曾短暂移除仿真支持，2026-12-01 起已恢复并继续维护。
