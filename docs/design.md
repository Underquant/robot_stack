> **文档性质说明**：本文是项目启动前的架构设计提案（讨论"要不要做"和"大致怎么做"），
> 写在 `robot_stack` 真正开始实现之前。多数设计意图已经落地，但具体实现以
> [`tech.md`](tech.md)、[`architecture.md`](architecture.md) 为准——那两份文档描述的是代码仓库
> 当前的真实行为，本文仅作历史背景参考，部分细节（如控制算法选型）已被后续实现取代。

下面的方案按**室内或园区的轮式/履带地面移动机器人，配 3D 激光雷达和 IMU** 来设计。如果你用的是四足、机械臂或室外大场景，告诉我，我再调整。

---

## 一、现状与差距

你已经做完了感知和定位的核心部分，完整的系统还缺这几块：

| 层级 | 状态 | 还要做的 |
|---|---|---|
| 驱动层：雷达 / IMU / 底盘 | 部分完成 | 底盘驱动、轮速里程计、急停 |
| 定位层 | ✅ 完成 | 统一 TF、定位质量监控、失效后的恢复 |
| 地图层 | 只有点云 | 把点云转成 2D 栅格（导航用），做地图管理 |
| 感知层 | ❌ | 地面分割、障碍物点云、动态障碍物 |
| 规划控制层 | ❌ | 用 Nav2 做全局规划、局部控制和恢复行为 |
| 安全层 | ❌ | 速度仲裁、碰撞监控、看门狗 |
| 任务层 | ❌ | 多点巡航、任务调度、状态机 |
| 系统层 | ❌ | 启动管理、健康诊断、日志、部署、远程监控 |

---

## 二、整体架构

```
┌──────────────────────── 任务层 ────────────────────────┐
│ mission_manager（任务调度 / 状态机） ← 上位机/App（rosbridge / gRPC）│
└───────────────┬──────────────────────────────────────┘
                │ NavigateToPose / FollowWaypoints (Action)
┌───────────────▼──────── 导航层（Nav2）─────────────────┐
│ bt_navigator → planner_server（Smac）→ controller_server（MPPI）│
│ global_costmap（静态栅格 + 障碍）   local_costmap（体素/障碍）│
│ behavior_server（恢复）  velocity_smoother  collision_monitor │
└───────────────┬──────────────────────────────────────┘
                │ cmd_vel
┌───────────────▼──────── 安全层 ────────────────────────┐
│ twist_mux（遥控 > 急停 > 导航） → safety_guard（看门狗/限速） │
└───────────────┬──────────────────────────────────────┘
                ▼
          底盘驱动（ros2_control / 串口 / CAN） → /wheel_odom

感知与定位（已有，需要规范化）：
 雷达+IMU → FAST-LIO → odom→base_link（高频）
          → 重定位（ICP/NDT 对先验地图）→ map→odom（低频）
          → 地面分割 → /obstacle_points → costmap
```

---

## 三、最关键的一步：统一 TF

这是 FAST-LIO 接入 Nav2 时最容易出错的地方，建议先做这个。

**标准 TF 树（REP-105）：**
```
map ──(重定位，1~5 Hz)──> odom ──(FAST-LIO，50~100 Hz)──> base_link ──(静态)──> lidar_link / imu_link
                                                              └──> base_footprint（可选）
```

**要点：**
1. **FAST-LIO 默认的坐标系是 `camera_init → body`，而 body 指雷达或 IMU 本身。** 需要写一个 `odom_bridge` 节点，用外参把它换算成 `odom → base_link`。不要让 FAST-LIO 直接往 TF 里发布。
2. **重定位节点只发布 `map → odom`**。计算方法是 `T_map_odom = T_map_base(配准结果) × T_odom_base⁻¹`。这样配准跳变时，局部控制看到的位姿仍然连续。
3. **地面机器人要把位姿压到 2D**：z、roll、pitch 归零（或者另发一份 2D 的位姿）。否则 Nav2 会因为 z 方向漂移报错。
4. 如果底盘有轮速计，可以用 `robot_localization` 的 EKF 融合 FAST-LIO 和轮速。雷达退化时（比如长走廊、空旷场地）这样更稳。

**定位质量监控**（`localization_monitor`）：
- 指标：配准 fitness score、内点比例、FAST-LIO 协方差、和轮速计的位姿差异
- 状态：`OK / DEGRADED / LOST`，发布到 `/localization/status`
- 状态是 LOST 时：先让导航减速或暂停，再触发全局重定位，成功后恢复任务

---

## 四、地图层

| 用途 | 做法 |
|---|---|
| 定位用 | 保留原始 PCD，降采样后供配准使用 |
| 导航全局地图 | PCD → 地面分割 → 按高度区间投影成 `.pgm + .yaml`（工具：`pcd2pgm`、`octomap_server`，或者自己写一个） |
| 地图管理 | `map_manager`：每张地图一个目录，包含 PCD、pgm、yaml 和可选的禁行区；通过服务切换地图（多楼层或多区域用） |

禁行区和减速区可以用 Nav2 的 **Keepout / Speed Filter**（Costmap Filters），Humble 已经支持。

---

## 五、感知层：障碍物

```
/cloud_registered_body（或原始点云）
   → 剔除机器人自身（crop box）
   → 地面分割（推荐 Patchwork++，比 RANSAC 稳）
   → /obstacle_points（PointCloud2，base_link 坐标系）
   → [可选] pointcloud_to_laserscan → /scan
```
- 局部 costmap：用 **VoxelLayer** 或 **STVL**（时空体素层，适合 3D 雷达），能自动清除走掉的动态障碍
- 雷达有盲区的话，在近处加超声或深度相机作为补充

---

## 六、规划与控制（Nav2 Humble）

| 模块 | 推荐 | 说明 |
|---|---|---|
| 全局规划 | `SmacPlanner2D`（差速）/ `SmacPlannerHybrid`（阿克曼） | 比 NavFn 更平滑 |
| 局部控制 | **MPPI**（Humble 已有），或者 RPP | MPPI 避障效果好；RPP 简单稳定，适合跟踪固定路线 |
| 速度平滑 | `velocity_smoother` | 限制加速度 |
| 碰撞监控 | `collision_monitor` | 直接用原始点云做停车区和减速区，不依赖 costmap |
| 行为树 | 在默认 BT 基础上加“定位丢失 → 暂停 → 重定位”分支 | 自定义 BT 节点 |

建议从 `nav2_bringup` 的参数改起，**不需要启动 AMCL 和 map_server 里的定位部分**，因为定位由你自己的节点负责。map_server 只用来提供栅格地图。

---

## 七、安全层

```
遥控手柄 /cmd_vel_joy   (优先级 100)
急停/锁定 /cmd_vel_lock (优先级 255，lock topic)
导航     /cmd_vel_nav   (优先级 10)
      → twist_mux → /cmd_vel_safe → safety_guard → 底盘
```
`safety_guard` 负责：
- 超过 200 ms 没收到指令就自动停车（看门狗）
- 定位状态是 LOST 或者雷达掉线时禁止自动运动
- 硬件急停状态的反馈
- 最大速度和加速度的硬限制（不依赖上层配置）

---

## 八、任务层

`mission_manager` 建议用 **C++ 或 Python 的状态机**（简单场景），或者 **BehaviorTree.CPP**（复杂场景）：

```
IDLE → INITIALIZING（等定位OK）→ READY
READY → EXECUTING（逐点 NavigateToPose / 到点动作）
EXECUTING → PAUSED（人工/定位降级）→ EXECUTING
EXECUTING → RECOVERING → FAILED/EXECUTING
任意状态 → ESTOP
低电量 → RETURN_TO_DOCK → CHARGING
```
- 任务定义用 YAML 或 JSON：航点列表、每个点的动作、速度档位、循环次数
- 对外接口：`rosbridge_suite`（Web/App），或者自己写 gRPC/HTTP 网关

---

## 九、代码结构（colcon 工作空间）

```
robot_ws/src/
├── robot_bringup/          # launch、全局参数、systemd 脚本
│   ├── launch/ (sensors / localization / navigation / system .launch.py)
│   └── config/ (nav2_params.yaml, fastlio.yaml, twist_mux.yaml ...)
├── robot_description/      # URDF/xacro、外参（唯一的外参来源）
├── robot_interfaces/       # 自定义 msg/srv/action
│   ├── msg/LocalizationStatus.msg, RobotState.msg, Mission.msg
│   ├── srv/Relocalize.srv, LoadMap.srv
│   └── action/ExecuteMission.action
├── robot_drivers/          # 底盘、IMU、雷达驱动的封装
├── robot_localization_pkg/ # FAST-LIO(第三方) + odom_bridge + relocalization + monitor
├── robot_perception/       # 地面分割、点云过滤
├── robot_maps/             # map_manager + 地图数据 + pcd2pgm 工具
├── robot_navigation/       # Nav2 插件、自定义 BT 节点
├── robot_safety/           # safety_guard
├── robot_mission/          # mission_manager
├── robot_system/           # 健康诊断、日志、上位机网关
└── third_party/            # FAST_LIO, patchwork++ 等（git submodule）
```
**原则：** 接口包单独放；外参只在 URDF 里定义一份；参数全部写在 YAML 里，不在代码里写死；核心节点用 Lifecycle Node 实现，由 lifecycle_manager 按顺序拉起。

---

## 十、数据通信设计

**核心话题与 QoS：**

| 话题 | 类型 | 频率 | QoS |
|---|---|---|---|
| `/livox/lidar` 或 `/points_raw` | PointCloud2 / CustomMsg | 10 Hz | SensorData（best effort） |
| `/imu` | Imu | 200 Hz | SensorData |
| `/odometry/lio` | Odometry | 10~100 Hz | Reliable, depth 10 |
| `/localization/status` | 自定义 | 1~5 Hz | Reliable + **transient local** |
| `/obstacle_points` | PointCloud2 | 10 Hz | SensorData |
| `/map` | OccupancyGrid | 一次 | Reliable + transient local |
| `/cmd_vel_*` | Twist | 20 Hz | Reliable, depth 1 |
| `/wheel_odom` | Odometry | 50 Hz | Reliable |
| `/diagnostics` | DiagnosticArray | 1 Hz | 默认 |

**通信模式怎么选：**
- 连续数据用 Topic；一次性操作用 Service（重定位、切图）；长时任务用 Action（导航、执行任务）
- 点云链路上的节点（驱动 → 分割 → costmap）尽量做成 **Composable Node 并开启进程内通信**，避免大点云在进程间复制
- DDS 推荐 **CycloneDDS**，Humble 下比默认的 FastDDS 稳定。单机设置 `ROS_LOCALHOST_ONLY=1`，或者用 XML 限定网卡，并调大 socket buffer 以适应点云（`net.core.rmem_max`）
- 远程监控走 **Foxglove Bridge**，不要直接把 DDS 暴露到 WiFi 上

---

## 十一、系统工程

- **启动：** 分层 launch，用 systemd 开机自启，加上重启策略
- **诊断：** 用 `diagnostic_updater` 监控每个模块（雷达频率、CPU 温度、定位状态），由 `diagnostic_aggregator` 汇总
- **日志：** 关键话题用 rosbag2（mcap 格式）环形录制，出故障时自动保存前后 60 秒
- **部署：** Docker（基础镜像 `ros:humble`）加上 GitHub Actions 或 GitLab CI 编译
- **测试：** 先在 Gazebo（或 Isaac）仿真里跑通 Nav2，再用录好的 bag 做回放回归测试，最后上实车

---

## 十二、实施顺序建议

1. **TF 规范化和 odom_bridge**，在 RViz 里确认 `map→odom→base_link` 正确 ⭐ 最优先
2. 底盘驱动、twist_mux、safety_guard，先能用手柄安全遥控
3. 把 PCD 转成栅格地图，用 map_server 加载
4. 地面分割，把障碍物接入 costmap
5. Nav2 跑通单点导航，再调 MPPI 或 RPP 参数
6. 加上定位监控、自定义 BT 的恢复分支和 collision_monitor
7. mission_manager 实现多点任务，再做上位机接口
8. 诊断、日志、自启动和 Docker 化

你可以选一块，我给出可以直接用的代码或配置：