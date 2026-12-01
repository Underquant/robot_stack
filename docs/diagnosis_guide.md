# robot_stack 诊断指南

> 配合 `tools/diagnose.sh`（一键跑完本文档里的全部检查项）使用。
> 遇到故障先按本文件第 2 节"分层速度链"定位到哪一层，再查第 3 节对应模块的详细表。

---

## 1. 整体数据流与各环节的频率/延迟要求

```
Mid-360 雷达 ──/livox/lidar(10Hz)──┐
Mid-360 IMU  ──/livox/imu(200Hz)──┼──▶ FAST-LIO ──/Odometry,/cloud_registered(~10Hz)──▶ lio_bridge
                                   │         (处理延迟应 < 0.1s，日志出现
                                   │          "LIO falling behind" 说明算力不够)
                                   ▼
                            lio_bridge ──TF odom→base_footprint, /odom, /registered_scan(~10Hz)──▶
                                   │
                                   ▼
                            relocalization ──TF map→odom, /global_pose(~10Hz,
                                   │           随 scheduled 模式可能降到 1~2Hz),
                                   │           /localization/ready, /localization/state
                                   ▼
                            coverage_node（横向控制器）──cmd_topic（见下）──▶
                                   │
                        （enable_safety=true，2026-12-01 起默认）    （enable_safety=false，需显式传）
                                   ▼                                  ▼
                 collision_monitor(若启用)/twist_relay              直接 cmd_vel_out
                                   ▼
                      twist_mux → safety_guard(50Hz) → cmd_vel_out
                                   │
                                   ▼
                            grinder_remote（Modbus，串口 19200bps）
                                   │  写指令 10Hz，轮速反馈 8Hz（见 3.6 节的硬件限制）
                                   ▼
                              底盘电机（自带速度 PID）
```

### 1.1 关键频率/延迟一览表

| 话题 | 期望频率 | 允许延迟 | 由谁判定超时 | 配置位置 |
|---|---|---|---|---|
| `/livox/lidar` | 10 Hz | — | — | 雷达固件 |
| `/livox/imu` | 200 Hz | — | — | 雷达固件 |
| `/Odometry`、`/cloud_registered` | ~10 Hz | FAST-LIO 单帧处理应 < 0.1s | FAST-LIO 自身日志报 `falling behind` | `mid360_real.yaml` / `mid360_rk3588.yaml` |
| `/odom`、`/registered_scan` | ~10 Hz | lio_bridge 只做坐标变换，几乎不增加延迟（实测 <0.06s） | `safety_guard` 的 `lidar_timeout`（若 enable_safety） | `safety.yaml` |
| `/global_pose` | 10 Hz（`mode: continuous`）或降频到 1~2 Hz（`mode: scheduled`，默认） | 配准本身耗时，实测 0.06~0.2s | coverage_node 的 `pose_timeout`（0.3s） | `localization.yaml`、`coverage.yaml` |
| `/localization/ready` | latched，状态变化时发布 | — | — | — |
| `cmd_vel_out`（安全层开时为 `safety_guard` 输出；关时为 coverage 直出） | 50 Hz | — | `grinder_remote` 的 `cmd_timeout`（1.0s） | `safety.yaml` / `grinder_remote.yaml` |
| `/wheel_rpm`、`/grinder/*_speed` 等反馈 | 8 Hz（硬件上限，见 3.6） | — | coverage 的 `imu_timeout`（已不用轮速做控制，仅供人工查看） | `grinder_remote.yaml` |
| 串口单帧 Modbus 事务 | — | ~20ms/帧（驱动器响应延迟，硬限制） | — | 实测，见 `tools/calib/serial_timing.py` |

**判断"正常"的经验法则**：
- 雷达链路（`/livox/lidar` → `/registered_scan`）任何一级掉到 8Hz 以下、或延迟超过 0.3s，先怀疑 RK3588 负载过高，不要急着改参数。
- `/global_pose` 用 `scheduled` 模式时本来就不是每帧都更新，**低频率不代表故障**，看 `/localization/state` 是否为 `TRACKING` 才是关键。
- 串口（`grinder_remote`）每帧 ~20ms 是实测的硬件/驱动器限制，`poll_rate`/`write_rate` 乘以单帧耗时的总和要留 20% 余量（见 3.6 节公式），调这两个参数前先明确这一点，不要以为还能无限提高。

---

## 2. 分层速度链：定位问题在哪一层

这是最常用的排障路径——"车不动/乱动"时，从后往前（或从前往后）逐层查看对应话题是否有数据、数值是否合理。

### 2.1 `enable_safety=false`（旧的调参模式，现在需要显式传才会用到）
```
coverage_node ──cmd_vel_out──▶ grinder_remote ──串口──▶ 底盘
```
只有两层，查两个话题就够：
```zsh
ros2 topic hz /cmd_vel_out
ros2 topic echo /cmd_vel_out --field linear.x
```

### 2.2 `enable_safety=true`（2026-12-01 起默认，正式作业，含完整保护）
```
coverage_node ──cmd_vel_smoothed（需手动改回，见下）──▶
  [enable_collision_monitor=true] collision_monitor ──cmd_vel_localized──▶
  [否则] twist_relay（自建，绕过 collision_monitor）──cmd_vel_localized──▶
relocalization 门控(ready) ──cmd_vel_gated──▶
twist_mux(优先级：遥控100 > 导航10) ──cmd_vel_mux──▶
safety_guard(急停/限速/看门狗) ──cmd_vel_out──▶
grinder_remote ──串口──▶ 底盘
```
**注意**：2026-12-01 起 `enable_safety` 默认已是 `true`，`coverage.yaml` 的 `cmd_topic`
也已同步改回 `cmd_vel_smoothed`，默认就走完整安全链路（见本节 2.2）。避障
（`enable_collision_monitor`）仍默认 `false`，待点云延迟根因排查清楚后再开。
如果要临时切回旧的"只调参数、无安全保护"模式，需要同时做两件事：
1. 启动参数显式加 `enable_safety:=false`；
2. 把 `coverage.yaml` 的 `cmd_topic` 改回 `cmd_vel_out`。
只改第 1 项、不改第 2 项，coverage 仍会走 `cmd_vel_smoothed`，但安全层的几个节点不会被启动，
`twist_mux`/`safety_guard` 等于空转。

逐层排查命令：
```zsh
ros2 topic echo /cmd_vel_smoothed   --field linear.x   # ① coverage 输出
ros2 topic echo /cmd_vel_localized  --field linear.x   # ② collision_monitor / twist_relay 之后
ros2 topic echo /cmd_vel_gated      --field linear.x   # ③ 定位门控之后
ros2 topic echo /cmd_vel_mux        --field linear.x   # ④ twist_mux 之后
ros2 topic echo /cmd_vel_out        --field linear.x   # ⑤ safety_guard 之后（底盘最终收到的）
```
哪一层开始变成 0 或者没有输出，问题就在那一层和上一层之间。常见原因：

| 卡在哪一层 | 常见原因 |
|---|---|
| ①就是 0 | coverage 在等位姿（`/global_pose` 超过 `pose_timeout`）或还没 `cov start` |
| ①有值，②是 0 | `collision_monitor` 停车区里检测到点云（先看是否误报，见 3.4） |
| ③是 0，②有值 | `relocalization` 的 `/localization/ready` 不是 true |
| ④是 0，③有值 | `twist_mux` 被某个 lock 锁住（`nav_hold`/`safety/pause`），查 `/nav_hold`、`goal_hold` 日志 |
| ⑤是 0，④有值 | `safety_guard` 判定非 `OK`（急停/故障/雷达掉线/无定位），看 `/safety/state` |
| ⑤有值，底盘仍不动 | 进入 3.6 节查 `grinder_remote` 和串口 |

---

## 3. 各模块详解

### 3.1 FAST-LIO（激光惯性里程计）
- **输入**：`/livox/lidar`（10Hz）、`/livox/imu`（200Hz）
- **输出**：`/Odometry`（camera_init→body，~10Hz）、`/cloud_registered`（camera_init 系点云）
- **健康标准**：输出频率贴近输入雷达帧率（10Hz）；日志不出现 `falling behind`、退化告警；`/Odometry` 的 z 在静止/慢速移动时应稳定（平地先验生效，波动 < 几厘米）
- **异常排查**：
  - 频率低 → CPU 不够（RK3588 上确认用了 `mid360_rk3588.yaml`，而不是 PC 版配置）
  - z 持续漂移 → 检查启动时车是否真正静止了 2 秒以上（`ground.init_delay`），IMU 初始化依赖这一点
  - 完全没输出 → 先查 `/livox/lidar`、`/livox/imu` 本身有没有数据（驱动/网络问题，不是 FAST-LIO 的问题）

### 3.2 lio_bridge
- **输入**：`/Odometry`、`/cloud_registered`
- **输出**：TF `odom→base_footprint`、`/odom`、`/registered_scan`（odom 系）
- **健康标准**：延迟很小（实测 <0.06s），输出频率应与输入基本一致；不应该引入额外的几百毫秒延迟——如果 `/registered_scan` 比 `/cloud_registered` 晚很多，先怀疑是取样时机问题而不是代码延迟（见 `tools/diag_lidar_lag.sh` 的注释，两个订阅不保证拿到同一帧，差值可能只是帧间隔的误差）

### 3.3 relocalization（全局定位）
- **输入**：`/registered_scan`、先验地图 PCD
- **输出**：TF `map→odom`、`/global_pose`、`/localization/ready`、`/localization/state`
- **状态机**：`INITIALIZING → TRACKING ⇄ DEAD_RECKONING → LOST → (全局重定位) → TRACKING`
- **健康标准**：稳定运行时应长期停在 `TRACKING`；`mode: scheduled`（默认）下 `/global_pose` 本来就是按距离/角度/最长间隔触发，不是恒定 10Hz，**低频率不是故障**
- **异常排查**：
  - 长期 `INITIALIZING` 不进 `TRACKING` → 看日志里 KISS-Matcher/GICP 的 `rejected` 原因，或给 `/initialpose` 提示初值
  - 频繁在 `TRACKING`/`DEAD_RECKONING` 间跳 → 环境特征不足或地图与实际场景不一致
  - `ready` 一直是 false → 下游所有依赖它的模块（coverage 的 require_region 判断、safety_guard 的门控）都会受影响

### 3.4 collision_monitor（若 `enable_collision_monitor:=true`）
- **输入**：`/registered_scan`
- **输出**：`cmd_vel_localized`（原样转发或清零/减速）
- **超时判定**：`source_timeout: 1.0s`、`transform_tolerance: 0.3s`——点云时间戳与节点当前时间差超过这个值就整条忽略（日志报 `Ignoring the source`）
- **2026-11-28 已知问题（未查清根因）**：现场曾持续报告延迟 1~2 秒，但用同一时刻采样对比 `/cloud_registered` 和 `/registered_scan` 的滞后都只有 0.06~0.2s，怀疑是诊断取样方式本身的误差，不是真实链路延迟；这也是目前临时默认关闭 `enable_collision_monitor` 的原因之一。重新启用前建议先用 `tools/diag_lidar_lag.sh` 复测确认。
- **停车区误报排查**：RViz 看 `/polygon_stop`、`/polygon_slow` 和同一时刻的 `/registered_scan`，确认框内是否真的有点（常见原因：框比实车尺寸大很多，扫到了自身车体/磨盘罩）

### 3.5 twist_mux / safety_guard / goal_hold / speed_manager（若 `enable_safety:=true`）
- **twist_mux**：按优先级合并谁能控制底盘——遥控 `cmd_vel_joy`(100) > 导航 `cmd_vel_gated`(10)；`nav_hold`(50)/`safety/pause`(255) 是锁，锁住时对应优先级以下的源都被屏蔽
- **safety_guard**：50Hz 循环，`cmd_timeout`(0.25s) 判指令过期，`lidar_timeout`(1.0s) 判雷达掉线，`loc_ok` 判定位是否 ready，`estop`/`fault` 判故障；`/safety/state` 的取值：`OK`/`ESTOP`/`FAULT`/`NO_LOCALIZATION`/`NO_LIDAR`
- **goal_hold**：导航目标完成/失败后锁 `nav_hold`，新目标来了解锁；coverage 执行期间（`/coverage/active=true`）不受这个锁影响
- **speed_manager**：统一改 Nav2 控制器/平滑器/behavior_server/safety_guard 的速度上限，`/speed/current` 广播当前档位

### 3.6 grinder_remote（底盘驱动，Modbus RTU）
- **输入**：`cmd_vel_out`（或 `cmd_vel_joy`，键盘遥控）
- **输出**：`/wheel_rpm`、`/grinder/left_speed`、`/grinder/right_speed`、`/wheel/vel`、`/wheel/odom`、`/chassis/state`、故障码/电压/电流（降频 ~2Hz）
- **硬件限制（2026-11-28 实测，`tools/calib/serial_timing.py`）**：
  - 每个 Modbus 事务（无论读写）约 20ms，主要是驱动器处理延迟（首字节到达约 15.7ms），不是传输耗时，**无法通过改读取方式压缩**
  - 该驱动器**不支持**一帧读多个寄存器（`0x03 count>1`），轮速反馈固定是左右轮各一帧，约 40ms
  - 预算公式：`write_rate × 0.04 + poll_rate × 0.04 < 0.8`（留 20% 余量给故障码/诊断量的独立 ~2Hz 读取）；当前 `write_rate=10, poll_rate=8` 正好对应这个预算
  - 串口写入在独立线程里执行（`_write_loop`），不会阻塞 ROS 执行器——这是修复"转向卡死 20 秒"问题的关键改动，执行器被阻塞时 `ros2 param get` 等服务调用仍可能正常返回，不能据此认为节点没卡住
- **健康标准**：`/wheel_rpm` 稳定在 8Hz 左右（±20% 正常）；左右轮反馈符号与写入指令符号一致（前进为正）；`imu_yaw_invert` 的方向需要和实际装车方向匹配（已标定为 false，若后续更换安装方式需要重新验证）
- **异常排查**：
  - 看门狗报 `cmd_vel 超时 Xs` → 先排除"上游真的没发"（查 `/cmd_vel_out` 频率），再怀疑执行器被某个回调阻塞（曾出现过写线程阻塞执行器的 bug，已修复，升级后留意是否复现）
  - 故障码非零但车能正常走 → 检查 `fault_mask` 是否该驱动器型号的残留码误报，而非真故障

### 3.7 coverage_node（覆盖规划 + 运动控制，2026-11-29 架构调整后）
- **输入**：`/map`、`global_costmap/costmap`、`/global_pose`、`/livox/imu`（高频航向积分，替代原来的 `/wheel/odom`）、`/localization/ready`、`/speed/current`
- **输出**：`cmd_topic`（2026-12-01 起默认 `cmd_vel_smoothed`，走完整安全链路）、`/coverage/path`、`/coverage/markers`、`/coverage/state`、`/coverage/active`
- **架构要点（与旧版的关键区别）**：
  - 不再做纵向速度闭环：直行段恒定速度 `v_cmd`，假设电机瞬间到位（电机自带 PID）
  - 原地旋转独立成状态："先转圈再直行"，不再是连续轨迹跟踪
  - 只保留横向微调：`LateralController`（`pid`/`lqr`/`mpc` 可切换，`motion.lateral_kind` 参数）输出角速度修正，贴着全局规划的直线走
  - 位姿融合不再用轮速，改用 IMU 角速度积分航向 + 最近一次 `/global_pose` 的位置（见 `fusion.py`）
- **健康标准**：`/coverage/state` 的正常流转是 `IDLE → PLANNED → RUNNING → DONE`；卡在某一步重试超过 `max_retries` 会 `skip`，连续跳过超过 `max_skips` 判 `FAILED`
- **异常排查**：
  - `already running` → 上一次任务还没结束就又发了 `cov start`，先查真实状态再决定要不要 `cov stop`
  - `turn failed` / `line failed` → 先用 2.1/2.2 节的分层排查确认指令是否真的传到了底盘，再检查 `imu_yaw_invert`、`drive_reverse` 等符号是否与实际装车一致
  - 转向/直行一直不收敛 → 现场重新调 `motion.lateral.*` 对应控制器的增益（见下方"调参建议"）

---

## 4. 调参建议（按模块）

| 现象 | 优先检查的参数 |
|---|---|
| 直行左右摆动 | `motion.lateral_kind` 切换到 `lqr` 试试（离线仿真里最稳）；或降低当前控制器的增益（PID 的 `kp_e`/`kp_psi`，LQR 的 `lqr_q_e`，MPC 的 `mpc_q_e`） |
| 转弯转不到位/转太久 | `motion.yaw_tol`、`motion.w_cmd`；若用 `kp_turn>0` 的 P 模式，调 `motion.kp_turn` |
| 频繁误判"被挡"(`BLOCKED`) | `_line_step`/`_turn_step` 里的卡住检测阈值（当前硬编码为期望速度的 30%，必要时改代码里的系数后重新编译） |
| 底盘反馈频率上不去 | 先看 3.6 节的硬件预算公式，确认不是在做徒劳的调参 |
| `NO_LIDAR`/`NO_LOCALIZATION` 抖动 | `safety.yaml` 的 `lidar_timeout`；先用诊断脚本确认是真延迟还是瞬时抖动 |

---

## 5. 一键诊断脚本

见 `tools/diagnose.sh`，覆盖本文档第 1、2 节的所有检查项：节点是否在跑、各级话题频率、速度链逐层输出、定位/安全/底盘状态、CPU 与负载、串口相关警告扫描。跑之前先 `cov start`（或任何让车在动的操作），诊断才有意义——节点都在、车没在动的"静态快照"查不出问题。
