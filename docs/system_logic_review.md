# 系统运行逻辑复盘（模拟用户思维走一遍）

> 背景：进入交付阶段，要和 App 对接，所以先把"整机到底是怎么跑起来的"这件事理清楚、
> 消掉隐患，再往上叠接口。本文只做复盘和结论，具体代码改动见对应 commit /
> `App接口联调清单` 的落地情况、`src/rs_app_bridge/README.md` 的覆盖范围对照表。

## 一、用户会问的第一个问题：开机自动跑哪些程序？

**结论：目前什么都不会自动跑。**

扫了整个仓库，没有找到任何 `.service` / `crontab` / `rc.local` 之类的自启动配置
（参考项目 `lk_Ros2grinder/robot-controller/deploy/robot-controller.service` 有，
但那是旧架构的参考实现，不属于 `robot_stack`）。`tech.md` 第 14 节写的"自启动：
systemd 服务调用 `system.sh`"只是**设计意图**，没有落地成文件。

实际现状：
- `scripts/robot.sh start`／`ros2 launch rs_bringup system.launch.py ...` 都要手动跑；
- 断电重启后机器人不会自己恢复到巡检/导航状态，需要人上去敲命令。

这对"交付阶段要和 App 调试"没有直接影响（App 对接可以手动起栈），但正式交付前
必须补一个开机自启动单元，否则现场人员每次断电都要用命令行启动，不符合产品形态。
**建议**：基于 `lk_Ros2grinder` 的 `robot-controller.service` 样式，为
`scripts/robot.sh start` 做一个 systemd unit（`After=network.target`，
`Restart=on-failure`，`OOMPolicy=continue` ——原因见下一节），本次先不动，列入
交付前检查清单，需要再做可以单独起一个任务。

## 二、定位和建图会冲突吗？

**会，而且是设计上的"互斥"而不是"冲突"：两者不会同时跑，但也没有互斥锁，全靠人记住。**

- `mapping.launch.py` 只拉起 `lio_nodes(mapping=True)`：Livox 驱动 + FAST-LIO +
  `lio_bridge --mapping:=true`。`lio_bridge` 在建图模式下自己发 `map -> odom`
  （单位阵）、`/map`、`/global_map_cloud`，根本不会启动 `relocalization` 节点。
- `navigation.launch.py` 拉起 `lio_nodes(mapping=False)` + `relocalization`
  （定位）+ `map_server`（读取已存地图）+ Nav2。
- 两个 launch 文件**在代码层面没有互斥检查**：如果一个人手滑在同一台机器上同时
  `ros2 launch rs_bringup mapping.launch.py` 和
  `ros2 launch rs_bringup navigation.launch.py`，会出现：
  - 两份 `livox_ros_driver2_node` / `laser_mapping`（FAST-LIO）争用同一个雷达 UDP
    端口和同一片 `/livox/lidar`，必然有一个绑定失败或者数据错乱；
  - 两份 `lio_bridge` 同时发 `odom -> base_footprint` 的 TF，TF 树会打架，
    `tf2` 会不断报 "TF_REPEATED_DATA" 或两个 publisher 互相覆盖。
- `scripts/robot.sh` 的模块化脚本（`tf chassis lidar lio lio_map loc nav safety app`）
  同理：`lio` 和 `lio_map` 都会启动 FAST-LIO，`loc` 模块又会再跑一次定位用的
  `lio_bridge`（通过 `lio` 模块）+ `relocalization`，如果用户同时
  `robot.sh start` 和 `robot.sh mapping`，会撞上同样的端口/TF 冲突。

**结论**：当前没有"建图模式"和"导航模式"互斥的保护代码，完全依赖操作流程
（"建图完 `/save_map` 之后手动 stop，再切到 navigation"）。这是现场最容易
踩的坑之一，比接口联调更紧急，建议补一个轻量互斥检查（例如 `robot.sh` 增加
"检测到 lio/lio_map 已在跑就拒绝新的 start"），但这属于另一项改动，这次先
记录清楚、不在这轮里动 `robot.sh` 的互斥逻辑，等 App 侧确认"建图/定位/导航"
三个状态谁来触发切换（这正是接口清单里 `/api/v1/slam/start`、
`/api/v1/slam/map/select` 等要解决的事）后再一起做，避免两头改出不一致。

## 三、安全层开着会不会跟"调参阶段"的假设冲突？

现在看到的默认值：`enable_safety:=false`、`enable_collision_monitor:=false`，
`coverage.yaml` 的 `cmd_topic` 直接发 `cmd_vel_out`（跳过安全层直连底盘）。
这是 2026-11-29 架构调整时为了"先调通控制器参数"临时关闭的，`tech.md` 第 8 节
专门写了"上车清扫前必须检查清单"——但那份清单要求同时改 3 处
（`enable_safety`、`enable_collision_monitor`、`coverage.yaml` 的 `cmd_topic`），
分散在 `system.sh` / `system.launch.py` / `robot.env` / `coverage.yaml` 四个文件里，
非常容易漏改一处导致"自以为开了安全层，实际上控制器还在绕过它"。

这次按你的要求（第 5 项）把 `enable_safety` 的**默认值**改成 `true`，
`enable_collision_monitor` 继续保持 `false`（避障后面单独调试）。改完之后：
- 急停 / 看门狗 / 硬限速会默认生效；
- 碰撞监测（点云避障）依然不开，所以靠近障碍物不会自动减速/停车，这点需要和
  App 侧明确告知"当前阶段没有避障，操作员要自己注意安全"；
- `coverage.yaml` 的 `cmd_topic` 同步改回 `cmd_vel_smoothed`，让清扫指令重新
  走 `collision_monitor(旁路)→定位门控→twist_mux→safety_guard` 的完整链路
  （`collision_monitor` 本身仍关闭，走的是 `twist_relay` 旁路，不做点云避障，
  但急停/限速/定位门控三件事都会生效）。

## 四、仿真环境怎么接入 App 调试，会不会跟真实部署的假设冲突？

`tech.md` v0.4 版本说明写的是"仿真模块已移除，专注实车部署"，但代码里
`src/rs_simulation` 整个包还在，`sim.launch.py` / `sim_mapping.launch.py` /
`system.launch.py` 的 `mode:=sim` 分支都完整保留——**文档滞后于代码，不代表
仿真真的被删了**。这次按你的要求把仿真重新利用起来，用于和 App 的接口联调，
不用去厂房对接真实硬件。

已知现象：仿真里跑真实 FAST-LIO + KISS-Matcher 重定位经常失败。看了
`rs_simulation/rs_simulation/sim_lio.py` 和 `sim.launch.py`，大概率原因：
- Gazebo Fortress 的 GPU lidar 点云稠密度、噪声特性跟 Livox Mid-360 真实点云
  差异很大，KISS-Matcher 用于全局初始化的特征点匹配（FPFH + ROBIN）在仿真点云
  上收敛性本来就差；
- `sim_lio.py` 当前是"用 Gazebo 里程计伪造 FAST-LIO 输出"（见其 `on_odom`/
  `on_cloud`，故意叠加了 `yaw_drift_per_m`/`pos_drift_per_m` 漂移模拟真实 LIO
  误差），这套漂移是为了测试 relocalization 的纠偏能力设计的，不是为了接口
  联调——对接 App 时这种漂移反而会拖慢定位、偶尔直接判定重定位失败，没必要。

既然这轮的目标是"把 App 接口跑通"而不是"验证定位算法鲁棒性"，用仿真器真值
直接当作 `/global_pose` 是对的选择，详见下面的实现（新增
`rs_simulation/ground_truth_localizer.py`，可选替换掉
FAST-LIO→lio_bridge→relocalization 整条链路）。等接口联调完、真要测试定位
算法本身的鲁棒性时，再切回真实链路配合 `sim_lio.py` 的漂移模拟。

## 五、小结：这轮改动的范围边界

本次改动只覆盖：
1. 新增 `rs_app_bridge` 包，补齐接口联调清单里"非业务系统"的部分；
2. 新增定位置信度字段（`LocalizationStatus.msg`），默认 100% 的说法改成按
   点云匹配质量换算、钳制在 90~100%；
3. 新增仿真直通真值定位模式，方便和 App 在仿真环境里把接口跑通；
4. `enable_safety` 默认值改为 `true`（避障 `enable_collision_monitor` 继续
   保持 `false`，后面再调）。

不在本次改动范围内（已记录在案，需要后续单独排期）：
- 开机自启动 systemd 单元；
- 建图/导航模式互斥保护（等 App 侧确认模式切换的触发方式后一起做）；
- 避障（`enable_collision_monitor`）的点云延迟根因排查。

## 七、2026-12-01 后续更新（登录 / 地图库 / 进程管理）

- **互斥保护**：第二节指出的"建图与导航无互斥"，通过 App 接口启停时已加检查
  （`routes/system.py`，409）；直接命令行起停仍无保护。
- **谁来起其它节点**：`robot.sh` 的 `app` 拆成 `app` 与 `bridge`；开机只需要起 `bridge`，
  其余由 App 调 `/api/v1/system/start` 拉起。这也让"开机自启动"的范围缩到一个服务——
  systemd 单元只需要 `robot.sh start bridge`，单元已写在 `deploy/robot-stack-bridge.service`，未在真机验证。
- 其余缺口（systemd 单元、避障）状态不变。

## 六、接口桥接（`rs_app_bridge`）接入位置

新增的 `rs_app_bridge` 包跟着 `app` 模块一起启动（`robot.sh`/`system.sh`/
`system.launch.py` 里都在 `mission_manager`、`coverage_node` 之后紧跟着拉起），
不需要单独的启动顺序考虑——它只是订阅/调用已经跑起来的话题和服务，不产生新的
启动期依赖。具体哪些接口清单条目被接上、哪些明确不支持，见
`src/rs_app_bridge/README.md` 的对照表，不在本文件重复。
