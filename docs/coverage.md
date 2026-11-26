# 洗地全覆盖清扫（rs_coverage）

## 流程
1. 启动后 coverage 节点读取 `/map` 与 `/global_pose`，自动规划，RViz 立即显示：
   | 颜色 | 含义 |
   |---|---|
   | 蓝色实线 | 清扫行 |
   | 红色实线 | 行末横移（直角转弯：停 → 转 90° → 直行一个行距 → 转 90°） |
   | 黄色圆点 | 原地旋转点 |
   | 橙色虚线 | 平滑转移（区域之间、起点到首行；不要求直角） |
   | 紫色实线 | 执行中遇到障碍时的实际绕障路线（`/coverage/avoidance_path`） |
   | 绿色粗线 | 已完成部分 |
   | 绿球 START / 红块 END | 离机器人最近的角落 / 最远的角落 |
2. RViz 里会出现一个白色矩形框（以机器人为中心，默认 6×6 m），工具栏选 **Interact** 后：
   - 拖 4 个角点调整大小，拖中心圆平移
   - 绿色角点 = 清扫起点（默认离机器人最近的角），点 **⇄ 切换起点** 换角
   - 点 **✔ 规划区域** → 框变青色并显示路线；再点 **▶ 开始清扫**
   ```bash
   ros2 service call /coverage/confirm_region std_srvs/srv/Trigger
   ros2 topic pub --once /coverage/start std_msgs/msg/Empty
   暂停 / 停止 / 重新规划：按钮，或 `/coverage/pause` `/coverage/stop` `/coverage/replan`。
3. 未点击开始前机器人不会动（goal_hold 锁住导航速度）。

## 算法
- 可行域：地图腐蚀两次——行驶区（`drive_clearance`）、原地旋转区（`turn_clearance`），只保留与机器人连通的区域。
- 方向：`sweep_angle` 指定，或自动在 0~180° 搜索使行段数（转弯数）最少的方向。
- Boustrophedon 单元分解：扫描线遇到障碍导致区间分裂/合并处切分单元。
- 行距自适应：每个单元行数 = ⌈宽度 / 最大行距⌉ + 1，均分，首末行贴边，行距 ≤ `clean_width·(1-overlap)`。
- 行末直角转弯：转弯点必须在旋转区内，否则该处改为平滑转移。
- 顺序：从 START 角开始，贪心选择入口最近的下一单元，离 END 最近的单元放最后。
- 执行：直线段用 Nav2 `FollowPath`（RPP 严格跟踪，`precise_goal_checker` 精确停在行端），旋转用 `Spin`。
- 避障：清扫行被挡 → `ComputePathToPose` 规划到障碍后方行上空闲点（平滑绕行，显示为紫线）→ 原地对正 → 继续本行剩余部分。动态障碍由 collision_monitor 先停车，持续阻塞再触发绕行。

## 参数（`src/rs_coverage/config/coverage.yaml`，可在线修改）
```bash
ros2 param set /coverage clean_width 0.6
ros2 param set /coverage overlap 0.15
ros2 param set /coverage sweep_angle 0.0       # 固定沿 x 方向；nan = 自动
```
空闲时修改后自动重新规划并刷新 RViz。也可在启动时传 `sweep_angle:=90 clean_width:=0.5`。

## 离线预览
```bash
ros2 run rs_coverage plan_preview maps/factory/factory.yaml --robot -2 -7 --width 0.5 -o /tmp/cov.png
```

## 调速
```bash
ros2 launch rs_bringup system.launch.py ... speed:=slow          # slow 0.20 / normal 0.35 / fast 0.50 m/s，或 speed:=0.3
ros2 topic pub --once /speed_level std_msgs/msg/String "{data: fast}"
ros2 topic pub --once /speed_limit std_msgs/msg/Float32 "{data: 0.25}"
ros2 param set /speed_manager max_angular 0.5
ros2 topic echo /speed/current --qos-durability transient_local
```
一次修改同时下发到 RPP、velocity_smoother、Nav2 speed_limit、原地旋转速度、safety_guard 硬限速，运行中立即生效。
