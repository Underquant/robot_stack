# Android 车机与 robot_stack 联调

Android 沿用 `Config.kt` 和 `RetrofitService.kt` 定义的 HTTP 路径，以及 `/ws` 状态协议。车机 FastAPI 直接管理 `robot_stack` 的 ROS 2 会话。应用启动入口已撤下旧车机的 Action Server、Lightning 和路径跟随进程，Android 的建图、定位和点选导航已转到 `robot_stack`。原 `sbRosPackage` 源码留作接口比对，外层 `COLCON_IGNORE` 将车机源码排除在主工作区构建之外。车机启动及状态推送使用本地 HTTP 和 WebSocket。

## 本地运行

从仓库根目录进入 Bash。准备工作区依赖并构建一次。已有正常构建产物时，从加载环境开始。 [环境准备](getting_started.md)

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to rs_bringup rs_simulation \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

安装本地验证依赖。测试入口会直接加载仓库中展开的 `subei-sbkit`，临时目录隔离地图、数据库和日志。

```bash
python3 -m pip install --user 'fastapi==0.162.0' 'uvicorn==0.54.0' httpx websockets
python3 src/lk_Ros2grinder/robot-controller/tools/smoke_stack_app.py
```

自动测试用 FastAPI 的 HTTP/WS 测试客户端发送 Android 使用的请求，底层运行真实的 Gazebo、FAST-LIO、重定位和 Nav2。测试覆盖 WS 首帧状态、开始建图、读取栅格、结束并保存、切换地图、两次发送定位提示、Nav2 受理与取消及不保存结束建图。导航航向使用测试专用的 `0` 弧度。局部匹配按测试专用的弱位姿提示执行。

手动联调时，在一个终端运行：

```bash
python3 src/lk_Ros2grinder/robot-controller/tools/local_stack_app.py \
  --test-pose-hint --test-nav-yaw 0
```

另一个终端发送 Android 同款请求：

```bash
curl -sS -X POST http://127.0.0.1:8765/api/v1/slam/start
curl -sS http://127.0.0.1:8765/api/v1/slam/status
curl -sS http://127.0.0.1:8765/api/v1/slam/map
curl -sS -X POST 'http://127.0.0.1:8765/api/v1/slam/stop?save=true'
curl -sS http://127.0.0.1:8765/api/v1/slam/save/status
```

等 `server_online=true` 再读图或保存。保存是后台任务，轮询到 `data.saved=true` 时可在地图列表取到 `map_name`。测试 HTTP 服务监听 `127.0.0.1:8765`，本地 ROS Domain 默认是 79。测试中间件使用临时数据目录，并覆盖登录依赖以模拟已登录的 App。真实车机的常规入口仍是 `start.sh`，部署到独立路径时用 `ROBOT_STACK_WS` 指向已安装工作区。

定位和导航可这样单独验证：

```bash
curl -sS -X POST http://127.0.0.1:8765/api/v1/slam/origin/auto \
  -H 'Content-Type: application/json' -d '{"map_name":"factory"}'
curl -sS -X POST http://127.0.0.1:8765/api/v1/slam/origin \
  -H 'Content-Type: application/json' \
  -d '{"map_name":"factory","x":-2,"y":-7,"theta":0}'
curl -sS -X POST http://127.0.0.1:8765/api/v1/nav/goal \
  -H 'Content-Type: application/json' -d '{"x":-1.1,"y":-7}'
curl -sS http://127.0.0.1:8765/api/v1/nav/status
curl -sS -X POST http://127.0.0.1:8765/api/v1/nav/cancel
```

`origin/auto` 运行原有的全局配准参数。在本机厂房仿真出生点 `(-2, -7)` 实测，KISS-Matcher 的匹配内点数多次低于 12，接口最终返回定位超时。使用同一位置的测试位姿提示后可以收敛。此处保留原算法参数。

## 需要确认的接口

| 功能 | Android 或原车机 | robot_stack | 当前处理 |
| --- | --- | --- | --- |
| 点选导航航向 | `/api/v1/nav/goal` 只传 `x/y` | `NavigateToPose` 要求目标四元数 | 只在 Gazebo 测试时显式传 `--test-nav-yaw`。实际 App 请求等待导航航向规则。 |
| 人工标原点 | `/origin` 旧服务用严格航向确认，App 还可传 `odom_x/odom_y` | `/initialpose` 提供配准初值，可能搜索附近航向 | 有里程计锚点的请求返回待确认。在仿真可用 `--test-pose-hint` 验证弱提示。 |
| 标原点扫描和位姿参考点 | `/wall_scan_display` 和旧 `base_link`／`/odom_base` | 可选 `/scan`，`/global_pose` 对应 `base_footprint` | 状态提供新全局位姿，扫描返回不可用。扫描投影、安装外参与里程计语义待确认。 |
| 定位置信度 | Lightning/NDT 置信度 | `/localization/ready` 和 `/localization/state` | 定位成功看 `ready=true`、`TRACKING` 和新鲜位姿。待确认 Android 置信度显示如何处理。 |
| 手动和硬件控制 | `/cmd_vel_manual`、旧版急停与升降、磨盘接口 | `/cmd_vel_joy`、`/chassis/state`、`/grinder/*` | 控制请求返回待确认，实车集成入口当前使用 `chassis_backend:=none`。需核对优先级、急停反馈和磨盘、升降协议。 |
| 地图兼容 | 旧 Lightning 点云资产和既有地图业务数据 | `map.pcd`、`map.yaml`、`map.pgm` | 新地图按车机布局落盘。同名覆盖、分块地图迁移及自动生成标点规则待确认。 |
| 覆盖与断点 | App 多边形选区、路径方案、段范围与跨重启续作 | RViz 矩形或 `/coverage/plan_from_pose`，暂停状态在内存 | 区域作业、作业参数和续作写接口返回待确认。 |
| 导航停障与停稳 | 旧执行器回传障碍方向、距离和停稳确认 | `NavigateToPose` 提供剩余距离和任务终态 | 仿真验收到 Nav2 受理和取消终态。停障展示及实车停稳反馈待确认。 |
