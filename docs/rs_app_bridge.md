# rs_app_bridge —— App 接口服务（登录 / 地图库 / 进程管理 / 机器人控制）

FastAPI（HTTP + WebSocket）+ rclpy，常驻进程，通过 `robot.sh` 启动时默认监听 `192.168.90.1:8000`。
App 只需要连这一个服务：登录 → 看地图 → 一键拉起建图/导航 → 控制作业。

## 一、从连上到跑起来（操作流程）

systemd 开机执行 `scripts/robot.sh system`，一次启动基础模块、`mission_manager`、`coverage_node` 和 App Bridge。登录请求只校验账号并返回 token，不启动 ROS 进程。建图或导航算法由 App 的对应操作启动：

```bash
scripts/robot.sh system
```

`robot.sh system` 根据 `uname -m` 识别运行平台。x86/x86_64 会启动仿真机器人描述与 Gazebo，或复用已运行的 Gazebo，并使用仿真 FAST-LIO 配置和仿真时钟；ARM 启动实车 TF、Livox 驱动和配置的底盘后端。仿真默认 headless，可用 `RS_GAZEBO_HEADLESS=false` 开启 Gazebo 窗口。可用 `RS_SIMULATION=true|false` 覆盖平台识别。

之后 **App 端按这个顺序调接口**：

| 步骤 | 接口 | 说明 |
|---|---|---|
| 1 登录 | `POST /api/v1/auth/login` `{username,password}` | 默认账号 `admin/admin123`，首次登录后改密 |
| 2 看地图 | `GET /api/v1/slam/maps` | 地图列表 + 当前选中 |
| 3a 建图 | `POST /api/v1/slam/start`（受理即返回，轮询 `/slam/status` 到 `state=mapping`） → 遥控走一圈（`/move`） → `POST /api/v1/slam/save` → `POST /api/v1/slam/stop` | 建完新图自动出现在列表里 |
| 3b 导航 | `GET /api/v1/slam/map/select?name=<图>` → `POST /api/v1/system/start` `{"mode":"navigation"}` | 拉起 tf/chassis/lidar/lio/loc/safety/nav/app |
| 4 等就绪 | `GET /api/v1/status` 看 `localization.state=="TRACKING"`、`confidence` | 没就绪前下发作业会被拒 |
| 5 必要时给初始位姿 | `POST /api/v1/slam/origin` `{x,y,theta}` | 对应 `/initialpose` |
| 6 作业 | `POST /api/v1/region/selected` `{frame_id:"map",points:[[x1,y1],[x2,y2],[x3,y3],[x4,y4]]}` → `/region/start` / `/stop` / `/abort`；或 `/nav/goal` | App 矩形框选发布给 `coverage_node` 规划 |
| 7 实时状态 | `WS /ws`（5 Hz） | 位姿/定位/清扫/任务/底盘/安全 |
| 8 停止 | `POST /api/v1/system/stop` `{}` 或 `{"modules":[]}` | 响应发出后停止全部受管模块，包含 App Bridge |

要点：
- **建图与导航互斥**：一边在跑时启动另一边会返回 409，先 `system/stop`。
- 换地图：先 `map/select`，再 `system/stop` + `system/start`，已运行的栈不会热切换。
- `/api/v1/status` 提供 `localization_ready` 和 `localization_message`。导航目标、区域规划和作业起步会在定位未进入 `TRACKING` 或位姿过期时返回定位未就绪。
- **开始作业 = 启磨盘 → 预热 → 移动**（`job_control.py` 编排）：`/region/start` 自动读取设定的磨盘转速（`/vfd/speed`）和直行/转向速度（`/working/params`），先开磨盘，延时 `disc_start_delay`（默认 8s）后再触发 `coverage/start`；`/region/stop`、`/region/abort` 立刻停磨盘并作废预热期内挂起的移动，PAUSED 恢复重新走启磨盘+预热。预热延时可通过 `/working/params` 的 `disc_start_delay` 实时修改（0~60s）。
- **控制参数实时修改 + 记录**：磨盘转速 `/vfd/speed`、直行/转向速度与预热延时 `/working/params`，即时生效，每次修改由 `api_log` 请求日志写入 `bridge.log`。
- 建图启动已改为异步受理：`/slam/start` 立即返回 `state=starting`，真正的停 loc/nav、重启 lio 在后台进行；App 必须轮询 `/slam/status` 到 `state=mapping` 再下发遥控/作业。`starting/saving/returning` 期间看门狗和作业入口都会被状态机挡住。
- 定位模块启动后异步收敛，`system/start` 不等待定位 180 秒。用 `/api/v1/status` 观察状态，并从 `/api/v1/system/log?module=loc` 查看定位日志。
- `system/stop` 不带模块会在返回确认后关闭全部受管模块与 App Bridge。需要恢复服务时由 systemd 或 `robot.sh system` 启动。

## 二、接口一览

### 登录（`routes/auth.py`）
`POST /auth/login`、`GET /auth/me`、`PUT /auth/password`、`POST /auth/logout`。账号增删改用命令行：`ros2 run rs_app_bridge user_admin --help`。
账户库 SQLite：`RS_APP_BRIDGE_DB`，默认 `~/.rs_app_bridge/users.db`。
**注意：个人账号接口使用登录返回的 Bearer token，ROS 控制接口尚未接入 token 校验**（见"已知限制"）。

### 地图库（`routes/maps.py`，读 `$WS/maps/<name>/<name>.{pcd,pgm,yaml}`）
| 接口 | 说明 |
|---|---|
| `GET /slam/maps` | 列表（名称/大小/时间/是否可导航/是否选中） |
| `GET /slam/map/detail?name=` | 分辨率、原点 |
| `GET /slam/map/thumbnail?name=` | 栅格缩略图 PNG |
| `GET /slam/map/nav?name=` | Android 占据栅格 JSON |
| `GET /slam/map/pointcloud?name=` | 下载 PCD |
| `GET|POST /slam/map/select` | 选择地图（GET 兼容接口清单） |
| `PUT /slam/map/rename` `{name,new_name}` | 改名（同步目录/文件/yaml） |
| `DELETE /slam/map?name=` | 删除；正被运行中的栈使用时 409 |
| `POST /slam/map/generate-all-thumbnails` | 校验所有栅格可读 |
| `auto-gen` `add-start-end` `erase` `boundary`、`/map/landmarks` `/map/areas` | **501 未实现**：robot_stack 没有这层数据 |

### 进程管理（`routes/system.py`，包装 `scripts/robot.sh`）
`GET /system/status`、`POST /system/start|stop|restart`、`GET /system/log?module=&lines=`。
`start` 参数：`{"mode":"navigation"|"mapping"}` 或 `{"modules":[...]}`。

### 建图（`routes/mapping.py`）
`POST /slam/start`（= 启动 mapping 模式）、`POST /slam/stop[?save=true]`、`POST /slam/save`（`/save_map`）。
Android 收到 WebSocket 的 `map_diff.full=true` 后，通过 `GET /slam/map` 拉取最新栅格。
实时和导航栅格按从北到南的行序返回 Base64，空闲为 0，占用为 1–100，未知为 255。
保存接口启动后台导出，客户端轮询 `GET /slam/save/status` 获取进度和地图名。

### 定位 / 导航 / 作业 / 底盘 / 状态
与上一版一致，详见各 route 文件头注释：
`slam/origin`、`slam/origin/auto`、`slam/tf_pose`、`nav/*`、`region/*`、`move`、`stop`、
`motor/reset`、`vfd/*`、`aux/*`、`robot/lidar-offset-calib/*`、`status`、`mode`、`ws`。
不支持项（运行时切图以外）：`region/obstacle-mode`、`region/servo-mode`、`path/variants`、
`vfd/freq`、`lift/*`、`aux` 的 water/fan。

## 三、环境变量

| 变量 | 默认 | 用途 |
|---|---|---|
| `WS` | 源码树仓库根，否则 `~/robot_stack` | 仓库根；地图与 robot.sh 的推断基准 |
| `RS_MAPS_DIR` | `$WS/maps` | 地图库；**必须与 robot.sh 建图输出同目录** |
| `RS_ROBOT_SH` | `$WS/scripts/robot.sh` | 进程管理调用的脚本 |
| `RS_LOG_ROOT` | `~/robot_logs` | `/system/log` 读取目录 |
| `RS_APP_BRIDGE_DB` | `~/.rs_app_bridge/users.db` | 账户库 |

`robot.sh system` 已自动带上 `WS`/`RS_MAPS_DIR`/`RS_ROBOT_SH`/`RS_LOG_ROOT`。
若用 `colcon build` 不带 `--symlink-install` 后手动 `ros2 run`，包在 `install/` 里，推不出仓库根，
**务必手动设置 `WS`**，否则会出现"列表为空"。

## 四、排障

| 现象 | 原因 / 处理 |
|---|---|
| 登录后地图列表为空 | `RS_MAPS_DIR` 与建图输出目录不一致；看 `GET /slam/maps` 返回的 `maps_dir` |
| 列表接口 404 | 跑的是旧版本包（没有 `maps.py`），重新 `colcon build --packages-select rs_app_bridge` |
| `system/start` 报找不到 robot.sh | 设 `RS_ROBOT_SH` |
| `system/start` 报"还没选择地图" | 先 `slam/map/select` |
| 导航起来但一直没定位 | `GET /system/log?module=loc`；必要时 `slam/origin` 给初始位姿 |
| 409 建图与导航互斥 | 先 `POST /system/stop` |

## 五、已知限制
- ROS 控制和地图接口目前可直接调用。账号会话用于个人信息、改密和退出。
- WebSocket 是 5 Hz 轮询缓存值。
- 单进程单 rclpy 节点，无高可用。
- 进程管理依赖 `robot.sh` 与其 `robot.env` 配置（PCD/PLATFORM/CHASSIS 等）。
- 依赖由 `scripts/setup_deps.sh` 安装，包括 FastAPI、Uvicorn、Pillow 和 PyYAML。
- 自动化测试覆盖 OpenAPI 中的 HTTP 操作和 WebSocket 地图通知。Gazebo 用于验证实时栅格和落盘导出。
