# rs_app_bridge —— App 接口服务（登录 / 地图库 / 进程管理 / 机器人控制）

部署新机器人后，FastAPI（rs_app_bridge）会**自动创建管理员账户 `admin / admin123`**，无需手工初始化。

## 背景说明

账户存在 SQLite 数据库里（`~/.rs_app_bridge/users.db`，可用环境变量 `RS_APP_BRIDGE_DB` 改路径）。系统**首次启动且没有任何管理员时，自动创建默认管理员 admin / admin123**，可直接登录。出于安全考虑，正式交付前请尽快改密。旧版本遗留的 `admin / admin` 会在下次启动时自动升级为 `admin123`；若管理员已自行改过密码，则不会被覆盖。

## 步骤

**1. 编译（如果还没编译过）**

```bash
cd ~/robot_stack
colcon build --packages-select rs_app_bridge
source install/setup.zsh   # 注意 shell 是 zsh，用 setup.zsh；bash 则是 setup.bash
```

**2. 启动服务（触发自动建管理员）**

按项目正常方式启动（如 `scripts/robot.sh`）。启动后如果库里没有管理员，会自动创建 `admin / admin123`；直接登录即可，无需再手工改密。

**3. 正式交付前修改默认密码**

```bash
ros2 run rs_app_bridge user_admin passwd admin <你的新密码>
```

**4. 验证**

```bash
# 查看账户列表，确认 admin 存在且 role=1（管理员）
ros2 run rs_app_bridge user_admin list

# 登录接口验证（密码会被自动做一次 MD5，直接传明文即可）
curl -s -X POST http://127.0.0.1:<端口>/auth/login \
  -H 'Content-Type: application/json' \
  -d '{"username":"admin","password":"admin123"}'
```

## 补充

- 如需添加其他账号，命令行直接建：
  ```bash
  ros2 run rs_app_bridge user_admin add <用户名> <密码> --role 1 --nickname 管理员
  ```
- 密码存储是 PBKDF2-SHA256 加盐，命令行传明文即可，不需要自己算 MD5。
- 其他常用命令：`user_admin list` / `role <用户名> 1` / `del <用户名>`（不允许删除最后一个管理员）。


FastAPI（HTTP + WebSocket）+ rclpy，常驻进程，通过 `robot.sh` 启动时默认监听 `192.168.1.219:8000`。
App 只需要连这一个服务：登录 → 看地图 → 一键拉起建图/导航 → 控制作业。

## 一、从连上到跑起来（操作流程）

systemd 开机执行 `scripts/robot.sh system`，统一启动基础 ROS 模块、`coverage_node` 和 App Bridge。登录仅负责认证。建图或导航算法由 App 的对应操作启动：

```bash
scripts/robot.sh system
```

`robot.sh system` 在 x86/x86_64 上启动或复用 Gazebo 仿真，ARM 上启动实车驱动。Gazebo 默认 headless，可通过 `RS_GAZEBO_HEADLESS=false` 显示窗口；App 登录只做认证。

之后 **App 端按这个顺序调接口**：

| 步骤 | 接口 | 说明 |
|---|---|---|
| 1 登录 | `POST /api/v1/auth/login` `{username,password}` | 默认账号 `admin/admin123`，首次登录后改密 |
| 2 看地图 | `GET /api/v1/slam/maps` | 地图列表 + 当前选中 |
| 3a 建图 | `POST /api/v1/slam/start`（清空上一轮点云、停旧图定位）→ 遥控走一圈（`/move`）→ `POST /api/v1/slam/stop?save=true` 保存并切回导航；`POST /api/v1/slam/cancel` 丢弃 | 新图自动出现在列表里并被选中 |
| 3b 导航 | `GET /api/v1/slam/map/select?name=<图>` → `POST /api/v1/system/start` `{"mode":"navigation"}` | 拉起 tf/chassis/lio/loc/safety/nav/app；lidar 先手动 `scripts/robot.sh start lidar` |
| 4 等就绪 | `GET /api/v1/status` 看 `localization.state=="TRACKING"`、`confidence` | 没就绪前下发作业会被拒 |
| 5 必要时给初始位姿 | `POST /api/v1/slam/origin` `{x,y,theta}` | 对应 `/initialpose` |
| 6 作业 | `POST /api/v1/region/selected` `{frame_id:"map",points:[[x1,y1],[x2,y2],[x3,y3],[x4,y4]]}` → `/region/start` / `/stop` / `/abort`；或 `/nav/goal` | App 四点矩形框选送给 `coverage_node` 规划 |
| 7 实时状态 | `WS /ws`（5 Hz） | 位姿/定位/清扫/任务/底盘/安全 |
| 8 停止 | `POST /api/v1/system/stop` `{}` 或 `{"modules":[]}` | 响应发出后停止全部受管模块，包含 App Bridge |

要点：
- **建图与导航互斥**：一边在跑时启动另一边会返回 409，先 `system/stop`。
- 换地图：先 `map/select`，再 `system/stop` + `system/start`，已运行的栈不会热切换。
- `/api/v1/status` 提供 `localization_ready` 和 `localization_message`。导航目标、区域规划和作业起步会在定位未进入 `TRACKING` 或位姿过期时返回定位未就绪。
- `/region/start` 可选 `{seg_from, seg_to, timeout}`：段范围先写 `/job_seg_range` 再由 `coverage/start` 一次性消费；本栈没有作业超时参数，`timeout` 只回显不生效。
- **开始作业 = 启磨盘 → 预热 → 移动**（`job_control.py` 编排）：`/region/start` 自动读取设定的磨盘转速（`/vfd/speed` 的 target_rpm）和直行/转向速度（`/working/params`），先下发转速并开磨盘，延时 `disc_start_delay`（默认 5s）后再触发 `coverage/start` 让车移动；回包 data 带回本次采用的 `disc_rpm/work_speed/turn_speed/preheat_delay_s`。预热延时期间点 `/region/stop`、`/region/abort` 会作废那次挂起的移动并**立刻停磨盘**（磨盘停了车绝不会在 5s 后自己动起来）；从 PAUSED 恢复会重新走「启磨盘 + 预热」。
- **控制参数实时修改 + 记录**：磨盘转速 `POST /vfd/speed`、直行/转向速度 `POST /working/params`、预热延时 `POST /working/params` 的 `disc_start_delay`（0~60s，0=不延时），三者都即时生效；每次修改的入参与返回值由 `api_log` 请求日志写入 `bridge.log`（见 `api_log.py`）。
- 作业状态：`/job_state`、`/coverage/state` 是 latched 且只在跳变时发布，WS/HTTP 均按缓存读（不做 5s 过期），否则 App 会在作业跑起来后误判「没有进行中的作业」而无法点「结束」。
- 定位模块启动后异步收敛，`system/start` 不等待 180 秒。用 `/api/v1/status` 观察状态，并从 `/api/v1/system/log?module=loc` 查看定位日志。
- `system/stop` 不带模块会在返回确认后关闭全部受管模块与 App Bridge。需要恢复服务时由 systemd 或 `robot.sh system` 启动。
- `/api/v1/move` 收到非零速度后会锁存并按 20 Hz 续发 `cmd_vel_joy`，直到 `/api/v1/stop` 或 1 s 无新指令自动停车；WS 的 `move`/`stop` 走同一套锁存。这样 HTTP 帧间隔偶尔超过安全层 0.25 s 看门狗也不会被清零造成顿挫。
- WS 状态帧的 `grinder.full_path_pts` 取自 `coverage_node` 的 `/coverage/path`（规划结果，最多 2000 点，清区/未规划时为 `[]`）；`grinder.region_polygon` 取自 `/region/selected` 最近一次成功提交的框选顶点，`/region/selected`（DELETE）清区后为 `[]`。两者只反映当前栈真实状态，不是占位数据。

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
| `DELETE /slam/map?name=` | 删除；当前选中的地图被运行中的栈占用时，若还有别的地图会自动切到最新一张再删（运行中栈需重启才用上新地图）；只有这一张图时才 409 |
| `POST /slam/map/generate-all-thumbnails` | 校验所有栅格可读 |
| `POST /slam/map/erase` | 手动改图：`{name, shapes, paint_rects, erase_unknown}`，世界坐标；擦除障碍/补障写回 PGM，自动备份，清栅格缓存；建图/导航中拒绝 |
| `GET|POST|PUT|DELETE /map/areas` | 分区数据（`<map_dir>/map_areas.json`，车机热重载） |
| `auto-gen` `add-start-end` `boundary`、`/map/landmarks` | **501 未实现**：robot_stack 没有这层数据 |

### 进程管理（`routes/system.py`，包装 `scripts/robot.sh`）
`GET /system/status`、`POST /system/start|stop|restart`、`GET /system/log?module=&lines=`。
`start` 参数：`{"mode":"navigation"|"mapping"}` 或 `{"modules":[...]}`。

### 建图（`routes/mapping.py`）
`POST /slam/start`、`POST /slam/stop[?save=true]`、`POST /slam/cancel`、`POST /slam/save`（`/save_map`）。

建图是**一次会话**，不是常驻状态（lio 一直 `mapping:=true`，但它的点云、八叉树和轨迹都在进程内存里）：

- `slam/start`：停 `loc`/`nav`（否则 relocalization 的 PCD、map_server 的 YAML、Nav2 的静态图都是旧的，
  而且 lio 会让出 `/map`，App 看到的"实时图"其实是旧图）→ 重启 `lio` 清零点云 → 写会话标记
  `$RS_LOG_ROOT/mapping.session`。重复请求是幂等的。
- `slam/stop?save=true`：`/save_map` 导出 → 选中新图 → 重启 lio 让出 `/map`、`loc` 加载新图、恢复 `nav`。
- `slam/stop` / `slam/cancel`：丢弃本次点云，按上面同样的路径切回导航（`loc` 还是加载地图库里原来那张图）。
- `slam/status`、`GET /mode`、ws 的 `slam.is_mapping` 都以会话标记为准；`/save_map` 在导航时也在线，
  不能拿它判断"在建图"。

Android 收到 WebSocket 的 `map_diff.full=true` 后，通过 `GET /slam/map` 拉取最新栅格。
实时和导航栅格按从北到南的行序返回 Base64，空闲为 0，占用为 1–100，未知为 255。
保存接口启动后台导出，客户端轮询 `GET /slam/save/status` 获取进度和地图名（`warning` 字段表示
"地图已保存但切回导航失败"这类部分成功）。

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
