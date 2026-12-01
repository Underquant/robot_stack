# rs_app_bridge

App 接口联调桥接层：FastAPI（HTTP + WebSocket）+ rclpy，常驻进程，参考
`lk_Ros2grinder/robot-controller` 的实现方式（FastAPI 常驻 + 内部 ROS2 桥接节点），
但目标话题/服务/action 全部对接 robot_stack 自己的实现，不复用旧架构的
`sbRosPackage`/`0x1301~0x1509` cmd_id 协议。

## 范围边界

只实现《App接口联调清单(接口清单).csv》里"对接ROS"列标注"驱动ROS"的条目。
"无关ROS"（登录鉴权、任务库增删改查、统计报表、日志、WiFi、相机、变频器等）
的条目不在本包范围——那些是业务系统/云端平台的职责，robot_stack 本身不持有
用户、任务、日志这些业务数据。

## 对照表（节选，完整对照见各 route 文件头部注释）

| 接口清单条目 | 本包实现 | 说明 |
|---|---|---|
| `GET /api/v1/slam/status` | `routes/mapping.py` | 无专用建图状态话题，返回导航栈状态 |
| `POST /api/v1/slam/start`\|`stop` | `routes/mapping.py` | **不支持**：建图是独立 launch 进程，不是运行时指令 |
| `POST /api/v1/slam/save` | `routes/mapping.py` | 接 `/save_map` Trigger（真实可用） |
| `GET /api/v1/slam/map` | `routes/mapping.py` | **不支持**：OccupancyGrid 太大，不适合塞 REST |
| `GET /api/v1/slam/map/select` | `routes/localization.py` | **不支持**：地图是启动参数，不支持运行时切换 |
| `POST /api/v1/slam/origin` | `routes/localization.py` | 发 `/initialpose`，真实可用 |
| `POST /api/v1/slam/origin/auto` | `routes/localization.py` | 接 `/relocalization/correct`，语义不完全等价，见注释 |
| `GET /api/v1/slam/tf_pose` | `routes/status.py` | 用 `/global_pose` 代替旧话题 `/odom_base` |
| `GET /api/v1/slam/scan` | `routes/localization.py` | **不支持**：点云数据建议走专门通道，不走 REST |
| `GET /api/v1/nav/status`\|`POST .../goal`\|`.../cancel` | `routes/navigation.py` | 接标准 Nav2 `NavigateToPose` action |
| `POST /api/v1/region/selected` | `routes/region.py` | 接 `coverage/plan_from_pose`，只支持矩形，不支持任意多边形 |
| `DELETE /api/v1/region/selected` | `routes/region.py` | 接 `coverage/clear_region` |
| `GET /api/v1/region/current` | `routes/region.py` | 读 `coverage/state` + `coverage/active` |
| `POST /api/v1/region/start`\|`stop`\|`abort` | `routes/region.py` | 接 `coverage/start`\|`pause`\|(`pause`+`clear_region`) |
| `POST /api/v1/region/obstacle-mode`\|`servo-mode` | `routes/region.py` | **不生效**：无对应运行时话题，仅记录 |
| `GET /api/v1/path/variants`\|`variant-info` | `routes/region.py` | **不支持**：路径是算法自动求解，没有预置方案列表 |
| `GET /api/v1/segment_progress` | `routes/region.py` | 无百分比进度，只有整体状态 |
| `GET /api/v1/status` | `routes/status.py` | 聚合定位/清扫/导航栈/底盘/安全状态 |
| `GET/POST /api/v1/mode` | `routes/status.py` | 只读（推断值），**不支持**写入 |
| `WS /ws` | `routes/ws.py` | 5Hz 推送位姿/定位/清扫/任务/底盘/安全快照 |
| `POST /api/v1/move`\|`/stop` | `routes/chassis.py` | 发 `/cmd_vel_joy`（twist_mux 优先级 100，走 safety_guard 保护，不绕过安全层） |
| `POST /api/v1/motor/reset` | `routes/chassis.py` | 接 `/grinder/reset`（grinder_remote.py 已有订阅，1=左 2=右） |
| `POST/GET /api/v1/vfd/cmd`\|`speed`\|`status` | `routes/chassis.py` | 接 `/grinder/disc_speed`\|`disc_switch`（真实话题名，和参考项目文档里的 `/vfd/*` 不同） |
| `POST /api/v1/vfd/freq` | `routes/chassis.py` | **不支持**：grinder_remote 只接受 RPM 指令，没有独立频率话题 |
| `POST/GET /api/v1/lift/status`\|`control` | `routes/chassis.py` | **不支持**：没有独立升降平台硬件；磨盘升降走 `aux/control` 的 `grind_lift` |
| `POST/GET /api/v1/aux/control`\|`status` | `routes/chassis.py` | 只接 `light`（`/grinder/light`）和 `grind_lift`（`/grinder/disc_lift`）；`water`/`fan` 无对应硬件 |
| `POST/GET /api/v1/robot/lidar-offset-calib/*` | `routes/calib.py` | 不是参考项目那套实时双步协议，是把 `tools/calib/calib_record.sh`（离线录包+求解，约 2 分钟）包成子进程管理+状态查询；求解结果是否写回 `mount.yaml` 需要人工用 `calib_solve.py --apply` 确认，不自动应用 |
| 地图文件管理（增删查改/缩略图/标记点/区域） | 未实现 | robot_stack 没有地图文件服务层（`maps_dir` 读写），需要先在 robot_stack 侧补一个地图文件管理节点才有可对接的 ROS 侧实现——这是本次仍未覆盖的唯一一组 |
| 业务系统（auth/tasks/config/statistics/log/system/camera/ros 管理） | 不在范围内 | 接口清单标注"无关ROS"，由云端平台负责 |

## 运行

```bash
colcon build --packages-select rs_app_bridge
source install/setup.bash
ros2 run rs_app_bridge app_bridge --host 0.0.0.0 --port 8080
```

依赖 `fastapi`、`uvicorn`（python3-fastapi/python3-uvicorn，`scripts/setup_deps.sh`
需要补充安装这两个 apt/pip 包，本次未改 `setup_deps.sh`，请在实际部署前确认）。

## 已知限制

- 单进程内一个 rclpy 节点常驻，没有做多副本/高可用；
- WebSocket 推送是轮询缓存值，不是按话题更新事件驱动，默认 5Hz，和 App 需要的
  刷新率如果不一致，调 `routes/ws.py` 的 `_PUSH_HZ`；
- 没有做鉴权（`get_current_user` 之类的用户态校验），和云端平台的业务系统集成
  时需要在前面套一层网关或者把鉴权中间件补上，本次不在范围内。


## 账户与登录

- 账号密码登录，不使用 token，其他接口不做登录校验。
- 首次启动自动创建默认管理员 **admin / admin**（只有库里没有管理员时才创建）。
- 账户库：SQLite，默认 `~/.rs_app_bridge/users.db`，可用环境变量 `RS_APP_BRIDGE_DB` 指定。
- 角色：1=管理员，2=操作员，3=只读（登录返回 role，由 App 自己决定界面权限）。
- 接口：
  - `POST /api/v1/auth/login` `{"username","password"}` → `{"status":"ok","data":{"user":{...}}}`，失败返回 401
  - `PUT /api/v1/auth/password` `{"username","old_password","new_password"}`
  - password 明文或 MD5 都可以。
- 加管理员（命令行，在机器人上执行）：

```bash
ros2 run rs_app_bridge user_admin add deg 密码 --role 1
ros2 run rs_app_bridge user_admin list
ros2 run rs_app_bridge user_admin passwd admin 新密码
ros2 run rs_app_bridge user_admin del deg
```
