# lkmqtt 代码结构与对接口消息说明

> 机器人端 MQTT + ROS2 桥接工程。负责与云端 EMQX 平台的 RRPC 指令收发、状态上报，
> 并把下行指令翻译成 ROS2 Action Goal（cmd_id 协议）或话题直发。
>
> 对齐参考工程：sb（subei-sbkit）的解析规范与 cmd_id 协议。

---

## 一、目录结构

```
lkmqtt/
├── setup.py                  # ament_python 包定义 + 统一节点入口（console_scripts: mqtt_receiver_node）
├── setup.cfg                 # setuptools 配置（develop/install script_dir）
├── package.xml               # ROS 包依赖（rclpy/std_msgs/geometry_msgs/nav_msgs/sensor_msgs/interface_package）
├── start.sh                  # 一键启动统一收发节点（订阅+发布一起启动）
├── build_interface.sh        # 编译本地 interface_package（Action 消息包，x86_64）
├── bridge.json               # ROS 双向桥接规则（ros_to_mqtt / mqtt_to_ros）
├── requirements.txt          # Python 依赖（paho-mqtt>=2.0）
├── interface_package/        # Action 消息包源码（CommonInterface.action）
├── resource/lkmqtt           # ament 资源标记
├── deploy/lkmqtt.service     # systemd 服务文件
├── docs/                     # 文档
└── src/                      # 业务源码（Python 包）
    ├── protocol.py           # ★ MQTT 主题模板 + 协议常量（单一事实来源）
    ├── ros_config.py         # ★ ROS2 对接参数：cmd_id 映射表 / Action Server 名 / 话题名
    ├── dispatcher.py         # ★ 下行指令解析 + 分发 + 回执组装
    ├── action_client.py      # ★ JSON-over-Action 客户端封装（ActionClientBase）
    ├── robot_actions.py      # ★ 指令 -> cmd_id -> Action Goal 发送器
    ├── topic_pub.py          # ★ 话题直发封装（TopicPublisher）
    ├── client.py             # MQTT 客户端封装（paho 连接/订阅/发布/重连）
    ├── receiver_node.py      # ★ 统一收发节点（订阅下行 + 回执 + 下发 ROS + Action + 状态上报 + 桥接）
    ├── ros_bridge.py         # ROS 话题类型注册表（TYPE_REGISTRY / RosBridge）
    ├── robot_state.py        # 机器人状态缓存
    ├── status_builder.py     # status 快照组装
    ├── pose_collector.py     # 位姿采集（/odom_base /tf）
    ├── log_upload.py         # HTTP 日志上报（读日志文件 -> POST 批量上报，不走 MQTT）
    ├── log_reader.py         # 本地日志文件读取（list/read/resolve）
    └── atomic_json.py        # 原子 JSON 读写（游标持久化）
```

标注 ★ 的 7 个文件是**核心链路**（协议定义 → 解析 → 下发），其余是状态采集与桥接辅助模块。

---

## 二、统一收发节点

| 入口命令 | 节点类 | 职责 |
|---|---|---|
| `ros2 run lkmqtt mqtt_receiver_node` | `receiver_node.py` | 订阅+发布一体：订阅下行指令 + dispatch 解析 + 回执 + 下发 ROS 话题 + Action（cmd_id）+ 周期 status 上报 + ROS 双向桥接 |

**一个节点同时启动订阅和发布**，无需分开跑两个进程：

```bash
./start.sh                              # 一键编译 + 启动统一节点
./start.sh --no-build                   # 跳过编译直接启动
./start.sh --stop                       # 停止
DEVICE_NO=900770477761100 ./start.sh    # 指定设备号
```

---

## 三、MQTT 对接口（protocol.py）

### 3.1 平台连接

| 项 | 默认值 | 环境变量 |
|---|---|---|
| Broker | `36.137.168.187:1883` | `MQTT_HOST` / `MQTT_PORT` |
| 用户名 | `ygd_hl_robot` | `MQTT_USERNAME` |
| 密码 | `hladming@ygd15963.` | `MQTT_PASSWORD` |
| 设备号 | `900770477761100` | `DEVICE_NO` |

### 3.2 下行主题（机器人订阅）

```
/sys/{deviceNo}/rrpc/request/{msgId}
```

下行消息格式（两种字段，二选一）：

```jsonc
// ① 协议指令（type 字段）
{ "type": "configRead", ... }

// ② 动作指令（action 字段 + 可选 cmd）
{ "action": "move", "linear_x": 0.5, "angular_z": 0.1 }
{ "action": "slam", "cmd": "start_mapping" }
```

### 3.3 上行主题（机器人发布）

| 主题 | 用途 |
|---|---|
| `/sys/{deviceNo}/rrpc/response/{msgId}` | 指令回执 + 主动推送 |
| `robot/{deviceNo}/status` | 状态快照 + 遥测 + 报警（约 0.5s 一拍）|
| `robot/{deviceNo}/online` | 上下线通知 |
| `robot/{deviceNo}/resp` | 指令回执（副本）|
| `robot/{deviceNo}/log` | 运行日志 |
| `robot/{deviceNo}/{module}/status` | L3 业务模块状态（module=clean）|
| `robot/{deviceNo}/{module}/event` | L3 业务模块事件 |

---

## 四、下行指令解析（dispatcher.py）

### 4.1 三级路由（classify）

下行 payload 按字段路由：

1. 有 `type` 且是已知协议指令 → **PROTOCOL**（type 协议指令）
2. 有 `action` → **ACTION**（动作指令，再细分三类）
3. 只有 `type` 但未知 → **UNKNOWN_TYPE**
4. 缺 type/action → **INVALID**

### 4.2 action 三类

| 类别 | action | 处理 | 下发方式 |
|---|---|---|---|
| 控制 CONTROL | `move` `stop` | 真解析 + 限幅 | **话题直发** `/cmd_vel_manual` |
| 控制 CONTROL | `lift` | 真解析（stop/up/down） | 仅更新 `robot_state.lift_state`（未下发话题） |
| 动作 ACTION | `nav` `loc` | 真解析 + 校验 | **Action** `/nav_cmd_group` `/loc_cmd_group` |
| 注册表 | `slam` `grind_region` `grind_job` `firmware` 等 | 专门 handler | **Action**（slam/region）或占位回执 |

### 4.3 回执规范（对齐 sb 协议 07）

```jsonc
// 成功
{ "status": "ok", "action": "move", "cmd": "", "linear_x": 0.5, "angular_z": 0.1 }

// 失败（一律带 code）
{ "status": "error", "action": "nav", "cmd": "nav_goto", "code": 400, "message": "..." }
```

| 错误码 | 含义 |
|---|---|
| 400 | 参数非法 / 未注册 action |
| 403 | 未授权 |
| 404 | 未找到 |
| 409 | 冲突 |
| 500 | 内部错误 |
| 503 | 不可用（如 Action Server 不在线）|
| 4003 | 门禁拒绝（底盘控制权被持有）|
| 4202 | 地图不存在 |

---

## 五、ROS2 对接口（ros_config.py + robot_actions.py）

### 5.1 走 Action Server 的指令（cmd_id 协议）

对齐 sb 的 JSON-over-Action：Goal 是 `interface_package.action.CommonInterface`，
唯一字段 `req_msg` 装 JSON 字符串，`cmd_id` 是业务字段。

| 分组 | Action Server | 指令 | cmd_id | 说明 |
|---|---|---|---|---|
| 建图 | `/map_cmd_group` | `start_mapping` | `0x1301` | 启动建图（2D+3D）|
| | | `save_map` | `0x1302` | 保存地图（is_save=1）|
| | | `stop_mapping` | `0x1303` | 停止不保存（is_save=0）|
| 定位 | `/loc_cmd_group` | `loc_start` | `0x1405` | 启动定位（target 位姿）|
| | | `loc_cancel` | `0x1406` | 取消定位 |
| | | `loc_switch` | `0x1407` | 切换地图 |
| | | `loc_republish` | `0x1408` | 补发初始位姿 |
| 导航 | `/nav_cmd_group` | `nav_goto` | `0x1401` | 导航到点（is_forward=1）|
| | | `nav_stop` | `0x1400` | 停止导航（cancel goal）|
| 作业 | `/region_cmd_group` | `region_publish` | `0x1501` | 框选作业区域 |
| | | `region_variant` | `0x1502` | 路径方案 |
| | | `region_start` | `0x1503` | 开始作业 |
| | | `region_stop` | `0x1504` | 停止作业 |
| | | `region_resume` | `0x1505` | 断点续打 |
| | | `region_clear` | `0x1506` | 清除续打 |
| | | `region_params` | `0x1507` | 作业参数 |
| | | `region_obstacle` | `0x1508` | 停障开关 |
| | | `region_abort` | `0x1509` | 结束作业 |

**Action 消息结构**（`interface_package.action.CommonInterface`）：

```python
Goal.req_msg     = '{"cmd_id":"0x1405","mode":0,"target":{"x":1.0,"y":2.0,"theta":0},"map_name":"map","map_path":""}'
Feedback.feedback_msg = '{"status":"running","step":"mapping"}'
Result.result_msg = '{"status":"success","message":"地图已保存"}'
```

发送方式：`rclpy.action.ActionClient.send_goal_async(goal)`。

### 5.2 走话题直发的数据

| 话题 | 消息类型 | 用途 |
|---|---|---|
| `/cmd_vel_manual` | `geometry_msgs/Twist` | 底盘速度（move/stop/lift）|
| `/robot_stop` | `std_msgs/String` | 车机停止指令（MQTT 断连等异常时本地直发，车机端订阅自行处理）|
| `/nav_goal` | `geometry_msgs/PoseStamped` | 导航目标（备选通道）|
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 初始位姿 |
| `/odom_base` | `nav_msgs/Odometry` | 里程计（订阅，位姿上报）|
| `/map` | `nav_msgs/OccupancyGrid` | 栅格地图 |
| `/job_state` | `std_msgs/String` | 作业状态 |
| `/segment_progress` | `std_msgs/String` | 段进度 |
| `/aux_ctrl` | `std_msgs/String` | 辅助设备开关 |
| `/vfd_ctrl` | `std_msgs/String` | 变频器控制 |

---

## 六、完整数据流（以「开始建图」为例）

```
云端下发 MQTT:
  /sys/900770477761100/rrpc/request/123
  {"action":"slam","cmd":"start_mapping"}

        ↓ receiver_node._on_mqtt_message
        ↓ dispatcher.dispatch(topic, raw)
        ↓   classify -> ACTION, action=slam
        ↓   _slam_handler -> robot_actions.send_slam_command("start_mapping")
        ↓   action_client.send_goal({"cmd_id":"0x1301"})
        ↓
  ROS2 ActionClient -> Action Server /map_cmd_group
        Goal.req_msg = '{"cmd_id":"0x1301"}'

        ↓ 回执
  /sys/900770477761100/rrpc/response/123  {"status":"ok","action":"slam","cmd":"start_mapping",...}
  robot/900770477761100/resp             （副本）
```

---

## 七、MQTT 断连异常处理

### 7.1 断线重连策略

- 正常断线由 paho 的 `loop_start` 后台线程自动重连。
- 连续连接失败达到 **3 次**（`src/client.py` 的 `MAX_CONNECT_FAILURES`）后，
  判定 broker 不可达，触发「放弃重连」流程。

### 7.2 放弃重连时发送车机停止指令

连续 3 次连接失败后，`MqttClient` 会：

1. 回调 `on_give_up`（`receiver_node._on_mqtt_give_up`）；
2. 本地直接发布一个**字符型话题** `/robot_stop`（`std_msgs/String`），
   内容为 `mqtt_lost:3`（`mqtt_lost:` + 失败次数）；
3. 停止 paho 自动重连，不再尝试。

> 设计意图：此时 broker 已不可达，无法靠平台下发停止，只能本地发一个
> 停止信号让车机端订阅后自行处理整机停止（具体控制逻辑由车机端实现，
> 本工程只负责发出这个字符串信号）。

### 7.3 相关参数

| 参数 | 位置 | 默认值 | 说明 |
|---|---|---|---|
| `MAX_CONNECT_FAILURES` | `src/client.py` | `3` | 连续失败多少次后放弃重连 |
| `TOPIC_ROBOT_STOP` | `src/ros_config.py` | `/robot_stop` | 车机停止指令话题名 |

---

## 八、HTTP 日志上报（读日志文件 → HTTP 批量上报）

日志上报走 **HTTP**（不走 MQTT）。由 `src/log_upload.py` 负责「读日志文件 + 批量
POST 到平台」，`src/log_reader.py` 提供「读文件」能力，`src/atomic_json.py` 负责
游标原子落盘（断点续传不重不漏）。

### 8.1 上报机制

| 项 | 说明 |
|---|---|
| 数据源 | 本地日志文件（对齐 sb 布局 `LOG_DIR/YYYYMMDD/{filename}.log`，平铺 `.log` 也支持）|
| 上报端点 | `POST {PLATFORM_HTTP_HOST}/api/RosDeviceLog/report` |
| 鉴权 | 先签到 `/api/RosDevice/sign` 换令牌，上报带 `Authorization: Bearer` + `X-Device-No` |
| 上线发送 | 启动时读「今天」日志文件末尾 200 条，立即上报一次 |
| 定时增量 | 每 10s 从游标位置增量读取新行续传 |
| 断点续传 | 游标 `{filename: 已读行数}` 持久化到 `data/log_upload_cursor.json`，先落盘再发下一批 |

### 8.2 接入方式

`receiver_node` 启动时自动调用 `log_upload.start_log_upload()`（幂等）。由环境变量
`PLATFORM_HTTP_HOST` 控制：**留空则自动关闭**（内部 `_http_ready()` 拦截，不会发请求）。

### 8.3 相关参数（环境变量）

| 变量 | 默认值 | 说明 |
|---|---|---|
| `PLATFORM_HTTP_HOST` | 空 | 平台 HTTPS 域名，留空 = 关闭 HTTP 日志上报 |
| `ROBOT_LOG_DIR` | 工程根 `logs/` | 日志文件根目录 |
| `LOG_REPORT_FILES` | 空（全部 `*.log`）| 逗号分隔指定要上报的文件名 |
| `LOG_UPLOAD_INTERVAL` | `10` | 定时增量发送间隔（秒）|
| `LOG_BOOT_LINES` | `200` | 上线发送最近 N 条 |
| `LOG_UPLOAD_BATCH` | `50` | 定时单批条数 |
| `LOG_SIGN_INTERVAL` | `60` | 签到检测间隔（秒）|

---

## 九、配置与开关

### 9.1 改参数去哪里

| 改什么 | 文件 |
|---|---|
| cmd_id / Action Server 名 / 话题名 | `src/ros_config.py` |
| MQTT 主题模板 / 设备号 / 限幅 | `src/protocol.py` |
| 指令字典（desc / cmd 参数说明）| `src/dispatcher.py` 的 `ACTION_SPEC` |

### 9.2 环境变量开关

| 变量 | 作用 |
|---|---|
| `DEVICE_NO` | 设备号（默认 900770477761100）|
| `MQTT_HOST` / `MQTT_PORT` | Broker 地址 |
| `MQTT_USERNAME` / `MQTT_PASSWORD` | 登录凭证 |
| `MAX_LINEAR_SPEED` / `MAX_ANGULAR_SPEED` | 底盘限幅（默认 1.0 / 0.8）|
| `LK_SIMULATION=1` | 模拟模式：只打印不发真实 ROS 指令 |
| `SB_WS_INSTALL` | sb interface_package 的 install 路径（回退用）|

---

## 十、依赖说明

- **ROS 包依赖**（package.xml 的 `exec_depend`）：`rclpy` / `std_msgs` / `geometry_msgs` / `nav_msgs` / `sensor_msgs` / `interface_package`
- **Python 依赖**（requirements.txt）：`paho-mqtt>=2.0`
- **interface_package**（`CommonInterface` Action 消息）：
  - 本地编译：`./build_interface.sh` → 产物 `install_iface/`（**推荐**，x86_64 架构匹配）
  - sb 已编译产物 `/home/tbj/sb/v2.0/ros_ws/install/` 是 **aarch64（ARM 机器人）** 编译的，
    在 x86_64 开发机上无法加载（报 `UnsupportedTypeSupport`）。
  - `start.sh` 优先 source 本地 `install_iface/`，找不到再回退 sb。
- 纯 MQTT 功能（无 ROS）可用 `.venv`（Python 3.13）跑；
  ROS 节点必须用 Python 3.10（ROS Humble rclpy 只适配 3.10）。
- 编译 interface_package 的坑：必须 `-DPYTHON_EXECUTABLE=/usr/bin/python3.10`
  （否则 cmake 选中 managed python 3.13，rosidl 生成 numpy 报错）。

---

## 十一、测试脚本

> 测试 / 验证脚本（`test_action_goal.py`、`watch_action_server.py`、
> `mock_mapping_server.py`、`test_downlink.sh`、`test_publish.sh`、`verify_uplink.py`）
> 已从仓库移除，联调时按需临时编写。

