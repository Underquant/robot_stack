# robot-controller 系统架构梳理

> 基于 FastAPI + ROS2 的研磨机器人后端。本文梳理**启动逻辑**、**工作逻辑**，重点说明**接口互动**（HTTP / WebSocket / ROS 三层之间如何传递指令与状态）。
>
> 代码根目录：`/home/wen/robot_stack/src/lk_Ros2grinder/robot-controller`  
> 通用包：`vendor/wheels/subei_sbkit-0.2.22/sbkit`（下文简称 sbkit）

---
接下来对接定位和导航模块，目前app提示存在问题
- 定位未就绪，请先启动定位并等待 TRACKING 与有效位姿
- 手动点击标原点service /relocalization/correct not available;注意：relocalization/correct 只是提前触发下一周期的一次局部配准
- 定位可信度不足，请设置机器人原点
另外单独的问题，fastlio的建图和lio模式冲突吗，就是说我现在的rs-bringup模块能不能同时支持建图和lio,我想默认启动全部程序，不再单独适配建图功能启动节点。

## 一、系统概览

一句话概括：**HTTP/WS 只做"门禁校验 + 转指令"，真正的执行在车机 ROS 节点；所有状态经 `robot_state` 单例汇聚，再由一条广播协程推回前端。**

三张核心认知：

1. **`robot_state` 单例是唯一真相源**。ROS 订阅回调只写它，`build_status_data()` 读它，所有 HTTP/WS 接口也读写它。
2. **两套并存的 ROS2 会话**（见 §4.1）：sbkit 生命周期节点负责手控/反馈/通用 Action group，RobotStack 私有节点负责 SLAM/Nav2 会话。
3. **大量接口处于"契约待确认"状态**（见 §6）：路由存在但被中间件短路，WS 的 Move/Stop/Lift 也被拦。

---

## 二、启动逻辑

### 2.1 四级接力

```
systemd (robot-controller.service)
  └─ start.sh         准备 ROS 环境、清理旧进程、拉起工作区、释放锁
       └─ main.py     注入 Common/python、set_project_root、import app、uvicorn.run
            └─ FastAPI app  app/__init__.py 装配中间件/异常处理器/health router
                 └─ lifespan  app/lifespan.py 初始化 DB、状态恢复、ROS、广播任务
```

### 2.2 systemd 单元

文件：`deploy/robot-controller.service`

- `Type=simple`、`User=root`、`WorkingDirectory=/opt/robot-controller`
- `ExecStart=/bin/bash /opt/robot-controller/start.sh`
- `Restart=on-failure`、`RestartSec=10`、`StartLimitIntervalSec=60` + `StartLimitBurst=3`
- `OOMPolicy=continue`：防止 fastlio 建图（实测峰值 6.1~6.8GB）被 OOM 杀掉时连带拆掉整个服务 cgroup
- `EnvironmentFile=-/etc/robot-controller/env`（可选）

### 2.3 start.sh 五段式

| 段 | 内容                                              | 说明                                                        |
| - | ----------------------------------------------- | --------------------------------------------------------- |
| 0 | `flock` 节点启动互斥锁                                 | 防止"自愈"与"正常启动"并发拉起双实例（两个 livox 抢雷达、两个执行端发 `/cmd_vel_auto`） |
| 1 | 杀旧 `main.py`、释放 8000 端口、清 `/dev/shm` 的 DDS 共享内存 | 正则用 `python3.*main\.py`（systemd 下是相对路径）                   |
| 2 | source ROS2 humble，固定 `rmw_fastrtps_cpp`        | `ROS_DOMAIN_ID` 优先级：env > 管理网段 IP 尾数 > 0；同局域网多车靠此隔离       |
| 3 | 按 `requirements.txt` 的 md5 决定是否装依赖              | hash 存 `.requirements_hash`                               |
| 4 | `source robot_stack/install/local_setup.bash`   | 路径由 `ROBOT_STACK_WS` 覆盖                                   |
| 5 | 释放锁后 `exec python3 main.py`                     | 退出码透传给 systemd，否则 `Restart=on-failure` 永不触发               |

**特殊模式 `--ensure-nodes`**：由 lifespan 看门狗调用，只跑第 2 段（ROS 环境）+ 节点启动部分，跳过第 1/3/5 段——否则会杀掉调用方 main.py 自己、抢自己的端口、清掉在跑节点的 DDS 共享内存。

### 2.4 main.py

```python
common_python = project_root.parents[1] / "Common" / "python"   # sys.path 兜底
set_project_root(str(project_root))
from app import app                    # 触发 app/__init__.py 装配
from app.routes import api             # 触发全部路由注册（import 即注册）
uvicorn.run(app, host=SERVER_HOST, port=SERVER_PORT, ...)
```

### 2.5 FastAPI 应用装配（`app/__init__.py`）

- `app = FastAPI(...)`，`ReadinessRegistry` + `install_runtime_probes`（启用 ROS/DB 探针，不启用 MQTT）
- 目录初始化：`DATA_DIR`、`MAP_SAVE_DIR`、`LOG_DIR`、`ROS_LOG_DIR`，统一 `chmod 0o2777`
- 尽早安装 `crash_reporter`（覆盖导入期与 lifespan 启动期异常）
- 三类全局异常 handler：`RequestValidationError` / `HTTPException` / `Exception` → `GlobalExceptionHandler`
- 注册 `unify_response_middleware`、health router、observability router
- `app.router.lifespan_context = _lifespan`

**中间件实际嵌套顺序**（`app.middleware()` 头插，`api.py` 后导入故在外层）：

```
api_old_path_redirect (api.py:60, 最外层)
  └─ unify_response_middleware (app/__init__.py:79)
       └─ ExceptionMiddleware
            └─ 业务路由
```

两个中间件短路时不经过内层，因此重定向响应与"待确认"响应不会二次包装。

### 2.6 lifespan 时序（`app/lifespan.py:384-503`）

**startup（严格有序）**：

1. `_bind_main_loop()` 抓主事件循环。**关键**：ROS executor 是 daemon 子线程，Python 3.10 子线程调 `get_event_loop()` 会抛 RuntimeError，因此错误/日志回调统一经 `call_soon_threadsafe` 投回主循环（`:54-72`）
2. 设备编号 `generate_device_no()` → `DatabaseManager()` + `seed_run_all()` → 崩溃钩子安装
3. `robot_state.load_from_json()` / `robot_err.load_from_json()` 恢复上次状态
4. 注册 4 组回调：机器人错误、ROS 日志事件、VFD→清扫记录、工艺参数 provider
5. 注册机型自检扩展（上装串口、雷达网口、任务号、自检台账）
6. `init_ros()` → `start_executor()` → `robot_stack.stack = RobotStack()`
7. `asyncio.create_task(broadcast_status())` + `broadcast_upgrade_status()`
8. 模拟模式写看板基准并启动 `sim_data_loop()`；真机只 `daily_stats.record_boot()`
9. 缩略图生成与当前地图缓存预热放到服务放行后的后台任务

**shutdown（逆序）**：

`stack.close()`（线程池）→ `stack = None` → `daily_stats.freeze_boot()` → 停摄像头流 → `stop_executor()` → flush 文件日志。

### 2.7 看门狗（`_watchdog_loop`, `:181-333`）

0.5s/2s 节拍，四套独立迟滞逻辑：

- 每 2s `check_action_timeout()` 检查建图/导航 feedback 超时
- ROS executor 健康检查：连续 3 次（~6s）不健康触发 `restart_ros()`，30s 冷却，最多 3 次（需开关 `watchdog_ros_auto_restart`）
- 常驻节点保活：每 10s 扫 `/proc`，连续 3 次缺席（~30s）才调 `start.sh --ensure-nodes` 自愈，120s 冷却，最多 3 次（需开关 `watchdog_node_guard`）
- 开机 30s 后做一次停障阈值一致性校验（需开关 `calib_stop_threshold_reconcile`）

---

## 三、工作逻辑：三条通道 + 一个中枢

| 通道        | 端点                                       | 鉴权                              | 用途                 |
| --------- | ---------------------------------------- | ------------------------------- | ------------------ |
| HTTP      | `/api/v1/*`（26 个 router，约 100 个接口）       | JWT `Depends(get_current_user)` | 命令、配置、CRUD、查询      |
| WebSocket | `/ws`（根路径，**不是** `/api/ws/`）             | 无                               | 实时状态推送 + 少量 action |
| ROS2      | topic / service / action + `ros2 launch` | —                               | 真正驱动车机             |

### 3.1 HTTP 接口全景

| 类别         | 模块（前缀）                                              | 主要接口                                                                                                                                                                                 |                               |
| ---------- | --------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------- |
| 本地框架       | `api.py` `/api/v1`                                  | `GET /ros/status`、`POST /ros/restart`、`GET /`                                                                                                                                        |                               |
| 认证/用户      | `auth.py` `/api/v1/auth`                            | `POST /login`、`/logout`、`GET/PUT /me`、`GET/POST /users`、`PUT /password`、`POST /verify-safety`                                                                                        |                               |
| 系统/自检/OTA  | `system.py` `/api/v1/system`                        | `GET /version`、`/selfcheck`、`POST /update/check`、`/update/apply`、`GET /update/status`、`POST /exec`                                                                                   |                               |
| WiFi       | `wifi.py` `/api/v1/system/wifi`                     | `GET /status`、`/scan`、`POST /connect`、`/disconnect`、`/uplink`                                                                                                                        |                               |
| 机器人状态/模式   | `robot.py` `/api/v1`                                | `GET /status`、`/mode`、`/robot/info`、`POST /mode`、`/motor/reset`、雷达纠偏标定三接口                                                                                                            |                               |
| 设备管理       | `robot_device.py` `/api/v1/robot`                   | `GET /device-options`、`PUT /type`、`/lidar-type`、`POST /restart`                                                                                                                      |                               |
| 手动运动       | `robot_move.py` `/api/v1`                           | `POST /move`、`/stop`（含 `emergency`）                                                                                                                                                  |                               |
| 升降 / 段进度   | `robot_lift.py`、`robot_nav.py` `/api/v1`            | \`GET/POST /lift/status                                                                                                                                                              | control`、`/segment_progress\` |
| 地图数据       | `map.py` `/api/v1/slam`                             | `GET /maps`、`/map/select`、`/map/nav`、`/map/boundary`、`/map/pointcloud`、`/map/thumbnail`、`/map/detail`，`POST /map/auto-gen`、`/erase`、`/add-start-end`，`DELETE /map`、`PUT /map/rename` |                               |
| 建图控制       | `mapSlam.py` `/api/v1/slam`                         | `GET /status`、`/map`、`/save/status`，`POST /start`、`/stop`、`/save`                                                                                                                    |                               |
| 标点/分区 CRUD | `mapPoint.py`、`mapArea.py` `/api/v1/map`            | \`GET/POST/DELETE /landmarks                                                                                                                                                         | areas`、`PUT /{id}\`           |
| 定位         | `mapLoc.py` `/api/v1/slam`                          | `GET /scan`、`/tf_pose`，`POST /origin/auto`、`/origin`                                                                                                                                 |                               |
| 导航         | `mapNav.py` `/api/v1/nav`                           | `GET /status`、`POST /goal`、`/cancel`                                                                                                                                                 |                               |
| 覆盖路径/作业参数  | `mapPath.py` `/api/v1`                              | `GET /path/variants`、`/variant-info`，`POST /path/set-variant`、`/next-variant`、`/working/params`、`/region/stats`                                                                      |                               |
| 区域作业       | `region.py` `/api/v1/region`                        | `POST/DELETE /selected`、`GET /current`，`POST /start`、`/stop`、`/abort`、`/obstacle-mode`、`/servo-mode`                                                                                 |                               |
| 断点续作       | `resume.py` `/api/v1/resume`                        | `GET /status`、`POST /start`、`/save`、`/clear`                                                                                                                                         |                               |
| 作业参数配置     | `sweep_params.py` `/api/v1/config/params`           | `GET ""`、`GET/PUT /{group_key}`、`POST /reset`                                                                                                                                        |                               |
| 辅助设备 / VFD | `auxiliary.py` `/api/v1/aux`、`vfd.py` `/api/v1/vfd` | `POST /control`、`GET /status`；`POST /cmd`、`/speed`、`/freq`、`GET /status`                                                                                                             |                               |
| 摄像头        | `camera.py` `/api/v1/camera`                        | `GET /status`、`/snapshot`、`/recognition`、`/stream`，`POST /focus`、`/settings`、`/models/install`                                                                                       |                               |
| 清扫记录/看板    | `sweep.py`、`sweep_statistics.py`                    | `GET /sweep/records`、`GET /statistics/dashboard`                                                                                                                                     |                               |
| 日志         | `log.py` `/api/v1/log`                              | `GET/DELETE /operation`、`/error`，`POST /crash/report`、`/error/self-test`                                                                                                             |                               |
| 任务         | `task.py` `/api/v1/tasks`                           | 14+ 接口，见 §3.4                                                                                                                                                                        |                               |

### 3.2 统一响应与门禁约定

**响应格式**（`app/utils/response.py` 的 `unify_response_middleware`）：

```
成功: {"status": "success", "message": "success", "data": ...}
失败: {"status": "error", "message": "...", "error_code": ...}
```

- `bypass` 条件：非 JSON、含 `content-encoding`（如 `/map/nav` 的 gzip）、`/openapi.json`、`/docs`、`/redoc`、`/ws*`
- 已有 `status` 字段的 dict 直接透传
- body 只消费一次；请求/响应体各截断 500 字符写 `log("http","API",...)`

**执行前门禁**（`app/utils/robot_helpers.py`，实现下沉在 `sbkit/ros/utils/robot_ops.py`）：

- `validate_speed`、`is_charging`、`is_ros_healthy`、`is_nav_running`、`is_job_running`、`is_task_running`
- `check_move_available`、`check_task_start_available`、`check_job_hardware_ready`（充电中 / 导航中 / 作业中 / ROS 不健康）
- `apply_twist` / `stop_twist` —— 由 `MotionAuthority` 单写者租约保证手动/导航/作业不会同时抢底盘
- 本模块自定义：`ensure_not_charging`（403）、`ensure_ros_healthy`（503）、`require_polygon_points`（400）

### 3.3 WebSocket 协议

端点 `/ws`（`app/routes/ws.py:41`），**无鉴权**。

**连接流程**：`accept()` → `robot_state.add_client()`（置 `reset_snapshot`）→ 推初始全量 `ws_status`（剔除 `robot_err`/`msg_status`，补 `chassis_fb`、`lift`、`isfull:true`、`params_rev`）→ 推 `upgrade_status` → `receive_text` 循环。

> 升级末尾 `systemctl restart` 会带走进程，重连后的第一帧是客户端拿到升级终态的**唯一途径**。

**收**：`{"action": ..., "request_id": ?, ...}`

| action       | 附加字段                      | 当前状态            |
| ------------ | ------------------------- | --------------- |
| `move`       | `linear_x/y`, `angular_z` | 已被 pending 门禁拦截 |
| `stop`       | `emergency`               | 已被 pending 门禁拦截 |
| `lift`       | `cmd` 0|1|2               | 已被 pending 门禁拦截 |
| `status`     | —                         | 可用              |
| `select_map` | `name`                    | 可用              |

**发**三类帧：

|   |   |   |   |
| - | - | - | - |

1. 指令回复：`{"action", "status": "success|error|moving|stopped", ..., "request_id"?}`
2. 状态推送：`{"action": "ws_status", ...状态字段}`（增量 diff）
3. 升级推送：`{"action": "upgrade_status", "update": {...}}`（刻意嵌套 `update`，避免与指令回复的 `status/message` 串味）

**广播节流**（`ws_broadcast.py`）：

- 0.5s 一拍，`_collect_state()` 构建全量并生成各字段指纹（odom/slam/nav/lift/mode/map/chassis/map_pose/vfd/grinder/aux/io/idle/map_seq）
- 有变化/导航中/VFD 运行 → 0.5s 推；完全空闲 → **10s 心跳**（稳定指纹 `idle_fp` 只含离散量，剔除 NDT 抖动、电流噪声等）
- `robot_state.force_broadcast`（导航结束/停障/建图结束/框选变更）→ 立即推并清标志
- 新客户端 `reset_snapshot` → 推全量
- 大字段 `full_path_pts`/`segment_labels`/`region_polygon` 内容未变不下发
- 偶数拍附带 `sweep_record.tick()`、`daily_stats.ensure_today()`、`task_manager.tick()`
- 独立协程 `broadcast_upgrade_status()` 1s 轮询升级状态

> 无 ping/pong 控制帧处理；"心跳"就是空闲时 10s 一帧带 `system/uptime/client_count` 的 `ws_status`。

### 3.4 任务执行链路（最能体现接口互动）

```
POST /api/v1/tasks/{id}/start                    (task.py:289)
  └─ asyncio.to_thread(task_manager.start_task)  (task.py:297)
       ├─ 校验：已有 running 任务则拒绝
       ├─ 写 task.run_count/start_time、插 task_work、置 task.status="running"
       ├─ 初始化 _runtime 全局字典、所有 item 置 pending、写 task_log
       └─ _advance_to_next_item(first=True)      (task_manager.py:364)
            └─ _publish_nav_goal()                (:142)
                 ├─ 模拟：update_robot_nav_start + 计算 _sim_arrive_ts
                 └─ 真机：invoke("navigate", x, y) → RobotStack.navigate()
                          → Nav2 /navigate_to_pose Action

WS 广播循环偶数拍（1s）→ task_manager.tick()     (:513)
  ├─ 累加 duration / mileage（每 10s 回写 task_work）
  ├─ 读 robot_state.nav_stage == "succeeded" → _on_arrive_current_item()
  ├─ stage == "failed" → _finish_runtime(FAILED)
  └─ _run_next_action() → _execute_action()
       1=等待  2=升降  3=洒水  4=磨盘  5=灯光  6=风机

全部完成 → _finish_runtime(COMPLETED)           (:569)
  ├─ invoke("cancel_navigation") 取消导航
  ├─ 回写 task / task_work / task_log
  └─ 清 _runtime，WS 广播终态
```


- 任务级状态：`pending → running → paused → completed / failed / canceled`
- 途经点级：`pending → running → action → wait_step / done / failed`
- `step_auto=0` 时动作完成后挂起为 `wait_step`，等前端 `POST /confirm-step`
- **关键点：任务推进不靠独立定时器，而是搭 WS 广播的 1s 心跳**。广播协程挂了，任务就停在原地。

### 3.5 建图 / 定位 / 导航链路

统一中枢是 `robot_stack.py:497` 的反射分发：

```python
def invoke(method, *args):
    return getattr(get_stack(), method)(*args)   # 捕获 StackError/OSError/ValueError → err_result
```

| 接口                       | 调用链                                                             | ROS 交互                                                                                   |
| ------------------------ | --------------------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| `POST /slam/start`       | `invoke("start_mapping")` → `RobotStack.start_mapping()` (:195) | `_launch("mapping.launch.py")` 起 `rs_bringup` 进程组；`set_mode(MAPPING)`                    |
| `GET /slam/map`          | `invoke("map_frame")` (:183)                                    | 订阅 `/map`（latched），`encode_occupancy()` 编码                                               |
| `POST /slam/save`        | `RobotStack.save_map()` (:242) → 后台线程 `_save()` (:257)          | Service `/save_map`（Trigger，60s 超时）→ 导出 `.pgm/.pcd/.yaml` 并刷缓存                           |
| `GET /slam/map/select`   | `select_map()` (:296) → `_start_navigation()` (:314)            | `ros2 launch rs_bringup system.launch.py`，传 `pcd_path`/`map_yaml`                        |
| `POST /slam/origin/auto` | `localize()` (:332)                                             | 发 `/initialpose`，轮询 `/localization/ready` + `state=="TRACKING"` + `/global_pose` 收敛（75s） |
| `POST /nav/goal`         | `invoke("navigate")` → `RobotStack.navigate()` (:378)           | Nav2 `/navigate_to_pose` ActionClient，feedback 用 `distance_remaining` 算进度                |
| `GET /slam/map/nav`      | `_build_nav_payload()` (:85)                                    | PGM→栅格，降采样到 ≤2M 像素，ETag/gzip/单飞锁缓存                                                       |

> `/map/nav` 的缓存机制专为解决 22.7M 像素 PGM 转换耗时 2s 且并发排队的问题。

### 3.6 区域作业与 VFD

- 区域作业走 **Action `/region_cmd_group`** 的 `0x1501~0x1509`：`/selected_region` → 0x1503 开始 → 0x1504 暂停 → 0x1505 续作 → 0x1508 避障模式 → 0x1509 结束。feedback 写回 `robot_state.segment_progress` 与 `set_obstacle_status()`。
- VFD 磨盘是**纯 topic**链路：`POST /vfd/cmd` → `publish_vfd_switch()` → `/vfd/status`（Int16，Modbus `0x4013`）；`POST /vfd/speed` → `/vfd/run_speed`（`0x4012`）。电流/电压/转速反馈由 `bridge.py:477` 镜像回 `robot_state`。

---

## 四、ROS 通信桥接层

### 4.1 两套并存的 ROS2 会话（关键）

|                  | 会话 A：sbkit 生命周期节点                                     | 会话 B：RobotStack 私有节点                      |
| ---------------- | ----------------------------------------------------- | ----------------------------------------- |
| 节点名              | `robot_controller`（TwistPublisher）                    | `grinder_robot_stack`                     |
| 管理方              | `init_ros()` / `start_executor()` / `stop_executor()` | `RobotStack.__init__` / `close()`         |
| Context/Executor | 全局默认 context + `MultiThreadedExecutor`                | 独立 `Context()` + `SingleThreadedExecutor` |
| 职责               | 手控 twist、车机话题订阅、4 个通用 Action group 客户端                | SLAM/Nav2 会话、建图 launch、地图保存服务、点选导航        |
| 代码               | `sbkit/ros/core/ros_lifecycle.py`                     | `app/services/robot_stack.py`             |

**生产主路径是会话 A 的通用 Action group**。会话 B 的 `navigate()` 必须传 `test_nav_yaw` 才生效（`robot_stack.py:379-380`），`localize()` 带 hint 必须 `test_pose_hint`（`:333-334`）——这更像为 Android 新契约预留、尚未定稿的分支。

### 4.2 统一指令协议

四个 Action group：`/map_cmd_group`、`/loc_cmd_group`、`/nav_cmd_group`、`/region_cmd_group`，共用 `interface_package/action/CommonInterface.action`——只有 `req_msg` / `result_msg` / `feedback_msg` 三个 JSON 字符串字段。

| cmd_id             | 含义                     |
| ------------------ | ---------------------- |
| `0x1301~0x1303`    | 开始/停止/保存建图             |
| `0x1401`, `0x1404` | 导航到点、停止                |
| `0x1405~0x1408`    | 定位开始/取消/切换/重发          |
| `0x1501~0x1509`    | 发布选区、开始、暂停、续作、避障模式、结束等 |

车机侧对应 5 个 Server（`sbRosPackage/robot_actions/robot_actions/servers/`）：`mapping_server`、`loc_server`（1359 行，含定位自愈与漂移熔断）、`nav_server`（525 行，置信度门槛）、`region_server`（1176 行）、`segment_planner`（2096 行）。执行端是 `robot_path_follower`，订阅 `/global_path` + `/odom_base`，发布 `/cmd_vel_auto`。

### 4.3 状态回流路径

```
ROS 订阅回调（TwistPublisher / GrinderBridgeMixin / RobotStack）
  → robot_state（RLock 保护的单例）
  → build_status_data() 汇总（sbkit/ros/state/robot_utils.py:131）
  → robot_stack.update_status() 注入 slam/map_pose/nav（:518）
  → broadcast_status() 0.5s 增量广播 → 所有 WS 客户端
```

错误/日志旁路：`robot_err.set_on_error_callback` → `sys_log_err`；车机 `/sb/log_event` 话题 → `log_events.set_on_event_callback` → `sys_log`。

### 4.4 状态持久化

`robot_state.py`（1465 行）是 dataclass，全部字段用 `RLock` 包装的 property；`_auto_save()`（`:1325`）5 秒防抖写 `DATA_DIR/state.json`，`robot_err` 同样写 `err.json`——这是 lifespan startup 能 `load_from_json()` 恢复上次状态的原因。

---

## 五、落库数据

基于 `sbkit.commonDb.db` 的 SQLite 封装，`register_entities()` 显式注册 14 个实体。

| 域    | 表                                                        | 内容                                 |
| ---- | -------------------------------------------------------- | ---------------------------------- |
| 认证   | `UserEntity`                                             | 用户、密码哈希                            |
| 任务定义 | `task` / `task_item` / `task_item_action` / `task_plan`  | 任务、途经点、动作 JSON、定时计划                |
| 任务运行 | `task_work` / `task_log`                                 | 起止时刻、时长、里程、状态、fail_reason、executor |
| 作业统计 | `sweep_record`                                           | 磨盘启动→创建，每秒累加时长/面积，停止→completed     |
| 看板   | `report_daily_stats`                                     | 按天聚合开机/作业时长、面积                     |
| 系统日志 | `SysLogEntity` / `SysLogErrEntity` / `SysAppCrashEntity` | 操作日志、错误日志、崩溃上报                     |
| 参数   | `SysParamEntity` / `SysParamGroupEntity`                 | 分组配置                               |

**不落库**：地图文件（`.pgm/.pcd/.yaml`、`map_points.json` 等，存 `MAP_SAVE_DIR`）、实时状态（内存单例）、WS 推送数据。

---

## 六、"契约待确认"机制（重要）

这是理解"为什么接口调了没反应"的关键。

### 6.1 HTTP 侧 `_PENDING_WRITES`（`api.py:47-75`）

`api_old_path_redirect` 中间件对 `POST/PUT/PATCH/DELETE` 做两件事：

1. `/api/xxx`（排除 `/api/v1/...` 与 `/api/ws/...`）→ 307 重定向到 `/api/v1/xxx`（用中间件而非通配路由，避免无限重定向）
2. 命中 `_PENDING_WRITES` → 直接返回 `pending_contract(feature)`，**不调用下游路由**

被拦截的精确路径：

```
/api/v1/move          手动控制
/api/v1/stop          手动停止及急停确认
/api/v1/lift/control  升降
/api/v1/vfd/cmd       磨盘开关
/api/v1/vfd/speed     磨盘转速
/api/v1/vfd/freq      磨盘频率
/api/v1/path/set-variant    覆盖路径方案
/api/v1/path/next-variant   覆盖路径方案
/api/v1/working/params      作业参数
```

外加前缀族：任何 `/api/v1/region/` 或 `/api/v1/resume/` 的写请求 → "区域作业及断点续作"。

返回值为 HTTP 200 + `{"status":"error","message":"<feature>的 ROS 接口语义待确认"}`。设计意图：保留 Android 端已有路由的可见性，待硬件/ROS 契约确认后再移除拦截。

### 6.2 WS 侧 `pending_actions`（`ws_handlers.py:228-235`）

`MOVE`/`STOP`/`LIFT` 的 handler 代码已完整实现，但 `dispatch()` 会先短路成 error。当前 WS 实际可用的只有 `status` 和 `select_map`。

### 6.3 RobotStack 侧 `test_*` 占位

`navigate()` 需 `test_nav_yaw`、`localize()` 带 hint 需 `test_pose_hint`，否则返回待确认错误。

---

## 七、排障要点与已知坑

1. **任务卡死先看 WS 广播**：`task_manager.tick()` 寄生在广播协程的 1s 节拍上，广播挂了任务就停。
2. **真机/模拟双轨**：几乎所有硬件操作按 `SIMULATION_MODE` 分支——真机走 ROS，模拟直接写 `robot_state`。源码留有多处历史 bug 注释，例如误用 `getattr(robot_state,"simulation",True)` 导致真机提前"到达"、旧 `/nav/cancel` 话题无订阅者导致取消无效（已改 Action cancel）。
3. **WS 无鉴权**：任何客户端可连接 `/ws` 并推 `status`/`select_map`；handler 的操作日志一律 `OperationLogger(None, None, ...)`。
4. **`/api/ws/` 并无真实路由**：只是重定向中间件的排除前缀，直接访问会 404。App 实际连的是根路径 `/ws`。
5. **两套 ROS 会话的关闭顺序**：lifespan 先 `stack.close()` 再 `stop_executor()`，顺序颠倒会导致 context 冲突。
6. **systemd 退出码透传**：start.sh 末尾必须 `exit $EXIT_CODE`，否则 `Restart=on-failure` 不触发（有实测段错误后单元停在 inactive(dead) 的记录）。
7. **地图数据一致性**：`select_map` 要求同名的 `map.pcd`、`map.yaml`、`map.pgm` 三者齐全，旧 Lightning 格式地图会拒绝。
8. **task 状态字段类型**：`TaskEntity.status` 声明为 INTEGER（`app/config.py:44-51` 的枚举 1~6），但 `task_manager` 实际写入字符串（`"running"` 等），依赖 SQLite 动态类型兼容。

---

## 八、关键代码速查

| 主题         | 文件                                                  | 关键符号（行号）                                                                                                                             |
| ---------- | --------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------ |
| 应用入口       | `main.py`                                           | `uvicorn.run` 20                                                                                                                     |
| 应用装配       | `app/__init__.py`                                   | `app` 16；异常 handler 59-69；中间件 79；lifespan 绑定 85                                                                                      |
| 路由注册/拦截    | `app/routes/api.py`                                 | `_PENDING_WRITES` 47；`api_old_path_redirect` 60；`include_router` 104-129                                                             |
| 生命周期       | `app/lifespan.py`                                   | `lifespan` 384；回调桥 54-111；看门狗 181；`RobotStack()` 444；广播任务 445-446                                                                    |
| 统一响应       | `app/utils/response.py`                             | `unify_response_middleware` 15；`_log_api_line` 122                                                                                   |
| 机器人门禁      | `app/utils/robot_helpers.py`                        | `ensure_not_charging` 31；`ensure_ros_healthy` 41；`require_polygon_points` 48                                                         |
| WS 端点      | `app/routes/ws.py`                                  | `websocket_endpoint` 41；`_build_initial_data` 15                                                                                     |
| WS 分发      | `app/routes/ws_handlers.py`                         | `_registry` 220；`dispatch` 226；`pending_actions` 228                                                                                 |
| WS 广播      | `app/routes/ws_broadcast.py`                        | `broadcast_status` 76；`_collect_state` 115；`_push` 255；1s tick 463-481；`broadcast_upgrade_status` 486                                |
| WS 格式      | `app/routes/ws_responder.py`                        | `WsAction` 9；`reply` 23；`encode_ws_status` 82；`push_upgrade_status` 92                                                               |
| ROS 中枢     | `app/services/robot_stack.py`                       | `RobotStack` 39；`start_mapping` 195；`save_map` 242；`select_map` 296；`navigate` 378；`_feedback` 429；`invoke` 497；`update_status` 518  |
| 任务状态机      | `app/services/task_manager.py`                      | `_runtime` 69；`start_task` 195；`_publish_nav_goal` 142；`tick` 513；`_run_next_action` 406；`_execute_action` 441；`_finish_runtime` 569 |
| 任务路由       | `app/routes/task.py`                                | `start_task` 289；`confirm_step` 357；`confirm_complete` 373                                                                           |
| 建图/导航路由    | `app/routes/mapSlam.py`、`mapNav.py`、`mapLoc.py`     | `slam_start` 19；`nav_set_goal` 18；`_localize` 28                                                                                     |
| 地图数据       | `app/routes/map.py`                                 | `_build_nav_payload` 85；`slam_map_select` 185；`slam_map_nav` 220；`slam_map_erase` 463                                                |
| ROS 生命周期   | `sbkit/ros/core/ros_lifecycle.py`                   | `init_ros` 29；`start_executor` 61；`is_ros_healthy` 103；`restart_ros` 193                                                             |
| 手控发布       | `sbkit/ros/core/ros_twist.py`                       | `TwistPublisher` 84；`set_twist` 285；`_manual_publish_step` 526                                                                       |
| 状态单例       | `sbkit/ros/state/robot_state.py`                    | `RobotState` 56；`set_mode` 287；`snapshot` 1238；`_auto_save` 1325；`load_from_json` 1347                                               |
| Action 客户端 | `sbkit/ros/actions/action_base.py`                  | `ActionClientBase` 21；`send_goal` 125                                                                                                |
| 四个 Action  | `sbkit/ros/actions/action_{nav,loc,slam,region}.py` | `/nav_cmd_group` 32；`/loc_cmd_group` 37；`/map_cmd_group` 33；`/region_cmd_group` 52                                                   |
| 车机 Server  | `sbRosPackage/robot_actions/robot_actions/servers/` | `nav_server._execute` 322；`mapping_server._execute` 35；`region_server._execute` 966；`loc_server` 1359                                |
| 启动脚本       | `start.sh`                                          | 五段式 139-378；自愈模式 51-52, 142-145, 318-338                                                                                             |
| systemd    | `deploy/robot-controller.service`                   | `ExecStart` 28；`Restart` 35；`OOMPolicy` 45                                                                                           |

---

*文档生成于 2026-12-02，基于对源码的静态走读。*
