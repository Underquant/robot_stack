# robot-controller 路由清单（app.routes）

> 本文档由源码 AST 自动解析生成，覆盖 `robot-controller/app/routes/` 下所有路由定义。

**统计**：共 **148** 条路由，分布于 **27** 个模块文件。

**鉴权分布**：公开 7 条、需登录 136 条、可选登录 4 条、无鉴权(WS) 1 条

## 鉴权说明

- **需登录**：`Depends(get_current_user)`，HTTP 请求需携带 JWT。
- **可选登录**：`Depends(get_optional_user)`，未登录也可访问。
- **公开**：无依赖注入（如登录、崩溃上报、ROS 状态、建图状态查询等）。
- **无鉴权(WS)**：`/ws` 端点无条件 `accept()`，无握手校验。

## 统一响应格式

|                                                                 |                                          |
| --------------------------------------------------------------- | ---------------------------------------- |
| HTTP 路由经 `unify_response_middleware` 包装为 \`{"status": "success" | "error", "message": ..., "data": ...}\`。 |

- `GET /`、`/openapi.json`、`/docs`、`/redoc`、gzip 地图响应、`/ws` 透传不包装。
- 参数标注 `*` 表示必填，`?` 表示可选（有默认值）。

## 路由可见性门禁（重要）

`api.py` 的 `api_old_path_redirect` 中间件对以下**写请求**（POST/PUT/PATCH/DELETE）短路返回  
`{"status":"error","message":"<功能>的 ROS 接口语义待确认"}`，**路由代码存在但不会真正执行**：

| 路径                          | 功能        |
| --------------------------- | --------- |
| `/api/v1/move`              | 手动控制      |
| `/api/v1/stop`              | 手动停止及急停确认 |
| `/api/v1/lift/control`      | 升降        |
| `/api/v1/vfd/cmd`           | 磨盘开关      |
| `/api/v1/vfd/speed`         | 磨盘转速      |
| `/api/v1/vfd/freq`          | 磨盘频率      |
| `/api/v1/path/set-variant`  | 覆盖路径方案    |
| `/api/v1/path/next-variant` | 覆盖路径方案    |
| `/api/v1/working/params`    | 作业参数      |
| `/api/v1/region/*`（前缀族）     | 区域作业及断点续作 |
| `/api/v1/resume/*`（前缀族）     | 区域作业及断点续作 |

此外该中间件把 `/api/xxx`（非 `/api/v1/`、非 `/api/ws/`）以 **307** 重定向到 `/api/v1/xxx`。  
WebSocket 侧 `ws_handlers.dispatch()` 也有 `pending_actions` 门禁，把 `move/stop/lift` 拦成错误，  
当前 WS 实际可用的 action 只有 `status` 与 `select_map`。

---

## 框架/健康检查（api.py）

app 单例上的根路由 + /api/v1/ros 本地路由，共 3 条。

| 方法     | 路径                    | 处理函数          | 用途                         | 入参 | 鉴权  | 行号  |
| ------ | --------------------- | ------------- | -------------------------- | -- | --- | --- |
| `GET`  | `/`                   | `get_index`   | 服务入口信息（service/api/docs）   | —  | 公开  | L79 |
| `GET`  | `/api/v1/ros/status`  | `ros_health`  | 检查 ROS 是否健康运行              | —  | 公开  | L84 |
| `POST` | `/api/v1/ros/restart` | `ros_restart` | 手动重启 ROS（executor 崩溃后尝试恢复） | —  | 需登录 | L93 |

## 认证与用户（auth.py）

登录/登出、用户 CRUD、密码、安全校验，共 10 条。

| 方法       | 路径                             | 处理函数                     | 用途                                      | 入参                           | 鉴权  | 行号   |
| -------- | ------------------------------ | ------------------------ | --------------------------------------- | ---------------------------- | --- | ---- |
| `POST`   | `/api/v1/auth/login`           | `login`                  | 用户登录，返回 JWT token                       | data*: dict                  | 公开  | L67  |
| `POST`   | `/api/v1/auth/logout`          | `logout`                 | 退出登录（客户端丢弃 token 即可）                    | —                            | 需登录 | L113 |
| `GET`    | `/api/v1/auth/me`              | `get_me`                 | 获取当前登录用户信息                              | —                            | 需登录 | L121 |
| `PUT`    | `/api/v1/auth/me`              | `update_me`              | 当前用户修改自己的账号信息（用户名 / 昵称）                 | data*: dict                  | 需登录 | L130 |
| `GET`    | `/api/v1/auth/users`           | `list_users`             | 获取用户列表（管理员）                             | —                            | 需登录 | L196 |
| `POST`   | `/api/v1/auth/users`           | `create_user`            | 创建用户（管理员）                               | data*: dict                  | 需登录 | L204 |
| `PUT`    | `/api/v1/auth/users/{user_id}` | `update_user`            | 编辑用户（管理员）                               | user_id\*: int, data\*: dict | 需登录 | L244 |
| `DELETE` | `/api/v1/auth/users/{user_id}` | `delete_user`            | 删除用户（管理员，不能删除自己）                        | user_id*: int                | 需登录 | L283 |
| `PUT`    | `/api/v1/auth/password`        | `change_password`        | 当前用户修改密码                                | data*: dict                  | 需登录 | L312 |
| `POST`   | `/api/v1/auth/verify-safety`   | `verify_safety_password` | 校验管理口令。口令正确返回 ok；错误返回 401，连续错误过多返回 429。 | data*: dict                  | 需登录 | L366 |

## 系统/自检/OTA（system.py）

版本、自检、OTA 升级检查与应用、命令执行，共 8 条。

| 方法     | 路径                                | 处理函数                      | 用途                                               | 入参                                                                | 鉴权   | 行号   |
| ------ | --------------------------------- | ------------------------- | ------------------------------------------------ | ----------------------------------------------------------------- | ---- | ---- |
| `GET`  | `/api/v1/system/version`          | `system_version`          | 获取系统版本信息 + **上次检查/升级的结果**（只读，不查平台）               | —                                                                 | 可选登录 | L367 |
| `GET`  | `/api/v1/system/selfcheck`        | `system_selfcheck`        | 环境自检 — 一次返回通讯链路 / 传感器与底盘 / ROS 服务 / 站点数据与系统资源    | —                                                                 | 可选登录 | L395 |
| `POST` | `/api/v1/system/selfcheck/repair` | `system_selfcheck_repair` | 一键修复 — 按当前自检结论执行可自动处理的恢复动作                       | —                                                                 | 需登录  | L412 |
| `POST` | `/api/v1/system/update/check`     | `system_update_check`     | 检查更新 — 经车机中转问平台（App 的「检查更新」按钮）                   | —                                                                 | 需登录  | L441 |
| `POST` | `/api/v1/system/update/apply`     | `system_update_apply`     | 触发系统升级 — 请平台建单，拿直链在本机 HTTP 取包并刷写（App 的「立即升级」按钮）  | —                                                                 | 需登录  | L468 |
| `GET`  | `/api/v1/system/update/status`    | `system_update_status`    | 查询升级进度（网页端 / 排障用；App 改由 WS 的 upgrade_status 帧推送） | —                                                                 | 需登录  | L521 |
| `POST` | `/api/v1/system/exec`             | `system_exec`             | 直接执行脚本内容 — 调试/运维用                                | data*: dict                                                       | 需登录  | L531 |
| `GET`  | `/api/v1/system/exec/log`         | `system_exec_log`         | 分段读取脚本执行日志 — 与 POST /exec 配套（排障用）                | path*: str, offset?: int=0, limit?: int=\_EXEC_READ_LIMIT_DEFAULT | 需登录  | L601 |

## WiFi 管理（wifi.py）

状态/扫描/连接/断开/上行链路，共 5 条。

| 方法     | 路径                               | 处理函数              | 用途                                                                   | 入参                        | 鉴权   | 行号   |
| ------ | -------------------------------- | ----------------- | -------------------------------------------------------------------- | ------------------------- | ---- | ---- |
| `GET`  | `/api/v1/system/wifi/status`     | `wifi_status`     | 查询 WiFi 连接状态                                                         | —                         | 可选登录 | L51  |
| `GET`  | `/api/v1/system/wifi/scan`       | `wifi_scan`       | 扫描 WiFi 热点                                                           | rescan?: bool=True        | 可选登录 | L56  |
| `POST` | `/api/v1/system/wifi/connect`    | `wifi_connect`    | 连接 WiFi                                                              | body*: WifiConnectBody    | 需登录  | L67  |
| `POST` | `/api/v1/system/wifi/disconnect` | `wifi_disconnect` | 断开 WiFi                                                              | body*: WifiDisconnectBody | 需登录  | L101 |
| `POST` | `/api/v1/system/wifi/uplink`     | `wifi_uplink`     | Switch the outbound route preference without restarting the hotspot. | body*: UplinkPrefBody     | 需登录  | L134 |

## 机器人状态与模式（robot.py）

全量状态、模式切换、信息、电机复位、雷达标定，共 8 条。

| 方法     | 路径                                        | 处理函数                            | 用途                                                  | 入参          | 鉴权  | 行号   |
| ------ | ----------------------------------------- | ------------------------------- | --------------------------------------------------- | ----------- | --- | ---- |
| `GET`  | `/api/v1/status`                          | `get_status`                    | 获取机器人全量状态（聚合多源）                                     | —           | 需登录 | L36  |
| `POST` | `/api/v1/mode`                            | `set_robot_mode`                | 切换机器人顶层模式: idle / manual / mapping / navigation     | data*: dict | 需登录 | L52  |
| `GET`  | `/api/v1/robot/info`                      | `robot_info`                    | 获取机器人基本信息 + 模拟模式标识                                  | —           | 需登录 | L78  |
| `GET`  | `/api/v1/mode`                            | `get_robot_mode`                | 获取当前机器人模式                                           | —           | 需登录 | L95  |
| `POST` | `/api/v1/motor/reset`                     | `motor_reset`                   | 左右电机复位: {"side": "left"|"right"|"both"}             | data*: dict | 需登录 | L103 |
| `POST` | `/api/v1/robot/lidar-offset-calib/start`  | `start_lidar_offset_calib`      | 发起标定。body 可选 {"step": "spin"|"straight"}，缺省 "spin"。 | —           | 需登录 | L138 |
| `GET`  | `/api/v1/robot/lidar-offset-calib/status` | `get_lidar_offset_calib_status` | 标定进度与结果                                             | —           | 需登录 | L161 |
| `POST` | `/api/v1/robot/lidar-offset-calib/abort`  | `abort_lidar_offset_calib`      | 中止标定：立即停车，本次结果作废（已采的采样点不再写入）                        | —           | 需登录 | L174 |

## 设备管理（robot_device.py）

设备选项、机型/雷达类型、设备重启，共 4 条。

| 方法     | 路径                             | 处理函数                   | 用途                              | 入参          | 鉴权  | 行号   |
| ------ | ------------------------------ | ---------------------- | ------------------------------- | ----------- | --- | ---- |
| `GET`  | `/api/v1/robot/device-options` | `get_device_options`   | 设备配置页所需的全部现值与候选项（一次读全，App 一次渲染） | —           | 需登录 | L69  |
| `PUT`  | `/api/v1/robot/type`           | `set_robot_type_route` | 切换机器型号（robot_type）              | data*: dict | 需登录 | L91  |
| `PUT`  | `/api/v1/robot/lidar-type`     | `set_lidar_type_route` | 切换雷达类型（lidar_type）              | data*: dict | 需登录 | L150 |
| `POST` | `/api/v1/robot/restart`        | `restart_controller`   | 一键重启主控服务（机型 / 雷达类型改动后使其端到端生效）   | —           | 需登录 | L181 |

## 手动运动（robot_move.py）

手动移动与停止（含急停），共 2 条。

| 方法     | 路径             | 处理函数         | 用途                                | 入参               | 鉴权  | 行号  |
| ------ | -------------- | ------------ | --------------------------------- | ---------------- | --- | --- |
| `POST` | `/api/v1/move` | `move_robot` | 手动移动（linear_x/linear_y/angular_z） | data*: dict      | 需登录 | L23 |
| `POST` | `/api/v1/stop` | `stop_robot` | 停止机器人（含急停）                        | data?: dict=None | 需登录 | L69 |

## 升降控制（robot_lift.py）

升降状态查询与控制，共 2 条。

| 方法     | 路径                     | 处理函数           | 用途                      | 入参          | 鉴权  | 行号  |
| ------ | ---------------------- | -------------- | ----------------------- | ----------- | --- | --- |
| `GET`  | `/api/v1/lift/status`  | `lift_status`  | 获取升降平台状态                | —           | 需登录 | L19 |
| `POST` | `/api/v1/lift/control` | `lift_control` | 升降平台控制: cmd=0停止/1升起/2下降 | data*: dict | 需登录 | L27 |

## 导航段进度（robot_nav.py）

分段导航进度查询与设置，共 2 条。

| 方法     | 路径                             | 处理函数                   | 用途                                                    | 入参          | 鉴权  | 行号  |
| ------ | ------------------------------ | ---------------------- | ----------------------------------------------------- | ----------- | --- | --- |
| `GET`  | `/api/v1/segment_progress`     | `get_segment_progress` | 读取 /segment_progress 段进度文本（真实模式：ROS；模拟模式：robot_state） | —           | 需登录 | L27 |
| `POST` | `/api/v1/segment_progress/set` | `set_segment_progress` | 模拟模式下手动设置段进度文本（调试用）；真实模式拒绝                            | data*: dict | 需登录 | L41 |

## 地图数据主路由（map.py）

地图列表/选中/导航数据/边界/点云/编辑/缩略图，共 13 条。

| 方法       | 路径                                         | 处理函数                           | 用途                                                                  | 入参                                 | 鉴权  | 行号   |
| -------- | ------------------------------------------ | ------------------------------ | ------------------------------------------------------------------- | ---------------------------------- | --- | ---- |
| `GET`    | `/api/v1/slam/maps`                        | `slam_list_maps`               | 列出所有已保存地图                                                           | —                                  | 需登录 | L181 |
| `GET`    | `/api/v1/slam/map/select`                  | `slam_map_select`              | 选中地图（记录 selected_map，同时缓存地图元数据）                                     | name*: str                         | 需登录 | L186 |
| `GET`    | `/api/v1/slam/map/nav`                     | `slam_map_nav`                 | 可导航的全量地图 — 加载已保存地图转为占据栅格格式返回                                        | name?: str=None                    | 需登录 | L221 |
| `GET`    | `/api/v1/slam/map/boundary`                | `slam_map_boundary`            | 获取地图边界信息（面积、四个角点坐标等）                                                | name?: str=None                    | 需登录 | L308 |
| `GET`    | `/api/v1/slam/map/pointcloud`              | `slam_map_pointcloud`          | 返回 App 用的轻量 SB3D 点云预览（体素降采样，二进制 float32 XYZ）。                       | name*: str                         | 需登录 | L331 |
| `POST`   | `/api/v1/slam/map/auto-gen`                | `slam_map_auto_gen`            | 根据地图 PGM+YAML 自动生成 map_points.json、map_areas.json、map_boundary.json | name*: str, num_loc_points?: int=1 | 需登录 | L364 |
| `POST`   | `/api/v1/slam/map/add-start-end`           | `slam_map_add_start_end`       | 为已有地图补加「起点」「终点」两个标点（不影响已有其他标点）                                      | name*: str                         | 需登录 | L419 |
| `POST`   | `/api/v1/slam/map/erase`                   | `slam_map_erase`               | 擦除地图障碍 / 反向设置障碍区（手动改图，覆盖当前地图）                                       | data*: dict                        | 需登录 | L464 |
| `DELETE` | `/api/v1/slam/map`                         | `slam_delete_map`              | 删除地图                                                                | name*: str                         | 需登录 | L564 |
| `PUT`    | `/api/v1/slam/map/rename`                  | `slam_rename_map`              | 重命名地图                                                               | old_name\*: str, new_name\*: str   | 需登录 | L577 |
| `GET`    | `/api/v1/slam/map/thumbnail`               | `slam_map_thumbnail`           | 获取地图缩略图 PNG 文件                                                      | name*: str, kind?: str='2d'        | 需登录 | L591 |
| `GET`    | `/api/v1/slam/map/detail`                  | `slam_map_detail`              | 一次性获取地图详情：地图信息 + 边界 + 分区(分列) + 标点列表                                 | name?: str=None                    | 需登录 | L611 |
| `POST`   | `/api/v1/slam/map/generate-all-thumbnails` | `slam_generate_all_thumbnails` | 为所有地图生成缩略图                                                          | —                                  | 需登录 | L650 |

## 建图控制（mapSlam.py）

建图启停、地图帧、保存状态与保存，共 6 条。

| 方法     | 路径                         | 处理函数               | 用途          | 入参               | 鉴权  | 行号  |
| ------ | -------------------------- | ------------------ | ----------- | ---------------- | --- | --- |
| `GET`  | `/api/v1/slam/status`      | `slam_status`      | 查询建图状态      | —                | 公开  | L15 |
| `POST` | `/api/v1/slam/start`       | `slam_start`       | 开始建图（充电中禁止） | —                | 需登录 | L20 |
| `POST` | `/api/v1/slam/stop`        | `slam_stop`        | 停止建图（可选保存）  | save?: bool=True | 需登录 | L30 |
| `GET`  | `/api/v1/slam/map`         | `slam_map`         | 获取当前建图地图帧   | —                | 公开  | L39 |
| `GET`  | `/api/v1/slam/save/status` | `slam_save_status` | 查询地图保存状态    | —                | 公开  | L45 |
| `POST` | `/api/v1/slam/save`        | `slam_save`        | 保存当前地图      | data?: dict=None | 需登录 | L50 |

## 标点 CRUD（mapPoint.py）

地标点的增删改查，共 5 条。

| 方法       | 路径                                    | 处理函数              | 用途           | 入参                                                                                                                                                                 | 鉴权  | 行号   |
| -------- | ------------------------------------- | ----------------- | ------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------ | --- | ---- |
| `GET`    | `/api/v1/map/landmarks`               | `list_landmarks`  | 标注点列表（分页+筛选） | map_name*: str, page?: int=Query(1, ge=1), page_size?: int=Query(20, ge=1, le=200), landmark_type?: Optional[int]=Query(None), keyword?: Optional[str]=Query(None) | 需登录 | L77  |
| `GET`    | `/api/v1/map/landmarks/{landmark_id}` | `get_landmark`    | 标注点详情        | landmark_id\*: int, map_name\*: str                                                                                                                                | 需登录 | L112 |
| `POST`   | `/api/v1/map/landmarks`               | `create_landmark` | 新增标注点        | data\*: dict, map_name\*: str                                                                                                                                      | 需登录 | L123 |
| `PUT`    | `/api/v1/map/landmarks/{landmark_id}` | `update_landmark` | 编辑标注点        | landmark_id\*: int, data\*: dict, map_name\*: str                                                                                                                  | 需登录 | L170 |
| `DELETE` | `/api/v1/map/landmarks/{landmark_id}` | `delete_landmark` | 删除标注点        | landmark_id\*: int, map_name\*: str                                                                                                                                | 需登录 | L211 |


## 定位（mapLoc.py）

按需激光扫描点、TF 位姿、原点定位，共 4 条。

| 方法     | 路径                         | 处理函数                      | 用途                                             | 入参          | 鉴权  | 行号  |
| ------ | -------------------------- | ------------------------- | ---------------------------------------------- | ----------- | --- | --- |
| `GET`  | `/api/v1/slam/scan`        | `scan`                    | 按需取 ≤1000 个 2D xy 底盘系扫描点，供 App 投到 PGM 对齐设初始位姿（自动定位失败也能用）；不请求不采样 | max_points?: int=1000(上限1000) | 需登录 | L103 |
| `GET`  | `/api/v1/slam/tf_pose`     | `localization_tf_pose`    | 查询当前定位位姿（含 yaw_deg）                            | —           | 需登录 | L21 |
| `POST` | `/api/v1/slam/origin/auto` | `auto_locate_origin`      | 自动定位原点（选图并收敛）                                  | data*: dict | 需登录 | L41 |
| `POST` | `/api/v1/slam/origin`      | `set_robot_origin`        | 人工标注原点（里程计锚点语义待确认）                             | data*: dict | 需登录 | L46 |

## 分区 CRUD（mapArea.py）

区域多边形分区的增删改查，共 5 条。

| 方法       | 路径                            | 处理函数          | 用途                                               | 入参                                            | 鉴权  | 行号   |
| -------- | ----------------------------- | ------------- | ------------------------------------------------ | --------------------------------------------- | --- | ---- |
| `GET`    | `/api/v1/map/areas`           | `list_areas`  | 获取分区列表：data 直接是分区数组，无分区时为 []（不暴露文件内部备注/map_info） | map_name*: str                                | 需登录 | L70  |
| `GET`    | `/api/v1/map/areas/{area_id}` | `get_area`    | 获取单个分区                                           | area_id\*: str, map_name\*: str               | 需登录 | L81  |
| `POST`   | `/api/v1/map/areas`           | `create_area` | 新增分区                                             | data\*: dict, map_name\*: str                 | 需登录 | L92  |
| `PUT`    | `/api/v1/map/areas/{area_id}` | `update_area` | 编辑分区                                             | area_id\*: str, data\*: dict, map_name\*: str | 需登录 | L141 |
| `DELETE` | `/api/v1/map/areas/{area_id}` | `delete_area` | 删除分区                                             | area_id\*: str, map_name\*: str               | 需登录 | L182 |

## 导航（mapNav.py）

导航状态、提交目标、取消，共 3 条。

| 方法     | 路径                   | 处理函数           | 用途                    | 入参               | 鉴权  | 行号  |
| ------ | -------------------- | -------------- | --------------------- | ---------------- | --- | --- |
| `GET`  | `/api/v1/nav/status` | `nav_status`   | 查询导航状态                | —                | 需登录 | L14 |
| `POST` | `/api/v1/nav/goal`   | `nav_set_goal` | 提交 Nav2 目标，等待受理后立即回包。 | data*: dict      | 需登录 | L19 |
| `POST` | `/api/v1/nav/cancel` | `nav_cancel`   | 取消当前导航                | data?: dict=None | 需登录 | L41 |

## 日志（log.py）

操作/错误日志查询与清理、崩溃上报、自检，共 11 条。

| 方法       | 路径                                   | 处理函数                        | 用途                                   | 入参                                                                                                                                                                                                                                                                                                      | 鉴权  | 行号   |
| -------- | ------------------------------------ | --------------------------- | ------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --- | ---- |
| `GET`    | `/api/v1/log/operation`              | `get_sys_log_list`          | 获取操作日志列表（分页）                         | page?: int=Query(1, ge=1), page_size?: int=Query(20, ge=1, le=100), action_type?: Optional[str]=Query(None), module?: Optional[str]=Query(None), username?: Optional[str]=Query(None), start_time?: Optional[str]=Query(None), end_time?: Optional[str]=Query(None), result?: Optional[int]=Query(None) | 需登录 | L58  |
| `GET`    | `/api/v1/log/operation/{log_id}`     | `get_sys_log_detail`        | 获取操作日志详情                             | log_id*: int                                                                                                                                                                                                                                                                                            | 需登录 | L90  |
| `DELETE` | `/api/v1/log/operation/{log_id}`     | `delete_sys_log`            | 删除操作日志                               | log_id*: int                                                                                                                                                                                                                                                                                            | 需登录 | L99  |
| `POST`   | `/api/v1/log/operation/batch-delete` | `batch_delete_sys_logs`     | 批量删除操作日志                             | data*: dict                                                                                                                                                                                                                                                                                             | 需登录 | L108 |
| `GET`    | `/api/v1/log/error`                  | `get_sys_log_err_list`      | 获取错误日志列表（分页）                         | page?: int=Query(1, ge=1), page_size?: int=Query(20, ge=1, le=100), level?: Optional[str]=Query(None), module?: Optional[str]=Query(None), username?: Optional[str]=Query(None), start_time?: Optional[str]=Query(None), end_time?: Optional[str]=Query(None)                                           | 需登录 | L118 |
| `GET`    | `/api/v1/log/error/{log_id}`         | `get_sys_log_err_detail`    | 获取错误日志详情                             | log_id*: int                                                                                                                                                                                                                                                                                            | 需登录 | L147 |
| `DELETE` | `/api/v1/log/error/{log_id}`         | `delete_sys_log_err`        | 删除错误日志                               | log_id*: int                                                                                                                                                                                                                                                                                            | 需登录 | L156 |
| `POST`   | `/api/v1/log/error/batch-delete`     | `batch_delete_sys_log_errs` | 批量删除错误日志                             | data*: dict                                                                                                                                                                                                                                                                                             | 需登录 | L165 |
| `DELETE` | `/api/v1/log/clear`                  | `clear_all_logs`            | 清空日志                                 | log_type?: str=Query('all', description='日志类型: operation/error/all')                                                                                                                                                                                                                                    | 需登录 | L175 |
| `POST`   | `/api/v1/log/crash/report`           | `report_app_crash`          | 接收 App 闪退 / 未处理异常并落库（协议 10 § 异常日志上报） | data*: dict                                                                                                                                                                                                                                                                                             | 公开  | L211 |
| `POST`   | `/api/v1/log/error/self-test`        | `error_self_test`           | 异常上报链路自检（诊断用，勿在正常运行时调用）              | —                                                                                                                                                                                                                                                                                                       | 需登录 | L249 |

## VFD 磨盘（vfd.py）

磨盘开关/转速/频率/状态，共 4 条。

| 方法     | 路径                   | 处理函数         | 用途             | 入参          | 鉴权  | 行号  |
| ------ | -------------------- | ------------ | -------------- | ----------- | --- | --- |
| `POST` | `/api/v1/vfd/cmd`    | `vfd_cmd`    | 磨盘启停（fwd/stop） | data*: dict | 需登录 | L49 |
| `POST` | `/api/v1/vfd/speed`  | `vfd_speed`  | 设置磨盘转速（RPM）    | data*: dict | 需登录 | L62 |
| `POST` | `/api/v1/vfd/freq`   | `vfd_freq`   | 设置磨盘频率（Hz）     | data*: dict | 需登录 | L75 |
| `GET`  | `/api/v1/vfd/status` | `vfd_status` | 组装 VFD 状态：     | —           | 需登录 | L88 |

## 覆盖路径与作业参数（mapPath.py）

路径方案变体、作业宽度等参数，共 6 条。

| 方法     | 路径                          | 处理函数                    | 用途                              | 入参               | 鉴权  | 行号   |
| ------ | --------------------------- | ----------------------- | ------------------------------- | ---------------- | --- | ---- |
| `GET`  | `/api/v1/path/variants`     | `list_path_variants`    | 返回全部 24 种路径方案元数据（含推荐标识）+ 贴边补扫状态 | —                | 需登录 | L86  |
| `GET`  | `/api/v1/path/variant-info` | `get_path_variant_info` | 查询路径方案详细信息                      | variant?: int=1  | 需登录 | L96  |
| `POST` | `/api/v1/path/set-variant`  | `set_path_variant`      | 设置覆盖路径方案（0~23）                  | data*: dict      | 需登录 | L110 |
| `POST` | `/api/v1/path/next-variant` | `next_variant`          | 切换下一个路径方案                       | data?: dict=None | 需登录 | L201 |
| `POST` | `/api/v1/working/params`    | `set_working_params`    | 设置作业参数（作业宽度/机器人宽度等）             | data*: dict      | 需登录 | L235 |
| `POST` | `/api/v1/region/stats`      | `region_stats`          | 基于框选多边形估算作业段数、面积、时长（纯计算，无需 ROS） | data*: dict      | 需登录 | L283 |

## 区域作业（region.py）

区域选择、开始/停止/中止、避障/伺服模式，共 8 条。

| 方法       | 路径                             | 处理函数                    | 用途                                                           | 入参               | 鉴权  | 行号   |
| -------- | ------------------------------ | ----------------------- | ------------------------------------------------------------ | ---------------- | --- | ---- |
| `POST`   | `/api/v1/region/selected`      | `post_selected_region`  | 请求格式：                                                        | data*: dict      | 需登录 | L39  |
| `DELETE` | `/api/v1/region/selected`      | `clear_selected_region` | 清除框选区域 → 切换为"全图覆盖"模式。                                        | —                | 需登录 | L140 |
| `GET`    | `/api/v1/region/current`       | `get_current_region`    | 查看当前 robot_state 中的 grinder 快照（用于前端恢复 UI）                    | —                | 需登录 | L175 |
| `POST`   | `/api/v1/region/obstacle-mode` | `set_obstacle_mode`     | 设置避障模式：{ "mode": "stop" }（只停障，默认）/ { "mode": "detour" }（绕障）/ | data*: dict      | 需登录 | L188 |
| `POST`   | `/api/v1/region/start`         | `start_region_job`      | 开始自动作业 (region_server 0x1503)。                               | data?: dict=None | 需登录 | L226 |
| `POST`   | `/api/v1/region/stop`          | `stop_region_job`       | 停止自动作业 (region_server 0x1504)                                | —                | 需登录 | L326 |
| `POST`   | `/api/v1/region/abort`         | `abort_region_job`      | 结束作业 (region_server 0x1509)：停车 + 作废车机现场 + 清后端选区              | —                | 需登录 | L345 |
| `POST`   | `/api/v1/region/servo-mode`    | `set_servo_mode`        | 舵机/伺服模式切换（磨头升降等）。与真实主控一致：发布 /mode。                           | data*: dict      | 需登录 | L386 |

## 断点续作（resume.py）

断点状态、启动/保存/清除，共 4 条。

| 方法     | 路径                      | 处理函数            | 用途                            | 入参          | 鉴权  | 行号   |
| ------ | ----------------------- | --------------- | ----------------------------- | ----------- | --- | ---- |
| `GET`  | `/api/v1/resume/status` | `resume_status` | 获取续打状态：                       | —           | 需登录 | L66  |
| `POST` | `/api/v1/resume/start`  | `resume_start`  | 断点续打 (region_server 0x1505)   | —           | 需登录 | L101 |
| `POST` | `/api/v1/resume/save`   | `resume_save`   | 保存续打进度（前端在暂停时调用）              | data*: dict | 需登录 | L148 |
| `POST` | `/api/v1/resume/clear`  | `resume_clear`  | 清除续打进度 (region_server 0x1506) | —           | 需登录 | L174 |

## 作业参数配置（sweep_params.py）

参数分组读取/保存/重置，共 4 条。

| 方法     | 路径                                  | 处理函数                | 用途                                                         | 入参                             | 鉴权  | 行号   |
| ------ | ----------------------------------- | ------------------- | ---------------------------------------------------------- | ------------------------------ | --- | ---- |
| `GET`  | `/api/v1/config/params`             | `get_all_params`    | 全量参数：sections(\_fieldMeta) + values + defaults，前端一次拉取渲染三级树 | —                              | 需登录 | L64  |
| `GET`  | `/api/v1/config/params/{group_key}` | `get_group_params`  | 读取指定参数分组的值                                                 | group_key*: str                | 需登录 | L80  |
| `PUT`  | `/api/v1/config/params/{group_key}` | `save_group_params` | 保存指定参数分组的值                                                 | group_key\*: str, data\*: dict | 需登录 | L102 |
| `POST` | `/api/v1/config/params/reset`       | `reset_params`      | 重置参数（可按分组）                                                 | data?: dict | None=None        | 需登录 | L137 |

## 辅助设备（auxiliary.py）

辅助开关控制与状态，共 2 条。

| 方法     | 路径                    | 处理函数          | 用途                                                                        | 入参          | 鉴权  | 行号   |
| ------ | --------------------- | ------------- | ------------------------------------------------------------------------- | ----------- | --- | ---- |
| `POST` | `/api/v1/aux/control` | `aux_control` | 辅助开关控制：{ "device": "grind_lift"|"water"|"fan"|"light", "on": true|false } | data*: dict | 需登录 | L68  |
| `GET`  | `/api/v1/aux/status`  | `aux_status`  | 返回 4 个辅助开关当前状态                                                            | —           | 需登录 | L104 |

## 摄像头（camera.py）

状态/抓图/对焦/识别/设置/模型安装/视频流，共 8 条。

| 方法     | 路径                              | 处理函数                     | 用途                                                                | 入参          | 鉴权  | 行号  |
| ------ | ------------------------------- | ------------------------ | ----------------------------------------------------------------- | ----------- | --- | --- |
| `GET`  | `/api/v1/camera/status`         | `camera_status`          | Return camera availability without opening the device.            | —           | 需登录 | L24 |
| `GET`  | `/api/v1/camera/snapshot`       | `camera_snapshot`        | Return one JPEG frame with cache disabled.                        | —           | 需登录 | L30 |
| `POST` | `/api/v1/camera/focus`          | `camera_focus`           | Trigger autofocus when supported; fixed-focus cameras return 409. | —           | 需登录 | L52 |
| `GET`  | `/api/v1/camera/recognition`    | `camera_recognition`     | Latest OCR/barcode results computed on the industrial PC.         | —           | 需登录 | L61 |
| `GET`  | `/api/v1/camera/settings`       | `camera_settings`        | Recognition switches and platform model-file status.              | —           | 需登录 | L67 |
| `POST` | `/api/v1/camera/settings`       | `update_camera_settings` | 更新摄像头识别设置                                                         | data*: dict | 需登录 | L73 |
| `POST` | `/api/v1/camera/models/install` | `install_camera_models`  | 安装识别模型（异步）                                                        | —           | 需登录 | L83 |
| `GET`  | `/api/v1/camera/stream`         | `camera_stream_view`     | Stream the shared latest frame as MJPEG for browser clients.      | —           | 需登录 | L89 |

## 看板统计（sweep_statistics.py）

统计看板数据，共 1 条。

| 方法    | 路径                             | 处理函数              | 用途                                                          | 入参 | 鉴权  | 行号  |
| ----- | ------------------------------ | ----------------- | ----------------------------------------------------------- | -- | --- | --- |
| `GET` | `/api/v1/statistics/dashboard` | `dashboard_stats` | 看板页全部统计数值（结构化：device / summary / today / trends / realtime） | —  | 需登录 | L91 |

## 清扫记录（sweep.py）

清扫作业记录查询，共 1 条。

| 方法    | 路径                      | 处理函数            | 用途              | 入参             | 鉴权  | 行号  |
| ----- | ----------------------- | --------------- | --------------- | -------------- | --- | --- |
| `GET` | `/api/v1/sweep/records` | `sweep_records` | 最近清扫记录（按开始时间倒序） | limit?: int=20 | 需登录 | L17 |

## 任务管理（task.py）

任务 CRUD、执行控制、进度/报告/日志，共 18 条。

| 方法       | 路径                                         | 处理函数               | 用途                                      | 入参                                                                   | 鉴权  | 行号   |
| -------- | ------------------------------------------ | ------------------ | --------------------------------------- | -------------------------------------------------------------------- | --- | ---- |
| `GET`    | `/api/v1/tasks`                            | `list_tasks`       | 任务列表（分页 + 状态 + 关键词）                     | status?: str='', keyword?: str='', page?: int=1, page_size?: int=20  | 需登录 | L98  |
| `GET`    | `/api/v1/tasks/current/progress`           | `current_progress` | 当前执行任务进度                                | —                                                                    | 需登录 | L118 |
| `GET`    | `/api/v1/tasks/{task_id}`                  | `get_task`         | 任务详情（含 waypoints + actions）             | task_id*: int                                                        | 需登录 | L124 |
| `GET`    | `/api/v1/tasks/all/works`                  | `list_all_works`   | 工作记录（可按任务过滤）                            | task_id?: Optional[int]=None, limit?: int=100                        | 需登录 | L133 |
| `GET`    | `/api/v1/tasks/{task_id}/works`            | `list_task_works`  | 单任务工作记录                                 | task_id*: int, limit?: int=100                                       | 需登录 | L148 |
| `GET`    | `/api/v1/tasks/{task_id}/logs`             | `list_task_logs`   | 任务日志（可按某次执行过滤）                          | task_id*: int, work_id?: Optional[int]=None, limit?: int=200         | 需登录 | L159 |
| `GET`    | `/api/v1/tasks/{task_id}/report`           | `task_report`      | 任务报告 = 详情 + 最近 20 条 works + 统计          | task_id*: int                                                        | 需登录 | L175 |
| `POST`   | `/api/v1/tasks`                            | `create_task`      | 创建任务（含途经点+动作，事务式）                       | req\*: Request, body\*: TaskCreateModel                              | 需登录 | L204 |
| `PUT`    | `/api/v1/tasks/{task_id}`                  | `update_task`      | 修改任务（运行中禁止）                             | task_id\*: int, req\*: Request, body\*: TaskUpdateModel              | 需登录 | L225 |
| `DELETE` | `/api/v1/tasks/{task_id}`                  | `delete_task`      | 删除任务（运行中禁止）                             | task_id\*: int, req\*: Request                                       | 需登录 | L246 |
| `POST`   | `/api/v1/tasks/{task_id}/duplicate`        | `duplicate_task`   | 复制任务（途经点+动作原样复制，new_name 默认 原名_副本）      | task_id\*: int, req\*: Request, body?: Optional[DuplicateModel]=None | 需登录 | L265 |
| `POST`   | `/api/v1/tasks/{task_id}/start`            | `start_task`       | 启动任务                                    | task_id\*: int, req\*: Request                                       | 需登录 | L290 |
| `PUT`    | `/api/v1/tasks/{task_id}/pause`            | `pause_task`       | 暂停任务                                    | task_id\*: int, req\*: Request                                       | 需登录 | L310 |
| `PUT`    | `/api/v1/tasks/{task_id}/resume`           | `resume_task`      | 继续任务                                    | task_id\*: int, req\*: Request                                       | 需登录 | L326 |
| `PUT`    | `/api/v1/tasks/{task_id}/end`              | `end_task`         | 手动结束任务                                  | task_id\*: int, req\*: Request                                       | 需登录 | L342 |
| `POST`   | `/api/v1/tasks/{task_id}/confirm-step`     | `confirm_step`     | 确认当前步骤完成（step_auto=0 等待确认时用）            | task_id\*: int, req\*: Request                                       | 需登录 | L358 |
| `POST`   | `/api/v1/tasks/{task_id}/confirm-complete` | `confirm_complete` | 前端确认任务全部完成（兜底：强制置为 completed，当运行态不一致时用） | task_id\*: int, req\*: Request                                       | 需登录 | L374 |
| `PUT`    | `/api/v1/tasks/{task_id}/select-waypoint`  | `select_waypoint`  | 跳到指定途经点（高级功能：直接切换 item_index 并重新发导航）    | task_id\*: int, req\*: Request, body\*: SelectWaypointModel          | 需登录 | L395 |

## WebSocket（ws.py）

实时状态推送与客户端指令通道，共 1 条。

| 方法          | 路径    | 处理函数                 | 用途                  | 入参                    | 鉴权      | 行号  |
| ----------- | ----- | -------------------- | ------------------- | --------------------- | ------- | --- |
| `WEBSOCKET` | `/ws` | `websocket_endpoint` | WebSocket 连接端点（无鉴权） | websocket*: WebSocket | 无鉴权(WS) | L42 |
