# 洛科智能 App 服务端接口调用文档

> 本文档基于当前工程源码整理，覆盖 App 对车机服务端（FastAPI）发起的全部 HTTP 接口与 WebSocket 通信。
> 每个接口写明：调用方法、路径、客户端函数、请求参数、响应字段、调用页面，并尽量给出请求/响应示例。
>
> 接口封装目录：`common/api/robot-http/`、`common/api/robot-ws/`
> 地图接口的协议细节另见 [map-api.md](./map-api.md)。

---

## 0. 快速索引（按功能找接口）

| 功能 | 方法 | 路径 | 关键参数 | 说明 |
|---|---|---|---|---|
| **开灯 / 关灯（灯光）** | POST | `/aux/control` | `device="light"`、`on=true/false` | 见 [5.3 灯光控制](#53-post-auxcontrol--灯光控制) |
| **喷淋 / 洒水** | POST | `/aux/control` | `device="water"`、`on=true/false` | 见 5.4 |
| **风机** | POST | `/aux/control` | `device="fan"`、`on=true/false` | 见 5.5 |
| **打磨升降（辅助）** | POST | `/aux/control` | `device="grind_lift"`、`on=true/false` | 见 5.6 |
| **升降控制（实际使用）** | WS | `ws://.../ws` | `action="lift"`、`cmd=0/1/2` | 见 13.2 |
| **磨盘启停** | POST | `/vfd/cmd` | `cmd="fwd"/"stop"` | 见 5.2 |
| **磨盘转速** | POST | `/vfd/speed` | `speed=0~1500` | 见 5.1 |
| 登录 | POST | `/auth/login` | `username`、`password(MD5)` | 见 3.1 |
| 退出 | POST | `/auth/logout` | 无 | 见 3.2 |
| 当前用户 | GET | `/auth/me` | 无 | 见 3.3 |
| 修改密码 | PUT | `/auth/password` | `old_password`、`new_password`（均 MD5） | 见 3.4 |
| 管理口令校验 | POST | `/auth/verify-safety` | `password(MD5)` | 见 3.5 |
| 用户列表 | GET | `/auth/users` | 无 | 见 3.6 |
| 新增用户 | POST | `/auth/users` | `username`、`password(MD5)`、`nickname`、`role` | 见 3.7 |
| 修改用户 | PUT | `/auth/users/{id}` | `role`/`nickname`/`password`/`status` | 见 3.8 |
| 删除用户 | DELETE | `/auth/users/{id}` | 路径 `id` | 见 3.9 |
| 环境自检 | GET | `/system/selfcheck` | 无 | 见 4.1 |
| 一键修复 | POST | `/system/selfcheck/repair` | 无 | 见 4.2 |
| WiFi 状态 | GET | `/system/wifi/status` | 无 | 见 4.3 |
| 扫描 WiFi | GET | `/system/wifi/scan` | `rescan` | 见 4.4 |
| 连接 WiFi | POST | `/system/wifi/connect` | `ssid`、`password`、`hidden` | 见 4.5 |
| 断开 WiFi | POST | `/system/wifi/disconnect` | `ssid`、`forget` | 见 4.6 |
| 出网策略 | POST | `/system/wifi/uplink` | `mode` | 见 4.7 |
| 版本信息 | GET | `/system/version` | 无 | 见 4.8 |
| 检查更新 | POST | `/system/update/check` | 无 | 见 4.9 |
| 触发升级 | POST | `/system/update/apply` | 无 | 见 4.10 |
| 全量参数 | GET | `/config/params` | 无 | 见 6.1 |
| 保存参数分组 | PUT | `/config/params/{groupKey}` | `values` | 见 6.2 |
| 恢复参数默认值 | POST | `/config/params/reset` | `group_key` | 见 6.3 |
| 设备配置选项 | GET | `/robot/device-options` | 无 | 见 6.4 |
| 机器人信息 | GET | `/robot/info` | 无 | 见 6.5 |
| 切换机型 | PUT | `/robot/type` | `robot_type` | 见 6.6 |
| 切换雷达类型 | PUT | `/robot/lidar-type` | `lidar_type` | 见 6.7 |
| 重启主控 | POST | `/robot/restart` | 无 | 见 6.8 |
| 雷达纠偏-开始 | POST | `/robot/lidar-offset-calib/start` | `step` | 见 6.9 |
| 雷达纠偏-进度 | GET | `/robot/lidar-offset-calib/status` | 无 | 见 6.10 |
| 雷达纠偏-中止 | POST | `/robot/lidar-offset-calib/abort` | 无 | 见 6.11 |
| TF 位姿 | GET | `/slam/tf_pose` | 无 | 见 7.1 |
| 激光扫描点 | GET | `/slam/scan` | 无 | 见 7.2 |
| 手动设原点 | POST | `/slam/origin` | `map_name`、`x`、`y`、`theta` | 见 7.3 |
| 全局自动定位 | POST | `/slam/origin/auto` | `map_name` | 见 7.4 |
| 开始建图 | POST | `/slam/start` | 无 | 见 8.1 |
| 停止建图 | POST | `/slam/stop` | `save` | 见 8.2 |
| 建图中保存 | POST | `/slam/save` | `name?` | 见 8.3 |
| SLAM 状态 | GET | `/slam/status` | 无 | 见 8.4 |
| 实时建图栅格 | GET | `/slam/map` | 无 | 见 8.5 |
| 保存进度 | GET | `/slam/save/status` | 无 | 见 8.6 |
| 地图列表 | GET | `/slam/maps` | 无 | 见 9.1 |
| 地图栅格 | GET | `/slam/map/nav` | `name` | 见 9.2 |
| 地图缩略图 | GET | `/slam/map/thumbnail` | `name`、`kind` | 见 9.3 |
| 选中地图 | GET | `/slam/map/select` | `name` | 见 9.4 |
| 重命名地图 | PUT | `/slam/map/rename` | `old_name`、`new_name` | 见 9.5 |
| 删除地图 | DELETE | `/slam/map` | `name` | 见 9.6 |
| 地图详情 | GET | `/slam/map/detail` | `name` | 见 9.7 |
| 地图擦除/补障 | POST | `/slam/map/erase` | `name`、`shapes`、`paint_rects`、`erase_unknown` | 见 9.8 |
| 分区列表 | GET | `/map/areas` | `map_name` | 见 10.1 |
| 新增分区 | POST | `/map/areas` | `map_name`、`name`、`type`、`points`、`visible` | 见 10.2 |
| 修改分区 | PUT | `/map/areas/{areaId}` | `map_name` + body | 见 10.3 |
| 删除分区 | DELETE | `/map/areas/{areaId}` | `map_name` | 见 10.4 |
| 当前作业快照 | GET | `/region/current` | 无 | 见 11.1 |
| 提交框选区域 | POST | `/region/selected` | `frame_id`、`points` | 见 11.2 |
| 清除框选 | DELETE | `/region/selected` | 无 | 见 11.3 |
| 开始/继续作业 | POST | `/region/start` | `seg_from?`、`seg_to?`、`timeout?` | 见 11.4 |
| 暂停作业 | POST | `/region/stop` | 无 | 见 11.5 |
| 结束作业 | POST | `/region/abort` | 无 | 见 11.6 |
| 停障开关 | POST | `/region/obstacle-mode` | `mode` | 见 11.7 |
| 作业参数 | POST | `/working/params` | `working_width` 等 | 见 11.8 |
| 路径方案 | POST | `/path/set-variant` | `variant`、`edge_sweep?` | 见 11.9 |
| 研磨压力 | PUT | `/config/params/grinder_1_3_2` | `values.grind_pressure` | 见 11.10 |
| 探活 | GET | `/status` | 无 | 见 12.1 |
| 首页看板统计 | GET | `/statistics/dashboard` | 无 | 见 12.2 |
| 急停（HTTP 兜底） | POST | `/stop` | `emergency` | 见 12.3 |
| 遥控点动（HTTP 兜底） | POST | `/move` | `linear_x`、`linear_y`、`angular_z` | 见 12.4 |

---

## 1. 通信基础

### 1.1 车机地址

| 项 | 值 |
|---|---|
| HTTP 地址 | `http://{host}:{port}` |
| 默认车机热点 IP | `192.168.90.1` |
| 默认端口 | `8000` |
| 统一前缀 | `/api/v1` |
| WebSocket 地址 | `ws://{host}:{port}/ws` |
| 地址设置函数 | `setHost(host, port)`（登录成功后调用，全局生效） |

完整 URL 示例：

```
http://192.168.90.1:8000/api/v1/auth/login
http://192.168.90.1:8000/api/v1/aux/control
```

### 1.2 统一请求封装

所有 HTTP 调用都经过 `request(path, opts)`，业务模块只拼接 `path`：

```ts
request<T>(path, {
  method?: 'GET' | 'POST' | 'PUT' | 'DELETE',
  data?: UTSJSONObject | null,   // 请求体
  noAuth?: boolean,              // 跳过 token 注入（仅登录接口）
  timeout?: number,              // 毫秒，默认 15000
  noKickOn401?: boolean,         // 401 当业务错误，不踢回登录页
  silent?: boolean               // 失败不打印 console.error
})
```

便捷函数：

| 函数 | 说明 |
|---|---|
| `get(path, opts)` | GET |
| `post(path, data, opts)` | POST，`data` 为请求体 |
| `put(path, data, opts)` | PUT |
| `del(path, opts)` | DELETE |

- 请求头固定带 `Content-Type: application/json`
- 非 `noAuth` 请求自动注入 `Authorization: Bearer <token>`
- 成功时 resolve 响应体的 `data` 字段；失败时 reject `Error(message)`

### 1.3 鉴权与密码

| 项 | 约定 |
|---|---|
| 登录返回 | JWT `token` + 用户信息 |
| 后续鉴权 | `Authorization: Bearer <token>` |
| 密码处理 | 前端先 `MD5(明文)` 转 32 位小写 hex，再提交 |
| 401 行为 | 默认视为登录失效：立即清登录态并回登录页 |
| 管理口令错误 | `/auth/verify-safety` 后端用 401/429 表示，设置 `noKickOn401`，不踢登录 |

> 注意：密码字段传的都是 MD5 后的 32 位小写字符串，不是明文。
> 例如明文 `123456` → `e10adc3949ba59abbe56e057f20f883e`。

### 1.4 响应格式

后端统一返回：

```json
{ "status": "success", "message": "", "data": { } }
```

成功示例：

```json
{
  "status": "success",
  "message": "",
  "data": { "available": true, "is_mapping": false }
}
```

失败示例：

```json
{
  "status": "error",
  "message": "车机正在作业中，无法开始建图",
  "data": null
}
```

客户端判定：

| 情况 | 处理 |
|---|---|
| HTTP 401 且未设 `noKickOn401` | 清登录态、踢回登录页 |
| HTTP >= 400 | reject，message 优先取后端 `message` |
| `status == "success"` 或 `"ok"` | resolve `data` |
| `status == "error"` | reject `message` |
| 网络失败 | reject「无法连接车机…」，触发离线计时 |

### 1.5 HTTP 状态码约定

| 状态码 | 含义 |
|---|---|
| 400 | 参数错误 |
| 401 | token 失效 / 口令校验失败 |
| 404 | 地图 / 文件不存在 |
| 409 | 车机运行态冲突 |
| 502 | 下发车机指令失败 |

### 1.6 超时一览

| 超时 | 接口 |
|---|---|
| 3s | `POST /auth/logout`、`GET /status` 探活 |
| 8s | `GET /slam/tf_pose`、`GET /slam/scan` |
| 15s | 默认值（多数接口） |
| 25s | `GET /system/selfcheck` |
| 30s | `GET /config/params`、`GET /slam/map/nav`、`POST /slam/map/erase`、`POST /system/update/*`、`POST /robot/restart`、`POST /robot/lidar-offset-calib/*` |
| 45s | `GET /system/wifi/scan` |
| 60s | `PUT /robot/type`、`PUT /robot/lidar-type` |
| 95s | `POST /system/wifi/connect` |
| 160s | `POST /system/wifi/uplink` |
| 180s | `POST /slam/origin`、`POST /slam/origin/auto`、`PUT /config/params/{group}`、`POST /config/params/reset` |
| 300s | `POST /system/selfcheck/repair` |

---

## 2. 认证与用户管理

代码位置：[auth.uts](../common/api/robot-http/auth.uts)

### 2.1 POST `/auth/login` —— 登录

- 函数：`login(host, port, username, password)`
- 场景：登录页
- 鉴权：无（`noAuth: true`）
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `username` | string | 是 | 用户名 |
| `password` | string | 是 | `MD5(明文密码)` |

请求示例：

```http
POST /api/v1/auth/login
Content-Type: application/json

{
  "username": "admin",
  "password": "e10adc3949ba59abbe56e057f20f883e"
}
```

响应 `data`：

| 字段 | 类型 | 说明 |
|---|---|---|
| `token` | string | JWT |
| `user.id` | number | 用户 ID |
| `user.username` | string | 用户名 |
| `user.nickname` | string | 昵称 |
| `user.role` | number | 1=管理员，2=操作员，3=只读 |
| `user.status` | number | 1=正常，0=禁用 |

响应示例：

```json
{
  "status": "success",
  "message": "",
  "data": {
    "token": "eyJhbGciOiJIUzI1NiIs...",
    "user": { "id": 1, "username": "admin", "nickname": "管理员", "role": 1, "status": 1 }
  }
}
```

登录成功后前端会：保存 token → 记录车机 IP/端口 → `setHost` → 建立 WebSocket。

### 2.2 POST `/auth/logout` —— 退出登录

- 函数：`logout()`
- 鉴权：有
- 请求体：无
- 超时：3s（审计接口，失败不影响本地退出）
- 说明：后端只记审计日志；前端无论成功与否都会清除本地登录态

### 2.3 GET `/auth/me` —— 当前用户

- 函数：`fetchMe()` / `fetchCurrentUser()`
- 鉴权：有
- 参数：无
- 响应 `data`：

```json
{
  "user": {
    "id": 1, "username": "admin", "nickname": "管理员",
    "role": 1, "status": 1, "created_at": "2026-01-01 10:00:00"
  }
}
```

### 2.4 PUT `/auth/password` —— 修改密码

- 函数：`changePassword(oldPassword, newPassword)`
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `old_password` | string | 是 | `MD5(旧密码)` |
| `new_password` | string | 是 | `MD5(新密码)` |

### 2.5 POST `/auth/verify-safety` —— 管理口令二次确认

- 函数：`verifySafetyPassword(password)`
- 特性：`noKickOn401: true`，口令错误不会被当作登录失效
- 场景：高级设置等敏感操作前校验
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `password` | string | 是 | `MD5(管理口令)` |

- 说明：
  - 所有角色都要输入；口令错误回 **401**（App 设 `noKickOn401`，不踢登录、只提示错误）。
  - **默认管理口令 `989898`**（App 传 `MD5("989898")` = `90bed51510b09ad5d325d8d174fa616c`）。
    curl 调试可直接传明文或 MD5 串，后端统一按 MD5 校验。
  - 可用环境变量 `RS_APP_BRIDGE_SAFETY_PASSWORD` 覆盖默认口令（明文或 MD5 串均可）。
  - 连续错误达 5 次锁定 60s（回 429），期间正确口令也被拒；输对一次即清零计数。
- 响应：成功 `{"status":"success","message":"验证通过"}`；失败 `{"status":"error","message":...}`

### 2.6 GET `/auth/users` —— 用户列表

- 函数：`fetchUsers()`
- 鉴权：管理员
- 参数：无
- 响应 `data`：

```json
{
  "users": [
    { "id": 1, "username": "admin", "nickname": "管理员", "role": 1, "status": 1, "created_at": "2026-01-01 10:00:00" }
  ]
}
```

### 2.7 POST `/auth/users` —— 新增用户

- 函数：`createUser(username, password, nickname, role)`
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `username` | string | 是 | 用户名 |
| `password` | string | 是 | `MD5(明文)` |
| `nickname` | string | 是 | 为空时前端用用户名回填 |
| `role` | number | 是 | 1/2/3 |

### 2.8 PUT `/auth/users/{id}` —— 修改用户

- 函数：
  - `updateUserInfo(id, nickname, role, password)` —— 改资料/角色/密码
  - `updateUserStatus(id, enabled)` —— 启用/禁用
  - `resetUserPassword(id, password)` —— 重置密码
- 路径参数：`id`（用户 ID）
- 请求体（按场景携带）：

| 字段 | 类型 | 说明 |
|---|---|---|
| `role` | number | 角色，改资料时必带 |
| `nickname` | string | 非空时提交 |
| `password` | string | 非空时提交，值为 `MD5(明文)` |
| `status` | number | 1=启用，0=禁用 |

示例（禁用账号）：

```http
PUT /api/v1/auth/users/3
Content-Type: application/json
Authorization: Bearer <token>

{ "status": 0 }
```

### 2.9 DELETE `/auth/users/{id}` —— 删除用户

- 函数：`deleteUser(id)`
- 路径参数：`id`

---

## 3. 系统设置

代码位置：[system.uts](../common/api/robot-http/system.uts)

### 3.1 GET `/system/selfcheck` —— 环境自检

- 函数：`fetchSelfCheck()`
- 超时：25s
- 参数：无
- 响应 `data`：

| 字段 | 类型 | 说明 |
|---|---|---|
| `timestamp` | string | 自检时间 |
| `elapsed_ms` | number | 耗时 |
| `simulation` | boolean | 是否仿真 |
| `device_id` / `device_no` | string | 设备标识 |
| `summary` | object | `{ total, pass, warn, fail, skip, level }` |
| `categories` | array | 分类自检项 |

`categories[i]` 结构：

```json
{
  "key": "ros",
  "name": "ROS 节点",
  "pass": 5, "warn": 1, "fail": 0, "skip": 0,
  "items": [
    { "key": "lidar", "name": "雷达节点", "status": "pass", "value": "running", "detail": "", "hint": "" }
  ]
}
```

`status` 取值：`pass` / `warn` / `fail` / `skip`。

### 3.2 POST `/system/selfcheck/repair` —— 一键修复

- 函数：`repairSelfCheck()`
- 超时：300s（最坏数分钟）
- 请求体：无
- 响应 `data`：

| 字段 | 说明 |
|---|---|
| `timestamp` | 修复时间 |
| `elapsed_ms` | 耗时 |
| `service_restart` | `true` 表示已安排重启主控 |
| `actions` | `[{ key, name, status, detail }]`，status：`done`/`skip`/`fail` |
| `selfcheck` | 修复后重新自检的结果；重启场景可能为 `null` |

### 3.3 GET `/system/wifi/status` —— 车机 WiFi 状态

- 函数：`fetchWifiStatus()`
- 参数：无
- 响应 `data`：

| 字段 | 说明 |
|---|---|
| `ap` | `{ iface, active, ssid, address }` 车机热点 |
| `sta` | `{ iface, exists, active, connection, ssid, address, signal, rate, saved }` 上行 WiFi |
| `uplink` | `{ iface, gateway, kind, label }`，kind：`wifi`/`4g`/`ethernet`/`none` |
| `uplink_pref` | `auto` / `wifi` / `4g` |
| `saved` | `[{ name, ssid, active, autoconnect }]` 已保存网络 |

### 3.4 GET `/system/wifi/scan` —— 扫描现场 WiFi

- 函数：`scanWifi(rescan = true)`
- 超时：45s
- 查询参数：

| 参数 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `rescan` | boolean | 否 | 默认 `true`，是否触发重新扫描 |

- 响应 `data`：

| 字段 | 说明 |
|---|---|
| `iface` | 网卡名 |
| `networks` | `[{ ssid, signal, security, secure, in_use, saved }]` |
| `message` | 非空表示扫描不可用原因（如 `wlan1` 不存在） |

### 3.5 POST `/system/wifi/connect` —— 连接现场 WiFi

- 函数：`connectWifi(ssid, password, hidden = false)`
- 超时：95s（等 DHCP）
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `ssid` | string | 是 | WiFi 名称 |
| `password` | string | 是 | WiFi 密码（明文） |
| `hidden` | boolean | 是 | 是否隐藏网络 |

- 响应 `data`：同 `/system/wifi/status`

### 3.6 POST `/system/wifi/disconnect` —— 断开 / 忘记 WiFi

- 函数：`disconnectWifi(ssid, forget = false)`
- 超时：30s
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `ssid` | string | 是 | WiFi 名称 |
| `forget` | boolean | 是 | `true` 同时删除保存的配置 |

- 响应 `data`：同 `/system/wifi/status`

### 3.7 POST `/system/wifi/uplink` —— 切换出网策略

- 函数：`setWifiUplink(mode)`
- 超时：160s
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `mode` | string | 是 | `auto` / `wifi` / `4g` |

- 响应 `data`：同 `/system/wifi/status`

### 3.8 GET `/system/version` —— 版本信息

- 函数：`fetchVersion()`
- 参数：无
- 响应 `data`：

```json
{
  "version": "1.2.0",
  "remote_version": "1.3.0",
  "update_available": true,
  "update_status": "idle",
  "update_message": "",
  "upgrade_api_url": "http://..."
}
```

### 3.9 POST `/system/update/check` —— 检查更新

- 函数：`checkUpdate()`
- 超时：30s
- 请求体：无
- 响应 `data`：

```json
{ "current_version": "1.2.0", "remote_version": "1.3.0", "update_available": true, "changelog": "..." }
```

### 3.10 POST `/system/update/apply` —— 触发升级

- 函数：`applyUpdate()`
- 超时：30s
- 请求体：无
- 说明：返回成功代表已受理，升级进度通过 WebSocket `upgrade_status` 推送

---

## 4. 遥控：磨盘

代码位置：[control.uts](../common/api/robot-http/control.uts)

### 4.1 POST `/vfd/speed` —— 设置磨盘转速

- 函数：`setVfdSpeed(rpm)`（control.uts、region.uts 各有一份）
- 场景：遥控页调速、自动作业页设置转速
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `speed` | number | 是 | 目标转速，0~1500 RPM |

示例：

```http
POST /api/v1/vfd/speed
Authorization: Bearer <token>
Content-Type: application/json

{ "speed": 1200 }
```

### 4.2 POST `/vfd/cmd` —— 启动 / 停止磨盘

- 函数：`vfdStart()` / `vfdStop()`
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `cmd` | string | 是 | `fwd`（正转启动）/ `stop`（停止） |

示例（启动）：

```json
{ "cmd": "fwd" }
```

示例（停止）：

```json
{ "cmd": "stop" }
```

---

## 5. 遥控：辅助设备（含灯光）

代码位置：[control.uts](../common/api/robot-http/control.uts)
页面位置：[remote-view.uvue](../pages/index/components/remote-view.uvue)

### 5.1 接口总说明

辅助设备全部走同一个接口：

```http
POST /api/v1/aux/control
Authorization: Bearer <token>
Content-Type: application/json

{ "device": "<设备名>", "on": true }
```

请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `device` | string | 是 | 设备名，见下表 |
| `on` | boolean | 是 | `true`=开启，`false`=关闭 |

设备名对照：

| App 按钮 | `device` 值 | 含义 |
|---|---|---|
| 磨盘 | —— | 不走本接口，走 `/vfd/cmd` |
| 喷淋 | `water` | 喷淋 / 洒水 |
| **灯光** | **`light`** | **照明灯开 / 关** |
| 风机 | `fan` | 风机 / 吸尘 |
| 打磨升降（辅助位） | `grind_lift` | 打磨头升降；当前 App 的升降操作实际走 WebSocket `lift` |

响应 `data`：返回控制后的 4 个开关全量状态：

```json
{
  "aux": {
    "grind_lift": false,
    "water": false,
    "light": true,
    "fan": false
  }
}
```

客户端函数：`setAux(device, on)`，返回 `{ grindLift, water, light, fan }`。

### 5.2 POST `/aux/control` —— 磨盘辅助升降

- 函数：`setAux('grind_lift', on)`
- 请求体：

```json
{ "device": "grind_lift", "on": true }
```

- 说明：接口支持该设备；当前 App 打磨头升降主要在遥控页通过 WebSocket `lift` 指令控制，`grind_lift` 更多用于状态回显。

### 5.3 POST `/aux/control` —— 灯光控制

- 函数：`setAux('light', on)`
- 场景：遥控页「功能」卡片 →「灯光」按钮
- 交互流程：
  1. 点击「灯光」按钮，读取当前状态
  2. 乐观更新 UI（先变色，不等接口）
  3. 调用 `POST /aux/control`，`device` 固定为 `light`，`on` 取反后的目标状态
  4. 用响应里的 `aux` 四个开关值刷新 UI
  5. 失败则回滚 UI 并 toast「设备控制失败」
- 开灯请求示例：

```http
POST /api/v1/aux/control
Authorization: Bearer <token>
Content-Type: application/json

{ "device": "light", "on": true }
```

- 关灯请求示例：

```json
{ "device": "light", "on": false }
```

- 响应示例：

```json
{
  "status": "success",
  "message": "",
  "data": {
    "aux": { "grind_lift": false, "water": false, "light": true, "fan": false }
  }
}
```

- 状态回显：WebSocket `ws_status` 帧里的 `aux.light` 也会同步灯光状态（`aux.water`=喷淋、`aux.fan`=风机），页面以状态帧为准回显按钮。

### 5.4 POST `/aux/control` —— 喷淋 / 洒水

- 函数：`setAux('water', on)`
- 场景：遥控页「喷淋」按钮（UI key 为 `spray`，实际下发 `water`）
- 请求体：

```json
{ "device": "water", "on": true }
```

- 响应：同 5.1（`aux` 全量状态）

### 5.5 POST `/aux/control` —— 风机

- 函数：`setAux('fan', on)`
- 场景：遥控页「风机」按钮
- 请求体：

```json
{ "device": "fan", "on": true }
```

- 响应：同 5.1（`aux` 全量状态）

### 5.6 辅助开关状态字段说明

| 字段 | 类型 | 说明 |
|---|---|---|
| `aux.grind_lift` | boolean | 打磨升降状态 |
| `aux.water` | boolean | 喷淋状态 |
| `aux.light` | boolean | 灯光状态 |
| `aux.fan` | boolean | 风机状态 |

> 页面读取容错：字段缺失时按 `false` 处理。

---

## 6. 参数与设备配置

代码位置：[params.uts](../common/api/robot-http/params.uts)

### 6.1 GET `/config/params` —— 全量参数

- 函数：`fetchAllParams()`
- 超时：30s
- 参数：无
- 响应 `data`：

| 字段 | 类型 | 说明 |
|---|---|---|
| `simulation` | boolean | 是否仿真 |
| `sections` | object | 分区元信息 |
| `values` | object | 当前值，以分组 key 索引 |
| `defaults` | object | 默认值，以分组 key 索引 |

结构示例：

```json
{
  "simulation": false,
  "sections": { "grinder_1_3_2": { "name": "研磨参数" } },
  "values": { "grinder_1_3_2": { "grind_pressure": 120 } },
  "defaults": { "grinder_1_3_2": { "grind_pressure": 100 } }
}
```

### 6.2 PUT `/config/params/{groupKey}` —— 保存单个分组

- 函数：`saveGroupParams(groupKey, values)`
- 超时：180s（保存会重启雷达/底盘节点）
- 路径参数：`groupKey`（分组 key）
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `values` | object | 是 | 该分组的参数键值对 |

示例：

```http
PUT /api/v1/config/params/grinder_1_3_2
Content-Type: application/json

{ "values": { "grind_pressure": 120 } }
```

### 6.3 POST `/config/params/reset` —— 恢复分组默认值

- 函数：`resetParams(groupKey)`
- 超时：180s
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `group_key` | string | 是 | 分组 key |

### 6.4 GET `/robot/device-options` —— 设备配置选项

- 函数：`fetchDeviceOptions()`
- 参数：无
- 响应 `data`：

| 字段 | 说明 |
|---|---|
| `version` | 版本 |
| `robot_type` / `lidar_type` | 当前机型 / 雷达类型 |
| `models` / `lidars` | 候选项 `[{ value, label }]` |
| `lidar_net_iface` + `lidar_net_iface_options` | 雷达网卡及候选项 |
| `chassis_serial_port` + `chassis_serial_port_options` | 底盘串口及候选项 |
| `chassis_serial_baud` + `baud_options` | 波特率及候选项 |

### 6.5 GET `/robot/info` —— 机器人信息

- 函数：`fetchRobotInfo()`
- 参数：无
- 响应 `data`：`{ robot_type, robot_model }`
- 场景：首页侧边栏底部展示机型

### 6.6 PUT `/robot/type` —— 切换机器型号

- 函数：`setRobotType(value)`
- 超时：60s
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `robot_type` | string | 是 | 目标机型 |

### 6.7 PUT `/robot/lidar-type` —— 切换雷达类型

- 函数：`setLidarType(value)`
- 超时：60s
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `lidar_type` | string | 是 | 目标雷达类型 |

### 6.8 POST `/robot/restart` —— 重启主控

- 函数：`restartController()`
- 超时：30s
- 请求体：无
- 说明：接口先回包，约 4 秒后真正重启

### 6.9 POST `/robot/lidar-offset-calib/start` —— 发起雷达纠偏标定

- 函数：`startLidarCalib(step)`
- 超时：30s
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `step` | string | 是 | `spin`（原地自转标雷达偏移）/ `straight`（直行标斜走角与漂移） |

- 响应 `data`：标定状态

| 字段 | 说明 |
|---|---|
| `running` | 是否运行中 |
| `step` / `phase` | 当前步骤 / 阶段 |
| `message` / `error` | 提示 / 错误 |
| `progress` | `{ turn_deg, target_deg, samples, elapsed, yaw_deg, buckets, sector_min, dist_m, target_m }` |
| `result` | 结果（可能为 null） |

### 6.10 GET `/robot/lidar-offset-calib/status` —— 查询标定进度

- 函数：`fetchLidarCalibStatus()`
- 参数：无
- 响应 `data`：同 6.9 的标定状态

### 6.11 POST `/robot/lidar-offset-calib/abort` —— 中止标定

- 函数：`abortLidarCalib()`
- 超时：30s
- 请求体：无

---

## 7. 定位 / 原点

代码位置：[origin.uts](../common/api/robot-http/origin.uts)

### 7.1 GET `/slam/tf_pose` —— 当前 TF 位姿

- 函数：`fetchTfPose()`
- 超时：8s，静默失败（老固件可能 404，返回 `available=false`）
- 参数：无
- 响应 `data`（`x/y/yaw` 为**机器人当前位姿 map→base**）：

```json
{ "available": true, "frame_id": "map", "x": 1.23, "y": 4.56, "yaw": 0.78, "yaw_deg": 44.7, "age_sec": 0.2 }
```

- 语义：来自 relocalization 发布的 `/global_pose`，机器人一动位姿就变，接口每次读 1s 内的最新值。
  没有有效位姿（未定位）时返回 `available=false`，App 静默失败。

### 7.2 GET `/slam/scan` —— 激光扫描点

- 函数：`fetchScanPoints()`
- 超时：8s，静默失败
- 参数：`max_points`（可选，int，默认 1000，上限 1000；再多 App 匹配也用不上）
- 响应 `data`：

```json
{ "available": true, "points": [[1.0, 2.0], [1.1, 2.1]], "frame": "base_footprint", "count": 2 }
```

- 用途：App 拿当前一帧扫描点与 PGM 对齐，反算初始位姿后调 `POST /slam/origin`。
- **坐标（关键）**：点始终是「底盘系」——以机器人为原点、x 朝前的二维偏移。App 用
  `world = center(x,y) + R(yaw)·p` 把点投到 PGM(map) 系再与墙体打分，因此后端给底盘系点，
  不能给已投到 map 的点（否则重复平移旋转）。`frame` 字段如实返回 `base_footprint`；
  只有在尚未收到 `/odom`（FAST-LIO 未出里程计）时才退化为原样 odom 点并标注 `frame="odom"`。
  底盘变换来自 FAST-LIO 的 `odom→base`，与配准状态无关，自动初始化失败时照样能取点。
  后端只用 yaw + 平面位移（planarize），避免地面颠簸的 roll/pitch/z 混进二维点。
- **与自动定位解耦**：底盘变换来自 FAST-LIO 的 `odom→base`，不依赖 `map→odom`，
  所以即使自动初始化定位失败（没有 map→odom，正是需要手动标原点的场景）也照样能取到可用点；
  用户对齐后经 `POST /slam/origin` → `/initialpose` 发布 `map→base`，relocalization 立即重新配准。
- 点数是 `max_points` 的均匀采样（默认最多 1000），只含 x/y 两维，不含 z。
- **按需取点**：车机只在收到本 GET 时采样一次，App 不请求就不采样、不发布点云，节省算力；
  `available=false` 为静默失败（定位节点未启动/无扫描/超时），此时 `reason` 给出原因。
- 日志：本接口的入参与点数组均不写入 bridge 日志（只记字节数），避免上千个点刷屏。
- 客户端拍平成 `[x0, y0, x1, y1, ...]`

### 7.3 POST `/slam/origin` —— 手动设置原点

- 函数：`setRobotOrigin(mapName, x, y, theta)`
- 超时：180s（后端最长约 60s）
- **成功判定**：后端发布 `/initialpose` 后会等待 relocalization 真正重新配准进入
  `TRACKING + ready`（轮询 localization/status，最长 60s），达标才回 `status=success`
  且 `localized=true`。确保「HTTP 成功」等价于「确实定位成功」，不再有发完位姿就假报成功。
- **失败快返回（关键）**：手动选的点与地图对不上时，relocalization 连续配准失败达阈值
  （`initial_pose.max_failures`，默认 2 次）就放弃该位姿、停止用同一个错误 hint 反复重试，
  并发布 `localization/hint_failed=true`。后端一收到**本轮新的**失败信号（用请求起点时刻
  区分上一轮残留信号）就立即回 `status=error` + `localized=false` + `reason="hint_failed"`，
  文案提示「请重新手动匹配」，不用干等 60s、也不会重试十几次。成功路径不受影响，仍等满
  配准直到 TRACKING（选对点约需 4s）。仅当一直没有失败信号也没成功时才走 60s 兜底超时
  （`reason="timeout"`）。
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `map_name` | string | 是 | 当前地图名 |
| `x` | number | 是 | 世界坐标 X（米） |
| `y` | number | 是 | 世界坐标 Y（米） |
| `theta` | number | 是 | 朝向（弧度） |

示例：

```json
{ "map_name": "auto_map_20261123", "x": 1.2, "y": 3.4, "theta": 1.57 }
```

- 响应 `data`：

```json
{
  "localized": true,
  "map_name": "auto_map_20261123",
  "x": 1.2, "y": 3.4, "yaw": 1.57,
  "confidence": 0.95,
  "auto_searched": false,
  "source": "manual"
}
```

### 7.4 POST `/slam/origin/auto` —— 全局自动定位

- 函数：`autoRelocalize(mapName)`
- 超时：180s（全流程约 120~150s）
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `map_name` | string | 是 | 当前地图名 |

- 响应 `data`：`{ localized, map_name, x, y, yaw, confidence, auto_searched }`
- 说明：失败时后端返回 `status:error`，客户端直接 reject

---

## 8. 建图（SLAM）

代码位置：[slam.uts](../common/api/robot-http/slam.uts)

### 8.1 POST `/slam/start` —— 开始建图

- 函数：`startMapping()`
- 请求体：无
- 说明：**受理即返回**（2026-12-19 起），后端在后台停旧模块/重启 lio。响应 `data.state`
  为 `starting`，`data.operation_id` 可用于跟踪；不要以这次响应判断“已开始建图”，
  轮询 `/slam/status` 直到 `data.state == "mapping"` 再下发遥控/作业。
- 说明：充电中 / ROS 异常会被后端拒绝（409）
- 2026-12-19：受理时会同步停磨盘、作废挂起的预热启动，并清除上一轮作业的
  `DONE/100%/旧路径/段标签/选区`；响应 `data.cleared` 列出已清理的缓存，
  `data.clearing` 列出后台补发的 `coverage/stop`、`coverage/clear_region`。
  因此开始建图后 `/region/current` 不应再显示上一轮作业现场。

### 8.2 POST `/slam/stop?save=` —— 停止建图

- 函数：`stopMapping(save = true)`
- 查询参数：

| 参数 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `save` | boolean | 是 | `true` 保存地图（异步）；`false` 丢弃 |

- 保存后需轮询 `/slam/save/status` 直到 `saved=true`
- `save=true` 保存完成后车机会自动从建图切回定位+导航：重启 lio 让出 `/map` 与
  `global_pose`、加载新图并拉起 Nav2；`save=false`（或 `/slam/cancel`）丢弃本次点云后
  同样自动切回导航，无需再单独下发一次"启动导航"

### 8.3 POST `/slam/save` —— 建图中单独保存

- 函数：`saveMap(name = null)`
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `name` | string | 否 | 地图名；不传则后端自动命名 |

### 8.4 GET `/slam/status` —— SLAM 状态

- 函数：`getSlamStatus()`
- 参数：无
- 响应 `data`：`{ available, is_mapping, state, operation_id, error, stopped, started, server_online, map_save_path }`
- `state`：`idle` / `starting` / `mapping` / `saving` / `returning` / `failed`。
  `starting`、`saving`、`returning` 期间 `is_mapping` 仍为 true，但不要下发作业。

### 8.5 GET `/slam/map` —— 实时建图栅格

- 函数：`getMappingMap()`
- 参数：无
- 响应 `data`：

| 字段 | 说明 |
|---|---|
| `available` | 是否可用 |
| `width` / `height` | 栅格宽高 |
| `resolution` | 米/格 |
| `origin_x` / `origin_y` | 左下角世界坐标（米） |
| `data` | base64 占据栅格 |

- 说明：非建图时后端回退到最近的 `auto_map`

### 8.6 GET `/slam/save/status` —— 保存进度

- 函数：`getSaveStatus()`（内部 `waitForMapSaved` 轮询）
- 参数：无
- 响应 `data`：

| 字段 | 说明 |
|---|---|
| `saved` | 是否保存完成 |
| `saving` | 是否保存中 |
| `failed` | 是否失败 |
| `map_name` | 保存后的地图名 |

---

## 9. 地图管理

代码位置：[map.uts](../common/api/robot-http/map.uts)

### 9.1 GET `/slam/maps` —— 已保存地图列表

- 函数：`fetchMaps()`
- 参数：无
- 响应 `data`：`{ count, maps: [...] }`，客户端读取 `maps` 数组
- `maps[i]` 字段：

| 字段 | 说明 |
|---|---|
| `name` / `display_name` | 地图名 / 显示名 |
| `dir` / `size` / `modified` / `modified_str` | 目录、占用、修改时间 |
| `width` / `height` / `resolution` | 栅格尺寸与分辨率 |
| `width_m` / `height_m` / `area_m2` | 物理尺寸与面积 |
| `landmark_count` / `area_count` | 标点数 / 分区数 |
| `thumbnail_url` | 缩略图相对路径 |

### 9.2 GET `/slam/map/nav?name=` —— 地图占据栅格（主接口）

- 函数：`fetchMapGrid(name)`
- 超时：30s（后端转换约 2s，有缓存）
- 查询参数：

| 参数 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `name` | string | 是 | 地图名（`encodeURIComponent`） |

- 响应 `data`：`{ available, name, width, height, resolution, origin_x, origin_y, data }`
- 说明：`data` 为 base64 字节串；该接口带切图副作用（与当前 selected_map 不同时后端会切图）

### 9.3 GET `/slam/map/thumbnail?name=&kind=` —— 地图缩略图

- 函数：`downloadThumbnail(urlPath)`、`mapThumbnailPath(name, kind)`
- 查询参数：

| 参数 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `name` | string | 是 | 地图名 |
| `kind` | string | 是 | `2d` / `3d` |

- 返回：PNG 二进制（不走 JSON 封装）
- 客户端实现：`uni.downloadFile` 并手动带 `Authorization: Bearer <token>`

### 9.4 GET `/slam/map/select?name=` —— 选中地图

- 函数：`selectMap(name)`
- 查询参数：

| 参数 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `name` | string | 是 | 地图名 |

- 说明：后端记录 `selected_map` 并下发切图指令（定位会重新启动）
- 2026-12-19：切图同时清除上一轮作业现场（磨盘/预热/状态/进度/路径/段标签/选区），
  响应 `data.cleared` 与 `data.clearing` 含义同 `/slam/start`；避免 App 仍读到旧图上的
  `DONE/100%`。WS 的 `select_map` 指令也走同一套清理。

### 9.5 PUT `/slam/map/rename?old_name=&new_name=` —— 重命名地图

- 函数：`renameMap(oldName, newName)`
- 查询参数：

| 参数 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `old_name` | string | 是 | 原地图名 |
| `new_name` | string | 是 | 新地图名 |

### 9.6 DELETE `/slam/map?name=` —— 删除地图

- 函数：`deleteMap(name)`
- 查询参数：

| 参数 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `name` | string | 是 | 地图名 |

### 9.7 GET `/slam/map/detail?name=` —— 地图详情聚合

- 函数：`fetchMapDetail(name)`
- 查询参数：

| 参数 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `name` | string | 是 | 地图名 |

- 响应 `data`：

| 字段 | 说明 |
|---|---|
| `available` | 是否可用 |
| `boundary` | `map_boundary.json`：`create_time`、`description`、`dimensions{width_m,height_m,area_m2}`、`map_info{resolution,origin_x,origin_y,image_width,image_height}`、`center_point{x,y}`、`boundary_corners[]` |
| `loc_points` | 标点数组 |
| `areas` | 分区数组 |

### 9.8 POST `/slam/map/erase` —— 手动改图（擦除 / 补障）

- 函数：`eraseMap(name, shapes, paintRects, eraseUnknown)`
- 超时：30s
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `name` | string | 是 | 地图名 |
| `shapes` | array | 是 | 擦除图形（世界坐标矩形/圆/多边形） |
| `paint_rects` | array | 是 | 补障矩形（世界坐标） |
| `erase_unknown` | boolean | 是 | 是否同时处理未知格 |

- 响应 `data`：`{ erased, painted, width, height, backup, shapes, paint_rects, name }`

---

## 10. 地图分区（areas）

代码位置：[map-area.uts](../common/api/robot-http/map-area.uts)

区域类型常量：`FORBIDDEN` / `WORKING` / `CHARGING` / `PARKING` / `CUSTOM`

### 10.1 GET `/map/areas?map_name=` —— 分区列表

- 函数：`fetchAreas(mapName)`
- 查询参数：

| 参数 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `map_name` | string | 是 | 地图名 |

- 响应：`data` 直接是数组（不是 `{areas:[]}`）

```json
[
  { "id": "a1", "name": "禁行区", "type": "FORBIDDEN", "points": [[0,0],[1,0],[1,1]], "visible": true }
]
```

### 10.2 POST `/map/areas?map_name=` —— 新增分区

- 函数：`createArea(mapName, name, type, points)`
- 查询参数：`map_name`
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `name` | string | 是 | 分区名 |
| `type` | string | 是 | 区域类型 |
| `points` | number[][] | 是 | 世界坐标顶点 `[[x,y],...]` |
| `visible` | boolean | 是 | 固定 `true` |

### 10.3 PUT `/map/areas/{areaId}?map_name=` —— 修改分区

- 函数：`updateArea(mapName, areaId, name, type, points)`
- 路径参数：`areaId`
- 查询参数：`map_name`
- 请求体：同新增

### 10.4 DELETE `/map/areas/{areaId}?map_name=` —— 删除分区

- 函数：`deleteArea(mapName, areaId)`
- 路径参数：`areaId`
- 查询参数：`map_name`

---

## 11. 作业区域与作业参数

代码位置：[region.uts](../common/api/robot-http/region.uts)

### 11.1 GET `/region/current` —— 当前作业快照

- 函数：`fetchCurrentRegion()`
- 参数：无
- 响应 `data`：

| 字段 | 说明 |
|---|---|
| `path_variant` | 路径方案编号 |
| `working_width` / `robot_width` | 作业宽 / 车宽 |
| `obstacle_mode` | 停障模式 |
| `servo_mode` | 伺服模式 |
| `job_state` | 作业状态 |
| `segment_progress` | 段进度，格式 `当前段号/末段号 已完成X%`（分母是末段号，非 step 数） |
| `segment_total` | 总段数（弓字作业行数）。规划完成时 coverage_node 发 latched `/segment_total`，App「开始作业」弹窗的「总段数」读此字段；未规划时为 0 |
| `selected_points_count` | 框选点数 |
| `region_stats` | 区域统计（全图模式可能为 null） |
| `full_path_pts` | 完整路径点 `[[x,y],...]` |
| `region_polygon` | 选区区多边形 |
| `segment_labels` | 段号标签 `[[段号,x,y],...]`，每条作业行首点；规划/切方案时刷新，清区时为 `[]` |
| `preheat` | 磨盘预热状态 `{pending, delay_s, remaining_s}` |
| `preheat_pending` / `preheat_remaining_s` | `preheat` 的扁平副本，便于 App 直接绑定字段 |
| 预热期状态 | `preheat_pending=true` 期间 `state=RUNNING`、`active=true`、`job_state=running`（WS 同口径）。作业已受理、磨盘已转，只是车还没开始走；App 的「暂停」按钮据此立即出现，不必等满 8s。预热结束/暂停后由 coverage 真实状态接管 |

**路径来源与读取时机（2026-12-15 对齐 robotcontroller）**：本接口是「拉」模式——App 在打开
「开始作业」弹窗 / 恢复 UI 时调 `fetchCurrentRegion()` 读一次，返回的是后端 latched 快照，
不是订阅话题。`full_path_pts` 来自 coverage_node 规划完成时发布的 latched `coverage/path`
（每次重规划 / 切方案 / 清区都会覆盖发布，清区发空 Path），bridge 订阅后常驻缓存；因此规划完
几分钟再读也能拿到最新路径，App 据此判断「有无作业路径」。此前本接口只回状态/进度 5 个字段、
缺 `full_path_pts`，导致弹窗误报"当前还没有作业路径，开始后将执行整条路径"，已补齐全部字段
并统一按 latched（`max_age=None`）读取。WS 状态帧的 `grinder.full_path_pts` 走同一份缓存，
两通道口径一致。`coverage_node` 规划完成/切方案重规划时会发布 latched `/segment_labels`
（JSON `[[段号,x,y],...]`；2026-12-19 与深圳参考项目对齐：**每段（sweep/换行 transit）单独
编号**、坐标取**段中点**、「当前位置→作业起点」的进段不算段），清区时覆盖发布 `[]`；
bridge 订阅后与 `full_path_pts` 共用同一份缓存，用于 App 画「段开始」标记，段号与
`/region/start.seg_from` 同口径（点第 N 段即从该段起点开始）。

**话题缓存 key 口径（2026-12-15 实车日志复核）**：`segment_total`/`segment_progress`/`job_state`
三个话题常量带前导斜杠（`/segment_total` 等），而本接口与 WS 历来用不带斜杠的 key 读
（`get_latest('segment_total')`）。bridge 订阅回调对带斜杠话题同时缓存两种 key，两种写法都能命中；
否则 coverage 规划日志明明 `segment_count:5`，弹窗的「总段数」却一直是 0、「段进度」是空。

### 11.2 POST `/region/selected` —— 提交框选作业区域

- 函数：`selectRegion(points)`
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `frame_id` | string | 是 | 固定 `map` |
| `points` | number[][] | 是 | 世界坐标框选点，≥3 个 |

示例：

```json
{ "frame_id": "map", "points": [[0,0],[5,0],[5,5],[0,5]] }
```

- 响应 `data`：区域统计

```json
{
  "total_area_m2": 25.0,
  "estimated_duration_min": 12.5,
  "total_segments": 8,
  "segment_count": 8,
  "working_width": 2.0,
  "robot_width": 2.5,
  "overlap_ratio": 0.1,
  "effective_width_m": 1.8
}
```

### 11.3 DELETE `/region/selected` —— 清除框选

- 函数：`clearSelectedRegion()`
- 参数：无
- 说明：回到全图覆盖模式

### 11.4 POST `/region/start` —— 开始 / 继续作业

- 函数：`startJob(segFrom, segTo, timeoutSec)`
- 请求体（按需携带）：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `seg_from` | number | 否 | 起始段（绝对 0-based，**与 `/region/current.segment_labels` 的段号同口径**：每段=相邻拐点连线，sweep 与换行 transit 都单独编号） |
| `seg_to` | number | 否 | 结束段，`-1` 表示到末尾 |
| `timeout` | number | 否 | 超时秒数 |

- 说明：`seg_from` 不为空时才下发段范围，`seg_to` 默认 `-1`
- 段号口径（2026-12-19 与深圳参考项目对齐）：每段（sweep/transit）单独编号、避开障折步也算独立段；「当前位置→作业起点」的进段不算段。App 点选的段号直接就是 `seg_from`
- **选定哪段开始 = 把该段设为起点**：`seg_from=N` 时 coverage_node 从段 N 的起点起步，并先规划一条「当前位置→该段起点」的进段（对齐参考项目 `segment_planner._apply_seg_range` + `_plan_approach_to`），走完才开始作业，避免斜插横穿未磨区；`seg_from=0`（首段）或断点续作不加进段
- 不带 `seg_from` = 从断点继续（不会把起点重置回第 0 段）；`timeout` 当前仅回显 `timeout_applied=false`，未实际生效
- 执行时序：HTTP 先启磨盘（默认预热 8s，`/working/params` 的 `disc_start_delay` 可改），
  到期才触发 `coverage/start`；响应与 WS 均带 `preheat_pending`/`preheat_remaining_s`，
  App 不要把这段工艺预热误判成无响应。同一段范围在预热中重复点「开始」不会重置倒计时
- 状态回显（2026-12-19 修复「点开始要等 8s 才显示暂停」）：预热窗口内 `/region/current`
  与 WS 的 `job_state` 立即报 `running`（`state=RUNNING`/`active=true`），并立刻推一帧 WS，
  App 的「暂停」按钮无需等 `coverage/start`。车实际起步时间仍严格按预热延时，不受影响

### 11.5 POST `/region/stop` —— 暂停作业

- 函数：`pauseJob()`
- 请求体：无
- 说明：保留段/进度/选区，可再次开始续走
- 预热期内调用也返回成功（`grinder_stopped=true`、`paused_before_start=true`）：此时 coverage 还在
  PLANNED，`coverage/pause` 必然回 `not running`，后端已先作废挂起的移动并停磨盘，不再把该拒绝当失败返回

### 11.6 POST `/region/abort` —— 结束作业

- 函数：`abortJob()`
- 请求体：无
- 说明：作废现场并清后端选区

### 11.7 POST `/region/obstacle-mode` —— 停障开关

- 函数：`setObstacleMode(mode)`
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `mode` | string | 是 | `stop`（判障停车）/ `off`（不判障） |

### 11.8 POST `/working/params` —— 作业参数

- 函数：`setWorkingParams(workingWidth, robotWidth, workSpeed, turnSpeed)`
- 请求体（部分更新，按需携带）：

| 字段 | 类型 | 说明 |
|---|---|---|
| `working_width` | number | 作业宽度（有效清扫宽 m，量程 0.02~2.2）。2026-12-15 修复：经 `/working_width`（latched）真实覆盖规划用 `plan.clean_width`，此前只记状态、规划一直用 yaml 默认 1.55 |
| `robot_width` | number | 车宽（仅状态回显，不参与本版弓字规划） |
| `work_speed` | number | 作业速度 |
| `turn_speed` | number | 转向速度 |
| `disc_start_delay` | number | 磨盘预热延时（秒，0~60，默认 8；0=启磨盘后立即移动）。「开始作业」先启磨盘、延时这么久后才让车动 |
| `edge_sweep` | boolean | 贴边补扫开关的**第二个入口**（2026-12-15）：部分 App 版本把它放进作业参数；收到后保留当前 `variant`、只切换贴边，等价于 `/path/set-variant` 的 `edge_sweep` |

### 11.9 路径方案（4 个接口）

覆盖规划默认使用**车机完整算法**（`plan.planner_engine: full`，2026-12-18）：24 方案
（弓字 0~7 / 螺旋 8~15 / 错位光栅 16~23）全部真正实现，含栅格 A* 避障与进段规划，
从 `coverage_planner_ws` 原样移植进 `rs_navigation`。轻量几何引擎保留作回退对照
（`planner_engine: lite`，仅 0~7 弓字、8~23 降级）。两引擎 App 接口完全相同，
`plan.variant` 与 `plan.edge_sweep` 语义一致；元数据与规划内核同源，共 24 项：

> 在线切换：`ros2 param set /coverage plan.planner_engine lite`（或 `full`）。
> `/path/variants` 的 `implemented` 字段随引擎变化：`full` 下 24 项全 `true`，`lite` 下仅 0~7。

| 接口 | 方法 | 路径 | 说明 |
|---|---|---|---|
| 方案列表 | GET | `/path/variants` | 返回 24 项元数据（`variants` + `count`），每项含 `name`/`family`/`direction`/`start_corner`/`recommended`/`implemented` |
| 方案详情 | GET | `/path/variant-info?variant=N` | 单个方案元数据 |
| 选择方案 | POST | `/path/set-variant` | 见下 |
| 下一方案 | POST | `/path/next-variant` | 当前生效方案 +1 取模 24，保留 edge_sweep |

- 函数：`setPathVariant(variant, edgeSweep)`
- `set-variant` 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `variant` | number | 是 | 后端取值 0~23 |
| `edge_sweep` | boolean | 否 | 贴边补扫：开启后弓字**首行贴框下边、末行落框上边**（行距不够也在对侧框边），全程一条弓字，不是「横扫完再在两边竖向补扫」的独立环 |

**避障范围（2026-12-15）**：`plan.avoid_obstacles` 开启时，被挡行的绕行折线（矩形侧移 / 局部 A*）所有顶点都被约束在 App 框选矩形内，不会甩到框外；框内绕不过去的行保留原样交执行层兜底。

**方案语义**：`variant % 4` = 起点角（0 左下 / 1 右下 / 2 右上 / 3 左上），
`variant // 4` 决定几何族与方向（0~7 弓字、8~15 螺旋、16~23 错位光栅）。

**本次实现范围（诚实标注）**：真正实现的是 **0~7 八种弓字**（4 起点角 × 横/纵）。
8~23 会**降级到同起点角的弓字**生成，`variant-info`/`variants` 的 `implemented=false`
即表示该项未原生实现，规划结果 `stats.degraded_from` 也会标注来源。App 可据此提示用户。
作业进行中（`running`/`paused`）切换方案会被 coverage_node 拒绝，以 WS 回显的
`path_variant` 真实值为准。

**方案回显不会锁死在 0（2026-12-15 实车日志复核）**：`path_variant` 权威来源是
coverage_node 的 latched `/coverage/variant_applied`；此前只在话题切换时才发，节点
重启或 bridge 早于 coverage 启动时读不到回执，`applied_variant()` 回退硬编码 0，
于是 WS / `/region/current` 永远报 0、App 下次又下发 0（日志里所有 variant=0）。
修复两处：coverage_node 启动即发一次初始回执；bridge 在 HTTP 受理 `set-variant`
时记录用户意图，无回执时回退到该值而非 0。coverage 的实时回执到达后仍按权威值
覆盖，作业中被拒绝切换时 App 能看到真实生效方案。

**避障口径（2026-12-15 实车日志复核）**：配置 `plan.avoid_obstacles` 默认开启，
从 `/map` 取 cost≥`lethal_cost` 的格子并按 `avoid_dilate` 膨胀；只有被障碍穿过的
作业行会被局部调整，其余行保持纯几何。简单障碍走矩形侧移；大块障碍占满整行时，
对该行做 0.15m 粗栅格局部 A*（走廊 8m，只在被挡行上跑，实车图全量约 0.4s），
折线以 `transit` 输出，段号仍按作业行计。确实无通路的行保留原样，由执行层
runner→Nav2 兜底，并通过 `stats.detour_fail_rows` 明确记录，不再静默。

**PGM 障碍口径（2026-12-15 用户地图核对）**：与参考项目 robot-controller 的
`pgm_to_occupancy` 完全对齐——trinary 地图 **只有像素值 0 是障碍**（→ occupancy 100），
**205 是 unknown（-1）**、254 是空闲。**unknown 默认不算障碍**（`plan.avoid_unknown_obstacle=false`）：
用户地图 99% 是 205 灰区，若把 unknown 一律当障碍，膨胀后整框糊死、真障碍反而绕不出来。
需要保守时在线改参数 `plan.avoid_unknown_obstacle true`。规划日志会打印
`避障掩码: occupied=N cells, 框内障碍=M cells`，框内 M=0 说明选区内确实没有 0 值障碍格
（画面上小黑点可能是框外障碍或 unknown 着色），此时直线扫过是正确行为。

**段数上报（2026-12-19 口径与深圳参考项目对齐）**：规划完成后 coverage_node 发 `/segment_total`
（Int32, latched）= 段数（每段=相邻拐点连线，sweep/换行 transit 都算，进段不算），并立即发一次
`/segment_progress` 的 `0/(总段数-1) 已完成0%`。桥接层订阅后从 WS `grinder.segment_total` /
顶层 `segment_total` 和 `GET /region/current` 的 `segment_total` 读出，App「开始作业」弹窗据此
显示总段数。段号与 `/segment_labels`、`seg_from`/`seg_to` 同一口径：避障拆步也算独立段；
`seg_from`/`seg_to` 缺省 = 执行全部段。

**生效回执**：coverage_node 把实际生效方案发布到 `/coverage/variant_applied`（latched JSON），
WS 状态帧的 `path_variant` / `grinder.path_variant` / `grinder.full_path_variant` /
`grinder.edge_sweep` 均读此回执，不再硬编码。

### 11.10 PUT `/config/params/grinder_1_3_2` —— 研磨压力

- 函数：`setGrinderPressure(pressure)`
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `values` | object | 是 | `{ grind_pressure: number }`，0~300 N |

---

## 12. 其他直接调用（页面内）

以下接口未封装进 `common/api/robot-http`，由页面直接调用 `get/post`。

### 12.1 GET `/status` —— 车机连通性探活

- 位置：[App.uvue](../App.uvue)
- 超时：3s
- 参数：无
- 场景：App 回到前台时探测车机是否可达，失败则标记离线

### 12.2 GET `/statistics/dashboard` —— 首页看板统计

- 位置：[dashboard-view.uvue](../pages/index/components/dashboard-view.uvue)
- 参数：无
- 响应 `data`（客户端读取的字段）：

| 字段 | 说明 |
|---|---|
| `summary.boot_time` | 累计开机时长文本 |
| `summary.net_efficiency_m2ph` | 净作业效率（㎡/h） |
| `summary.yesterday.work_duration_h` | 昨日作业时长（小时） |
| `summary.yesterday.work_ratio` | 昨日作业占比 |
| `summary.yesterday.boot_duration_h` | 昨日开机时长（小时） |
| `summary.yesterday.boot_ratio` | 昨日开机占比 |
| `summary.yesterday.area_m2` | 昨日作业面积 |
| `today.work_duration_h` / `today.boot_duration_h` | 今日作业/开机时长 |
| `today.area_m2` | 今日面积 |
| `today.first_boot_time` | 今日首次开机时间 |
| `today.work_ratio` / `today.boot_ratio` / `today.all_ratio` | 今日各类占比 |
| `trends.dates` | 近 7 天日期 |
| `trends.boot_hours` | 近 7 天开机时长 |
| `trends.area_m2` | 近 7 天作业面积 |

### 12.3 POST `/stop` —— 急停（HTTP 兜底）

- 位置：[remote-view.uvue](../pages/index/components/remote-view.uvue)
- 场景：WebSocket 急停失败时改走 HTTP
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `emergency` | boolean | 是 | 固定 `true` |

### 12.4 POST `/move` —— 遥控点动（HTTP 兜底）

- 位置：[remote-view.uvue](../pages/index/components/remote-view.uvue)
- 场景：WS 未连接时补发首帧遥控指令
- 请求体：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `linear_x` | number | 是 | 线速度 X |
| `linear_y` | number | 是 | 线速度 Y，通常 0 |
| `angular_z` | number | 是 | 角速度 Z |

---

## 13. WebSocket 长连接

代码位置：[socket.uts](../common/api/robot-ws/socket.uts)

### 13.1 连接信息

| 项 | 值 |
|---|---|
| 地址 | `ws://{host}:{port}/ws` |
| 鉴权 | 不需要 token |
| 建立时机 | 登录成功后、冷启动已登录恢复地址后 |
| 状态帧 | 连上立即收 `ws_status` 全量快照；之后活跃期 0.5s / 空闲期 10s 推增量 |
| 升级帧 | `upgrade_status`，进度在 `update` 字段 |

### 13.2 客户端下行指令

每条指令都带 `request_id`，服务端按 `request_id` 回执。

| 指令 | 参数 | 说明 | 客户端函数 |
|---|---|---|---|
| `move` | `linear_x`、`linear_y`、`angular_z`、`request_id` | 遥控点动，10Hz 流式，不等回执 | `robotSocket.move(lx, ly, az)` |
| `stop` | `emergency`、`request_id` | 停止 / 急停 | `robotSocket.stop(emergency)` |
| `lift` | `cmd`、`request_id` | `0`=停止，`1`=升起，`2`=下降 | `robotSocket.lift(cmd)` |
| `status` | `request_id` | 主动拉一次全量快照 | `robotSocket.status()` |
| `select_map` | `name`、`request_id` | 切换地图（字段名是 `name`） | `robotSocket.selectMap(name)` |

指令示例：

```json
{ "action": "lift", "cmd": 1, "request_id": "c1730000000000_1" }
```

```json
{ "action": "move", "linear_x": 0.3, "linear_y": 0, "angular_z": 0.0, "request_id": "c1730000000000_2" }
```

### 13.3 服务端上行帧

| `action` | 说明 |
|---|---|
| `ws_status` | 全量/增量状态快照（`status` 指令的回执也是该帧，带 `request_id`） |
| `upgrade_status` | 升级进度，数据在 `update` 字段 |
| `move` / `stop` / `lift` / `select_map` | 指令回执，含 `status: success \| moving \| stopped \| error` 与 `message` |

回执示例：

```json
{ "action": "lift", "status": "success", "request_id": "c1730000000000_1" }
```

客户端订阅事件：

| 事件名 | 常量 | 数据 |
|---|---|---|
| `robot:status` | `EVT_STATUS` | `ws_status` 帧 |
| `robot:upgrade` | `EVT_UPGRADE` | `upgrade_status` 的 `update` |
| `robot:conn` | `EVT_CONN` | boolean（true=已连接） |

### 13.4 状态帧常用字段（App 侧消费）

> 字段以服务端实际推送为准，以下为当前页面读取的常用字段。

| 分组 | 字段 |
|---|---|
| 作业 | `job_state`、`robot_status`、`robot_mode`、`segment_progress`、`segment_total`（规划完成后总段数）、`path_variant`、`map_name` |
| 辅助开关 | `aux{ grind_lift, water, light, fan }`（灯光状态在 `aux.light`） |
| 位姿 | `map_pose{ x, y, yaw_deg }`、`odom{ linear_actual, angular_actual, yaw_deg, total_distance }` |
| 磨盘 | `vfd{ disc_rpm, run_speed_rpm, current_a, bus_voltage_v, temp_c, left_voltage_v, right_voltage_v, left_current_a, right_current_a }` |
| 研磨头 | `grinder{ job_state, segment_total, head_lift_state, grinder_runtime_min, current_pressure, grinder_wear_pct, path_variant }` |
| 底盘 | `chassis_fb.bms_fb{ soc, voltage, current, capacity, temp_high, temp_low }`、`chassis_fb.ctrl_fb{ velocity }` |
| 定位 | `ndt_confidence{ confidence_percent }` |
| IO | `io` |

### 13.5 连接管理策略

| 项 | 策略 |
|---|---|
| 心跳超时 | 15s 内未收到任何帧判定断开（TCP 半开兜底） |
| 看门狗 | 每 3s 检查一次 |
| 重连退避 | 2s 起翻倍，最大 15s；稳定连接 10s 以上才重置退避 |
| 回执超时 | 离散指令 3s |
| 被踢/退出 | 先尽力发一帧急停，再关闭连接并停止重连 |

---

## 14. 页面 ↔ 接口映射

| 页面 / 模块 | 调用的接口 |
|---|---|
| `pages/common/login.uvue` | `POST /auth/login`、建立 WebSocket |
| `App.uvue` | `GET /status`（探活）、WebSocket 连接 |
| `pages/index/index.uvue` | `GET /robot/info`、WebSocket |
| `pages/index/components/dashboard-view.uvue` | `GET /statistics/dashboard`、WebSocket `ws_status` |
| `pages/index/components/remote-view.uvue` | 磨盘：`POST /vfd/speed`、`POST /vfd/cmd`；辅助：`POST /aux/control`（灯光/喷淋/风机/打磨升降）；兜底：`POST /stop`、`POST /move`；WS `move/stop/lift` |
| `pages/index/components/auto-view.uvue` | `/region/current`、`/region/selected`、`/region/start|stop|abort`、`/region/obstacle-mode`、`/working/params`、`/path/set-variant`、`/vfd/speed`、`/config/params/grinder_1_3_2`、`/map/areas`、WS `status` |
| `pages/index/components/map/map-view.uvue` | `GET /slam/maps`、`GET /slam/map/nav`、`GET /slam/map/select`、`PUT /slam/map/rename`、`DELETE /slam/map` |
| `pages/index/components/status-view.uvue` | WebSocket `status` + `ws_status` |
| `pages/index/components/settings-view.uvue` | `GET /system/version` |
| `pages/map/detail.uvue` | `GET /slam/maps`、`GET /slam/map/detail`、`GET /slam/map/thumbnail` |
| `pages/map/build-logic.uts` | `POST /slam/start`、`POST /slam/stop`、`POST /slam/save`、`GET /slam/status`、`GET /slam/map`、`GET /slam/save/status`、WS `move/stop` |
| `pages/map/erase.uvue` | `GET /slam/map/nav`、`POST /slam/map/erase` |
| `pages/map/areas-logic.uts` | `GET /slam/map/nav`、`GET/POST/PUT/DELETE /map/areas` |
| `pages/map/area-form-dialog.uvue` | `POST/PUT/DELETE /map/areas` |
| `pages/map/pick-origin-logic.uts` | `GET /slam/tf_pose`、`GET /slam/scan`、`POST /slam/origin`、`POST /slam/origin/auto`、`GET /slam/map/nav` |
| `pages/settings/selfcheck.uvue` | `GET /system/selfcheck`、`POST /system/selfcheck/repair` |
| `pages/settings/network.uvue` | `/system/wifi/status|scan|connect|disconnect|uplink` |
| `pages/settings/account.uvue` | `GET/POST/PUT/DELETE /auth/users` |
| `pages/settings/profile.uvue` | `GET /auth/me`、`PUT /auth/password` |
| `pages/settings/advanced.uvue` | `POST /auth/verify-safety` |
| `pages/settings/params.uvue` | `GET /config/params`、`PUT /config/params/{group}`、`POST /config/params/reset` |
| `pages/settings/device_config.uvue` | `GET /robot/device-options`、`PUT /robot/type`、`PUT /robot/lidar-type`、`POST /robot/restart`、`PUT /config/params/{group}` |
| `pages/settings/lidar_calib.uvue` | `POST /robot/lidar-offset-calib/start`、`GET /robot/lidar-offset-calib/status`、`POST /robot/lidar-offset-calib/abort` |
| `pages/settings/version.uvue` | `GET /system/version`、`POST /system/update/check`、`POST /system/update/apply`、WS `upgrade_status` |

---

## 15. 附录

### 15.1 关键单位与坐标系

| 项 | 约定 |
|---|---|
| 坐标单位 | 米（m） |
| 角度 | 弧度（rad），逆时针为正；部分字段直接给 `yaw_deg` |
| 栅格分辨率 | 米/格 |
| 栅格行序 | 第 0 行是地图最上方（y 最大） |
| 速度 | m/s |
| 磨盘转速 | RPM |
| 研磨压力 | N（0~300） |

### 15.2 角色与状态码

| 字段 | 取值 |
|---|---|
| `role` | 1=管理员，2=操作员，3=只读 |
| `status` | 1=正常，0=禁用 |
| 自检 `level` | `pass` / `warn` / `fail` |
| 自检项 `status` | `pass` / `warn` / `fail` / `skip` |
| 辅助设备 `device` | `grind_lift` / `water` / `light` / `fan` |

### 15.3 常见问题

| 问题 | 原因 / 处理 |
|---|---|
| 找不到「灯光接口」 | 灯光没有独立路径，走 `POST /api/v1/aux/control`，`device` 传 `light` |
| 灯光按钮状态不回显 | 以 WebSocket `ws_status` 帧的 `aux.light` 为准 |
| 图片/缩略图 401 | `<image>` 不带 Authorization；改用 `uni.downloadFile` 并带 Bearer |
| 建图开始被拒 | 充电中或 ROS 异常，后端返回 409 |
| 手动设原点超时 | 后端最长约 60s，客户端超时需 ≥180s |
