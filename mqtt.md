# 设备日志上报接口说明（协议 10 · HTTP）

> 范围：车机 `robot-controller` 与平台之间的**签到换令牌 / 操作日志与错误日志上报 / 异常（App 崩溃）上报**三个匿名 HTTP 接口。
> 对应代码：`ygd-modules/ygd-robot`（`controller/RobotDevice*ApiController`、`service/impl/RobotDeviceAuthServiceImpl`、`service/impl/RobotLogServiceImpl`）。
> 协议依据：设备侧 `.doc/mqtt协议/10-HTTP接口.md`；参考实现：原平台 `lk_web_api`（.NET）。

---

## 1. 为什么日志不走 MQTT

| 通道 | 用途 | 特征 |
|---|---|---|
| MQTT（RRPC） | 平台→设备指令、设备→平台状态与指令回执 | 小报文、实时、按 msgId 配对 |
| HTTP（设备主动出站） | 日志、参数快照、任务终态、自检结果、文件、崩溃 | 体积大、可积压补传、需要批量确认 |

MQTT 侧 `type=log` / `type=taskResult` 已显式下线（`docs/设备状态上报与在线判定逻辑.md` §2.1），日志统一改走 HTTP。

---

## 2. 接口总览

| 接口 | 方法 | 鉴权 | 说明 |
|---|---|---|---|
| `/api/RosDevice/sign` | POST | 无（匿名） | 签到换令牌；未建档设备签到即建档 |
| `/api/RosDeviceLog/report` | POST | Bearer 令牌 + `X-Device-No` | 操作日志 / 错误日志批量上报 |
| `/api/RosDeviceLog/error` | POST | Bearer 令牌 + `X-Device-No` | App 崩溃 / 未处理异常批量上报（独立队列） |

三个接口均为匿名放行：

- 控制器上 `@SaIgnore`；
- `application.yml` 的 `security.excludes` 增加 `/api/RosDevice/**`、`/api/RosDeviceLog/**`；
- 回包**不使用**后台的 `R` 包装，直接是车机端期望的结构。

---

## 3. 签到换令牌 `/api/RosDevice/sign`

### 3.1 请求

```http
POST /api/RosDevice/sign
Content-Type: application/json
```

```json
{
  "device_no": "907698943294106",
  "timestamp": 1767225600,
  "nonce": "a1b2c3d4",
  "lat": 31.230416,
  "lng": 121.473701
}
```

| 字段 | 必填 | 说明 |
|---|---|---|
| `device_no` | 是 | 设备编号，平台以它识别设备 |
| `timestamp` / `nonce` / `sign` | 否 | 当前平台免密钥，只接收不校验（为后续 HMAC 预留） |
| `lat` / `lng` | 否 | 必须**成对**出现；纬度 -90~90、经度 -180~180 |

### 3.2 处理逻辑

1. 参数校验失败 → HTTP **400** + `{status:false,msg}`（请求体为空、`device_no` 为空、经纬度不成对或越界）。
2. 按 `device_no` 查 `robot_device`：**未建档直接拒绝**，回 `{status:false,msg:"设备未建档，请先在平台新建设备"}`，**不自动建档**（避免匿名接口被刷出假设备）。
3. 令牌复用：档案里已有令牌且签发时间在 24 小时内 → 直接复用原令牌，只按需刷新定位；令牌为空、缺少签发时间或已过期才换发 32 位 UUID 新令牌，旧值立即失效。
4. 有效经纬度写入档案 `latitude` / `longitude` / `location_time`；设备室内无定位不上报时，平台保留上一次有效值。
5. 换发令牌时只更新 `device_token`、`last_sign_time`（即令牌签发时间）与有效定位三组列，不整实体提交，避免用旧值覆盖 MQTT 正在写的实时快照；若更新影响 0 行（档案被并发改动/删除），重查一次再更新，仍失败回 `status:false`。
6. 令牌本身不写日志。

### 3.3 响应

```json
{
  "status": true,
  "msg": "签到成功",
  "data": {
    "deviceNo": "907698943294106",
    "token": "3f2c9d8e4b7a41c6a1f05d2e6b8c9a10",
    "issuedAt": "2026-12-17 10:30:43"
  }
}
```

车机端判定成功只看两点：HTTP 200 且 `data.token` 非空；`issuedAt` 为**令牌签发时间**（复用场景返回原签发时间），可用于比对本机时钟。

未建档**不能签到**；停用、服务到期仍可签到（停用/到期只挡作业，不挡通讯）。

---

## 4. 日志上报 `/api/RosDeviceLog/report`

### 4.1 请求

```http
POST /api/RosDeviceLog/report
Content-Type: application/json
Authorization: Bearer 3f2c9d8e4b7a41c6a1f05d2e6b8c9a10
X-Device-No: 907698943294106
```

```json
{
  "device_id": "907698943294106",
  "device_no": "907698943294106",
  "robot_name": "研磨一号",
  "robot_type": "grinder",
  "app_version": "1.4.2",
  "sent_at": "2026-12-17T10:30:43.123+08:00",
  "count": 2,
  "logs": [
    {
      "log_id": 1024,
      "kind": "operation",
      "level": "info",
      "module": "task",
      "message": "创建任务 T20261217-001",
      "created_at": "2026-12-17T10:28:11.000+08:00",
      "data": { "action_type": "create", "result": 0, "username": "admin" }
    },
    {
      "log_id": 1025,
      "kind": "error",
      "level": "error",
      "module": "nav",
      "message": "定位失败：地图未加载",
      "created_at": "2026-12-17T10:29:02.000+08:00",
      "data": { "error_type": "RuntimeError", "stack_trace": "..." }
    }
  ]
}
```

| 字段 | 说明 |
|---|---|
| `X-Device-No` | 优先取用；缺失才回落正文 `device_no` |
| `Authorization` | `Bearer <签到令牌>`；兼容不带前缀的裸 token，前缀大小写不敏感 |
| `count` | 必须等于 `logs` 数组长度 |
| `logs[].kind` | 只认 `operation` / `error`（异常走 `/error` 接口） |
| `logs[].log_id` | 设备本地自增主键，与 `kind` 一起构成幂等键 |
| `created_at` | 日志发生时刻（ISO 8601，通常带时区偏移），缺失/非法回落平台当前时间 |

### 4.2 状态码与回包口径

| 场景 | HTTP | 回包 | 车机端行为 |
|---|---|---|---|
| 整批受理 | 200 | `{"success":true,"accepted":N}` | 推进本地游标 |
| 令牌不匹配 / 尚未签到 | **401** | `{"success":false,"message":"平台日志上报凭据无效"}` | **重新签到一次**后重发本批 |
| 设备未注册（`device_no` 缺失或档案不存在） | 200 | `{"success":false,"message":"device_no 未注册"}` | 按退避重试 |
| 空批 / 超过 200 条 / `count` 不一致 / `kind` 非法 / `log_id` 缺失 | 200 | `{"success":false,"message":"..."}` | 按退避重试 |
| 请求体格式错误 | 400 | `{"success":false,"message":"请求体格式错误"}` | 按 4xx 处理 |
| 平台落库异常 | 500 | `{"success":false,"message":"平台内部错误"}` | 按退避重试 |

> 设计要点：**401 只用于令牌问题**。其余非法一律 `200 + success:false`，否则车机端会把 4xx 当“不可自愈”，连续 10 次后丢弃整批并推进游标，造成日志静默丢失。

### 4.3 落库规则

写入 `robot_log`，字段映射：

| robot_log 列 | 来源 |
|---|---|
| `device_id` / `device_no` | 设备档案 |
| `device_name` | 设备档案名称（上报时刻快照，设备改名后历史日志仍显示当时名称） |
| `log_kind` | `logs[].kind`（`operation` / `error`） |
| `log_id` | `logs[].log_id`（设备本地自增主键，非本表主键） |
| `log_level` | `logs[].level`，缺省 `info`，截断 16 |
| `log_module` | `logs[].module`，截断 64 |
| `log_message` | `logs[].message`，截断 2000 |
| `log_time` | `logs[].created_at` 解析，失败取当前时刻 |
| `log_data` | `logs[].data` JSON 原文，空则 `{}` |
| `err_type` | `data.error_type`（若有），截断 32 |
| `company_*` / `brand_company_*` / `company_site_*` | 设备档案冗余 |

幂等与批量：

- 幂等键 `(device_no, log_kind, log_id)`；先按类别一次性查出库里已存在的 `log_id`，命中即跳过；**同批内重复同样跳过**。
- 整批 `insertBatch` 包在事务中；任一失败整批回滚，车机端重试由幂等键吸收。
- `accepted` 取**整批口径**（= 本批条数），包含被幂等跳过的条目，车机端据此推进游标。

---

## 5. 异常上报 `/api/RosDeviceLog/error`

### 5.1 请求

```json
{
  "device_id": "907698943294106",
  "device_no": "907698943294106",
  "robot_name": "研磨一号",
  "robot_type": "grinder",
  "app_version": "1.4.2",
  "sent_at": "2026-12-17T10:30:43.123+08:00",
  "count": 1,
  "errors": [
    {
      "err_id": 88,
      "err_type": "crash",
      "module": "app",
      "code": "E1002",
      "message": "空指针：任务详情页",
      "stack": "java.lang.NullPointerException ...",
      "created_at": "2026-12-17T10:20:00.000+08:00",
      "data": { "page": "task/detail" }
    }
  ]
}
```

| 字段 | 说明 |
|---|---|
| `err_id` | 设备本地自增主键（幂等键的一半） |
| `err_type` | 只认 `crash` / `unhandled` / `other` |
| `app_version` | 异常发生时的版本（崩溃后可能已升级，取批次最早一条） |

### 5.2 校验与响应

- 与 `/report` 完全一致：401 只用于令牌；其余非法 `200 + success:false`；落库异常 500。
- `count` 必须等于 `errors` 长度，单批最多 200 条。

### 5.3 落库规则

- `log_kind` 固定 `exception`，`log_id = err_id`，幂等键 `(device_no, exception, err_id)`。
- `log_level` 固定 `error`，`log_module` / `log_message` 同日志接口。
- 表里没有独立堆栈列，`log_data` 合并为：

```json
{
  "code": "E1002",
  "stack": "java.lang.NullPointerException ...",
  "app_version": "1.4.2",
  "data": { "page": "task/detail" }
}
```

- 车机侧来源：App 闪退先 POST 到车机本地 `/api/v1/log/crash/report` 落本地库，再由 `app_crash_upload` 带令牌转发，保证 App 断网时崩溃不丢。

---

## 6. 车机端配合（无需改动）

| 后台任务 | 周期 | 行为 |
|---|---|---|
| `platform_sign.sign_loop` | 60s | 本地无令牌才签到；令牌落盘 `platform_log_token` |
| `log_upload.upload_loop` | 10s | 按游标取本地 `sys_log` / `sys_log_err`，两类合并、≤200 条、按 `created_at` 排序后上报 |
| `app_crash_upload.upload_loop` | 10s | 独立游标上报异常队列 |

失败处理：

- `401` → 重签一次后重发本批；
- 网络异常 / 429 / 5xx → 指数退避（5s→300s）无限重试；
- 4xx（除 429）→ 累计 10 次后丢弃本批并推进游标；
- 游标 `data/log_upload_cursor.json` 只前进不后退，先落盘再发下一批；
- 本地保留期 `log_retention_days`（默认 30 天）到期清理，未上报的同样放弃。

平台开关：`platform_http_host` 留空 = 关闭全部 HTTP 能力（签到不跑、日志只落本地）；配成非 HTTPS 同样不发。

---

## 7. 与原平台（.NET）实现的口径对照

| 点 | 原平台 | 本实现（合并后） |
|---|---|---|
| 未建档签到 | 签到即建档 | **直接拒绝，不自动建档** |
| 令牌换发 | 每次签到换发，旧值失效 | 有效期内（24h）复用，过期或丢失才换发 |
| 令牌校验 | 逐字比对，兼容裸 token | 相同，另加**常量时间比较** |
| 令牌权限面 | 仅日志等低危入口 | 相同（指令下发、OTA 仍走后端权限点） |
| 设备未注册 | 200 + `success:false` | 相同 |
| 校验严格度 | `count`/`kind`/`log_id` 全量校验 | 相同 |
| 幂等 | `(device_no, kind, log_id)` + 批内去重 | 相同（另加整批事务） |
| `accepted` | 整批口径 | 相同 |
| 异常上报 | 有 `/api/RosDeviceLog/error` | 已补 |
| 签到响应附加项 | `mqtt` / `oss` / `location` / `device` / `ota` | **暂未返回**（车机端只取 token，缺省走默认行为） |
| 出厂密钥 HMAC | 已废弃（免密钥） | 未启用（设备端已预留 `sign` 字段） |

---

## 8. 安全说明与待办

已收窄的风险：

- 令牌只够调用日志/异常上报，不能下发指令、不能建 OTA 单；
- 签到不再自动建档，未建档设备拿不到令牌，无法写入日志表；
- 令牌有效期内复用，避免反复签到把真设备令牌顶掉；
- 令牌值不落日志；比对使用常量时间，避免耗时侧信道。

已加固项：

- `robot_log` 的 `(tenant_id, device_no, log_kind, log_id)` 已升级为**唯一索引 `uk_tenant_dedup`**，兜住并发重投；撞键时整批回滚、车机退避重试，重试走存在性过滤，不重复也不丢。
- `device_name` 列已补入建表脚本与上报写入路径（快照语义）。
- 同一设备连续被拒达 20 次时平台打一次错误日志（进程内计数，30 分钟过期），便于发现“某台设备日志一直发不上去”。
- 签到更新令牌时若影响 0 行（档案被并发改动/删除），会重查一次再更新，仍失败则回 `status:false`，不返回“假成功”。

待办：

1. 按 IP / 设备号对 `/api/RosDevice/sign` 做频次限制（当前仅对“已知设备编号”有建档约束，冒名签到仍无频率门槛）；
2. 设备端烧录出厂密钥后启用 HMAC 校验，彻底消除“知道编号即可换令牌”；
3. 签到响应补 `mqtt{host,port}`、`oss`、`location`、`device{usable…}`、`ota{targetVersion}`（需先确认平台侧配置项）；
4. 日志列表页目前只覆盖 `robot_log` 查询/删除/清理，未提供按 `kind=exception` 的专用筛选视图。
5. MQTT 首次上线仍是自动建档（`MqttClientSubscribeListener`），HTTP 侧“必须已建档”的约束不覆盖 MQTT 通道；若需全链路严格，另行收敛。

注：`last_sign_time` 现语义为**令牌签发时间**（复用签到不刷新），管理端展示时按此口径理解。

已有库升级：执行 `script/sql/ygd_robot_log_http_install.sql`（补 `device_name` 列 + 升级唯一索引，可重复执行；执行前先按脚本第 0 节检查重复数据）。

---

## 9. 相关文件

| 文件 | 职责 |
|---|---|
| `controller/RobotDeviceSignApiController.java` | 签到入口（匿名） |
| `controller/RobotDeviceLogApiController.java` | 日志 / 异常上报入口（匿名，含校验与状态码口径） |
| `service/IRobotDeviceAuthService.java` | 签到时序、设备查询、令牌校验 |
| `service/impl/RobotDeviceAuthServiceImpl.java` | 签到换令牌、令牌复用、更新兜底 |
| `service/IRobotLogService.java` / `service/impl/RobotLogServiceImpl.java` | 幂等落库、异常条目合并 |
| `domain/bo/RobotDeviceSignBo.java` | 签到入参 |
| `domain/bo/RobotDeviceLogReportBo.java` / `RobotDeviceLogItemBo.java` | 日志批次入参 |
| `domain/bo/RobotDeviceErrReportBo.java` / `RobotDeviceErrItemBo.java` | 异常批次入参 |
| `domain/RobotLog.java` | 日志实体（含 `log_id` / `err_type` / `log_data`） |
| `ruoyi-admin/src/main/resources/application.yml` | 匿名路径排除配置 |
| `script/sql/ygd_robot.sql` | 建表脚本（含 `device_name` 列与唯一索引） |
| `script/sql/ygd_robot_log_http_install.sql` | 已有库升级脚本（补列 + 升级唯一索引，可重复执行） |
