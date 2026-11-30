# 架构说明

# 洛科智能研磨机器人工程 · 架构说明

> 本文件是 `subei_2026_ros2_lk` 全量架构梳理，覆盖每一个子工程、每一个目录、每一个核心文件。
> 生成依据：对三个子工程源码的完整目录扫描与关键文件阅读。

---

## 一、项目总览

**项目**：洛科智能研磨机器人（混凝土/石材地面研磨，ROS2 自主导航 + 区域作业）。

**三个子工程**：

| 子工程 | 角色 | 技术栈 | 部署位置 |
| --- | --- | --- | --- |
| `lk_Ros2grinder/` | 车机主控（机器人端） | Python FastAPI + ROS2 + Android | 机器人本体 |
| `lk_web_api/` | 平台后端（云端） | .NET 9（Furion + SqlSugar） | 云服务器 |
| `lk_web/` | 平台前端（浏览器） | Vue 3 + Vite + Ant Design Vue | 与后端同源部署 |

**通信关系（三条链路）**：

```
┌────────────┐  HTTP/WebSocket   ┌──────────────┐
│  lk_web    │ ────────────────▶ │  lk_web_api  │  (前端接口直连后端)
│  (浏览器)   │ ◀── MQTT(wss) ──── │   (.NET)     │  (浏览器直连 EMQX 收实时状态)
└────────────┘                   └──────┬───────┘
                                        │ MQTT 1883 (RRPC)
                                        ▼
                              ┌──────────────────┐
                              │  lk_Ros2grinder   │  (车机主控)
                              │  FastAPI + ROS2   │
                              └──────────────────┘
                                        ▲
                              ┌─────────┴─────────┐
                              │  Android App       │  (本机控制页, HTTP/WS 直连车机)
                              └───────────────────┘
```

- `lk_web` ↔ `lk_web_api`：HTTP 接口（`baseURL=/` 同源）。
- 车机 ↔ `lk_web_api`：MQTT 1883，上报遥测、接收任务/指令（RRPC 请求-响应）。
- 浏览器 ↔ EMQX：`wss` 直连，收机器人实时状态推送。
- Android App ↔ 车机主控：HTTP + WebSocket（本机局域网内操作页面）。

---

## 二、`lk_Ros2grinder/` — 车机主控

车机端是核心，包含四大块：**主控后端（FastAPI）、ROS2 工作区（sbRosPackage）、Android 控制页、第三方 ROS 源码（hl\_****ws / livox）**。

```
lk_Ros2grinder/
├── robot-controller/        # ★ 主控后端：FastAPI + MQTT + ROS2 桥接
│   ├── app/                 #   FastAPI 应用主体
│   ├── sbRosPackage/        #   ★ ROS2 工作区（Action Server、路径跟随等）
│   ├── deploy/              #   部署/打包/OTA 脚本
│   ├── config/              #   车机配置（地图/雷达型号）
│   ├── business/            #   业务逻辑（地图标点）
│   ├── data/                #   运行时状态 JSON（本地落盘）
│   ├── tests/               #   294 个 pytest 测试
│   ├── tools/               #   OTA 发布等工具
│   ├── main.py              #   入口
│   ├── start.sh / stop.sh   #   启停脚本
│   └── setup.py / build.py  #   打包
├── app/                     # ★ Android 主控页面（Kotlin）
├── hl_ws/                   # 第三方/自研 ROS2 源码（工作区）
└── livox/                   # 激光雷达 SDK 与驱动工作区
```

### 2.1 `robot-controller/` — 主控后端

`app/`** 目录**（FastAPI 应用）：

| 文件/目录 | 职责 |
| --- | --- |
| `main.py` | 进程入口 |
| `app/lifespan.py` | 应用生命周期（启动时初始化 MQTT、ROS 桥接、守护进程等） |
| `app/config.py` | 全局配置 |
| `app/routes/` | HTTP / WebSocket 路由（见下表） |
| `app/services/` | 业务服务层（见下表） |
| `app/utils/` | 工具（response、robot\_helpers、platform\_context） |
| `app/database/` | 本地 SQLite 实体（任务/清扫记录等） |

`app/routes/`** — 路由清单**（这是车机对外 HTTP/WS 接口的核心）：

| 文件 | 职责 |
| --- | --- |
| `api.py` | API 聚合入口 |
| `auth.py` | 登录/鉴权 |
| `robot.py` | 机器人总状态 |
| `robot_move.py` | 手动移动控制 |
| `robot_nav.py` | 点选导航 |
| `robot_lift.py` | 升降控制 |
| `robot_device.py` | 设备信息 |
| `map.py` / `mapSlam.py` | 地图管理 / 建图 |
| `mapLoc.py` | **定位原点（标原点/自动定位）** — 即前文 `loc_start` HTTP 通道 |
| `mapNav.py` | 地图导航 |
| `mapPoint.py` | 地图标点 |
| `mapArea.py` | 作业区域 |
| `mapPath.py` | 路径方案 |
| `region.py` | 区域作业控制 |
| `resume.py` | 断点续打 |
| `sweep.py` / `sweep_params.py` / `sweep_statistics.py` | 清扫/参数/统计 |
| `task.py` | 任务管理 |
| `vfd.py` | 磨盘变频器控制 |
| `camera.py` | 摄像头 |
| `wifi.py` | WiFi 配置 |
| `system.py` | 系统设置 |
| `log.py` | 日志 |
| `auxiliary.py` | 辅助功能 |
| `ws.py` / `ws_handlers.py` / `ws_responder.py` / `ws_broadcast.py` | WebSocket 通道（action 分派） |

`app/services/`** — 服务清单**：

| 文件 | 职责 |
| --- | --- |
| `location.py` | 定位（HTTP 标原点后端逻辑） |
| `location_credentials.py` | 定位凭证 |
| `coordinate_frame.py` | 坐标系转换（base↔lidar） |
| `lidar_apply.py` / `lidar_offset_calib.py` | 雷达参数/倾斜校正 |
| `grinder_params.py` | 研磨机参数 |
| `param_apply.py` / `robot_param_apply.py` | 参数下发 |
| `task_manager.py` / `task_report.py` | 任务管理/上报 |
| `map_pointcloud.py` | 地图点云 |
| `camera_recognition.py` / `camera_stream.py` | 摄像头识别/推流 |
| `daily_stats.py` | 日报统计 |
| `selfcheck_state.py` / `selfcheck_report.py` | 自检 |
| `debug_script.py` / `debug_report.py` | 调试 |
| `file_upload.py` / `log_upload.py` | 文件/日志上传 |
| `platform_http.py` / `platform_sign.py` | 平台 HTTP 交互/签名 |
| `app_crash_upload.py` / `backend_crash_guard.py` | 崩溃上传/守护 |
| `node_restart.py` | 节点重启 |
| `sim_data.py` | 模拟数据 |
| `sweep_record.py` | 清扫记录 |
| `config_report.py` | 配置上报 |

### 2.2 `sbRosPackage/` — ROS2 工作区

这是车机的 ROS2 算法/服务层，包含三个 ROS 包：

```
sbRosPackage/
├── robot_actions/        # ★ Action Server 包（核心）
│   └── robot_actions/
│       ├── protocol.py           # 协议常量（0x1301~0x1509 指令码、话题名）
│       ├── state.py              # 机器人模式状态
│       ├── paths.py / proc.py    # 路径 / 进程管理
│       ├── common.py / base.py   # 公共工具 / Action 基类
│       ├── loc_health.py         # 定位健康度判定
│       ├── map_state.py / map_store.py  # 地图状态/存储
│       ├── path_planner.py       # 路径规划
│       ├── plan_geometry.py / plan_grid.py / plan_detour.py / coverage_geom.py  # 规划几何
│       ├── segment_planner.py    # 分段作业规划
│       ├── json_codec.py / atomic_io.py  # JSON 编解码 / 原子写
│       └── servers/              # ★ 各 Action Server
│           ├── mapping_server.py # 建图 (0x1301~0x1303)
│           ├── loc_server.py     # 定位 (0x1405~0x1408) ← 前文重定位核心
│           ├── nav_server.py     # 导航 (0x1401/0x1404)
│           └── region_server.py  # 区域作业 (0x1501~0x1509)
├── robot_path_follower/  # 路径跟随执行器
│   └── robot_path_follower/
│       ├── path_follower.py      # 路径跟随主逻辑
│       ├── control_law.py        # 控制律
│       ├── path_utils.py         # 路径工具
│       └── job_recorder.py       # 作业记录
├── sb_ros_log/           # ROS 日志包
└── tools/action_probe.py # 指令探测工具（手动发 0x1405 等调试）
```

**关键协议（**`protocol.py`**）— cmd\_****id 指令码**：

| cmd\_id | 含义 |
| --- | --- |
| `0x1301/0x1302/0x1303` | 建图 开始/保存/强停 |
| `0x1401/0x1404` | 导航 去/停 |
| `0x1405` | **重定位开始**（loc\_start） |
| `0x1406` | 取消定位 |
| `0x1407` | 切换地图 |
| `0x1408` | 补发初始位姿 |
| `0x1501~0x1509` | 区域作业（框选/方案/开始/暂停/续打/参数/避障/结束） |

### 2.3 `app/` — Android 主控页面（Kotlin）

机器人本机的触屏控制页，包名 `com.subei.ros2grindmaster`：

| 目录 | 职责 |
| --- | --- |
| `base/` | App / BaseActivity / BaseFragment / CrashReporter |
| `config/Config.kt` | 配置 |
| `data/model/` | 数据模型（RobotData、GrinderParams、SysLog 等） |
| `network/api/` | Retrofit 网络（ApiClient、RetrofitService） |
| `network/websocket/` | WebSocket（WebSocketManager、WsApiService） |
| `network/` | GlobalAlertBus、MaintenanceWindow、UpgradeProgressWatcher |
| `ui/activity/` | ★ 大量页面（见下表） |
| `ui/fragment/` | 主界面分页（Auto/Control/Camera/Device/Map/Record/System） |
| `ui/adapter/` | RecyclerView 适配器 |
| `ui/dialog/` | 对话框 |
| `ui/viewmodel/MainViewModel.kt` | 主视图模型 |
| `utils/` | 工具（MapDiffApplier、AutoRegionStore、StateText 等） |
| `widget/common/` | ★ 自定义控件（雷达定位叠加、仪表盘、图表、标点选择器等） |

`ui/activity/`** 核心页面**：

| 页面 | 职责 |
| --- | --- |
| `MainActivity.kt` | 主界面 |
| `MapManageActivity.kt` / `MapEditActivity.kt` / `MapEraseActivity.kt` / `MapSelectActivity.kt` / `MapPickActivity.kt` / `MapDetailActivity.kt` | 地图管理/编辑/擦除/选择/选点/详情 |
| `MapManageAreaActivity.kt` / `MapManageAreaEditActivity.kt` / `MapManageAreaListActivity.kt` | 作业区域管理 |
| `MapManageLandmarkActivity.kt` / `MapManageLandmarkAdd/Edit/ListActivity.kt` | 地标（标点）管理 |
| `MapManageSlamActivity.kt` | 建图 |
| `LocalizationScanMatcher.kt` | **定位扫描匹配**（前文"自己匹配"相关） |
| `LidarCalibActivity.kt` | 雷达标定 |
| `GrinderParamsActivity.kt` / `AdvancedSettingsActivity.kt` / `DeviceConfigActivity.kt` | 参数/高级/设备配置 |
| `RobotUpgradeActivity.kt` | OTA 升级 |
| `SelfCheckActivity.kt` | 自检 |
| `MyLoginActivity.kt` / `MyCenterActivity.kt` / `MyInfoActivity.kt` / `MyUserList/Add/EditActivity.kt` | 登录/个人中心/用户管理 |
| `MyLogsActivity.kt` / `MyLogErrsActivity.kt` / `RobotLogActivity.kt` | 日志查看 |
| `PointCloudPreviewActivity.kt` | 点云预览 |
| `RobotMapBoundaryActivity.kt` | 地图边界 |
| `WifiSettingsActivity.kt` | WiFi 设置 |
| `LanguageSettingsActivity.kt` / `MyThemeSettingsActivity.kt` | 语言/主题 |

### 2.4 `hl_ws/` 与 `livox/` — 第三方 ROS 源码

| 目录 | 说明 |
| --- | --- |
| `hl_ws/grinder_remote/` | 研磨机遥控器 Modbus RTU 节点（众辰遥控器，寄存器 0x4010\~0x4023，控制轮速/磨盘/升降/照明） |
| `hl_ws/lightning-lm-master/` | **Lightning-LM**：Lightning-Speed Lidar Localization and Mapping（激光定位与建图，C++，NDT 匹配核心） |
| `hl_ws/boustrophedon_navigation/` | 弓字型（boustrophedon）覆盖路径导航 |
| `hl_ws/LiDAR_Human_Tracker_ROS2-main/` | 激光雷达人体追踪（第三方） |
| `livox/Livox-SDK2/` | 览沃激光雷达 SDK2 |
| `livox/ws_livox/` | Livox ROS2 驱动工作区 |

---

## 三、`lk_web_api/` — 平台后端（.NET 9 / Furion）

云端平台后端，负责设备、任务、数据管理，并接入车机 MQTT。采用 **Furion 框架**（动态 API：Service 自动生成 Controller，所以 `Controllers/` 下只有一个 `HomeController.cs`）。

```
lk_web_api/
├── iot-open-web-api.sln                  # 解决方案
├── Furion.Extras.DatabaseAccessor.SqlSugar/  # Furion 的 SqlSugar 扩展（框架）
├── Subei.Core/                           # 核心：缓存/鉴权/队列/Job/OAuth 等基础设施
├── Subei.Core.Application.Common/        # 通用业务（公司/会员/订单/商品等平台通用模块）
├── Subei.Core.Application.Ros/           # ★ ROS 机器人业务模块（本工程核心）
├── Subei.Web.Core/                       # Web 核心
└── Subei.Web.Entry/                      # 启动入口（Program/Startup/appsettings）
```

### 3.1 `Subei.Core.Application.Ros/` — ROS 业务模块（核心）

`Entity_IotRos/`** — 数据实体层**（35 张 `subei_ros_*` 表，字段说明见 `ROS数据字典.md`）：

| 子目录 | 说明 |
| --- | --- |
| `Base/` | ★ 各表的基类（属性真正定义在这里，如 `baseSubeiRosDevice.cs`） |
| `Module/` | 模块/能力/清扫/值守表（`SubeiRosCleanJob`、`SubeiRosModule`、`SubeiRosDeviceCapability`、`SubeiRosGuardHost`） |
| `Enum/` | 枚举（任务状态、报警级别、OTA 状态、清扫状态等 16 个） |
| `Dto/` | DTO |
| `DbInitializer.cs` | 数据库初始化 |
| `GlobalDefine.cs` | 全局常量 |

**核心实体（**`Base/`** + 同名实体）**：

| 实体 | 表 | 说明 |
| --- | --- | --- |
| `SubeiRosDevice` | `subei_ros_device` | 设备台账 |
| `SubeiRosDeviceType` | `subei_ros_device_type` | 设备型号 |
| `SubeiRosDeviceConfig` | `subei_ros_device_config` | 设备配置 |
| `SubeiRosDeviceOta` | `subei_ros_device_ota` | OTA 升级 |
| `SubeiRosFirmware` | `subei_ros_firmware` | 固件 |
| `SubeiRosMap` | `subei_ros_map` | 地图台账 |
| `SubeiRosMapPoint` | `subei_ros_map_point` | 地图标点 |
| `SubeiRosMapArea` | `subei_ros_map_area` | 作业区域 |
| `SubeiRosProject` / `ProjectDevice` / `ProjectPlan` / `ProjectVideo` | 项目相关 | 项目/项目设备/项目计划/项目视频 |
| `SubeiRosTask` / `TaskItem` / `TaskReport` / `TaskReportLog` / `TaskReportStep` | 任务相关 | 任务/任务项/任务报告 |
| `SubeiRosCommand` | `subei_ros_command` | 指令记录 |
| `SubeiRosTelemetry` | `subei_ros_telemetry` | 遥测 |
| `SubeiRosLog` | `subei_ros_log` | 日志 |
| `SubeiRosAlarm` | `subei_ros_alarm` | 报警 |
| `SubeiRosSelfCheck` | `subei_ros_self_check` | 自检 |
| `SubeiRosAdItem` / `AdManifest` | 广告相关 | 广告 |
| `SubeiRosDebugReport` | 调试报告 | 调试报告 |
| `SubeiRosDispatchLog` | 下发日志 | 下发日志 |
| `SubeiRosDeviceFile` | 设备文件 | 设备文件 |
| `SubeiRosBizUserSetting` | 用户设置 | 用户设置 |
| `SubeiRosCleanJob` / `CleanJobItem` / `CleanMetric` | 清扫相关 | 清扫任务 |

`Service/IotRos/`** — 服务层**（按业务域分组，每个域有 Service + Dto）：

| 目录 | 职责 |
| --- | --- |
| `Device/` | 设备、型号、固件、遥测、OTA |
| `Map/` | 地图、标点、区域、覆盖 |
| `Task/` | 任务、指令、报告、台账同步 |
| `Project/` | 项目、计划、计划生成器 |
| `Clean/` | 清扫 |
| `Ad/` | 广告 |
| `Alarm/` | 报警 |
| `Analysis/` | 数据分析 |
| `Business/` | 业务 |
| `Debug/` | 调试 |
| `Guard/` | 值守 |
| `Log/` | 日志 |
| `Model/` | 模型 |
| `Module/` | 模块/概览 |
| `Protocol/` | 协议（配置上报/文件/自检） |
| `SelfCheck/` | 自检 |
| `Video/` | 视频 |

`ServiceApi/ApiIot/IotRos/`** — 设备侧 API 层**（车机上报/交互的接口）：

| 文件 | 职责 |
| --- | --- |
| `ApiRosInitService.cs` | 初始化 |
| `ApiRosDeviceTaskService.cs` | 设备任务 |
| `ApiRosDeviceLogService.cs` | 设备日志 |
| `ApiRosDeviceFileService.cs` | 设备文件 |
| `ApiRosDeviceConfigService.cs` | 设备配置 |
| `ApiRosDeviceSelfCheckService.cs` | 自检上报 |
| `ApiRosDeviceSignService.cs` | 签名 |
| `ApiRosMapDeviceService.cs` | 地图 |
| `ApiRosOtaDeviceService.cs` | OTA |
| `ApiRosDeviceAdService.cs` | 广告 |
| `ApiRosDeviceDebugService.cs` | 调试 |
| `RosDeviceFileStorage.cs` | 文件存储 |
| `RosDeviceReportAuth.cs` | 上报鉴权 |
| `RosFwTicketStore.cs` / `RosMapExportTicketStore.cs` | 票据存储 |
| `ITrashRobotTaskSync.cs` | 任务同步接口 |

`Worker/`** — 后台 Worker**：

| 文件 | 职责 |
| --- | --- |
| `WorkerRosMqtt.cs` | ★ MQTT 接入（车机遥测/指令） |
| `RosMqttClient.cs` / `RosMqttOptions.cs` / `IRosMqttExtension.cs` | MQTT 客户端/配置/扩展 |
| `RosDispatchEngine.cs` | ★ 指令下发引擎 |
| `RosProjectPlanScheduler.cs` | 项目计划调度 |
| `RosDemoSimulator.cs` | 演示模拟器 |
| `WorkerRosLogClean.cs` | 日志清理 |

### 3.2 `Subei.Web.Entry/` — 启动入口

| 文件 | 职责 |
| --- | --- |
| `Program.cs` / `Startup.cs` | 启动配置 |
| `appsettings.json` / `.Development.json` / `.Production.json` | 配置（数据库/MQTT/OSS/地图 Key） |
| `Dockerfile` | 容器化 |
| `Controllers/HomeController.cs` | 唯一显式控制器（其余由 Furion 动态 API 生成） |
| `templates/` / `Views/` / `wwwroot/` | 模板/视图/静态资源 |

### 3.3 其他层

- `Subei.Core/`：基础设施（`Cache`/`Captcha`/`Const`/`Enum`/`Filter`/`Hubs`/`Job`/`Manager`/`OAuth`/`Service`/`SimpleQueue`/`Util`/`EventSubscriber`/`Extension`）。
- `Subei.Core.Application.Common/`：平台通用业务（公司/会员/订单/商品/优惠券/支付等，与 ROS 无关的通用模块）。
- `Subei.Web.Core/`：Web 通用核心（Handlers 等）。
- `Furion.Extras.DatabaseAccessor.SqlSugar/`：Furion 的 SqlSugar ORM 扩展（框架层，含 Repositories/UnitOfWork/Extensions/Internal）。

---

## 四、`lk_web/` — 平台前端（Vue 3）

云端管理平台前端。`mainIotRos` 是机器人业务，`system`/`main` 是通用平台功能。

```
lk_web/
├── index.html / vite.config.js / package.json / jsconfig.json
├── src/
│   ├── main.js / App.vue / permission.js   # 入口/权限
│   ├── api/modular/        # API 层（按模块分包）
│   ├── views/              # 页面
│   ├── components/         # 组件
│   ├── composables/        # 组合式函数
│   ├── layouts/            # 布局
│   ├── router/             # 路由
│   ├── stores/             # 状态管理（Pinia）
│   ├── config/             # 配置（主题/站点）
│   ├── utils/              # 工具
│   └── styles/             # 样式
```

### 4.1 `api/modular/` — API 层

| 目录 | 职责 |
| --- | --- |
| `mainIotRos/` | ★ 机器人业务 API（见下表） |
| `main/` | 平台通用业务（公司/会员/订单/商品等） |
| `system/` | 系统管理（用户/角色/菜单/字典等） |

`mainIotRos/`** 机器人 API 清单**：

| 文件 | 职责 |
| --- | --- |
| `rosRequest.js` | 统一请求封装（axios） |
| `rosCommand.js` | 指令（`/RosCommand/send` 等） |
| `rosDevice.js` / `rosDeviceType.js` / `rosDeviceOta.js` | 设备/型号/OTA |
| `rosFirmware.js` | 固件 |
| `rosMap.js` / `rosMapPoint.js` / `rosMapArea.js` | 地图/标点/区域 |
| `rosProject.js` / `rosProjectPlan.js` | 项目/计划 |
| `rosTask.js` / `rosTaskReport.js` | 任务/报告 |
| `rosTelemetry.js` | 遥测 |
| `rosAlarm.js` | 报警 |
| `rosLog.js` | 日志 |
| `rosSelfCheck.js` | 自检 |
| `rosModule.js` | 模块 |
| `rosModel.js` | 模型 |
| `rosOverview.js` | 概览 |
| `rosAnalysis.js` | 分析 |
| `rosClean.js` | 清扫 |
| `rosProtocol.js` | 协议 |
| `rosVideo.js` | 视频 |
| `rosAd.js` | 广告 |
| `subeiIotDevice.js` | IoT 设备 |

### 4.2 `views/mainIotRos/` — 机器人业务页面

| 目录 | 职责 |
| --- | --- |
| `dashboard/` | 仪表盘 |
| `monitor/` | ★ 实时监控（`index.vue`、`RosPoseMap.vue` 位姿地图、`RosTrendChart.vue` 趋势图） |
| `command/` | ★ 远程指令（含 `panels/clean.vue`；`useRosDevice.js` 里就是前文的 `locStart()` 等） |
| `device/` | 设备管理（含 `param/`、`type/`） |
| `map/` | ★ 地图（`index.vue`、`RosMapCanvas.vue` 地图画布、`mapEditForm/pointEditForm/pointBatchForm/areaEditForm`） |
| `project/` | 项目（含 `board/`、`detail/`、`areaEditor`、`planForm` 等） |
| `task/` | 任务（含 `record/`、`report/`） |
| `module/` | 模块（含 `clean/`） |
| `firmware/` | 固件 |
| `ota/` | OTA |
| `selfCheck/` | 自检 |
| `alarm/` | 报警 |
| `log/` | 日志 |
| `videoCenter/` | 视频中心 |
| `gis/` | GIS 地图 |
| `ad/` | 广告 |
| `composables/` | `useRosDevice.js`（★ 设备数据层 + 指令）、`useDeviceOptions.js`、`rosDateRange.js` |
| `constants.js` | 常量 |

### 4.3 其他

- `utils/`：`biz/rosMqtt.js`（★ MQTT 封装，`rosPublish`/`rosSendAction`/`rosRrpcById`）、`biz/hatCommand.js`、`net/realtime.js`、`net/request.js`、`buildingRobot/`（地图构建工具）、`chart/`、`media/`（直播/对讲）、`map/`（高德）、`subeiOss/`（OSS）。
- `components/`：`subeiCommon/`（通用表单/表格/上传）、`subeiMap/`（地图组件）、`charts/`（图表）、`datav/`（数据可视化）、`Menu/`、`AppIcon`、`UserMenu` 等。
- `stores/`：`user`、`permission`、`theme`、`deviceMsg`（Pinia 状态）。
- `views/system/`** + **`views/pup/`：系统管理页面 + 弹出选择器（`pup` 是 Popup 选择器）。
- `views/userLoginReg/`：登录/注册。

---

## 五、关键数据流（结合前文定位链路）

### 5.1 定位（loc\_start）的两条通道

| 通道 | 路径 | 原始数据 |
| --- | --- | --- |
| **MQTT** | 前端 `locStart()` → `rosPublish` RRPC → 车机 `ingress.py` → `cloud/actions.py` → `send_loc_command(CMD_LOC_START)` → 0x1405 Goal → `loc_server` | `{action:'loc', cmd:'loc_start'}`（无坐标） |
| **HTTP** | Android/浏览器 → 车机 `mapLoc.py` `/origin` → `send_loc_command(CMD_LOC_START, target={x,y,theta})` → 0x1405 Goal → `loc_server` | `{map_name, x, y, theta}`（带坐标） |

### 5.2 定位服务端处理（`loc_server.py` 的 0x1405）

```
收到 0x1405 Goal
 → 建图/导航/作业中拦截
 → 判 need_restart（进程存活 + 地图是否变 + 健康度）
 → 需要则：pkill lightning → 更新 yaml map_path → launch run_loc_online
 → 复用则：直接用存活进程
 → 发 /initialpose（x,y,theta）
 → 等 NDT 收敛（confidence≥1.8）→ 发 /lightning/confirm_init
 → 锚点闭合 → 存种子 → succeed
```

> 前文讨论的"方案 A"改动（`loc_start` 只开进程、不发 initialpose、自己匹配）即作用于本段第 5\~8 步。

---

## 六、配置文件索引

| 文件 | 说明 |
| --- | --- |
| `lk_web/.env` / `.env.iotRos` | 前端环境变量（接口地址/MQTT/OSS） |
| `lk_web_api/Subei.Web.Entry/appsettings*.json` | 后端配置（数据库/MQTT/OSS/地图 Key） |
| `lk_Ros2grinder/robot-controller/config/config.yaml` | 车机主配置 |
| `lk_Ros2grinder/robot-controller/config/models/*.yaml` | 机型配置（1h/2h/3h 磨头）+ 雷达型号 |
| `lk_Ros2grinder/app/local.properties` | Android SDK 路径 |
| `lk_Ros2grinder/app/version.properties` | Android 版本 |

---

## 七、构建与发布

| 动作 | 命令 |
| --- | --- |
| 平台后端运行 | `cd lk_web_api && dotnet run --project Subei.Web.Entry`（端口 5611） |
| 平台前端运行 | `cd lk_web && npm install && npm run dev` |
| 车机主控运行 | `cd robot-controller && python main.py` |
| 车机测试 | `python -m pytest tests -q` |
| Android 打包 | `cd lk_Ros2grinder/app && ./gradlew.bat :app:assembleDebug` |
| OTA 发布 | `python tools/publish_ota.py --bump patch --device-no <设备号> --with-hl-ws` |

---

> 附：数据表字段与源码行号的映射见 `字典字段源码位置映射.md`（由 `map_dict.py` 自动生成）；ROS 35 张表的字段说明见 `ROS数据字典.md`。
