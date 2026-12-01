# sbkit.zip 逆向分析报告

> 分析对象：`sbkit.zip`（解压后为单个 Python 包 `sbkit/`，v0.2.22，286 个 .py 文件）
> 定位：**机器人主控（robot-controller）后端通用库** —— ROS2 车机 + FastAPI Web 后端 + MQTT 云平台的一体化框架，业务层与库分离、可打包成 OTA 固件下发。

---

## 一、整体架构：10 个子包

| 子包 | 职责 |
|---|---|
| `common` | 日志 / 配置（config.yaml + env 覆盖）/ 认证 / 重试熔断限流 / HTTP 工具 |
| `commonDb` | 自研 SQLite ORM（Table/Column/QueryBuilder/备份恢复） |
| `commonIot` | MQTT 客户端、RRPC 报文信封、设备号、视频推流（WebRTC/SDP） |
| `commonAi` | LLM / TTS / Vision / YOLO / Pipeline 封装 |
| `ros` | **ROS2 交互骨架（核心，后端进程内运行）** |
| `ros_pkg` | **ROS2 colcon 工作区资产树（车机侧节点，非 Python 包）** |
| `cloud` | 云端协议框架（RRPC 指令分派、字段元数据、离线补发、OTA、固件升级） |
| `web` | FastAPI 工程骨架（app_factory / lifespan / selfcheck / readiness / Prometheus） |
| `models` | 机型 profile 加载 + 业务模块插件注册表 |
| `deploy` | Cython 源码保护 / OTA 打包 / 离线一键安装 |

关键设计：`import sbkit` **不加载任何子包**（PEP 562 惰性解析），deploy 脚本等轻量场景不会被拉起 FastAPI/MQTT/ROS 栈。

---

## 二、构建逻辑（逆向 `deploy/build.py` + `deploy/cython_build.py`）

`build.py` 落位到工程根执行，产物是 OTA 固件包，流程：

1. **版本自增**：读 `VERSION`，semver patch 自增（禁止 `-xxx` 后缀——平台用版本号做 OTA 比较，带后缀会被判成另一个版本），写回 `VERSION` 和 `sbkit/ros/config.py::APP_VERSION`，强制 LF（CRLF 会让车机健康检查版本比较失败误回滚）。
2. **预生成 Cython .c**：构建机先 `setup.py cythonize`，车机只跑 gcc，省一半编译时间；Windows 构建机没有 gcc 时跳过，由车机侧自行 cythonize。
3. **复制文件**：`main.py / requirements.txt / start.sh / stop.sh / VERSION / setup.py / sbkit/ / sbRosPackage/ / config/` + `deploy/` 白名单脚本（update.sh、install.sh、cython_build.py、ota/apply.sh、ros2/cython_build_ros.py、离线安装链路等）。
4. **清理**：删 `__pycache__`、`.pyc`、`.md`、`.c`；`.sh/.yaml` 全部转 LF；删 `sbRosPackage/tools/`（明文诊断脚本不随包发）。
5. **二进制包模式（核心）**：`apply_prebuilt_so()` 用车机上预编好的 aarch64 `.so` 替换**受保护模块**的明文 `.py`：
   - 受保护清单 = `critical_modules()` **按目录规则现算**（8 个子包递归收 .py，只保留各子包顶层 `__init__.py` 作入口；`sbkit/ros_pkg` 与 `sbkit/deploy` 不参与保护）；
   - 缺任何一个 .so 直接 `exit(1)`，绝不以明文源码上线；
   - ROS2 侧 3 个 ament_python 包（sb_ros_log / robot_actions / robot_path_follower）的业务 .py 同样换成 .so，由车机 colcon install 搬进 site-packages。
6. **清单与声明**：
   - `MANIFEST.json`：全部文件 SHA256 + git commit；
   - `firmware_manifest.json`：**必须放 tar 根级**（与 `robot-controller/` 同级），含 `version`、`robot_type`（单值，给未升级老固件的等值比对引导）、`robot_types`（机型白名单 = 包内 `config/models/` 实际携带的 profile）。
7. **打包与签名**：tar.gz（`robot-controller/` + 根级声明）→ SHA256 → RSA-4096 私钥签名（`--init-keys` 生成密钥对，公钥随包）。
8. **离线一键包（`--offline`）**：把 aarch64 wheel 打进 `deploy/installer/wheels/`，再用 `installer_header.sh + __PAYLOAD_BELOW__ + payload.tar.gz` 拼成自解压 `.run`（车机 sha256 自校验 → preflight → update.sh --local）。

**车机侧（cython_build.py）**：增量编译（源码 MD5 清单 `.cython-cache/src-md5.json`）、**不保留 .c 文件**（Cython 会把源码原文以注释嵌进 .c，留在车上等于源码落盘）、编译失败 `exit(1)` 触发 update.sh 回滚。

**sbRosPackage（ROS2 工作区）链路**：源码随 OTA 包送到车机 → update.sh 同步进 `~/ros_ws/src` → colcon build → 就地 Cython 保护 → 删除暂存明文源码。

### 构建逻辑的统一原则：**单一事实来源，清单现算不手抄**
- 受保护模块清单、bundle 排除目录、setup.py 的文件发现、预编 .so 校验，四处共用同一份规则函数，杜绝"新增模块忘了登记 → 明文源码留车"这类漂移；
- 协议常量（cmd_id、话题名、Action server 名）集中在 `protocol.py` 一处，所有 server/客户端引用它。

---

## 三、实现了哪些 ROS 功能

### A. `sbkit.ros`（Python 库侧，运行在主控后端进程）

| 模块 | 功能 |
|---|---|
| `_roscompat.py` | **rclpy/消息桩兼容层**：无 ROS2 环境（Windows 开发机）时自动安装 Twist/Odometry/Path/Marker 等消息桩和 Node/Executor/QoS 桩，使 SIMULATION_MODE 下整套后端可本机启动 |
| `config.py` | 配置注入中心：config.yaml + 环境变量覆盖；**机型 profile 热切换** `apply_robot_type()`（解析 profile → 刷新派生常量 → 重建回调 → 原子写回 config.yaml，失败整体回滚）；设备号、MQTT 平台参数、手动限速、看门狗超时 |
| `state/` | 全局状态单例：`robot_state`（模式/位姿/充电/故障）、`RobotMode`（idle/manual/mapping/navigation）、`robot_err` 故障表、`robot_msg` **端点状态表**（每个话题/Action 的订阅活性跟踪）、`simulation.py` 模拟数据生成（里程计运动学仿真等） |
| `core/ros_lifecycle.py` | ROS 生命周期：`init_ros` / MultiThreadedExecutor 起 daemon 线程 / 健康检查 / `restart_ros` / executor 崩溃落故障码 |
| `core/ros_twist.py` | **主节点 TwistPublisher（robot_controller）**：订阅 `/odom_base`、`/tf`（map→base_link）、`/joint_states`、定位置信度、作业状态等 20+ 话题；发布手动速度 `/cmd_vel_manual`（50Hz 活动/5Hz 空闲自适应定时器）；手动指令看门狗（超时自动零速停车）；内置 `MotionSafetySupervisor` 限幅与 `MotionAuthority` 运动权限租约 |
| `core/ros_bridge.py` | 门面 API：`get_odom / get_map_pose / get_chassis_fb / set_nav_goal / cancel_nav / set_robot_mode` |
| `core/ros_slam.py` | 建图全生命周期：subprocess 方式启动建图进程、异步保存地图（不阻塞 Web 线程）、保存后自动切图、地图列表/删除/重命名、auto_map 残留清理 |
| `actions/` | Action 客户端层：`ActionClientBase` + 定位/导航/区域作业/建图四组指令封装（cmd_id `0x13xx`/`0x14xx`/`0x15xx`，对齐 `CommonInterface.action`）+ 超时检查 |
| `qos.py / waits.py / freshness.py / diagnostics.py / endpoints.py` | QoS 规范与兼容性检查、Action Server/话题/服务的就绪等待、话题新鲜度跟踪、ROS 图快照诊断（`diagnose_ros`）、**声明式端点 profile**（话题/服务/Action 绑定可外置配置） |
| `utils/map_converter.py` | PGM 地图解析 → 占据栅格、像素↔世界坐标换算、降采样、缩略图生成（**这是全库唯一被 ROS 侧节点反向依赖的模块**） |
| `calibration.py / camera_calibration.py` | 手眼标定（eye-in-hand / eye-to-hand、离剔重标、static TF/URDF 导出）+ 相机内参标定（棋盘格/ChArUco/鱼眼/点云） |
| `grasp_planning.py / arm_plane_trajectory.py` | Marker 抓取位姿规划、机械臂平面轨迹/节拍计算（纯几何） |
| `hardware.py / motion_safety.py / motion_authority.py` | 底盘/执行器硬件抽象（含 Mock 实现）、运动安全限幅决策、**运动权限仲裁**（手动/导航/作业三类来源抢运动控制权） |
| `map_artifact.py / workspace.py` | 地图产物 manifest 校验；ROS 工作区完整性静态检查（`validate_ros_workspace --strict-entrypoints`） |
| `vendors/grinder/` | 机型专属桥接（磨盘 VFD 变频器、左右磨头电流/电压/转速/故障等话题），以 Mixin 可选导入——机型特有逻辑被隔离在此 |

### B. `sbkit.ros_pkg`（ROS2 colcon 工作区，落位后叫 `sbRosPackage/`）

| 包 | 类型 | 内容 |
|---|---|---|
| `interface_package` | ament_cmake | `CommonInterface.action`：Goal/Result/Feedback **三段均为 JSON 字符串** |
| `robot_actions` | ament_python | 入口 `segment_planner`（区域作业节点：选区→覆盖路径→分段下发→断点续作）；**与 ROS 解耦的纯规划内核**：A*、障碍膨胀、路径直线化、弓字/螺旋覆盖几何、绕障压缩、自交叉修复、地图热重载/禁区/安全半径（map_state/map_store）；`protocol.py` = 协议常量单一事实来源 |
| `robot_path_follower` | ament_python | 入口 `path_follower`：路径跟随执行层——状态机、梯形停障区、8 帧建停/15s 锁定/15 帧恢复迟滞、感知断流 fail-safe、绕障、定位质量保护、横偏分级、暂停续作同一作业记录文件；`control_law` 横向控制律 |
| `sb_ros_log` | ament_python | ROS 节点日志库（纯库包） |
| `examples/servers/` | 参考实现 | mapping/loc/nav/region 四个 Action Server 业务编排（**已出库，只作参考**）：如 nav_server 的置信度≥80 门槛、A* 逐段下发避障、到达圈停稳判定、停滞看门狗 |
| `tools/action_probe.py` | 调试脚本 | 发 goal 并打印 feedback/result |

四个 Action Server 名是**接口约定不可改**：`/map_cmd_group`（建图）、`/loc_cmd_group`（定位）、`/nav_cmd_group`（导航）、`/region_cmd_group`（区域作业）。

---

## 四、为什么要这样做（设计动机）

1. **库与 ROS 包彻底分离**：后端（FastAPI/MQTT/DB/AI）与 ROS2 工作区生命周期完全不同——前者 pip 装进 `/opt/robot-controller`，后者要 colcon build 进 `~/ros_ws`。所以 `ros_pkg` 是"资产树"而非 Python 包：保留 package.xml/setup.py 原结构、不被 `sbkit/__init__.py` 导入、wheel 打包有意排除，pip 装不出 colcon 工作区。
2. **唯一的跨树依赖可控**：只有 `map_store.py → sbkit.ros.utils.map_converter` 一处（PGM 解析逻辑不写两份），运行期要求 ROS 节点进程 PYTHONPATH 含 sbkit；缺失时 `_HAS_SHARED_CONVERTER=False` 降级到 cv2 兜底，不崩。
3. **JSON 化 Action 接口**：一个 `CommonInterface.action` 承载全部指令，靠 `cmd_id`（0x1301~0x1509）路由。加新指令不用改 .action 重新 rosidl 生成、不破坏老客户端兼容——版本演进成本极低。
4. **桩兼容层**：`_roscompat` 让无 ROS2 的开发机也能 import 全库，前端/后端/云协议开发与真车解耦，配合 SIMULATION_MODE 全链路仿真。
5. **机型中立**：库内零机型名词（README 里记录了逐处中立化清单），机型差异全部走 `config/models/<机型>.yaml` 声明式 profile；解析失败 fail-fast（宁可起不来也不按错误机型跑）。
6. **源码保护是硬约束**：Cython 编 .so + 删源码 + 不留 .c + 明文脚本不入包，整套失败即回滚，绝不带源码上线。
7. **安全分层**：运动权限（谁有权动）与运动安全（限幅/看门狗）分离，手动/导航/作业三类来源仲裁，防止并发抢车。
8. **可观测性内建**：端点活性表、话题新鲜度、图诊断、selfcheck/repair、crash reporter 都在库内，现场排查（"建图收不到点云"这类问题）有据可查。

---

## 五、接入自己的项目需要修改什么

### 必改（否则跑不起来或连错平台）

| # | 位置 | 改什么 |
|---|---|---|
| 1 | 工程目录 | 按 build.py 的 REQUIRED_FILES 组织工程根：`main.py`、`start.sh/stop.sh`、`VERSION`、`requirements.txt`、`setup.py`；`ros_pkg` 目录改名为 `sbRosPackage`（或自建 sync 落位） |
| 2 | `config/config.yaml` | `device_id / robot_type / lidar_type / simulation_mode / dir_* / platform_mqtt_* / manual_cmd_timeout_ms` 等全部换成你的值；**MQTT 默认指向人家平台 `iot.subei88.com`** |
| 3 | `sbkit/ros/config.py` | 协议登记键：`MQTT_HOST/PORT/USERNAME/PASSWORD`、`_BURNED_DEVICE_SECRET`（出厂密钥）、`FIRMWARE_APPLY_SCRIPT` 路径（默认 `/opt/robot-controller/deploy/ota/apply.sh`）、`generate_device_no` 的编号规则（15 位前缀 90） |
| 4 | `config/models/` | 机型 profile 全部按你的机器人重写（heads/modules/params_prefix/lidar_topic/defaults），`lidars.yaml` 换你的雷达型号表；profile 解析是 fail-fast 的，键名拼错起不来 |
| 5 | `ros_pkg/.../protocol.py` | **话题与 Action 名对齐你的驱动栈**：`/odom_base`、`/lightning/confidence`（NDT 定位置信度）、`/lightning/confirm_init`、`/cmd_vel_manual`、`/Odometry`（FAST-LIO）、四个 `*_cmd_group` Action 名、全部 cmd_id——这些是与 SLAM/定位/底盘的接口约定 |
| 6 | `ros/core/ros_slam.py` | 建图方式假设是 **subprocess 启动建图进程**（`is_mapping_alive` 轮询）；用别的方式（如 Action Server 方式建图）要改这一层 |
| 7 | `cloud/` | 整个云端协议框架是按对方"协议 05~10"（RRPC、签到换令牌、OTA 四端点、状态快慢节拍）写的；接自己平台要么重写 `module_base`/register 分派，要么不用 cloud 子包 |
| 8 | `vendors/grinder/` | 磨盘/VFD 机型桥接是你不需要的——删掉或换成你的执行机构（删除后 ros_twist 的 Mixin 导入有 try/except 兜底，能跑） |
| 9 | `deploy/` | 安装路径 `/opt/robot-controller`、systemd 服务名 `robot-controller.service`、update.sh/install.sh、OTA apply.sh、`--init-keys` 重新生成你自己的签名密钥对 |

### 按需改 / 可直接复用

- **可直接复用**：common（日志/重试/熔断）、commonDb（ORM）、web（FastAPI 骨架）、QoS/等待/诊断、map_converter、标定全家桶、硬件抽象与运动安全层——这些与具体车型无关。
- **接入顺序**（库的约定）：启动时先 `set_project_root()` 注入工程根 → `init_config(robot_type)` 落机型常量 → `init_ros()` + `start_executor()` → 再起 web/MQTT。
- **运行期注意**：ROS2 节点进程要把 sbkit 所在目录放进 `PYTHONPATH`（map_store 的跨树依赖）；examples/servers 的四个 server 是参考实现，需改写后放回 `robot_actions/robot_actions/servers/` 并在 setup.py 补回 console_scripts 入口。
- **打包**：如果不需要源码保护/OTA，可以完全不用 deploy 链路，只把 `sbkit/` 当普通 Python 库 pip 装（pyproject 有意排除 ros_pkg，ROS 侧单独 colcon build）。

### 最小接入路径（只想要 ROS 能力）

1. 拷 `sbkit/ros/` + `sbkit/common/` + `sbkit/models/`（ros 的依赖闭包）；
2. 写你自己的 `config.yaml` + 机型 profile；
3. colcon build `ros_pkg` 四个包（至少 interface_package + robot_path_follower，若不要覆盖规划可去掉 robot_actions）；
4. 后端进程 `init_ros()` 起 TwistPublisher，对齐 protocol.py 的话题名即可拿到：状态订阅/手动控制/导航/建图定位指令/安全限幅全套。

---

## 六、一句话总结

这是一套**「云端协议 + Web 后端 + ROS2 车机」三端一体的机器人主控框架**：Python 库（sbkit）负责状态管理、ROS 交互、安全与云对接并以 Cython .so 形态随 OTA 分发；ROS2 工作区（ros_pkg→sbRosPackage）负责规划与路径执行，通过 JSON 化 Action + 固定 cmd_id 协议与后端解耦。接入自己项目的核心工作量在：**配置键与平台地址、机型 profile、话题/Action 接口对齐、云端协议替换、机型专属 vendor 模块**这五处。
