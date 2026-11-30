# sbkit / ros_pkg —— ROS2 侧包骨架（**资产树**）

## 职责

保存新主控 ROS2 工作区（`<工程>/sbRosPackage/`）的**权威源码副本**，由
`Common/sync.manifest.json` 的 `python/sbkit/ros_pkg → <目标>/sbRosPackage` 条目 +
`Common/tools/sync_common.ps1` 整目录落到新主控（**落位后目录名与库内不同**，故在清单里单列一条）。

**本目录不是 Python 子包，是资产树** —— 这是它与 `sbkit` 其它子库的根本差别：

- 保留各 colcon 包原有目录结构（`package.xml` / `setup.py` / `setup.cfg` / `CMakeLists.txt` /
  `resource/<pkg>` / `action/*.action`），**不做任何包化改造**；
- `sbkit/__init__.py` **不导入**本目录，`import sbkit.ros_pkg` 无意义，本目录**不在 `sbkit` 的导入图内**；
- 内部 `import` 一律保持 colcon 包名（`robot_actions.*` / `robot_path_follower.*`），
  **不做 `sbkit.ros_pkg` 前缀替换**。

内容（实测 46 文件 = 33 py + 13 非 py）：4 个 colcon 包（`interface_package` / `robot_actions` /
`robot_path_follower` / `sb_ros_log`）+ 调试脚本 `tools/action_probe.py`。

静态完整性检查：

```bash
python -m sbkit.ros.workspace Common/python/sbkit/ros_pkg --strict-entrypoints
```

## 对外接口

### colcon 包与入口（按各 `setup.py` 的 `entry_points` / `interface_package` 的 `CMakeLists.txt` 实测）

| 包 | build_type | 入口（console_scripts → 实现） | 本目录内实现 |
|---|---|---|---|
| `interface_package` | `ament_cmake` | 无 console_scripts；`rosidl_generate_interfaces` 生成 action `interface_package.action.CommonInterface` | `action/CommonInterface.action` |
| `robot_actions` | `ament_python` | `segment_planner` → `robot_actions.segment_planner:main` | `robot_actions/segment_planner.py` |
| `robot_path_follower` | `ament_python` | `path_follower` → `robot_path_follower.path_follower:main` | `robot_path_follower/path_follower.py` |
| `sb_ros_log` | `ament_python` | 无 console_scripts（纯库包，被上面两包 import） | `sb_ros_log/log.py` |
| `tools/action_probe.py` | 非 colcon 包 | 无（命令行调试脚本：发 goal 并打印 feedback / result） | `tools/action_probe.py` |

### Action 接口

`CommonInterface.action` 三段均为 JSON 字符串：

```
string req_msg      # Goal
---
string result_msg   # Result
---
string feedback_msg # Feedback
```

四个 Action Server 名（按 `robot_actions/robot_actions/protocol.py` 实测；**接口约定，不可改名**，
改名会与现有主控的 Action 客户端不兼容）：

| 常量 | 值 | 用途 |
|---|---|---|
| `SERVER_MAP` | `/map_cmd_group` | 建图 |
| `SERVER_LOC` | `/loc_cmd_group` | 定位 |
| `SERVER_NAV` | `/nav_cmd_group` | 导航 |
| `SERVER_REGION` | `/region_cmd_group` | 区域作业 |

### 路径规划

`robot_actions` 同时携带与 ROS 节点解耦的纯规划内核，可在无 rclpy 环境下单独测试：

| 模块 | 职责 |
|---|---|
| `path_planner.py` | 稳定的公共门面，统一导出几何、A*、绕障与路线修复接口 |
| `plan_geometry.py` | 坐标换算、旋转/平移、线段密化 |
| `plan_grid.py` | 障碍膨胀、4 邻域 A*、路径直线化与连通分量标记 |
| `plan_detour.py` | 覆盖段裁剪、自由路线、轴向进段、自交叉修复与绕障压缩 |
| `coverage_geom.py` | 弓字/螺旋/错位扫描的覆盖几何 |
| `segment_planner.py` | 区域作业 ROS2 节点：选区 → 覆盖路径 → 分段下发与断点恢复 |
| `map_state.py` / `map_store.py` | 地图热重载、禁区、安全半径与规划掩码 |

`path_planner` 的核心导出包括 `DetourTrimmer`、`plan_free_route`、
`plan_axial_route`、`path_crossing_pairs`、`repair_self_crossings` 和
`compact_obstacle_detours`。调用方通过车宽、工作宽、起点方向与地图掩码注入机型差异，
核心库不读取业务配置。

路径规划资产通过 `sync_common` 落位到主控的 `sbRosPackage/`。Python wheel 有意
排除 `sbkit.ros_pkg`（见 `python/pyproject.toml`）；ROS2 侧请同步源码后执行
`colcon build`，不要期望从 `pip install subei-sbkit` 直接得到 colcon 工作区。

### 路径执行

`robot_path_follower` 是规划结果与底盘指令之间的通用执行层：

| 模块 | 职责 |
|---|---|
| `path_utils.py` | 路径投影、角度归一化、分段末速度规划 |
| `control_law.py` | 横向控制与转向输出 |
| `path_follower.py` | 路径状态机、停障迟滞、感知断流、绕障、定位与底盘反馈保护 |
| `job_recorder.py` | 规划路径、实走轨迹、暂停与作业完成记录 |

行为回归不依赖 rclpy，覆盖前方梯形停障区、8 帧建停 / 15 秒锁定 / 15 帧恢复、
感知断流 fail-safe、`stop/detour/off` 模式、横偏分级、行末与远跳变自愈、
底盘反馈保护、速度剖面以及暂停续作使用同一作业记录文件。

## 依赖

- **ROS2 运行时**：`rclpy`（含 `rclpy.action`）。`package.xml` 的 `exec_depend` 实测：
  - `robot_actions`：`rclpy`、`interface_package`、`sb_ros_log`
  - `robot_path_follower`：`rclpy`、`geometry_msgs`、`nav_msgs`、`visualization_msgs`、`std_msgs`、
    `python3-numpy`、`robot_actions`（复用参数文件路径解析）、`human_tracker_ros2`
    （`/tracked_humans` 障碍物来源，运行时 source 后可见）、`sb_ros_log`
  - `sb_ros_log`：`rclpy`
  - `interface_package`：`rosidl_default_runtime`、`action_msgs`、`builtin_interfaces`（buildtool：`ament_cmake`、`rosidl_default_generators`）
- **唯一的一处跨树依赖**：`robot_actions/robot_actions/map_store.py` 的
  `from sbkit.ros.utils.map_converter import parse_pgm, pgm_to_occupancy` —— PGM 解析在 Python 库
  `sbkit.ros` 内。方向是「ROS2 节点 → Python 库」，合法；**运行期要求主控的 ROS2 节点进程把
  `sbkit` 所在目录放进 `PYTHONPATH`**。缺失时不会崩：`_HAS_SHARED_CONVERTER=False`，
  退回 `cv2` / 手写阈值三值化（口径可能与主控显示层分叉）。
- **不依赖**上层工程：全库 `^\s*(from|import)\s+(sbRos|sbRosMqtt|app|sbCommon)\b` 实测**无命中**；
  注释里出现的 `sbRos` 只是同源说明（见「已知差异」6）。
- 第三方：`numpy`、`yaml`(PyYAML)；`cv2` 为可选（多处 `try/except` 兜底）。

## 同源

- 同源目录：`Ros2/robot-controller/sbRosPackage/`（当前主控 ROS2 工作区）。
- 路径规划与路径跟随回灌基线：`Ros2/robot-controller@b15c601b`（2026-11-01）；
  业务 Action Server 仍只以 `examples/servers/` 参考形式保留。
- 当前机器可执行资产：**46 文件 = 33 py + 13 非 py**（含说明文件和 `gitkeep.md`）。
- 行尾：源文件 13 个（计划扫描口径）/ 17 个（全量，含无扩展名 `resource/<pkg>` 3 个与
  `examples/servers/__init__.py`）为 CRLF，已全部归一为 LF；复核 `ALL LF`，无 BOM。

## 已知差异

1. **`lidar_tilt_correction/` 出库**（机型/雷达安装相关，spec §4.9）：源目录的
   `CMakeLists.txt` / `package.xml` / `src/lidar_tilt_correction_node.cpp` 3 个文件留在 `Ros2/`，不入库。
2. **`robot_actions/robot_actions/servers/` 出库**（业务编排：`mapping_server` / `loc_server` /
   `nav_server` / `region_server` + `__init__`，共 5 py），改以 `examples/servers/` 参考形式保留，
   `examples/servers/__init__.py` 顶部已注明「业务编排参考，新主控按需改写后放回自己的 ROS2 工作区；sbkit 不含这些实现」。
3. **出库 servers 的入口已清理**：`robot_actions/setup.py` 不再注册指向已出库
   `robot_actions.servers.*` 的 4 个 console_scripts，避免安装成功但启动时 `ImportError`。
   新主控把 `examples/servers/` 改写后放回 `robot_actions/robot_actions/servers/` 时，
   再按需补回 `mapping_server` / `loc_server` / `nav_server` / `region_server` 入口。
4. **`map_store.py` 的跨树依赖**（本目录唯一一处）：`from sbkit.ros.utils.map_converter import ...`，
   运行期要求 ROS2 节点进程的 `PYTHONPATH` 里有 `sbkit`（见「依赖」）。`except Exception` 兜底逻辑保留
   （导入 `sbkit.ros` 会连带拉入该包聚合入口的重依赖，失败不一定是 `ImportError`）。
5. **本目录是资产树、不是 Python 包**：无 `__init__.py` 之外的包化改造、内部 import 不加
   `sbkit.ros_pkg` 前缀、`sbkit/__init__.py` 不导入它、不在 `sbkit` 导入图内。同步落位到
   `<工程>/sbRosPackage/`（目录名与库内不同）。
6. **上游同源说明仍部分保留**：规划相关模块已把运行时代码依赖改为
   `sbkit.ros.utils.map_converter`，并将新增的机型表述中立化。未参与本轮回灌的
   `protocol.py` / `common.py` / `package.xml` / `CommonInterface.action` 等处仍可能保留
   `sbRos` 同源文字；这些只是说明，不是 import 或运行期依赖。
7. **Step 3 未改的机型标识符清单：实测为空（0 处）。** 中立化前共命中 11 处，**全部是注释 / docstring
   描述性文字**，无一是标识符、常量名、话题名或 action 名；已逐处改为中性表述，标识符与话题名一字未动：

   | 文件:行 | 原表述 | 现表述 |
   |---|---|---|
   | `robot_actions/robot_actions/protocol.py:37` | `grinder_remote` 订阅 /mode | `底盘节点` 订阅 /mode |
   | `robot_actions/robot_actions/protocol.py:40` | `grinder_remote` 订阅后写 Modbus 0x4013 | `底盘节点` 订阅后写 Modbus 0x4013 |
   | `robot_actions/robot_actions/segment_planner.py:57` | 与 `sbRos/utils/grinder_utils.py` 一致 | 与 `sbkit.ros` 的 variant 工具一致 |
   | `robot_actions/robot_actions/segment_planner.py:1348` | `GrinderUtils.parseSegmentProgress` | App 侧的段进度解析 |
   | `robot_path_follower/robot_path_follower/control_law.py:268` | 地坪研磨允许残差 | 作业执行允许残差 |
   | `robot_path_follower/robot_path_follower/path_follower.py:177` | 地坪研磨允许 1cm 横向残差 | 作业执行允许 1cm 横向残差 |
   | `robot_path_follower/robot_path_follower/path_follower.py:931` | `config/models/robot_grinder_*.yaml` | `config/models/` 下各机型 yaml |
   | `robot_path_follower/robot_path_follower/path_follower.py:1328` | 底盘(`grinder_remote`) | 底盘 |
   | `robot_path_follower/robot_path_follower/path_follower.py:1438` | (见 `grinder_remote`) | (见底盘节点侧) |
   | `examples/servers/region_server.py:255` | `grinder_remote` 写 Modbus 0x4013 | 底盘节点写 Modbus 0x4013 |
   | `examples/servers/region_server.py:301` | 见 `sbRos/core/ros_twist.py` 的 `_grinder_obstacle_cb` | 见后端 ros_twist 的障碍回执回调 |

   复核（`grinder` / `picking` / `fireguard` / `ros2controller` / `ros2grindmaster` / `研磨` / `采摘` / `巡检`，
   排除 `README.md` / `gitkeep.md`）：**全为 0**。
   > 注：工艺术语「磨盘」（执行机构）不在上述词表内，按计划未作改动，仍散见于 `protocol.py` /
   > `region_server.py` 等注释中，属同源事实描述。
8. **数字复核偏差**：Step 1 / Step 2 与计划 Expected 一致（无偏差）；Step 7 的 CRLF 文件数实测
   13（计划扫描口径）/ 17（全量扫描），已全部修正为 LF。本文件所有数字均以实测为准。
