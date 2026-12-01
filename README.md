# robot_stack

Ubuntu 22.04 + ROS 2 Humble，Livox Mid-360s + 两轮差速底盘。定位采用已验证的 KISS-Matcher + small_gicp 重定位（原 slam_bringup），FAST-LIO 为原版 hku-mars 源码。

```
src/
├── third_party/FAST_LIO            原版 + 3 处补丁（ROBOT_STACK_PATCHES.md）
├── third_party/livox_ros_driver2   官方驱动（ROS2 布局）
├── rs_localization                 lio_bridge / relocalization（内置配准库源码）
├── rs_bringup                      launch + 配置
├── rs_navigation                   Nav2 配置 + 覆盖规划 + 运动控制（docs/tech.md 第 6~7 节）
├── rs_description  rs_drivers  rs_safety  rs_mission  rs_simulation  rs_interfaces  rs_app_bridge
tools/pcd2pgm_clean.py   deploy/（开机自启动 systemd 单元）   docs/
```

| 启动 | 用途 |
|---|---|
| `mapping.launch.py` | 实车建图，`/save_map` 导出 pcd+pgm+yaml |
| `navigation.launch.py pcd_path:=...` | 定位 + Nav2（原 slam_bringup 用法） |
| `system.launch.py pcd_path:=... [mode:=sim]` | 整机：+底盘、twist_mux、safety_guard、mission |
| `sim_mapping.launch.py` | 仿真建图 |

仿真：Gazebo Fortress 20×20 m 厂房，见 `docs/simulation.md`。

文档全部统一在 `docs/` 下（2026-12-01 起合并整理，不再有根目录重复副本）：
- 上手：[`getting_started.md`](docs/getting_started.md)
- 架构总览：[`architecture.md`](docs/architecture.md)、[`tech.md`](docs/tech.md)（最完整，含变更记录）
- 设计提案（历史背景）：[`design.md`](docs/design.md)
- TF 树：[`tf_tree.md`](docs/tf_tree.md)
- 仿真：[`simulation.md`](docs/simulation.md)（含仿真直通真值定位）
- 低负载定位调优：[`localization_lowload.md`](docs/localization_lowload.md)
- App 接口服务（登录/地图库/进程管理，含从连上到跑起来的操作流程）：[`rs_app_bridge.md`](docs/rs_app_bridge.md)
- 开机自启动：[`deploy/README.md`](deploy/README.md)
- 诊断指南：[`diagnosis_guide.md`](docs/diagnosis_guide.md)
- 系统运行逻辑复盘（交付准备）：[`system_logic_review.md`](docs/system_logic_review.md)
- 历史调试记录（存档，不代表当前行为）：[`debug_log.md`](docs/debug_log.md)

### App 桥接启动与测试

在仓库根目录运行。需要 ROS 2 Humble、工作区依赖和已经构建的 ROS 接口包。
FastAPI、Uvicorn 和 Pillow 由 `scripts/setup_deps.sh` 安装，测试另需 pytest 和 httpx。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select rs_app_bridge
source install/setup.bash
scripts/robot.sh start bridge
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q src/rs_app_bridge/test
```

Android 连接主机的 `8080` 端口。通过 `APP_BRIDGE_PORT` 可以覆盖端口。

以下几份放在根目录，描述的是跨仓库/跨工程的东西，不属于 `robot_stack` 自身的技术文档，
故不并入 `docs/`：
- [`架构说明.md`](架构说明.md)：洛科智能研磨机工程整体架构（`lk_Ros2grinder`/`lk_web_api`/`lk_web` 三个子工程的梳理，`robot_stack` 只是其中车机主控的替代实现）
- [`ROS数据字典.md`](ROS数据字典.md)：云端平台（`lk_web_api`）的数据库表结构参考，与 `robot_stack` 的 ROS 话题/服务无关
- [`App接口联调清单(接口清单).csv`](App接口联调清单(接口清单).csv)：App 对接需求清单，`rs_app_bridge` 按此清单实现，参见 [`docs/rs_app_bridge.md`](docs/rs_app_bridge.md) 的覆盖对照表
