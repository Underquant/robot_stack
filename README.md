# robot_stack

Ubuntu 22.04 + ROS 2 Humble，Livox Mid-360s + 两轮差速底盘。定位采用已验证的 KISS-Matcher + small_gicp 重定位（原 slam_bringup），FAST-LIO 为原版 hku-mars 源码。

```
src/
├── third_party/FAST_LIO            原版 + 3 处补丁（ROBOT_STACK_PATCHES.md）
├── third_party/livox_ros_driver2   官方驱动（ROS2 布局）
├── rs_localization                 lio_bridge / relocalization（内置配准库源码）
├── rs_bringup                      launch + 配置
├── rs_navigation                   Nav2 规划/控制/碰撞监控（低速差速，仿真实车共用）
├── rs_description  rs_drivers  rs_safety  rs_mission  rs_cloud_bridge  rs_simulation  rs_interfaces
tools/mqtt_client_demo.py   docker/   docs/
```

| 启动 | 用途 |
|---|---|
| `mapping.launch.py` | 实车建图，`/save_map` 导出 pcd+pgm+yaml |
| `navigation.launch.py pcd_path:=...` | 定位 + Nav2（原 slam_bringup 用法） |
| `system.launch.py pcd_path:=... [mode:=sim]` | 整机：+底盘、twist_mux、safety_guard、mission、MQTT |
| `sim_mapping.launch.py` | 仿真建图 |

仿真：Gazebo Fortress 20×20 m 厂房，见 `docs/simulation.md`。

文档：`docs/getting_started.md`、`docs/architecture.md`、`docs/tf_tree.md`、`docs/mqtt_protocol.md`。
