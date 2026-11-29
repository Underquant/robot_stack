# robot_stack

Ubuntu 22.04 + ROS 2 Humble，Livox Mid-360s + 两轮差速底盘。定位采用已验证的 KISS-Matcher + small_gicp 重定位（原 slam_bringup），FAST-LIO 为原版 hku-mars 源码。

```
src/
├── third_party/FAST_LIO            原版 + 3 处补丁（ROBOT_STACK_PATCHES.md）
├── third_party/livox_ros_driver2   官方驱动（ROS2 布局）
├── rs_localization                 lio_bridge / relocalization（内置配准库源码）
├── rs_bringup                      launch + 配置
├── rs_navigation                   Nav2 配置 + 覆盖规划 + 运动控制（docs/coverage.md）
├── rs_description  rs_drivers  rs_safety  rs_mission  rs_simulation  rs_interfaces
tools/pcd2pgm_clean.py   docker/   docs/
```

| 启动 | 用途 |
|---|---|
| `mapping.launch.py` | 实车建图，`/save_map` 导出 pcd+pgm+yaml |
| `navigation.launch.py pcd_path:=...` | 定位 + Nav2（原 slam_bringup 用法） |
| `system.launch.py pcd_path:=... [mode:=sim]` | 整机：+底盘、twist_mux、safety_guard、mission |
| `sim_mapping.launch.py` | 仿真建图 |

仿真：Gazebo Fortress 20×20 m 厂房，见 `docs/simulation.md`。

文档：`docs/getting_started.md`、`docs/architecture.md`、`docs/tf_tree.md`。

sudo ifconfig eth0 192.168.3.5 netmask 255.255.255.0
sudo ifconfig wlan0 192.168.1.0 netmask 255.255.255.0 192.168.1.0

默认速度由启动参数 speed 控制，单位是 m/s：

- speed:=auto（默认）：实车用 normal 档，即 0.35 m/s；仿真用 0.8 m/s。实车硬上限为 0.6 m/s，仿真为 1.0 m/s。system.launch.py
- 启动时可指定档位或数值，例如 `src/rs_bringup/scripts/system.sh pcd_path:=... speed:=slow`，或 `speed:=0.4`。档位定义在 speed_manager.py。
- 运行中可即时修改，例如 ros2 param set /speed_manager level slow，或 ros2 param set /speed_manager max_linear 0.4。

机器人当前模型尺寸约为 长 0.42 m、宽 0.39 m、高 0.25 m，参数在 diff_mid360.urdf.xacro。修改车体外形时，也要同步调整 Nav2 的局部 footprint、全局 robot_radius 和清扫规划 footprint，分别位于 nav2_lowspeed.yaml 和 coverage.yaml。当前 footprint 相对驱动轮轴中点，前伸 0.10 m、后伸 0.32 m、左右各 0.195 m。差速轮距和轮半径在 Xacro 与 chassis.yaml 中也有对应参数，实车需要按测量值一致设置。
