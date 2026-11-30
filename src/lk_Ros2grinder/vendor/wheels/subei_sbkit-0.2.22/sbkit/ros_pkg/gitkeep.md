# 本目录不是 Python 包

`ros_pkg/` 保存新主控 ROS2 工作区（`<工程>/sbRosPackage/`）的权威源码副本。
`sbkit/__init__.py` **不导入**本目录；内部 `import` 使用 colcon 包名
（`robot_actions.*` / `robot_path_follower.*`），不做 `sbkit.ros_pkg` 前缀替换。
同步与落位见 `Common/sync.manifest.json` 与 `Common/tools/sync_common.ps1`。
