# ─────────────────────────────────────────────────────────────────────────────
# 本目录是**业务编排参考**, 不是 sbkit 的运行时组件, sbkit 不含这些实现。
#   这四个 Action Server 把 action 与各节点拼装起来, 属业务编排, 按 spec §4.9 出库;
#   新主控按需改写后放回自己的 ROS2 工作区 (robot_actions/robot_actions/servers/) —— 否则
#   robot_actions/setup.py 里 mapping_server / loc_server / nav_server / region_server
#   四个 console_scripts 入口会找不到实现。本目录不会被 sbkit 导入。
# ─────────────────────────────────────────────────────────────────────────────
"""四个 Action Server 入口
(console_scripts: ros2 run robot_actions mapping_server / loc_server / nav_server / region_server)"""
