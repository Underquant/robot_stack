"""robot_actions — 建图/定位/导航/区域作业 指令包
(四个 Action Server + 区域作业路径生成节点 segment_planner)

协议对齐 sbRos 客户端:
  * 接口: interface_package.action.CommonInterface (req_msg/result_msg/feedback_msg 均 JSON 字符串)
  * Server: /map_cmd_group(建图) /loc_cmd_group(定位) /nav_cmd_group(导航) /region_cmd_group(区域作业)
  * 建图命令: 0x1301 启动 / 0x1302 停止(保存/不保存) / 0x1303 停止不保存
  * 区域作业: 0x1501 框选区域 / 0x1502 路径方案 / 0x1503 开始作业 / 0x1504 停止
             0x1505 续打 / 0x1506 清除续打 / 0x1507 作业参数 / 0x1508 避障模式

模块结构:
  * base.py            — ActionNodeBase 公共基类 (feedback/goal/cancel/统一入口)
  * protocol.py        — 协议与常量 (cmd_id/话题/路径/QoS 单一事实来源)
  * paths.py           — 机器人端路径 (logs 目录 + 日志文件路径)
  * atomic_io.py       — 原子文本/JSON 写入 (软链与不可写目录降级)
  * json_codec.py      — JSON 对象解析、文件读取与统一序列化
  * proc.py            — 子进程工具 (pkill_f 按命令行杀进程)
  * common.py          — 建图进程管理 (启动/停止/保存 2D+3D)
  * state.py           — 轻量共享状态 (空闲/建图/导航/区域作业, 跨进程互斥判断)
  * path_planner.py    — 牛耕覆盖路径几何算法 (无 ROS 节点, 供 segment_planner 调用)
  * segment_planner.py — 区域作业路径生成节点 (框选区域 → 覆盖路径 → 逐段发 /global_path)
  * servers/           — 四个 Action Server 入口 (mapping_server / loc_server / nav_server / region_server)
"""
