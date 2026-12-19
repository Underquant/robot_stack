"""ROS2 对接参数集中配置（单一事实来源）。

把「指令 → cmd_id → Action Server / Topic」的映射全部收口到这里，
改参数只动这一个文件，业务代码（dispatcher / robot_actions / topic_pub）
都从这里读，不在各处散落字符串字面量。

协议对齐 sb（subei-sbkit）：
  - 走 Action Server 的指令用十六进制 cmd_id（JSON-over-Action，
    Goal.req_msg = json.dumps({"cmd_id":"0x1401", ...})）
  - 走 Topic 直发的数据用消息类型 + 话题名

三组 Action Server（cmd_id 前缀分组）：
  0x13xx  建图     /map_cmd_group   （mapping_server）
  0x14xx  定位/导航 /loc_cmd_group、/nav_cmd_group
  0x15xx  区域作业  /region_cmd_group
"""
import os

# ============================================================
# 全局开关：SIMULATION_MODE
# ============================================================
# 置 1 时不发真实 ROS2 Action Goal / Topic（联调无 ROS 环境时用），
# 只打印「模拟模式」日志并返回占位回执。
SIMULATION_MODE = os.environ.get("LK_SIMULATION", "0") == "1"

# ============================================================
# Action Server 名（建图 / 定位 / 导航 / 作业）
# ============================================================
ACTION_SERVER_MAP = "map_cmd_group"          # 建图 Action Server
ACTION_SERVER_LOC = "loc_cmd_group"          # 定位 Action Server
ACTION_SERVER_NAV = "nav_cmd_group"          # 导航 Action Server
ACTION_SERVER_REGION = "region_cmd_group"    # 区域作业 Action Server

# 自定义 Action 消息类型（interface_package.action.CommonInterface）
# Goal/Result/Feedback 均为单 string 字段：req_msg / result_msg / feedback_msg
ACTION_INTERFACE_PKG = "interface_package"
ACTION_INTERFACE_NAME = "CommonInterface"

# Action 等待超时（秒）
ACTION_SERVER_WAIT_TIMEOUT = float(os.environ.get("LK_ACTION_WAIT", "5.0"))
ACTION_GOAL_ACCEPT_TIMEOUT = float(os.environ.get("LK_GOAL_ACCEPT", "5.0"))
ACTION_RESULT_TIMEOUT = float(os.environ.get("LK_ACTION_RESULT", "30.0"))
# 导航耗时可能很长（最长 3600s），单独放宽
ACTION_NAV_RESULT_TIMEOUT = float(os.environ.get("LK_NAV_RESULT", "3660.0"))

# ============================================================
# cmd_id 映射表（指令 -> 十六进制 cmd_id）
# ============================================================
# 结构：{ action: { cmd: cmd_id } }
# cmd 为 None 表示该 action 无子命令（直接一个 cmd_id）。
#
# —— 建图 0x13xx ——
CMD_ID_SLAM = {
    "start_mapping": "0x1301",   # 启动建图（2D + 3D）
    "save_map":      "0x1302",   # 保存地图（is_save=1）
    "stop_mapping":  "0x1303",   # 停止建图不保存（is_save=0）
}

# —— 定位 0x14xx ——
CMD_ID_LOC = {
    "loc_start":     "0x1405",   # 启动定位（重定位到 target）
    "loc_cancel":    "0x1406",   # 取消定位（关闭 run_loc_online）
    "loc_switch":    "0x1407",   # 切换地图
    "loc_republish": "0x1408",   # 补发初始位姿
}

# —— 导航 0x14xx ——
CMD_ID_NAV = {
    "nav_goto": "0x1401",        # 导航到点（is_forward=1, target）
    "nav_stop": "0x1400",        # 停止导航（cancel goal）
}

# —— 区域作业 0x15xx ——
CMD_ID_REGION = {
    "region_publish":  "0x1501",   # 发布框选区域
    "region_variant":  "0x1502",   # 切换路径方案
    "region_start":    "0x1503",   # 开始自动作业
    "region_stop":     "0x1504",   # 停止作业
    "region_resume":   "0x1505",   # 断点续打
    "region_clear":    "0x1506",   # 清除续打
    "region_params":   "0x1507",   # 作业参数
    "region_obstacle": "0x1508",   # 停障开关
    "region_abort":    "0x1509",   # 结束作业（清段/进度/选区）
}

# action -> cmd 表（对外指令名，供 dispatcher 路由时查）
ACTION_CMD_ID = {
    "slam":   CMD_ID_SLAM,
    "loc":    CMD_ID_LOC,
    "nav":    CMD_ID_NAV,
    "grind_region": CMD_ID_REGION,   # 作业区域（协议 §3.2 的 grind_region 对应 sb region）
}

# 哪些 cmd 需要「同步等 result」（动作必须完成才回执）
SYNC_RESULT_CMDS = {
    # 建图：保存必须等 result
    "save_map",
    # 定位：切图 / 补发位姿同步等，start/cancel 异步
    "loc_switch", "loc_republish",
    # 作业：配置类同步，执行类异步
    "region_publish", "region_variant", "region_clear",
    "region_params", "region_obstacle", "region_stop", "region_abort",
}

# ============================================================
# 话题名（Topic 直发 —— 数据下发 / 上报）
# ============================================================
# 底盘速度指令（手动控制，move/stop 走这里）geometry_msgs/Twist
TOPIC_CMD_VEL_MANUAL = "/cmd_vel_manual"

# 车机停止指令（字符型话题 std_msgs/String）：MQTT 断连等异常时，
# 本地直接下发一个字符串信号，由车机端订阅后自行处理整机停止。
TOPIC_ROBOT_STOP = "/robot_stop"

# 导航目标（也可以走 Action 的 /nav_cmd_group；此处保留话题通道备选）
TOPIC_NAV_GOAL = "/nav_goal"

# 里程计（机器人位姿上报，订阅）nav_msgs/Odometry
TOPIC_ODOM_BASE = "/odom_base"

# 初始位姿（定位回灌）geometry_msgs/PoseWithCovarianceStamped
TOPIC_INITIAL_POSE = "/initialpose"

# 栅格地图（建图时实时推送）nav_msgs/OccupancyGrid
TOPIC_MAP = "/map"

# 作业状态上报 std_msgs/String（JSON：idle/ready/running/paused）
TOPIC_JOB_STATE = "/job_state"

# 段进度文本 std_msgs/String
TOPIC_SEGMENT_PROGRESS = "/segment_progress"

# 辅助设备开关（磨盘升降/水/风/灯）std_msgs/String（JSON）
TOPIC_AUX_CTRL = "/aux_ctrl"

# 变频器控制 std_msgs/String（JSON：start/stop/set_speed）
TOPIC_VFD_CTRL = "/vfd_ctrl"

# 话题 -> 消息类型（用于 topic_pub 动态创建发布器时选消息类）
# 取值是 import 路径，如 "geometry_msgs.msg.Twist"
TOPIC_MSG_TYPES = {
    TOPIC_CMD_VEL_MANUAL: "geometry_msgs.msg.Twist",
    TOPIC_ROBOT_STOP:     "std_msgs.msg.String",
    TOPIC_NAV_GOAL:       "geometry_msgs.msg.PoseStamped",
    TOPIC_ODOM_BASE:      "nav_msgs.msg.Odometry",
    TOPIC_INITIAL_POSE:   "geometry_msgs.msg.PoseWithCovarianceStamped",
    TOPIC_MAP:            "nav_msgs.msg.OccupancyGrid",
    TOPIC_JOB_STATE:      "std_msgs.msg.String",
    TOPIC_SEGMENT_PROGRESS: "std_msgs.msg.String",
    TOPIC_AUX_CTRL:       "std_msgs.msg.String",
    TOPIC_VFD_CTRL:       "std_msgs.msg.String",
}

# ============================================================
# 底盘控制限幅（对齐 sb ros_config，可环境变量覆盖）
# ============================================================
MAX_LINEAR = float(os.environ.get("MAX_LINEAR_SPEED", "1.0"))
MAX_ANGULAR = float(os.environ.get("MAX_ANGULAR_SPEED", "0.8"))

# ============================================================
# 便利查询
# ============================================================
def cmd_id(action: str, cmd: str) -> str | None:
    """查某个 action+cmd 对应的 cmd_id，无则 None。"""
    table = ACTION_CMD_ID.get(action)
    if not table:
        return None
    return table.get(cmd)


def is_sync_result(cmd: str) -> bool:
    """该 cmd 是否需要同步等 result。"""
    return cmd in SYNC_RESULT_CMDS
