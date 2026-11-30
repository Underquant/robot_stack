"""协议与常量 — 单一事实来源 (对齐 sbRos 客户端 cmd_id 与主控资料)

供 mapping_server / loc_server / nav_server / common 统一引用, 消除散落重复。
"""
import os

from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

# ---- 协议 cmd_id (对齐 sbRos 客户端) ----
CMD_MAP_START = "0x1301"        # 启动建图
CMD_MAP_SAVE = "0x1302"         # 停止并保存地图 (is_save=1 保存 / 0 不保存)
CMD_MAP_FORCE_STOP = "0x1303"   # 停止不保存 (超时兜底)
CMD_NAV_GOTO = "0x1401"         # 开始导航
CMD_NAV_STOP = "0x1404"         # 停止导航
CMD_LOC_START = "0x1405"        # 重定位开始
CMD_LOC_CANCEL = "0x1406"       # 取消定位 (主控无此操作, 忽略)
CMD_LOC_SWITCH = "0x1407"       # 切换地图
CMD_LOC_REPUBLISH = "0x1408"    # 补发初始位姿 (不重启进程, 后端未收到置信度时自动触发)
CMD_REGION_PUBLISH = "0x1501"   # 发布框选作业区域 → /selected_region
CMD_REGION_VARIANT = "0x1502"   # 切换路径方案 → /path_variant(+/edge_sweep)
CMD_REGION_START = "0x1503"     # 开始自动作业 (区域+方案已就绪, 置信度≥80)
CMD_REGION_STOP = "0x1504"      # 停止作业
CMD_REGION_RESUME = "0x1505"    # 断点续打 → /global_path + start
CMD_REGION_CLEAR_RESUME = "0x1506"  # 清除续打进度
CMD_REGION_PARAMS = "0x1507"    # 设置作业参数 (working_width / robot_width / work_speed / turn_speed)
CMD_REGION_OBSTACLE = "0x1508"  # 设置停障开关 (stop=停障开 / off=停障关; 绕障 detour 已停用)
CMD_REGION_ABORT = "0x1509"     # 结束作业 (彻底作废: 停车 + 清段/进度/选区, 与 0x1504 暂停区分)

# ---- Action Server 名 ----
SERVER_MAP = "/map_cmd_group"
SERVER_LOC = "/loc_cmd_group"
SERVER_NAV = "/nav_cmd_group"
SERVER_REGION = "/region_cmd_group"

# ---- 话题 ----
TOPIC_SERVO_MODE = "/mode"  # 客户正式话题: 底盘节点订阅 /mode(manual/auto)
TOPIC_MASTER_CMD = "/master_panel/cmd"
TOPIC_VFD_STATUS = "/vfd/status"  # std_msgs/Int16  磨盘变频器开关: 1=启动 0=停止。
                                # 底盘节点订阅后写 Modbus 0x4013(磨盘开关寄存器);
                                # 转速是另一条话题 /vfd/run_speed。后端 /vfd/cmd 与
                                # MQTT grind_vfd start|stop 都发这条话题, 同名同类型
                                # (见 sbRos/state/robot_msg.TOPIC_VFD_STATUS)。
                                # 硬件只单向下发、无开关状态回读, 只能靠固定延时让位。
                                # **开**的时机: **一开始作业就开**, 不等车走到作业段起点。
                                # 0x1503(区域作业)与 0x1505(续打)都由 region_server 在受理
                                # "开始"那一拍开(见 _start_job / _start_resume): 磨盘从收到
                                # 指令到有实际切削能力有爬坡时间(见 VFD_ON_LEAD_SEC), 等车
                                # 走到起点才开则路径开头一段是没磨到的。
                                # 早期版本曾把 0x1503 的"开"交给 segment_planner(到第一个
                                # 作业段才开), 2026-09-22 按现场要求改回"作业一开始就开"。
                                # 点选导航(0x1401)共用 /master_panel/cmd=start 但**不磨**,
                                # 该路径不经 region_server, 不会把它打开。
                                # **关**一律由 region_server 收尾时做(见 _finish_job)。

# ---- 时序常量 ----
# 开磨盘(/vfd/status=1)与发车之间的让位: 磨盘从收到指令到真转起来有爬坡时间, 太短会漏磨
# 路径开头一小段(0.5s 是按变频器起转到有实际切削能力的经验值)。两个使用点口径必须一致:
#   * region_server._start_job              —— 作业起步 (0x1503);
#   * region_server._start_resume           —— 续打起步 (0x1505)。
VFD_ON_LEAD_SEC = 0.5
TOPIC_GLOBAL_PATH = "/global_path"
TOPIC_CONFIRM_INIT = "/lightning/confirm_init"
TOPIC_CONFIDENCE = "/lightning/confidence"
TOPIC_LOC_STATUS = "/lightning/loc_status"      # std_msgs/Int8  定位状态位(lightning LocalizationStatus):
                                                # 0=IDLE 1=INITIALIZING 2=GOOD 3=FOLLOWING_DR 4=FAIL
                                                # 3/4 = lidarLoc 连续 100/300 帧匹配失败、位姿退化为 DR 递推
                                                # (分数是匹配质量, 不代表位置正确; 状态位才是"输出可不可信")
TOPIC_ODOM = "/odom_base"
# FAST-LIO 原始里程计 (nav_msgs/Odometry, 世界系 camera_init) —— 与 TOPIC_ODOM(主控
# /odom_base, 已做 odom_offset 修正的底盘里程计) 是两个不同来源, 不要混用:
# 建图重启 Fast-LIO 时靠它确认节点出数 (见 common._odom_ready)。
TOPIC_FASTLIO_ODOM = "/Odometry"
TOPIC_MAP_FILE = "/map_file"
TOPIC_MAP_YAML = "/map_yaml"
TOPIC_INITIALPOSE = "/initialpose"
TOPIC_MODE = "/robot_mode"                 # 机器人模式广播 (idle/mapping/navigation, 轻量共享状态)

# ---- 路径规划 / 区域作业话题 (对齐主控资料 4.5/4.8/4.9/4.10/4.11) ----
TOPIC_SELECTED_REGION = "/selected_region"      # geometry_msgs/PolygonStamped  框选作业区域
TOPIC_PATH_VARIANT = "/path_variant"            # std_msgs/Int32  路径方案 0~23 (0~7 弓字为车机正式)
TOPIC_EDGE_SWEEP = "/edge_sweep"                # std_msgs/Bool   贴边补扫开关
TOPIC_WORKING_WIDTH = "/working_width"          # std_msgs/Float32  作业宽度 (m)
TOPIC_ROBOT_WIDTH = "/robot_width"              # std_msgs/Float32  机器人宽度 (m)
TOPIC_WORK_SPEED = "/work_speed"                # std_msgs/Float32  作业巡航速度 (m/s) → path_follower vx
TOPIC_WORK_TURN_SPEED = "/work_turn_speed"      # std_msgs/Float32  作业转向角速度 (rad/s) → path_follower rotate_angular
TOPIC_OBSTACLE_MODE = "/obstacle_mode"          # std_msgs/String   停障开关: stop(开, 默认)/off(关)
TOPIC_OBSTACLE_STATUS = "/obstacle_status"      # std_msgs/String   执行端避障状态上报 (JSON:
                                                # {"obstacle_detected":bool,"obstacle_distance":float,
                                                #  "obstacle_mode":"stop|off","detour_supported":bool})
                                                # 由 path_follower 发布 → nav/region_server 填进 feedback
TOPIC_EXEC_STATE = "/path_follower/state"       # std_msgs/String   执行端作业态上报 (JSON:
                                                # {"running":bool,"state":"IDLE|GO_TURN|...","ts":float})
                                                # 边沿变化立即发 + 1s 心跳, 由 path_follower 发布。
                                                # 用途: 停止指令(/master_panel/cmd=stop)是单向话题,
                                                # 丢包时上层完全无感 —— 各 server 靠它确认"停到没有"
                                                # (2026-09-12: 连点 8 次 0x1509 全部丢包, 机器人仍在跑)
TOPIC_FULL_PATH = "/full_path"                  # visualization_msgs/Marker  完整扫描路径
TOPIC_SEGMENT_LABELS = "/segment_labels"        # visualization_msgs/MarkerArray  段标签
TOPIC_SEGMENT_PROGRESS = "/segment_progress"    # std_msgs/String  段进度文本 (如 "3/12 已完成 25%")
TOPIC_SEGMENT_DONE = "/segment_done"            # std_msgs/String  执行端走完一段的信号
                                                # (segment_planner 与 nav_server 共同订阅)
TOPIC_JOB_STATE = "/job_state"                  # std_msgs/String (TRANSIENT_LOCAL) 作业状态:
                                                # idle(无路径) / ready(有路径未跑) /
                                                # running(执行中) / paused(停止后可续)
                                                # 由 segment_planner 发布 → 后端透传给 App
TOPIC_JOB_PAUSE_REASON = "/job_pause_reason"    # std_msgs/String (LATCHED) 自动暂停原因 JSON:
                                                # {"code":"loc_conf_low","percent":63,"threshold":70,
                                                #  "window_s":10} / {"code":"loc_status_low",
                                                #  "status":"FOLLOWING_DR"} / {"code":"loc_fault"} 等。
                                                # 只在自动暂停时发布一次; 后端在 job_state 离开
                                                # paused 时清除。App 按码显示标题、按触发值显示数值
                                                # (2026-10-18 起 App 删除自判定, 统一由车机判定)
TOPIC_JOB_SEG_RANGE = "/job_seg_range"          # std_msgs/String  本次作业的段范围, JSON:
                                                # {"from": 起始段, "to": 结束段}; to<0 = 到末尾。
                                                # 段号是绝对 0-based(与 /segment_labels 的段标签、
                                                # /segment_progress 的分子同口径, 见 segment_planner)。
                                                # 语义是**改起始段**, 不是"作业范围声明":
                                                # segment_planner 拿 from 与自己的 current_seg_idx
                                                # 比较, 不等就重置起点并规划一条进段。
                                                # 所以**只在不指定范围时(= 按断点继续)一条都不发**,
                                                # 由 segment_planner 用 current_seg_idx 补发当前段。
                                                # 带范围时 region_server 在 0x1503 的 "start"
                                                # **之前**发, segment_planner 暂存后由 start 那一拍消费。
                                                # 注意"继续作业"走的也是 0x1503 但不带 seg_from,
                                                # 早期版本会补成 from=0, 那会被误当成"改回第 0 段"把车
                                                # 从断点处派回路径起点(2026-09-24 现场实测)。
                                                # 磨盘开关不依赖本话题(见 TOPIC_VFD_STATUS): 点选
                                                # 导航借道 /master_panel/cmd=start 也不带它,
                                                # 但那条路根本不经过 region_server。
TOPIC_RESUME_PATH = "/resume_path"              # nav_msgs/Path (TRANSIENT_LOCAL)  续打剩余路径


# ---- 共享 QoS ----
# TRANSIENT_LOCAL(depth=1, RELIABLE) = 发布者保留最后一条, 晚加入的订阅者一连上就拿到它。
# 用于"跨节点重启仍必须保留当前值"的状态类话题。原先四个话题各写了一份逐字相同的
# QoSProfile(protocol.MAP_PATH_QOS / state._MODE_QOS / segment_planner 内联一份 /
# region_server._RESUME_QOS), 改一处必然分叉, 故收成一份:
#   * /map_file + /map_yaml  (loc_server 发布 → segment_planner / nav_server 订阅)
#   * /robot_mode            (state 发布 + 订阅, 模式广播)
#   * /job_state             (segment_planner 发布 → 后端透传 App)
#   * /resume_path           (后端发布 → region_server 订阅)
# 默认 VOLATILE 不保留历史, 节点晚启动就永久停在"未收到": 例如 ROS 栈整体重启后
# segment_planner / nav_server 收不到地图路径, 卡在"地图未加载", 切方案(0x1502)与
# 点选导航一律被忽略, App 上表现为"看不到路径规划"(2026-09-14 现场)。
LATCHED_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)

# ---- 指令互斥 ----
CMD_LOCK_FILE = "/tmp/sb_robot_actions.lock"  # 全局指令锁文件 (同机跨进程 flock, 任一时刻只允许一个指令执行)

# ---- 机器人端路径 (默认业务目录, 与 deploy/config.py 约定一致; 客户端可在 goal 用 map_path 覆盖) ----
LIGHTNING_YAML = os.path.expanduser("~/hl_ws/src/lightning-lm-master/config/default_livox.yaml")
# 派生点云主题配置: 由 start.sh 4e-0b 按机型 profile 的 lidar_topic 落盘。Fast-LIO 的 base 配置
# 在 ws_livox/install/share 里, colcon build 会重铺 —— 就地改会在下次编译后静默丢(表现成
# 「建图读错点云」却不报错), 故派生副本到 ros_ws/params/ 由这里优先使用。
# 文件名与 start.sh 的 _FL_OUT 必须一致(两处不同步 = 派生不生效且无任何报错),
# 目录约定与 app/services/robot_param_apply.py 的 _PARAMS_SUBDIR 一致。
FAST_LIO_PARAMS_FILE = "fast_lio.yaml"
# 无派生副本时的回退: fast_lio 包只装在 ws_livox 工作区(hl_ws 没有), 必须在 WS_LIVOX 环境下启动
FAST_LIO_LAUNCH_FALLBACK = "ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml"


def _find_ws_livox() -> str:
    """探测 ws_livox 工作区 (探测顺序对齐 start.sh 4e-0)"""
    for d in (os.path.expanduser("~/ws_livox"), "/home/linaro/ws_livox", "/home/ubuntu/ws_livox"):
        if os.path.isfile(os.path.join(d, "install", "setup.bash")):
            return d
    return ""


def _find_ros_ws() -> str:
    """探测 sbRosPackage 工作区 (探测顺序对齐 start.sh 4e-5 / robot_param_apply._find_ros_ws)

    新位置 ~/ros_ws 优先、旧位置 ~/sb/v2.0/ros_ws（2026-10-14 前，数据面目录）兜底 —— 与
    deploy/update.sh 的 _find_ros_ws 同一口径，存量车未搬迁成功时不至于读不到参数。
    """
    for d in (os.path.expanduser("~/ros_ws"), "/home/linaro/ros_ws", "/home/ubuntu/ros_ws",
              os.path.expanduser("~/sb/v2.0/ros_ws"), "/home/linaro/sb/v2.0/ros_ws",
              "/home/ubuntu/sb/v2.0/ros_ws"):
        if os.path.isfile(os.path.join(d, "install", "setup.bash")):
            return d
    return ""


def fast_lio_launch() -> str:
    """Fast-LIO 启动命令: 有 start.sh 派生的点云主题配置就用它, 否则回落 fast_lio 自带 mid360.yaml

    每次起建图时求值(而非模块导入时), 取运行时状态才不会读到旧快照。
    """
    ws = _find_ros_ws()
    if ws:
        params_dir = os.path.join(ws, "params")
        if os.path.isfile(os.path.join(params_dir, FAST_LIO_PARAMS_FILE)):
            return (f"ros2 launch fast_lio mapping.launch.py "
                    f"config_path:={params_dir} config_file:={FAST_LIO_PARAMS_FILE}")
    return FAST_LIO_LAUNCH_FALLBACK


WS_LIVOX = _find_ws_livox()
# 地图默认目录 (2D map.pgm/yaml 与 3D *.pcd 同放 <name>/ 单目录)
# 与后端 sbRos/config.py 对齐: 优先读 ROBOT_MAP_DIR 环境变量, 避免两端默认值分叉
MAPS_DIR = os.environ.get("ROBOT_MAP_DIR") or os.path.expanduser("~/sb/v2.0/maps")
