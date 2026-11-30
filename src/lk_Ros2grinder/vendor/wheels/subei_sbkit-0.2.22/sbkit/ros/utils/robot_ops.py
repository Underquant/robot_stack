"""机器人操作共享验证与执行逻辑 — HTTP 路由 / WebSocket Handler / MQTT 共用

原在上层工程的 HTTP 工具层：车机侧编译产物也要用这些函数，
不应反向依赖 HTTP 路由层，故下沉到本库，由上层工程的两侧共用；
依赖 FastAPI / AppError 的 HTTP 层封装（ensure_not_charging / ensure_ros_healthy）
仍留在上层工程。

与真实主控 master_panel.py 对齐：
  - 手动摇杆速度发布到 /cmd_vel_manual（主控对应 `manual_vel_pub`）
  - 同时保留后台原本的 /cmd_vel 发布路径（用于 ROS twist 安全链）
  - 模式切换话题：/mode（grinder_remote 订阅 manual/auto）

注意（本模块位于本包内，会被 Cython 编译为 .so）：
  - 函数签名一律不写类型注解 —— Cython 会把 `x: float` 强类型化为 C double，
    实参传 None / 字符串时直接 TypeError；而调用方（WS 报文 / MQTT 上报的字符串
    数值）确实会传这类值（同 utils/job_utils.py 的模块说明）。
"""

from ..config import MAX_LINEAR, MAX_ANGULAR, SIMULATION_MODE
from ..core import ros_bridge, ros_lifecycle
from ..core import ros_twist as _tn
from ..state import robot_state, RobotMode
from ..motion_authority import MOTION_AUTHORITY
from ..actions import (
    send_region_command, CMD_REGION_PARAMS, CMD_REGION_VARIANT, CMD_REGION_OBSTACLE,
    CMD_REGION_PUBLISH,
)
from ...common import log

# ROS 不可用时的统一提示文案（各控制/建图端点共用）
ROS_UNAVAILABLE_MSG = "ROS 不可用，请尝试 /api/v1/ros/restart"

# 导航进行中重算清扫路径的拒绝文案（新路径会覆盖执行端正在跟踪的路径）
NAV_BUSY_MSG = ("导航进行中，无法重算清扫路径：新路径会覆盖执行端正在跟踪的路径，"
                "导致导航中断。请先停止导航。")


def validate_speed(linear_x, linear_y, angular_z):
    """校验速度参数，超范围返回错误消息，合法返回 None"""
    if abs(linear_x) > MAX_LINEAR:
        return f"线速度超出范围 (max={MAX_LINEAR})"
    if abs(linear_y) > MAX_LINEAR:
        return f"横向速度超出范围 (max={MAX_LINEAR})"
    if abs(angular_z) > MAX_ANGULAR:
        return f"角速度超出范围 (max={MAX_ANGULAR})"
    return None


def is_charging():
    """机器人是否正在充电"""
    return robot_state.is_charging


def is_ros_healthy():
    """ROS executor 是否健康"""
    return ros_lifecycle.is_ros_healthy()


# 作业/续打占用的 nav_stage（robot_state.begin_job 的实参），其外的非空闲 stage 归点导航
_JOB_STAGES = ("running", "resuming")
_MOTION_SOURCE_LABELS = {
    "manual": "手动控制",
    "navigation": "导航",
    "job": "区域作业",
    "calibration": "标定",
}


def is_nav_running():
    """点导航(0x1401)是否进行中

    nav_active 被导航与区域作业/续打共用（都走 robot_state.begin_job），只能按 stage
    区分：作业是 running/resuming，导航是 rotating（update_robot_nav_start 设置）。
    清扫路径重算会覆盖 /global_path 并让执行端切到 GO_TURN 走去清扫起点，导航进行中
    必须拒绝（供 mapPath / region 路由复用）。
    """
    return bool(robot_state.nav_active) and robot_state.nav_stage not in _JOB_STAGES


def is_job_running():
    """区域作业(0x1503 开始 / 0x1505 续打)是否进行中 —— 只看作业本身，不含点导航

    真实模式以 action goal 句柄为准（region_start/region_resume 异步下发期间持有，
    作业 result 到达后释放）；模拟模式没有 Action，由 region 路由的 begin_job()/end_job()
    维护 nav_active。

    mapPath（切换路径方案）与 MQTT grind_path 原先各写一份、判据逐字相同，故收口到这里：
    "作业中禁止切方案"在 App 与云端两侧必须是同一判据，缺一侧就能绕过。
    """
    if SIMULATION_MODE:
        return bool(robot_state.nav_active)
    from ..actions.action_region import is_job_running as _handle_running
    return _handle_running()


def is_task_running():
    """导航或区域作业/续打是否进行中 —— 手动控制的门禁依据

    三层都要看：robot_mode(NAVIGATION/JOB) 是最权威的顶层模式；action 句柄
    (is_job_running) 覆盖模式尚未落定的窗口；nav_active+stage(is_nav_running)
    兼容历史状态。
    """
    if robot_state.robot_mode in (RobotMode.NAVIGATION, RobotMode.JOB):
        return True
    try:
        from ..actions.action_region import is_job_running
        return is_job_running() or is_nav_running()
    except Exception:
        return is_nav_running()


def check_move_available(block_on_task=True):
    """判断是否允许执行控制类接口。返回 None 表示可执行，否则返回拒绝原因。

    供 HTTP 路由（move/lift 等控制类接口）与 WS MoveHandler 复用。
    block_on_task=False 时不做"任务进行中禁止"判断（升降平台等非行进类操作用）。
    """
    # 任务进行中一律禁止手动：手动速度会与执行端 path_follower 的 /cmd_vel_auto
    # 同时驱动底盘，而且 set_twist 会把作业任务(nav_active)清掉
    if block_on_task and is_task_running():
        return "导航/作业进行中，禁止手动操作"
    if is_charging():
        return "充电中禁止手动操作"
    if block_on_task:
        current = MOTION_AUTHORITY.current
        if current is not None and current.source != "manual":
            label = _MOTION_SOURCE_LABELS.get(current.source, current.source)
            return f"底盘控制权由{label}持有，请先停止当前任务"
    if SIMULATION_MODE:
        return None
    # 真实模式：ROS 健康才放行
    try:
        if not is_ros_healthy():
            return ROS_UNAVAILABLE_MSG
    except Exception:
        pass
    return None


# 顶层模式中文名（拒绝文案由 App 直接展示，避免出现 "机器人manual中" 这类英文）
_MODE_LABELS = {
    RobotMode.IDLE: "空闲", RobotMode.MANUAL: "手动", RobotMode.MAPPING: "建图",
    RobotMode.NAVIGATION: "导航", RobotMode.JOB: "路径中", RobotMode.CHARGING: "充电中",
    RobotMode.UPGRADING: "升级中",
}


def mode_label():
    """当前顶层模式的中文名"""
    return _MODE_LABELS.get(robot_state.robot_mode, robot_state.robot_mode_str)


def check_task_start_available(desc):
    """启动作业/续打的前置门禁。返回 None 表示可启动，否则返回拒绝原因。

    只能从空闲启动：手动/建图/导航/作业中启动会与在跑的任务争抢底盘（手动残留
    速度还会与执行端 path_follower 的 /cmd_vel_auto 叠加），充电中启动则是带电作业。

    这是**运行态**门禁，与 check_job_hardware_ready（硬件/定位）是两道独立门槛，缺一不可。
    """
    if robot_state.robot_mode != RobotMode.IDLE:
        return f"机器人{mode_label()}中，请先停止后再{desc}"
    if is_charging():
        return f"充电中禁止{desc}"
    return None


# ── 协议 21 § 业务码（MQTT 侧直接回给云端；REST 侧按 HTTP 语义映射状态码）──
CODE_VFD_NOT_READY = 4501    # 磨盘变频器未就绪 / 母线异常
CODE_MOTOR_FAULT = 4502      # 左右驱动电机故障
CODE_NO_ORIGIN = 4506        # 未标原点 / 定位不可用
CODE_GATE = 4003             # 运行态门禁（协议 21：一律 4003，不用 409）


def vfd_faults(vfd):
    """vfd 快照 → (电机故障, 变频器母线异常) 两个独立判据（可能同时成立）。

    **全仓唯一判定点**。原先三处各抄一份，且 status 的比对写法还不一致：
      - 门禁 check_job_hardware_ready（本文件）
      - 任务结束回云的业务码 p21_task_result._fault_hint
      - 告警评估 p08_alert_handler（MOTOR_FAULT / VFD_FAULT）
    其中本文件原用 `.upper()`、另两处用 `.strip().upper()` —— 带空白时门禁会漏判。
    目前 status 只由 robot_state.calc_vfd_run_values 写干净的 RUN/STOP/FAULT，
    属潜在不一致而非现网故障；统一取 `.strip().upper()` 后三处口径一致。

    两个判据**不合并**成单一业务码：告警侧两者要各发一条，门禁/业务码侧才按
    21 § 业务码表取"电机故障优先"。
    """
    if not isinstance(vfd, dict):
        vfd = {}
    try:
        motor = bool(int(vfd.get("left_fault") or 0) or int(vfd.get("right_fault") or 0))
    except (TypeError, ValueError):
        motor = False
    bus = str(vfd.get("status") or "").strip().upper() == "FAULT"
    return motor, bus


def check_job_hardware_ready(desc):
    """启动作业/续打/重算区域的硬件与定位前置。返回 (业务码, 拒绝原因)，通过返回 None。

    顺序按协议 21 § 业务码表的触发条件：电机故障 → 变频器未就绪 → 定位不可用。
    生产机没有水位 / 尘箱满的采样信号（robot_state.get_io_status 的 DI 表里无对应
    通道），故 4504 / 4505 不作前置判定 —— 信号接入后再补。

    REST（上层工程的区域路由）与 MQTT（云端作业模块）共用同一
    实现：两边门槛必须一致，否则 App / 云端任一侧都能绕过 —— 电机故障或定位不可用时
    照样下发 0x1503，车机带着故障开磨盘、或按错误位姿规划路径。
    """
    try:
        vfd = robot_state.get_vfd_snapshot() or {}
    except Exception:
        vfd = {}
    motor_fault, bus_fault = vfd_faults(vfd)
    if motor_fault:
        return CODE_MOTOR_FAULT, f"左右驱动电机故障，无法{desc}（请先执行电机复位）"
    if bus_fault:
        return CODE_VFD_NOT_READY, f"磨盘变频器未就绪（母线异常），无法{desc}"
    from ..vendors.grinder.job_utils import can_start_navigation
    if not can_start_navigation(robot_state.ndt_confidence_raw):
        return CODE_NO_ORIGIN, f"未标原点或定位不可用（定位置信度不足），无法{desc}"
    return None


def sync_work_settings_to_robot():
    """把后端持久化的作业设置补推给车机（幂等；失败只返回不抛）

    车机侧 segment_planner / path_follower 的作业参数都是**内存值**：初值硬编码
    （如 segment_planner.WORKING_WIDTH = 0.12），只由 0x1507/0x1502/0x1508 下发时
    更新，节点重启（部署发布、异常拉起）即回到初值。而后端这些值走 robot_state 的
    autosave 落盘，App 显示的也还是旧值 → 两边长期不一致，车机按初值规划，表现为
    「改了参数不生效 / 路径不更新」。区域或方案下发前调用本函数补推一次即可对齐。

    返回补推失败项的描述列表，调用方只记日志、不阻断后续下发（参数补推失败不该
    挡住作业区域的发布）。
    """
    if SIMULATION_MODE:
        return []
    failed = []
    pushes = [
        ("作业参数", CMD_REGION_PARAMS,
         {"working_width": robot_state.working_width,
          "robot_width": robot_state.robot_width,
          "work_speed": robot_state.work_speed,
          "turn_speed": robot_state.turn_speed}),
        # segment_planner 的 _variant_cb 在同值时直接 return，重复补推不会多触发重算
        ("路径方案", CMD_REGION_VARIANT,
         {"variant": robot_state.path_variant,
          "edge_sweep": bool(robot_state.edge_sweep)}),
        ("停障开关", CMD_REGION_OBSTACLE, {"mode": robot_state.obstacle_mode}),
    ]
    for name, cmd, payload in pushes:
        try:
            res = send_region_command(cmd, **payload)
        except Exception as e:
            failed.append(f"{name}: {e}")
            continue
        if res.get("status") != "success":
            failed.append(f"{name}: {res.get('message', '')}")
    # 这里**不补推**舵机模式(/mode)。/mode 是底盘的"运动使能"开关: grinder_remote 只在
    # auto 模式下才把 /cmd_vel_auto 应用到车轮。本函数只被"框选"和"选方案"调用, 二者都是
    # 配置类操作、不该让车动; 而重推 /mode=auto 会在执行端仍持有速度时(作业态未退出、
    # 停止指令丢包)让底盘立刻开走 —— 2026-09-12 现场: App 侧状态是空闲, 用户只点了"选方案",
    # /mode 被补推成 auto, 底盘随即按 path_follower 残留的 0.05m/s 开出去。
    # 模式切换一律走显式入口: POST /region/servo-mode(用户改设置)、region_server 的
    # 0x1503(auto) 与 0x1504/0x1509(manual)。
    return failed


def sync_region_to_robot():
    """把后端保存的作业选区补推给车机 (0x1501)；返回失败描述，成功 None。

    与 sync_work_settings_to_robot 同一类问题：segment_planner 的选区是**内存值**，
    节点重启/重新部署即丢，而后端 robot_state.region_polygon 走 autosave 还留着上次
    的多边形 → 两边脱节。此时切方案/开始作业后端全回 200，车机却只在日志里
    warn "收到方案切换(N)但无选中区域，忽略"，App 看到 path_pts_count=null、
    机器人停在原地，全程没有任何报错(2026-09-11 实测)。

    空列表 = 全图模式，非空 = 重建框选区域，都是合法的补推值。幂等：重复发只是让
    segment_planner 重算一次路径(代价一次首窗规划)。作业/导航进行中不补推 ——
    重发选区会覆盖执行端正在跟踪的路径并把机器人掉头拉回新起点。
    """
    if SIMULATION_MODE or is_task_running():
        return None
    try:
        res = send_region_command(CMD_REGION_PUBLISH,
                                  points=list(robot_state.region_polygon or []))
    except Exception as e:
        return f"作业区域: {e}"
    if res.get("status") != "success":
        return f"作业区域: {res.get('message', '')}"
    return None


def clear_job_cache():
    """清空后端缓存的作业现场：选区 / 区域统计 / 段进度 / 运行态 / 续打待确认标记。

    /region/abort 与 MQTT 的 grind_job abort 共用 —— 不清则下次"开始作业"的选区补推
    （sync_region_to_robot）会把刚作废的旧选区重新推回车机，机器人又照着它跑起来，
    与"结束作业"的语义正好相反。

    MQTT 侧必须在 task_result.finish() 收尾之后再调用：段进度被清空会让 TaskResult 的
    result_text "完成 N/M 段" 全成 0。
    """
    robot_state.set_region_polygon([])
    robot_state.region_stats = None
    robot_state.segment_progress = ""
    robot_state.end_job(servo=None)
    robot_state.clear_resume_pending()


def _publish_cmd_vel_manual(linear_x, linear_y, angular_z):
    """真实模式：额外发布主控兼容的 /cmd_vel_manual (Twist)

    与 master_panel `manual_vel_pub` 话题一致，保证 servo_diff_drive 节点
    在手动模式下能收到速度。
    """
    try:
        twist_dict = {
            "linear": {"x": float(linear_x), "y": float(linear_y), "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": float(angular_z)},
        }
        ros_bridge.publish_topic(_tn.TOPIC_CMD_VEL_MANUAL, "geometry_msgs/Twist", twist_dict)
    except Exception as e:
        log("pub", "WARN", f"发布 /cmd_vel_manual 失败: {e}")


def apply_twist(linear_x, linear_y, angular_z):
    """设置机器人命令速度并下发 twist

    - 后台默认发布 /cmd_vel（安全链 + 档位判断）
    - 额外发布 /cmd_vel_manual（与真实主控 master_panel 手动 D-pad 一致）
    """
    accepted = True
    if _tn.twist_publisher:
        accepted = _tn.twist_publisher.set_twist(linear_x, linear_y, angular_z)
    if not accepted:
        return False
    robot_state.set_command(linear_x, angular_z)
    # 兼容真实主控手动专用话题
    _publish_cmd_vel_manual(linear_x, linear_y, angular_z)
    return True


def stop_twist():
    """停止机器人（速度归零）

    同时在 /cmd_vel 和 /cmd_vel_manual 发零速。
    """
    robot_state.set_command(0.0, 0.0)
    if _tn.twist_publisher:
        stop_manual = getattr(_tn.twist_publisher, "stop_manual_control", None)
        if callable(stop_manual):
            stop_manual(reason="manual_stop")
        else:
            _tn.twist_publisher.set_twist(0.0, 0.0, 0.0)
    _publish_cmd_vel_manual(0.0, 0.0, 0.0)
