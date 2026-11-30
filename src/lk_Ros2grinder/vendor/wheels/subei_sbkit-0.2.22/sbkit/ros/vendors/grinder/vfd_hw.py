"""VFD / 辅助设备硬件接口定义与指令钩子 — 量程、设备映射、指令回调

原在上层工程的 VFD / 辅助设备路由：车机侧云端模块（编译产物）要用同一份定义，
不应反向依赖 HTTP 路由层，故下沉为常量 + 回调注册。
话题值须与 state/robot_msg.py 的 TOPIC_* 一致（那边是通信状态表）。

VFD 指令的业务副作用是"清扫记录的开始/结束"（写 sweep_record 表），属上层工程：
上层工程启动时经 set_on_vfd_cmd_callback() 注册 sweep_record.on_vfd_cmd，REST 与 MQTT
两条路径都只调 emit_vfd_cmd() —— 与 robot_err.set_on_error_callback /
log_events.set_on_event_callback 同样的分工（本库收口，上层工程落库）。

注意（本模块位于本包内，会被 Cython 编译为 .so）：
  - 函数签名一律不写类型注解，理由见 job_utils.py 模块头。
"""

from ....common import log
from .topics import TOPIC_GRINDER_DISC_LIFT, TOPIC_GRINDER_LIGHT

# ── VFD 磨盘变频器（_docs/主控资料 1.md servo_node；指令话题 Int16）──
# 量程/默认值都是 **rpm** 口径：App 滑条、/status 的 vfd 字段、swp 记录都读这套（界面数字不随
# 硬件量程变）。变频器/主控 0x4012 实际吃的是额定转速百分比（0~100），换算只在下发那一刻做，
# 见 vfd_speed_to_pct。
VFD_SPEED_MIN = 0
VFD_SPEED_MAX = 1800      # 作业电机转速上限（按电机额定转速取，界面量程口径）
VFD_SPEED_DEFAULT = 800

# 变频器百分比量程满刻度（100 = VFD_SPEED_MAX rpm）
VFD_SPEED_PCT_FULL = 100

# 量程下发载荷：随 /api/v1/status、/ws、/api/v1/vfd/status 一起给 App，
# 使 App 滑条范围以此处为唯一来源（App 内的同名常量只是离线兜底）
VFD_LIMITS = {
    "vfd_speed_min": VFD_SPEED_MIN,
    "vfd_speed_max": VFD_SPEED_MAX,
    "vfd_speed_default": VFD_SPEED_DEFAULT,
}

# ── 辅助设备（4 路开关）──
# device 名 → RobotState 布尔字段映射
AUX_DEVICE_FIELDS = {
    "grind_lift": "aux_grind_lift",  # 磨盘升降 (DO02)
    "water": "aux_water",            # 洒水     (DO05)
    "fan": "aux_fan",                # 风机吸尘 (DO03 风扇 + DO04 吸尘)
    "light": "aux_light",            # 灯光     (DO11)
}

# device 名 → 真实模式发布的独立话题
AUX_DEVICE_TOPICS = {
    "grind_lift": TOPIC_GRINDER_DISC_LIFT,
    "water": "/aux/water_cmd",
    "fan": "/aux/fan_cmd",
    "light": TOPIC_GRINDER_LIGHT,
}

# device 名 → 消息类型（新硬件接口 Int16，其余 Bool）
AUX_DEVICE_TYPES = {
    "grind_lift": "std_msgs/Int16",
    "water": "std_msgs/Bool",
    "fan": "std_msgs/Bool",
    "light": "std_msgs/Int16",
}

AUX_LABELS = {
    "grind_lift": "磨盘升降",
    "water": "洒水",
    "fan": "风机",
    "light": "灯光",
}

# VFD 指令回调 (cmd: "fwd"|"stop") -> None，由 app 层注册
_on_vfd_cmd = None


def set_on_vfd_cmd_callback(callback):
    """注册 VFD 指令回调（由 app 层在启动时注册，把指令变化写 sweep_record）"""
    global _on_vfd_cmd
    _on_vfd_cmd = callback


def emit_vfd_cmd(cmd):
    """通知一次 VFD 指令变化；未注册回调或回调抛异常都不影响指令下发本身"""
    callback = _on_vfd_cmd
    if callback is None:
        return
    try:
        callback(cmd)
    except Exception as e:
        log("vfd", "HOOK_ERR", f"{cmd}: {e}")


def publish_vfd_switch(cmd):
    """下发 VFD 开关 → /vfd/status(Int16, 1=启动 0=停止)；模拟模式只写 robot_state

    调用方：REST `/api/v1/vfd/cmd`、MQTT `grind_vfd` 的 start/stop、任务编排的动作
    4(磨盘)。三处原先各写一份，行为还不一致（任务编排那份在真实模式也会
    robot_state.set_vfd_cmd()，把模拟运行值盖到车机反馈上），故收口到这里。

    真实模式**不**写 robot_state —— set_vfd_cmd 会顺带用 calc_vfd_run_values 算出模拟的
    run_status / run_speed / 母线电压 / 电流并落进 robot_state，把车机反馈盖掉；真实模式
    的 VFD 运行态以车机反馈为准（同 publish_vfd_speed 只落目标转速的理由）。

    末尾统一 emit_vfd_cmd(cmd)：磨盘启停绑定清扫记录的开始/结束（钩子由 lifespan 注册），
    三条路径都必须触发，否则"只开磨盘"的手动作业不会落记录。
    返回规范化后的指令（"fwd" / "stop"）。
    """
    cmd = "fwd" if str(cmd).strip() == "fwd" else "stop"
    val = 1 if cmd == "fwd" else 0
    # 延迟导入：本模块只保留常量与钩子，不对 ROS 层形成 import 期依赖
    from ..config import SIMULATION_MODE
    from .. import robot_state, ros_bridge
    from .topics import TOPIC_VFD_STATUS

    if SIMULATION_MODE:
        robot_state.set_vfd_cmd(cmd)
        log("vfd", "SIM_CMD", f"{cmd}({val})")
    else:
        try:
            ros_bridge.publish_topic(TOPIC_VFD_STATUS, "std_msgs/Int16", {"data": val})
        except Exception as e:
            log("vfd", "PUB_CMD_FAIL", f"{cmd}: {e}")
        log("vfd", "PUB_CMD", f"{cmd}({val}) -> {TOPIC_VFD_STATUS}")
    emit_vfd_cmd(cmd)
    return cmd


def vfd_speed_to_pct(rpm):
    """目标转速 rpm → 变频器百分比量程 0~VFD_SPEED_PCT_FULL（100 = VFD_SPEED_MAX rpm）

    变频器/主控寄存器 0x4012 要的是额定转速百分比，不是 rpm；App 与车机内部一律用 rpm，
    换算法只此一处（下发前调用），避免界面数字跟着硬件量程变。
    """
    if VFD_SPEED_MAX <= 0:
        return 0
    pct = int(round(float(rpm) / VFD_SPEED_MAX * VFD_SPEED_PCT_FULL))
    return max(0, min(VFD_SPEED_PCT_FULL, pct))


def publish_vfd_speed(rpm):
    """下发 VFD 目标转速 → /vfd/run_speed(Int16, 额定转速百分比 0~100)；模拟模式只写 robot_state

    入参是 **rpm**（REST /vfd/speed、MQTT grind_vfd set_speed、作业编排动作 4、region 续作业
    四条路径都按 rpm 校验并落 robot_state）；真正发话题前经 vfd_speed_to_pct 折算成变频器要的
    百分比 —— 硬件量程变了，App 滑条、/status 的 target_speed_rpm、清扫记录仍全是 rpm。

    与遥控页"先设转速再启动"同口径：遥控页点启动前会先发一次转速，作业开始(0x1503/0x1505)
    同样要先补一次 —— 车机 region_server 只发 /vfd/status(开关) 不发转速，变频器会按
    0x4012 里残留的值转，与界面滑条设定值不一致。发布失败只记日志不抛，
    转速没设上不该阻断启动作业。
    """
    rpm = float(rpm)
    val = vfd_speed_to_pct(rpm)
    # 延迟导入：本模块只保留常量与钩子，不对 ROS 层形成 import 期依赖
    from ..config import SIMULATION_MODE
    from .. import robot_state, ros_bridge
    from .topics import TOPIC_VFD_RUN_SPEED

    # 两种模式都要把目标转速落进 robot_state：它是"后台当前转速"的唯一来源
    # (get_vfd_snapshot 的 target_speed_rpm，以及作业开始前补发转速时读的值)。
    # 真实模式原先只发话题不落状态，后台会一直停在默认 800，作业开始就补发不准。
    # 注意落的是 rpm（不是 val）：状态/界面口径不变，下次补发时再折一次百分比。
    robot_state.set_vfd_speed(rpm)
    if SIMULATION_MODE:
        log("vfd", "SIM_SPEED", f"{rpm} RPM")
        return
    try:
        ros_bridge.publish_topic(TOPIC_VFD_RUN_SPEED, "std_msgs/Int16", {"data": val})
    except Exception as e:
        log("vfd", "PUB_SPEED_FAIL", f"{rpm} RPM({val}%): {e}")
    log("vfd", "PUB_SPEED", f"{rpm} RPM -> {val}% -> {TOPIC_VFD_RUN_SPEED}")
