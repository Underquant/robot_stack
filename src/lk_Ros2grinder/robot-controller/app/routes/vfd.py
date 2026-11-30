"""
VFD 磨片电机控制路由

接口：
  POST /api/v1/vfd/cmd     {"cmd": "fwd"|"stop"}
  POST /api/v1/vfd/speed   {"speed": 0~1800 RPM}
  POST /api/v1/vfd/freq    {"freq": Float32}   (备选/仅状态)
  GET  /api/v1/vfd/status  返回 vfd 完整状态（含左右电机反馈）

硬件接口（_docs/主控资料 1.md servo_node，Int16）：
  /vfd/status    Int16  变频器开关：1=启动 0=停止
  /vfd/run_speed Int16  变频器转速指令（额定转速百分比 0~100；入参 rpm 由
                        sbRos/utils/grinder_hw.publish_vfd_speed 折算后发布）

支持 SIMULATION_MODE：true 时直接写入 robot_state，不依赖 ROS2
"""

from fastapi import APIRouter, Depends, Request

from app.utils import AppError, OperationLogger
from sbkit.ros.vendors.grinder.job_utils import validate_working_param
from sbkit.ros.vendors.grinder.vfd_hw import (
    VFD_SPEED_MIN, VFD_SPEED_MAX, VFD_SPEED_DEFAULT, VFD_LIMITS,
    publish_vfd_switch, publish_vfd_speed,
)

from sbkit.ros import ros_bridge, robot_state
from sbkit.ros.config import SIMULATION_MODE
from sbkit.ros.state.robot_msg import (
    TOPIC_GRINDER_BUS_VOLTAGE, TOPIC_GRINDER_VFD_CURRENT, TOPIC_GRINDER_DISC_RPM,
    TOPIC_GRINDER_LEFT_VOLTAGE, TOPIC_GRINDER_RIGHT_VOLTAGE,
    TOPIC_GRINDER_LEFT_CURRENT, TOPIC_GRINDER_RIGHT_CURRENT,
)
from sbkit import get_current_user, ok_result, log

router = APIRouter(prefix="/api/v1/vfd")


def _publish_vfd_freq(freq: float):
    """VFD 频率：新硬件接口（1.md）无 /vfd/freq 话题，仅更新状态不再发布"""
    robot_state.set_vfd_freq(float(freq))
    if SIMULATION_MODE:
        log("vfd", "SIM_FREQ", f"{freq} Hz")
    else:
        log("vfd", "LEGACY_FREQ", f"{freq} Hz（硬件接口已改 /vfd/run_speed，不再发布 /vfd/freq）")


@router.post("/cmd")
async def vfd_cmd(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="vfd", action_type="EXECUTE")
    cmd = str(data.get("cmd", "")).strip().lower()
    if cmd not in ("fwd", "stop"):
        msg = "VFD cmd 必须是 'fwd'(启动) 或 'stop'(停止)"
        await op_log(f"VFD 指令失败: {cmd}", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)
    publish_vfd_switch(cmd)
    await op_log(f"VFD 指令: {'启动' if cmd == 'fwd' else '停止'} (sim={SIMULATION_MODE})")
    return ok_result({"cmd": cmd, "simulation": SIMULATION_MODE})


@router.post("/speed")
async def vfd_speed(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="vfd", action_type="UPDATE")
    speed = data.get("speed", VFD_SPEED_DEFAULT)
    err = validate_working_param("VFD转速设定", speed, VFD_SPEED_MIN, VFD_SPEED_MAX)
    if err:
        await op_log("VFD 转速设定", result=1, error_message=err)
        raise AppError(status_code=400, message=err)
    publish_vfd_speed(float(speed))
    await op_log(f"VFD 转速设定: {speed} RPM (sim={SIMULATION_MODE})")
    return ok_result({"speed_rpm": float(speed), "simulation": SIMULATION_MODE})


@router.post("/freq")
async def vfd_freq(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="vfd", action_type="UPDATE")
    freq = data.get("freq", 0.0)
    err = validate_working_param("VFD频率", freq, 0.0, 400.0)
    if err:
        await op_log("VFD 频率设定", result=1, error_message=err)
        raise AppError(status_code=400, message=err)
    _publish_vfd_freq(float(freq))
    await op_log(f"VFD 频率设定: {freq} Hz (sim={SIMULATION_MODE})")
    return ok_result({"freq_hz": float(freq), "simulation": SIMULATION_MODE})


@router.get("/status")
async def vfd_status(current_user: dict = Depends(get_current_user)):
    """
    组装 VFD 状态：
    - 模拟模式：直接从 robot_state 取快照
    - 真实模式：/vfd/status、/vfd/run_speed 已是指令话题（v2.0 发布），
      运行状态/转速取 robot_state（命令回显）；母线电压/电流取话题反馈；
      左右电机速度/故障码取 /grinder/* 反馈（robot_state 已同步）
    """
    if SIMULATION_MODE:
        return ok_result({"simulation": True, **VFD_LIMITS, **robot_state.get_vfd_snapshot()})

    def _safe(topic, default):
        try:
            v = ros_bridge.get_last_message(topic)
            return default if v is None else v
        except Exception:
            return default

    state_default = robot_state.get_vfd_snapshot()
    return ok_result({
        "simulation": False,
        # 量程（App 滑条上限以此为准，唯一来源 sbRos/utils/grinder_hw.py）
        **VFD_LIMITS,
        "cmd": state_default["cmd"],
        "target_speed_rpm": state_default["target_speed_rpm"],
        "target_freq_hz": state_default["target_freq_hz"],
        "status": state_default["status"],
        # 新接口优先：/grinder/bus_voltage、/grinder/vfd_current 有数据时覆盖旧 /vfd/* 话题
        "bus_voltage_v": float(_safe(TOPIC_GRINDER_BUS_VOLTAGE, state_default["bus_voltage_v"])),
        "current_a": float(_safe(TOPIC_GRINDER_VFD_CURRENT, state_default["current_a"])),
        "run_speed_rpm": float(_safe(TOPIC_GRINDER_DISC_RPM, state_default["run_speed_rpm"])),
        "disc_rpm": float(_safe(TOPIC_GRINDER_DISC_RPM, state_default["disc_rpm"])),
        "left_voltage_v": float(_safe(TOPIC_GRINDER_LEFT_VOLTAGE, state_default["left_voltage_v"])),
        "right_voltage_v": float(_safe(TOPIC_GRINDER_RIGHT_VOLTAGE, state_default["right_voltage_v"])),
        "left_current_a": float(_safe(TOPIC_GRINDER_LEFT_CURRENT, state_default["left_current_a"])),
        "right_current_a": float(_safe(TOPIC_GRINDER_RIGHT_CURRENT, state_default["right_current_a"])),
        # 左右电机反馈
        "left_speed_rpm": state_default["left_speed_rpm"],
        "right_speed_rpm": state_default["right_speed_rpm"],
        "left_fault": state_default["left_fault"],
        "right_fault": state_default["right_fault"],
    })
