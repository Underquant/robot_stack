"""
辅助设备开关控制 + IO 状态路由

接口：
  POST /api/v1/aux/control  {"device": "grind_lift"|"water"|"fan"|"light", "on": true|false}
  GET  /api/v1/aux/status   返回 4 个辅助开关状态

支持 SIMULATION_MODE：true 时直接写入 robot_state，不依赖 ROS2；
真实模式按设备发布对应话题（硬件接口以 _docs/主控资料 1.md servo_node 为准）：
  /grinder/disc_lift  (std_msgs/Int16)  磨盘升降（1=升 0=降）
  /aux/water_cmd      (std_msgs/Bool)   洒水
  /aux/fan_cmd        (std_msgs/Bool)   风机 + 吸尘
  /grinder/light      (std_msgs/Int16)  前照灯（1=开 0=关）

注：模块文件名用 auxiliary 而非 aux，因为 aux 是 Windows 保留设备名，
    Git for Windows 会拒绝追踪 (error: Invalid path)。URL prefix 仍为 /api/v1/aux。
"""

from fastapi import APIRouter, Depends, Request

from app.utils import AppError, OperationLogger

from sbkit.ros import ros_bridge, robot_state
from sbkit.ros.config import SIMULATION_MODE
from sbkit.ros.vendors.grinder.vfd_hw import (
    AUX_DEVICE_FIELDS, AUX_DEVICE_TOPICS, AUX_DEVICE_TYPES, AUX_LABELS,
)
from sbkit import get_current_user, ok_result, log

router = APIRouter(prefix="/api/v1/aux")


def _set_aux(device: str, on: bool) -> None:
    """写入 robot_state 对应布尔字段"""
    setattr(robot_state, AUX_DEVICE_FIELDS[device], bool(on))


def _get_aux_status() -> dict:
    """当前 4 个辅助开关状态"""
    return robot_state.get_aux_snapshot()


def _publish_aux_cmd(device: str, on: bool) -> bool:
    """真实模式按设备发布独立 Bool 话题。

    Returns:
        True 表示发布动作无异常（乐观语义，不等同硬件已执行）；
        False 表示发布过程中抛出异常（通常是 ROS 桥未初始化或话题类型错误）。

    说明：ROS 话题发布是异步 fire-and-forget，最终硬件状态以底盘/IO 板
         回推的 DO 状态为准（robot_utils 会通过 WS 广播同步回来）。
    """
    topic = AUX_DEVICE_TOPICS[device]
    msg_type = AUX_DEVICE_TYPES[device]
    try:
        if msg_type == "std_msgs/Int16":
            ros_bridge.publish_topic(topic, msg_type, {"data": 1 if on else 0})
        else:
            ros_bridge.publish_topic(topic, msg_type, {"data": bool(on)})
    except Exception as e:
        log("aux", "PUB_CMD_FAIL", f"{device}={on} topic={topic}: {e}")
        return False
    log("aux", "PUB_CMD", f"{device}={on} -> {topic} ({msg_type})")
    return True


@router.post("/control")
async def aux_control(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """辅助开关控制：{ "device": "grind_lift"|"water"|"fan"|"light", "on": true|false }"""
    op_log = OperationLogger(current_user, request, module="aux", action_type="EXECUTE")
    device = str(data.get("device", "")).strip().lower()
    if device not in AUX_DEVICE_FIELDS:
        msg = "device 必须是 'grind_lift'(磨盘升降), 'water'(洒水), 'fan'(风机) 或 'light'(灯光)"
        await op_log("辅助开关控制失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)
    on = data.get("on", False)
    if not isinstance(on, bool):
        msg = "on 必须是布尔值 true/false"
        await op_log("辅助开关控制失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)

    if SIMULATION_MODE:
        _set_aux(device, on)
        log("aux", "SIM_CMD", f"{device}={on}")
        await op_log(
            f"辅助开关 {AUX_LABELS[device]}({device}) {'开启' if on else '关闭'} (sim=True)"
        )
    else:
        ok_pub = _publish_aux_cmd(device, on)
        if not ok_pub:
            msg = f"辅助开关指令发布失败（ROS桥未就绪）: {AUX_LABELS[device]}"
            await op_log(msg, result=1, error_message=msg)
            raise AppError(status_code=503, message=msg)
        # 乐观更新内存态；最终硬件状态由底盘/IO板通过WS回推覆盖
        _set_aux(device, on)
        await op_log(
            f"辅助开关 {AUX_LABELS[device]}({device}) {'开启' if on else '关闭'} "
            f"(-> {AUX_DEVICE_TOPICS[device]})"
        )
    return ok_result({"aux": _get_aux_status(), "simulation": SIMULATION_MODE})


@router.get("/status")
async def aux_status(current_user: dict = Depends(get_current_user)):
    """返回 4 个辅助开关当前状态"""
    return ok_result({"aux": _get_aux_status(), "simulation": SIMULATION_MODE})
