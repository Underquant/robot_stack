"""
机器人状态、模式与系统维护路由

拆分说明（原 robot.py 过大，已拆分为 4 个文件）：
  - robot.py         状态 /mode /robot/info /motor/reset（本文件）
  - robot_move.py    /move /stop
  - robot_lift.py    /lift/status /lift/control
  - robot_nav.py     置信度(随 WS 推送) /segment_progress*（原 /confidence* /nav/* /pose/set 已删除）

支持 SIMULATION_MODE：
  - /mode：模拟模式直接更新 robot_state；真实模式走 ros_bridge
  - /robot/info：返回 simulation 标识 + SIMULATION_MODE
"""

from fastapi import APIRouter, Depends, Request

from app.utils import AppError

from app.config import APP_VERSION, APP_NAME
from app.services import lidar_offset_calib
from app.utils import OperationLogger
from app.utils.robot_helpers import ensure_not_charging
from sbkit.ros import DEVICE_ID, ROBOT_NAME, ROBOT_MODEL
from sbkit.ros import config as ros_config
from sbkit.ros import robot_state, ros_bridge
from app.services.robot_stack import update_status
from sbkit.ros import build_status_data
from sbkit.ros.config import SIMULATION_MODE
from sbkit.ros.state.robot_msg import TOPIC_GRINDER_RESET
from sbkit import get_current_user, ok_result, log

router = APIRouter(prefix="/api/v1")


@router.get("/status")
async def get_status(current_user: dict = Depends(get_current_user)):
    data = update_status(build_status_data())
    # 记录里程计（抽样）
    uptime = data["uptime"].get("total", 0) if isinstance(data["uptime"], dict) else float(data["uptime"] or 0)
    try:
        if int(uptime * 2) % 5 == 0:
            odom = data.get("odom", {})
            log("robot", "RX/odom",
                f"x={odom.get('x', 0):.2f}  y={odom.get('y', 0):.2f}  heading={odom.get('yaw_deg', 0):.1f}",
                console=False)
    except Exception:
        pass
    return data


@router.post("/mode")
async def set_robot_mode(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """切换机器人顶层模式: idle / manual / mapping / navigation"""
    op_log = OperationLogger(current_user, request, module="robot", action_type="UPDATE")
    mode = str(data.get("mode", "idle")).strip().lower()
    if mode not in ("idle", "manual", "mapping", "navigation"):
        await op_log(f"切换模式: {mode}", result=1, error_message=f"无效模式: {mode}")
        raise AppError(status_code=400, message="模式必须是 'idle', 'manual', 'mapping' 或 'navigation'")
    if mode != "idle":
        await ensure_not_charging(op_log, f"切换模式: {mode}", "充电中禁止切换模式")

    if SIMULATION_MODE:
        from sbkit.ros.state.robot_state import RobotMode
        # robot_mode 是只读 property，只能经 set_mode(枚举) 切换：原写法先给只读属性赋值
        # (必然 AttributeError 且被 except 吞掉)、又把 str 传给 set_mode，模式实际从未改变
        if not robot_state.set_mode(RobotMode(mode)):
            log("robot", "SIM_set_mode_REJECT",
                f"{mode}: 当前 {robot_state.robot_mode_str}，须先回到空闲再切换")
        await op_log(f"[SIM] 切换模式: {mode}")
        return ok_result({"mode": mode, "simulation": True})

    result = ros_bridge.set_robot_mode(mode)
    await op_log(f"切换模式: {mode}")
    return result


@router.get("/robot/info")
async def robot_info(current_user: dict = Depends(get_current_user)):
    """获取机器人基本信息 + 模拟模式标识"""
    return ok_result({
        "device_id": DEVICE_ID,
        "robot_name": ROBOT_NAME,
        "robot_type": ros_config.ROBOT_TYPE,
        "robot_model": ROBOT_MODEL,
        "version": APP_VERSION,
        "app_name": APP_NAME,
        "mode": robot_state.robot_mode_str,
        "status": robot_state.robot_status_str,
        "simulation": SIMULATION_MODE,
        "robot_online": robot_state.robot_status_str == "online",
    })


@router.get("/mode")
async def get_robot_mode(current_user: dict = Depends(get_current_user)):
    """获取当前机器人模式"""
    return ok_result({"mode": robot_state.robot_mode_str, "simulation": SIMULATION_MODE})


# ── 左右电机复位（_docs/主控资料 1.md：/grinder/reset Int16，1=左 2=右）──

@router.post("/motor/reset")
async def motor_reset(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """左右电机复位: {"side": "left"|"right"|"both"}
    发布 /grinder/reset Int16：1=左电机复位，2=右电机复位；both 依次发送两个指令。
    """
    op_log = OperationLogger(current_user, request, module="robot", action_type="EXECUTE")
    side = str(data.get("side", "left")).strip().lower()
    mapping = {"left": 1, "right": 2}
    if side not in ("left", "right", "both"):
        msg = "side 必须是 'left', 'right' 或 'both'"
        await op_log("电机复位失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)

    targets = (1, 2) if side == "both" else (mapping[side],)
    if SIMULATION_MODE:
        for v in targets:
            log("robot", "SIM/motor/reset", f"side={side} val={v}")
        await op_log(f"[SIM] 电机复位: {side}")
        return ok_result({"side": side, "simulation": True})

    try:
        for v in targets:
            ros_bridge.publish_topic(TOPIC_GRINDER_RESET, "std_msgs/Int16", {"data": v})
    except Exception as e:
        msg = f"发布电机复位指令失败: {e}"
        await op_log(msg, result=1, error_message=msg)
        raise AppError(status_code=500, message=msg)
    await op_log(f"电机复位: {side} -> /grinder/reset {targets}")
    return ok_result({"side": side, "values": list(targets), "simulation": False})


# ── 雷达纠偏 / 直线标定（两步向导，见 app/services/lidar_offset_calib.py）──
#   step=spin（第一步）：原地自转采原始 TF + 最小二乘解 lidar_x / lidar_y
#   step=straight（第二步）：开环直行（ω≡0）解 crab_deg（斜走角前馈）

@router.post("/robot/lidar-offset-calib/start")
async def start_lidar_offset_calib(request: Request, current_user: dict = Depends(get_current_user)):
    """发起标定。body 可选 {"step": "spin"|"straight"}，缺省 "spin"。

    step=spin：车会自行原地转一圈(约 30s)，标定期间临时关闭停障 —— 场地需空旷且无人。
    step=straight：车会沿当前朝向前进约 3m（同样关闭停障、全程角速度恒为 0），
                   标 Crab 斜走角 —— 发起前必须确认前方 ≥5m 无人无物。
    发起后立刻返回，进度查 GET /robot/lidar-offset-calib/status，可 POST .../abort 中止。
    """
    op_log = OperationLogger(current_user, request, module="robot", action_type="EXECUTE")
    try:
        body = await request.json()
    except Exception:                       # 无 body / 非 JSON：按默认第一步处理
        body = {}
    step = str((body or {}).get("step") or "spin").strip().lower()
    ok, err = lidar_offset_calib.start(step)
    if not ok:
        await op_log(f"标定发起失败({step})", result=1, error_message=err)
        raise AppError(status_code=400, message=err)
    await op_log(f"标定: 已发起({step})")
    return ok_result(lidar_offset_calib.status())


@router.get("/robot/lidar-offset-calib/status")
async def get_lidar_offset_calib_status(current_user: dict = Depends(get_current_user)):
    """标定进度与结果

    step: spin(第一步) / straight(第二步)
    phase: precheck(前置检查) / spinning(自转采点) / straight(直行采点) / solving(求解) /
           applying(写参数+重启节点) / done / failed
    progress.turn_deg 为已转过的角度，progress.dist_m 为已行进的距离；结束时 result 里
    有新旧值、残差与自检指标（第一步含 lidar_x/lidar_y，第二步含 crab_deg + 直行质量指标）。
    """
    return ok_result(lidar_offset_calib.status())


@router.post("/robot/lidar-offset-calib/abort")
async def abort_lidar_offset_calib(request: Request, current_user: dict = Depends(get_current_user)):
    """中止标定：立即停车，本次结果作废（已采的采样点不再写入）"""
    op_log = OperationLogger(current_user, request, module="robot", action_type="EXECUTE")
    ok, err = lidar_offset_calib.abort()
    if not ok:
        await op_log("标定取消失败", result=1, error_message=err)
        raise AppError(status_code=400, message=err)
    await op_log("标定: 已请求取消")
    return ok_result(lidar_offset_calib.status())
