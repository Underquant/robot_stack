"""
WebSocket Action Handler — 将 /ws 端点的每个 action 处理逻辑封装为独立类

职责：
  - 每个 Handler 只处理一种 action（MOVE/STOP/LIFT/STATUS/SELECT_MAP）
  - Handler 类通过 _registry 字典注册，main loop 按 action 名称分发
"""

import asyncio
import time
from abc import ABC, abstractmethod
from typing import Any, Dict

from fastapi import WebSocket

from ...common import log
from ...ros import (
    DEFAULT_MAP_RESOLUTION,
    MAP_SAVE_DIR,
    CMD_LOC_SWITCH,
    CMD_REGION_ABORT,
    build_status_data,
    list_maps,
    load_map_from_file,
    log_move_action,
    log_stop_action,
    robot_state,
    send_loc_command,
    send_region_command,
)
from ...ros.utils.map_dir import get_map_root
from ...ros.utils.robot_ops import (
    apply_twist,
    check_move_available,
    is_ros_healthy,
    stop_twist,
    validate_speed,
)
from ..operation_log import OperationLogger
from .responder import WsAction, WsResponder


# ══════════════════════════════════════════════════════════════
#  抽象基类
# ══════════════════════════════════════════════════════════════

class WsHandler(ABC):
    """WebSocket Action Handler 基类"""

    action: str = ""

    @abstractmethod
    async def handle(self, websocket: WebSocket, message: Dict[str, Any], request_id: str) -> None:
        """处理 WebSocket 消息"""


# ══════════════════════════════════════════════════════════════
#  Handler 实现
# ══════════════════════════════════════════════════════════════

class MoveHandler(WsHandler):
    """处理 move 指令：验证速度范围 → 检查 ROS 健康 → 下发速度"""

    action = WsAction.MOVE

    def __init__(self):
        self._last_move_log_time: float = 0.0
        # 遥控点动是高频连续指令（App 每 ~100ms 发一条），逐条写操作日志会灌爆 sys_log，
        # 因此这里只在"由静止进入遥控移动"时记一条离散日志（等价于进入手动模式），
        # 退出（停止/急停）由 StopHandler 记录；速度校验失败/门禁拒绝同样属高频，不逐条入库。
        self._moving: bool = False

    def mark_stopped(self) -> None:
        """停止/急停后复位进入标记, 使下次点动重新记一条进入手动遥控的日志"""
        self._moving = False

    async def handle(self, websocket: WebSocket, message: Dict[str, Any], request_id: str) -> None:
        # 急停锁存期间禁止遥控移动（须先 estop cmd=0 解除）
        if robot_state.estop_active:
            await WsResponder.reply_err(websocket, WsAction.MOVE, "急停中，禁止遥控移动", request_id)
            return

        linear_x = float(message.get("linear_x", 0.0))
        linear_y = float(message.get("linear_y", 0.0))
        angular_z = float(message.get("angular_z", 0.0))

        log("ws_cmd", "MOVE", f"收到 move: linear_x={linear_x:.3f}, linear_y={linear_y:.3f}, angular_z={angular_z:.3f}")

        err_msg = validate_speed(linear_x, linear_y, angular_z)
        if err_msg:
            await WsResponder.reply_err(websocket, WsAction.MOVE, err_msg, request_id)
            return

        # 与 HTTP /move 用同一套门禁: 充电中 / 导航或作业进行中 / ROS 不健康
        block = check_move_available()
        if block:
            await WsResponder.reply_err(websocket, WsAction.MOVE, block, request_id)
            return

        apply_twist(linear_x, linear_y, angular_z)

        # WS 无登录会话信息，故不传 user_id/username
        if not self._moving:
            self._moving = True
            op_log = OperationLogger(None, None, module="robot", action_type="EXECUTE")
            await op_log(f"进入手动遥控: linear_x={linear_x}, angular_z={angular_z}")

        now = time.time()
        if now - self._last_move_log_time > 0.5:
            log_move_action(linear_x, angular_z)
            self._last_move_log_time = now

        await WsResponder.reply_moving(websocket, linear_x, linear_y, angular_z, request_id)


class StopHandler(WsHandler):
    """处理 stop 指令：清理速度 → 发送停止"""

    action = WsAction.STOP

    async def handle(self, websocket: WebSocket, message: Dict[str, Any], request_id: str) -> None:
        log("ws_cmd", "STOP", "收到 stop 指令")

        is_emergency = message.get("emergency", False)
        # WS 无登录会话信息，故不传 user_id/username；停止/急停是离散语义操作，逐条记库
        op_log = OperationLogger(None, None, module="robot", action_type="EXECUTE")
        if not is_ros_healthy():
            await op_log("急停失败" if is_emergency else "停止机器人失败",
                         result=1, error_message="ROS 不可用")
            await WsResponder.reply_err(websocket, WsAction.STOP, "ROS 不可用，请尝试重启 ROS", request_id)
            return

        stop_twist()

        # 急停与普通停止区分：急停要锁存（后续 move/lift 被门禁拒绝，
        # 直到客户端显式 estop cmd=0 解除），普通停止不改锁存
        if is_emergency:
            robot_state.estop_active = True

        log_stop_action(is_emergency)

        # 退出遥控（停止/急停）后复位 MoveHandler 的进入标记，
        # 使下次点动重新记一条"进入手动遥控"
        move_handler = _registry.get(WsAction.MOVE)
        if move_handler is not None:
            move_handler.mark_stopped()

        await op_log("急停" if is_emergency else "停止机器人（退出手动遥控）")

        await WsResponder.reply_stopped(websocket, request_id)


class EStopHandler(WsHandler):
    """处理 estop 指令：cmd=1 急停（锁存） / cmd=0 解除急停"""

    action = WsAction.ESTOP

    async def handle(self, websocket: WebSocket, message: Dict[str, Any], request_id: str) -> None:
        cmd = int(message.get("cmd", 1))
        # WS 无登录会话信息，故不传 user_id/username；急停/解除是离散语义操作，逐条记库
        op_log = OperationLogger(None, None, module="robot", action_type="EXECUTE")
        if cmd not in (0, 1):
            await op_log(f"急停控制: cmd={cmd}", result=1,
                         error_message="cmd must be 0(解除急停) or 1(急停)")
            await WsResponder.reply_err(websocket, WsAction.ESTOP,
                                        "cmd must be 0(解除急停) or 1(急停)", request_id)
            return

        log("ws_cmd", "ESTOP", f"收到 estop 指令: cmd={cmd}")

        if cmd == 1:
            if not is_ros_healthy():
                await op_log("急停失败", result=1, error_message="ROS 不可用")
                await WsResponder.reply_err(websocket, WsAction.ESTOP,
                                            "ROS 不可用，请尝试重启 ROS", request_id)
                return
            stop_twist()
            robot_state.estop_active = True
            # 退出遥控后复位 MoveHandler 的进入标记，使解除急停后的首次点动重新记日志
            move_handler = _registry.get(WsAction.MOVE)
            if move_handler is not None:
                move_handler.mark_stopped()
        else:
            # 解除急停只清锁存，不动速度（速度归零由 stop 负责）
            robot_state.estop_active = False

        estop_status = "急停" if robot_state.estop_active else "解除急停"
        await op_log(estop_status)
        await WsResponder.reply_ok(websocket, WsAction.ESTOP, estop_status,
                                   {"estop_active": robot_state.estop_active, "cmd": cmd},
                                   request_id)


class LiftHandler(WsHandler):
    """处理 lift 指令：验证 cmd 范围 → 更新升降状态（主控资料无升降 Service，直接写 robot_state）"""

    action = WsAction.LIFT

    async def handle(self, websocket: WebSocket, message: Dict[str, Any], request_id: str) -> None:
        # 急停锁存期间禁止升降（须先 estop cmd=0 解除）
        if robot_state.estop_active:
            await WsResponder.reply_err(websocket, WsAction.LIFT, "急停中，禁止升降操作", request_id)
            return

        cmd = int(message.get("cmd", 0))
        # WS 无登录会话信息，故不传 user_id/username
        op_log = OperationLogger(None, None, module="robot", action_type="EXECUTE")
        if cmd not in (0, 1, 2):
            await op_log(f"升降控制: cmd={cmd}", result=1,
                         error_message="cmd must be 0(停止), 1(升起) or 2(下降)")
            await WsResponder.reply_err(websocket, WsAction.LIFT,
                                        "cmd must be 0(停止), 1(升起) or 2(下降)", request_id)
            return
        robot_state.lift_state = cmd
        log("lift", "CMD", f"升降状态更新: cmd={cmd}")
        await op_log(f"升降控制: cmd={cmd}")
        await WsResponder.reply_ok(websocket, WsAction.LIFT, {"state": cmd}, request_id)


class StatusHandler(WsHandler):
    """处理 status 请求：返回当前全量状态快照"""

    action = WsAction.STATUS

    async def handle(self, websocket: WebSocket, message: Dict[str, Any], request_id: str) -> None:
        status_data = build_status_data()
        status_data.pop("robot_err", None)
        status_data["request_id"] = request_id
        await WsResponder.push_ws_status(websocket, status_data)


class SelectMapHandler(WsHandler):
    """处理 select_map 指令：校验地图存在 → 切换定位 → 更新元数据"""

    action = WsAction.SELECT_MAP

    async def handle(self, websocket: WebSocket, message: Dict[str, Any], request_id: str) -> None:
        # WS 无登录会话信息，故不传 user_id/username；切换地图是离散语义操作
        op_log = OperationLogger(None, None, module="map", action_type="UPDATE")
        map_name = message.get("name", "")
        if not map_name:
            await op_log("切换地图失败", result=1, error_message="缺少地图名称")
            await WsResponder.reply_err(websocket, WsAction.SELECT_MAP, "缺少地图名称", request_id)
            return

        maps_result = await asyncio.to_thread(list_maps)
        maps = maps_result.get("maps", [])
        match = [m for m in maps if m.get("name") == map_name]
        if not match:
            await op_log(f"切换地图失败: {map_name}", result=1, error_message="地图不存在")
            await WsResponder.reply_err(websocket, WsAction.SELECT_MAP,
                                        f"地图 {map_name} 不存在", request_id)
            return

        log("ws_cmd", "SELECT_MAP", f"select_map: {map_name}，来源: WebSocket")

        map_path = get_map_root()
        loc_result = await asyncio.to_thread(send_loc_command, CMD_LOC_SWITCH, map_name=map_name, map_path=map_path)
        if loc_result.get("status") == "error":
            err_msg = loc_result.get("message", "定位切换失败")
            log("ws_cmd", "SELECT_MAP_FAIL", f"select_map 定位切换失败: {err_msg}")
            await op_log(f"切换地图失败: {map_name}", result=1, error_message=f"定位切换失败: {err_msg}")
            await WsResponder.reply_err(websocket, WsAction.SELECT_MAP,
                                        f"定位切换失败: {err_msg}", request_id)
            return

        display_name = match[0].get("display_name", map_name)
        robot_state.set_selected_map(map_name, display_name=display_name)

        # 旧图的作业区域/规划段坐标属于上一张地图，切图后必须一并作废，
        # 否则新地图上首次作业会沿用旧图选区（0x1509 清段/进度/选区）。
        # 尽力而为：失败只记日志，不影响切图结果。
        try:
            reset = await asyncio.to_thread(send_region_command, CMD_REGION_ABORT)
            if reset.get("status") == "success":
                robot_state.set_region_polygon([])
                robot_state.region_stats = None
                # 旧图现场已作废（0x1509 同时清掉车机侧断点），开机弹框的待确认标记一并消费
                robot_state.clear_resume_pending()
            else:
                log("ws_cmd", "SELECT_MAP_REGION_RESET_FAIL",
                    f"region_abort 未成功: {reset.get('message', '')}")
        except Exception as e:
            log("ws_cmd", "SELECT_MAP_REGION_RESET_FAIL", f"region_abort 异常: {e}")

        map_data = await asyncio.to_thread(load_map_from_file, map_name, MAP_SAVE_DIR)
        if map_data:
            robot_state.set_map_metadata(
                map_data.get("width", 0), map_data.get("height", 0),
                map_data.get("resolution", DEFAULT_MAP_RESOLUTION),
                map_data.get("origin_x", 0), map_data.get("origin_y", 0)
            )

        await op_log(f"切换地图: {map_name}")
        await WsResponder.reply_ok(websocket, WsAction.SELECT_MAP,
                                   f"已切换到地图: {map_name}", {"name": map_name}, request_id)


class SetViewYawHandler(WsHandler):
    """处理 set_view_yaw 指令：记录地图 2D 视角朝向（度）

    视角朝向属于客户端展示状态，机器人端只做中转存储：任一客户端旋转后上报，
    其它客户端（含另一台平板）经状态广播读取同一朝向，保证多端一致。
    """

    action = WsAction.SET_VIEW_YAW

    async def handle(self, websocket: WebSocket, message: Dict[str, Any], request_id: str) -> None:
        raw = message.get("deg")
        try:
            deg = float(raw)
        except (TypeError, ValueError):
            await WsResponder.reply_err(websocket, WsAction.SET_VIEW_YAW,
                                        "缺少或非法的视角角度 deg", request_id)
            return

        # 归一化到 [-180, 180)，避免客户端长期累加后数值越来越大
        deg = (deg + 180.0) % 360.0 - 180.0
        robot_state.map_view_yaw_deg = deg

        log("ws_cmd", "SET_VIEW_YAW", f"地图视角朝向: {deg:.1f}°，来源: WebSocket")
        await WsResponder.reply_ok(websocket, WsAction.SET_VIEW_YAW,
                                   "视角已同步", {"deg": deg}, request_id)


# ══════════════════════════════════════════════════════════════
#  Handler 注册表 — 自动收集所有非抽象 Handler
# ══════════════════════════════════════════════════════════════

_registry: Dict[str, WsHandler] = {}
for _cls in WsHandler.__subclasses__():
    instance = _cls()
    _registry[instance.action] = instance


async def dispatch(websocket: WebSocket, action: str, message: Dict[str, Any], request_id: str):
    """根据 action 名称分发到对应的 Handler"""
    handler = _registry.get(action)
    if handler:
        await handler.handle(websocket, message, request_id)
    else:
        await WsResponder.reply_err(websocket, action or "unknown", f"未知 action: {action}", request_id)
