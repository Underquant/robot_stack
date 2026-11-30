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

from app.utils.robot_helpers import (validate_speed, is_ros_healthy, apply_twist,
                                    stop_twist, check_move_available)
from app.services import lidar_offset_calib
from app.utils import OperationLogger
from sbkit.ros import robot_state
from sbkit.ros import list_maps
from sbkit import log
from app.services.robot_stack import select_map, update_status
from sbkit.ros import build_status_data, log_move_action, log_stop_action
from .ws_responder import WsResponder, WsAction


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

        # 雷达纠偏标定期间车在自行自转，禁止摇杆再插手（零速=松杆/停止放行，不拦）
        if (linear_x != 0.0 or linear_y != 0.0 or angular_z != 0.0) and lidar_offset_calib.is_running():
            await WsResponder.reply_err(websocket, WsAction.MOVE,
                                        "雷达纠偏标定进行中，暂不能手动移动", request_id)
            return

        if not apply_twist(linear_x, linear_y, angular_z):
            await WsResponder.reply_err(
                websocket,
                WsAction.MOVE,
                "底盘控制权被其他运动任务持有，手动指令未下发",
                request_id,
            )
            return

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

        log_stop_action(is_emergency)

        # 退出遥控（停止/急停）后复位 MoveHandler 的进入标记，
        # 使下次点动重新记一条"进入手动遥控"
        move_handler = _registry.get(WsAction.MOVE)
        if move_handler is not None:
            move_handler.mark_stopped()

        await op_log("急停" if is_emergency else "停止机器人（退出手动遥控）")

        await WsResponder.reply_stopped(websocket, request_id)


class LiftHandler(WsHandler):
    """处理 lift 指令：验证 cmd 范围 → 更新升降状态（主控资料无升降 Service，直接写 robot_state）"""

    action = WsAction.LIFT

    async def handle(self, websocket: WebSocket, message: Dict[str, Any], request_id: str) -> None:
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
        status_data = update_status(build_status_data())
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

        loc_result = await asyncio.to_thread(select_map, map_name)
        if loc_result.get("status") == "error":
            err_msg = loc_result.get("message", "定位切换失败")
            log("ws_cmd", "SELECT_MAP_FAIL", f"select_map 定位切换失败: {err_msg}")
            await op_log(f"切换地图失败: {map_name}", result=1, error_message=f"定位切换失败: {err_msg}")
            await WsResponder.reply_err(websocket, WsAction.SELECT_MAP,
                                        f"定位切换失败: {err_msg}", request_id)
            return

        display_name = match[0].get("display_name", map_name)
        robot_state.set_selected_map(map_name, display_name=display_name)

        await op_log(f"切换地图: {map_name}")
        await WsResponder.reply_ok(websocket, WsAction.SELECT_MAP,
                                   f"已切换到地图: {map_name}", {"name": map_name}, request_id)


# ══════════════════════════════════════════════════════════════
#  Handler 注册表 — 自动收集所有非抽象 Handler
# ══════════════════════════════════════════════════════════════

_registry: Dict[str, WsHandler] = {}
for _cls in WsHandler.__subclasses__():
    instance = _cls()
    _registry[instance.action] = instance


async def dispatch(websocket: WebSocket, action: str, message: Dict[str, Any], request_id: str):
    """根据 action 名称分发到对应的 Handler"""
    pending_actions = {
        WsAction.MOVE: "手动控制",
        WsAction.STOP: "手动停止及急停确认",
        WsAction.LIFT: "升降",
    }
    if action in pending_actions:
        await WsResponder.reply_err(websocket, action, f"{pending_actions[action]}的 ROS 接口语义待确认", request_id)
        return
    handler = _registry.get(action)
    if handler:
        await handler.handle(websocket, message, request_id)
    else:
        await WsResponder.reply_err(websocket, action or "unknown", f"未知 action: {action}", request_id)
