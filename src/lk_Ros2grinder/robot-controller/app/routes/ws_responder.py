"""WebSocket 消息回复工具类 — 统一消息格式，减少重复代码"""

import json
from typing import Any, Dict, Optional

from fastapi import WebSocket


class WsAction:
    MOVE = "move"
    STOP = "stop"
    LIFT = "lift"
    STATUS = "status"
    WS_STATUS = "ws_status"
    SELECT_MAP = "select_map"
    UPGRADE_STATUS = "upgrade_status"


class WsResponder:
    """WebSocket 消息回复封装"""

    @staticmethod
    async def reply(websocket: WebSocket, action: str, status: str,
              data: Optional[Dict[str, Any]] = None,
              request_id: Optional[str] = None) -> None:
        """
        发送标准回复消息

        Args:
            websocket: WebSocket 连接
            action: 动作名称
            status: 状态（success/error/moving/stopped）
            data: 附加数据字典
            request_id: 请求 ID（用于客户端追踪）
        """
        message = {
            "action": action,
            "status": status,
        }
        if data:
            message.update(data)
        if request_id:
            message["request_id"] = request_id

        await websocket.send_text(json.dumps(message))

    @staticmethod
    async def reply_ok(websocket: WebSocket, action: str,
                       message: str = "", data: Optional[Dict[str, Any]] = None,
                       request_id: Optional[str] = None) -> None:
        """发送成功回复"""
        payload = {"message": message} if message else {}
        if data:
            payload.update(data)
        await WsResponder.reply(websocket, action, "success", payload, request_id)

    @staticmethod
    async def reply_err(websocket: WebSocket, action: str,
                        message: str, request_id: Optional[str] = None) -> None:
        """发送错误回复"""
        await WsResponder.reply(websocket, action, "error", {"message": message}, request_id)

    @staticmethod
    async def reply_moving(websocket: WebSocket, linear_x: float, linear_y: float,
                           angular_z: float, request_id: Optional[str] = None) -> None:
        """发送移动指令回复"""
        await WsResponder.reply(websocket, WsAction.MOVE, "moving", {
            "linear_x": linear_x,
            "linear_y": linear_y,
            "angular_z": angular_z,
        }, request_id)

    @staticmethod
    async def reply_stopped(websocket: WebSocket, request_id: Optional[str] = None) -> None:
        """发送停止指令回复"""
        await WsResponder.reply(websocket, WsAction.STOP, "stopped", {
            "linear_x": 0.0,
            "angular_z": 0.0,
        }, request_id)

    @staticmethod
    def encode_ws_status(data: Dict[str, Any]) -> str:
        data["action"] = WsAction.WS_STATUS
        return json.dumps(data)

    @staticmethod
    async def push_ws_status(websocket: WebSocket, data: Dict[str, Any]) -> None:
        """推送一帧 WS_STATUS（在 data 上补 action 字段后原样发送）"""
        await websocket.send_text(WsResponder.encode_ws_status(data))

    @staticmethod
    async def push_upgrade_status(websocket: WebSocket, status: Dict[str, Any]) -> None:
        """推送一帧 UPGRADE_STATUS

        状态装在 update 字段里下发，而不是平铺 —— 平铺会用到 status/message 两个键，
        与指令回复（reply/reply_ok）的 status/message 同名不同义，客户端解析同一条
        action 时容易串味。
        """
        await websocket.send_text(json.dumps(
            {"action": WsAction.UPGRADE_STATUS, "update": status},
            ensure_ascii=False,
        ))
