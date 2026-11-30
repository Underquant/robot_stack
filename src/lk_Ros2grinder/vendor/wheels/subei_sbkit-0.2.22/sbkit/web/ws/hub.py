"""WebSocket 端点 —— /ws 连接管理、初始全量推送与消息循环

源：`Ros2/robot-controller/app/routes/ws.py`。

差异：原实现把 `@app.websocket("/ws")` 直接挂在模块级 `app` 单例上；本库改为
`register_ws(app)`，由 `create_app()` 在装配阶段调用，模块导入本身零副作用。
原有「推送升级状态」一段属业务（读上层工程的升级状态文件），已出库，见
`sbkit/web/README.md`「已知差异」。
"""

import json

from fastapi import FastAPI, WebSocket, WebSocketDisconnect

from ...common import log
from ...ros import build_status_data, get_slam_status, robot_state, ros_bridge

from .broadcast import collect_task
from .handlers import dispatch
from .responder import WsResponder


def _build_initial_data() -> dict:
    """构建新客户端连接时的初始全量状态推送"""
    data = build_status_data()
    data.pop("robot_err", None)
    data.pop("msg_status", None)

    try:
        slam_status = get_slam_status()
        data["slam"] = slam_status
    except Exception as e:
        log("ws_err", "PUSH_SLAM", f"获取 SLAM 状态失败: {e}")
        data["slam"] = {"available": False, "is_mapping": False}

    try:
        chassis_fb = ros_bridge.get_chassis_fb()
        if chassis_fb is not None:
            data["chassis_fb"] = chassis_fb
    except Exception as e:
        log("ws_err", "PUSH_CHASSIS", f"获取底盘状态失败: {e}")

    try:
        lift_status = ros_bridge.get_lift_status()
        if lift_status is not None:
            data["lift"] = lift_status
    except Exception as e:
        log("ws_err", "PUSH_LIFT", f"获取升降状态失败: {e}")

    # 任务进度：来自调用方注入的提供方；未注入时不出现该键
    task = collect_task()
    if task:
        data["task"] = task

    data["isfull"] = True
    return data


def register_ws(app: FastAPI) -> None:
    """把 /ws 端点注册到给定应用（重复调用不重复注册）"""
    if getattr(app.state, "_sbkit_ws_registered", False):
        return
    app.state._sbkit_ws_registered = True

    @app.websocket("/ws")
    async def websocket_endpoint(websocket: WebSocket):
        await websocket.accept()
        client_ip = websocket.client.host if websocket.client else "unknown"
        robot_state.add_client(websocket)
        log("ws", "CONNECT", f"客户端 {client_ip} 已连接, 当前在线: {robot_state.client_count}")

        # ── 推送初始全量状态 ──
        try:
            initial_data = _build_initial_data()
            await WsResponder.push_ws_status(websocket, initial_data)
            log("ws", "PUSH", f"已向新客户端 {client_ip} 推送初始状态")
        except Exception as e:
            log("ws_err", "PUSH", f"向新客户端 {client_ip} 发送初始状态失败: {e}")

        # ── 消息循环 ──
        try:
            while True:
                raw = await websocket.receive_text()
                try:
                    message = json.loads(raw)
                except json.JSONDecodeError:
                    await WsResponder.reply_err(websocket, "unknown", "无效的 JSON 格式")
                    continue

                action = message.get("action")
                request_id = message.get("request_id")
                await dispatch(websocket, action, message, request_id)
        except WebSocketDisconnect:
            robot_state.remove_client(websocket)
            log("ws", "DISCONNECT", f"客户端 {client_ip} 已断开, 当前在线: {robot_state.client_count}")
        except Exception as e:
            robot_state.remove_client(websocket)
            log("ws_err", "WS_ERROR", f"客户端 {client_ip} 异常断开: {e}, 当前在线: {robot_state.client_count}")
