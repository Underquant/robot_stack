import json
from fastapi import WebSocket, WebSocketDisconnect

from app import app
from sbkit.ros import robot_state
from sbkit.ros import ros_bridge
from sbkit import log
from app.services.robot_stack import update_status
from sbkit.ros import build_status_data
from .ws_responder import WsResponder
from .ws_handlers import dispatch
from .system import read_app_upgrade_status


def _build_initial_data() -> dict:
    """构建新客户端连接时的初始全量状态推送"""
    data = update_status(build_status_data())
    data.pop("robot_err", None)
    data.pop("msg_status", None)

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

    data["isfull"] = True
    # 参数版本号（仅 WS 下发）：其它 App 调参后 +1，本端参数页据此自动重拉
    data["params_rev"] = robot_state.params_rev
    return data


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

    # ── 推送当前升级状态 ──
    # 升级末尾 systemctl restart robot-controller 会带走本进程、WS 随之断开，
    # 而升级结果只写在 /tmp（重启不丢）⟹ 重连时的这一帧就是客户端拿到终态的唯一途径，
    # 否则升级完成的 App 会永远停在「主控正在重启」。
    # read_app_upgrade_status 优先取平台 MQTT 固件会话（取包阶段不写 /tmp），
    # 平台下发 OTA 后平板重连 / 首次连上也能弹出全局升级进度弹窗。
    try:
        await WsResponder.push_upgrade_status(websocket, read_app_upgrade_status())
    except Exception as e:
        log("ws_err", "PUSH_UPDATE", f"向新客户端 {client_ip} 发送升级状态失败: {e}")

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
