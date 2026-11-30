"""Built-in robot actions shared by all robot models."""

from __future__ import annotations

import threading

from ..common import log
from ..commonIot import MqttErrorCode
from ..ros import (
    CMD_LOC_CANCEL,
    CMD_LOC_START,
    CMD_LOC_SWITCH,
    CMD_NAV_GOTO,
    CMD_NAV_STOP,
    log_move_action,
    log_stop_action,
    robot_state,
    ros_twist,
    send_loc_command,
    send_nav_command,
)
from ..ros import config as ros_config
from .module_base import code_for_message

CONTROL_ACTIONS = ("move", "stop", "lift")
ACTION_ACTIONS = ("nav", "loc")

MAP_MISSING_CODE = 4202
LIFT_COMMANDS = {"stop": 0, "up": 1, "down": 2}

_twist_lock = threading.Lock()


def action_error(action: str, cmd: str, code: int, message: str) -> dict:
    return {
        "status": "error",
        "action": action,
        "cmd": cmd,
        "code": code,
        "message": message,
    }


def _clamp(value: float, cap: float) -> float:
    return max(-cap, min(cap, value))


def _map_exists(name: str) -> bool:
    try:
        from ..ros import list_maps

        maps = (list_maps() or {}).get("maps") or []
    except Exception as exc:
        log("mqtt", "WARN", f"地图列表查询失败: {exc}")
        return False
    return any((item or {}).get("name") == name for item in maps)


def wrap_action_result(
    action: str,
    cmd: str,
    result: dict,
    **extra,
) -> dict:
    if isinstance(result, dict) and result.get("status") == "error":
        message = result.get("message", "")
        return action_error(
            action,
            cmd,
            code_for_message(message),
            message,
        )
    response = {"status": "ok", "action": action, "cmd": cmd}
    response.update(extra)
    response["result"] = result
    return response


def handle_control_command(payload: dict, topic: str) -> dict:
    action = str(payload.get("action", "")).strip().lower()
    cmd = str(payload.get("cmd", "")).strip().lower()

    if action == "move":
        try:
            linear_x = float(payload.get("linear_x", 0.0))
            angular_z = float(payload.get("angular_z", 0.0))
        except (TypeError, ValueError):
            return action_error(
                action,
                cmd,
                MqttErrorCode.INVALID_REQUEST,
                "linear_x / angular_z 必须是数值",
            )
        effective_linear = _clamp(linear_x, ros_config.MAX_LINEAR)
        effective_angular = _clamp(angular_z, ros_config.MAX_ANGULAR)
        accepted = True
        with _twist_lock:
            if ros_twist.twist_publisher:
                accepted = ros_twist.twist_publisher.set_twist(
                    effective_linear,
                    0.0,
                    effective_angular,
                )
        if not accepted:
            return action_error(
                action,
                cmd,
                MqttErrorCode.GATE_REJECTED,
                "底盘控制权被导航或作业持有，手动指令未下发",
            )
        robot_state.set_command(effective_linear, effective_angular)
        log_move_action(effective_linear, effective_angular)
        return {
            "status": "ok",
            "action": "move",
            "linear_x": effective_linear,
            "angular_z": effective_angular,
        }

    if action == "stop":
        emergency = bool(payload.get("emergency", False))
        robot_state.set_command(0.0, 0.0)
        with _twist_lock:
            if ros_twist.twist_publisher:
                stop_manual = getattr(
                    ros_twist.twist_publisher,
                    "stop_manual_control",
                    None,
                )
                if callable(stop_manual):
                    stop_manual(
                        reason="emergency_stop" if emergency else "manual_stop"
                    )
                else:
                    ros_twist.twist_publisher.set_twist(0.0, 0.0, 0.0)
        log_stop_action(emergency)
        return {"status": "ok", "action": "stop", "emergency": emergency}

    if action == "lift":
        raw = payload.get("cmd")
        if not isinstance(raw, str) or raw.strip().lower() not in LIFT_COMMANDS:
            return action_error(
                "lift",
                "" if raw is None else str(raw).strip().lower(),
                MqttErrorCode.INVALID_REQUEST,
                "cmd 必须是 stop / up / down",
            )
        cmd = raw.strip().lower()
        robot_state.lift_state = LIFT_COMMANDS[cmd]
        return {"status": "ok", "action": "lift", "cmd": cmd}

    return action_error(
        action,
        cmd,
        MqttErrorCode.INVALID_REQUEST,
        f"未知控制指令: {action}",
    )


def handle_action_command(payload: dict, topic: str) -> dict:
    action = str(payload.get("action", "")).strip().lower()
    cmd = str(payload.get("cmd", "")).strip().lower()

    if action == "nav":
        if cmd == CMD_NAV_GOTO:
            try:
                x = float(payload.get("x", 0.0))
                y = float(payload.get("y", 0.0))
                yaw = payload.get("yaw")
                yaw = None if yaw is None else float(yaw)
            except (TypeError, ValueError):
                return action_error(
                    action,
                    cmd,
                    MqttErrorCode.INVALID_REQUEST,
                    "x / y / yaw 必须是数值",
                )
            kwargs = {"x": x, "y": y}
            extra = {"x": x, "y": y}
            if yaw is not None:
                kwargs["yaw"] = yaw
                extra["yaw"] = yaw
            return wrap_action_result(
                action,
                cmd,
                send_nav_command(CMD_NAV_GOTO, **kwargs),
                **extra,
            )
        if cmd == CMD_NAV_STOP:
            return wrap_action_result(
                action,
                cmd,
                send_nav_command(CMD_NAV_STOP),
            )
        return action_error(
            action,
            cmd,
            MqttErrorCode.INVALID_REQUEST,
            f"未知导航指令: {cmd}",
        )

    if action == "loc":
        if cmd == CMD_LOC_START:
            result = send_loc_command(CMD_LOC_START)
        elif cmd == CMD_LOC_CANCEL:
            result = send_loc_command(CMD_LOC_CANCEL)
        elif cmd == CMD_LOC_SWITCH:
            raw_map = payload.get("map")
            if not isinstance(raw_map, str) or not raw_map.strip():
                return action_error(
                    action,
                    cmd,
                    MqttErrorCode.INVALID_REQUEST,
                    "loc_switch 必须携带 map（目标地图名）",
                )
            map_name = raw_map.strip()
            if not _map_exists(map_name):
                return action_error(
                    action,
                    cmd,
                    MAP_MISSING_CODE,
                    f"地图不存在: {map_name}",
                )
            result = send_loc_command(CMD_LOC_SWITCH, map_name=map_name)
        else:
            return action_error(
                action,
                cmd,
                MqttErrorCode.INVALID_REQUEST,
                f"未知定位指令: {cmd}",
            )
        return wrap_action_result(action, cmd, result)

    return action_error(
        action,
        cmd,
        MqttErrorCode.INVALID_REQUEST,
        f"未知动作指令: {action}",
    )


__all__ = [
    "ACTION_ACTIONS",
    "CONTROL_ACTIONS",
    "LIFT_COMMANDS",
    "MAP_MISSING_CODE",
    "action_error",
    "handle_action_command",
    "handle_control_command",
    "wrap_action_result",
]
