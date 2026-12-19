"""下行指令解析器 + 分发器（对齐 sb 项目 sbkit/cloud 的解析规范）。

收到下行 MQTT 消息后：
  1. classify()  大小写无关三级路由（PROTOCOL / ACTION / UNKNOWN_TYPE / INVALID）
  2. 按 route.kind 分四路：
       - PROTOCOL      -> handle_type_command（type 协议指令）
       - ACTION+move/stop/lift -> handle_control_command（底盘控制，真解析+限幅）
       - ACTION+nav/loc        -> handle_action_command（导航/定位，真解析+校验）
       - ACTION+其他           -> 注册表分派（handle_robot_command）
  3. 组装规范错误码回执（status=ok/error + code）

对齐 sb 协议 07 错误码：
  400 参数非法 / 403 未授权 / 404 未找到 / 409 冲突 / 500 内部 / 503 不可用
  4003 门禁拒绝（底盘控制权被持有）/ 4202 地图不存在
"""
import json

from . import protocol
from . import ros_config
from . import type_handlers
from . import firmware_session

# ============================================================
# 错误码（对齐 sb 协议 07）
# ============================================================
class MqttErrorCode:
    INVALID_REQUEST = 400
    UNAUTHORIZED = 403
    NOT_FOUND = 404
    CONFLICT = 409
    INTERNAL = 500
    UNAVAILABLE = 503
    GATE_REJECTED = 4003
    MAP_MISSING = 4202


# action 细分三类（对齐 sb actions.py）
CONTROL_ACTIONS = ("move", "stop", "lift")
ACTION_ACTIONS = ("nav", "loc")

# 升降指令映射
LIFT_COMMANDS = {"stop": 0, "up": 1, "down": 2}

# 动作 handler 注册表：action 名 -> 处理函数(payload) -> dict
_ACTION_HANDLERS = {}

# 类型 handler 注册表：type 名 -> 处理函数(payload) -> dict
_TYPE_HANDLERS = {}


def register_action_handler(action: str, handler):
    """注册/覆盖动作指令处理器。handler(payload) 返回回执 dict。"""
    _ACTION_HANDLERS[action] = handler


def register_type_handler(type_name: str, handler):
    """注册/覆盖 type 协议指令处理器。"""
    _TYPE_HANDLERS[type_name] = handler


# ============================================================
# 指令分类器（大小写无关三级路由，对齐 classify_mqtt_command）
# ============================================================
def classify(payload):
    """对下行 payload 做大小写无关的路由分类。

    返回 dict：
      {
        "kind": "protocol" | "action" | "unknown_type" | "invalid",
        "raw_type": ..., "raw_action": ..., "raw_cmd": ...,
        "protocol_type": 归一化 type（kind=protocol）,
        "action": 归一化 action（小写）,
        "cmd":    归一化 cmd（小写）,
      }
    """
    if not isinstance(payload, dict):
        return {"kind": "invalid", "raw_type": "", "raw_action": "", "raw_cmd": "",
                "action": "", "cmd": ""}

    raw_type = str(payload.get("type") or "").strip()
    raw_action = str(payload.get("action") or "").strip()
    raw_cmd = str(payload.get("cmd") or "").strip()
    normalized_type = raw_type.lower()
    normalized_action = raw_action.lower()
    normalized_cmd = raw_cmd.lower()
    known_types = {str(t).lower() for t in protocol.TYPE_COMMANDS}

    if normalized_type and normalized_type in known_types:
        return {
            "kind": "protocol",
            "raw_type": raw_type, "raw_action": raw_action, "raw_cmd": raw_cmd,
            "protocol_type": normalized_type,
            "action": normalized_action, "cmd": normalized_cmd,
        }
    if normalized_action:
        return {
            "kind": "action",
            "raw_type": raw_type, "raw_action": raw_action, "raw_cmd": raw_cmd,
            "action": normalized_action, "cmd": normalized_cmd,
        }
    kind = "unknown_type" if raw_type else "invalid"
    return {
        "kind": kind,
        "raw_type": raw_type, "raw_action": raw_action, "raw_cmd": raw_cmd,
        "action": normalized_action, "cmd": normalized_cmd,
    }


# ============================================================
# 指令解析（结构化字段，供联调观察）
# ============================================================

# 动作指令规范表（协议清单 §3.2）
# 结构：action -> dict(desc=中文说明, cmds={cmd: (参数列表, 说明)})
#   - cmds 为空 {} 表示该 action 不带 cmd 子命令（如 move/stop）
#   - cmd 为 None 表示「视业务而定」或无需固定 cmd
ACTION_SPEC = {
    "move": {
        "desc": "运动控制（高频，直发不落库）",
        "cmds": {None: (["linear_x", "angular_z"], "运动控制")},
    },
    "stop": {
        "desc": "停止 / 急停",
        "cmds": {None: (["emergency"], "停止/急停（emergency=bool）")},
    },
    "lift": {
        "desc": "升降控制",
        "cmds": {
            "up": ([], "上升"),
            "down": ([], "下降"),
            "stop": ([], "停止升降"),
        },
    },
    "nav": {
        "desc": "导航",
        "cmds": {
            "nav_goto": (["x", "y"], "导航到点"),
            "nav_stop": ([], "取消导航"),
        },
    },
    "loc": {
        "desc": "定位",
        "cmds": {
            "loc_start": ([], "启动定位"),
            "loc_cancel": ([], "取消定位"),
            "loc_switch": ([], "切换定位地图"),
        },
    },
    "slam": {
        "desc": "建图 / 地图管理",
        "cmds": {
            "start_mapping": ([], "开始建图"),
            "stop_mapping": (["save"], "停止建图（save=bool）"),
            "save_map": (["name", "display_name"], "保存地图"),
            "list_maps": ([], "地图列表"),
            "delete_map": (["name"], "删除地图"),
            "rename_map": (["name", "new_name", "display_name"], "重命名地图"),
            "export_map": (["name", "files"], "整图存档导出"),
        },
    },
    "map_point": {
        "desc": "标点台账",
        "cmds": {"list": (["map"], "标点台账列表")},
    },
    "map_area": {
        "desc": "区域台账",
        "cmds": {"list": (["map"], "区域台账列表")},
    },
    "map": {
        "desc": "地图选择",
        "cmds": {"select": (["name"], "选择地图")},
    },
    "grind_job": {
        "desc": "作业控制",
        "cmds": {
            "start": ([], "开始作业"),
            "pause": ([], "暂停作业"),
            "resume": ([], "恢复作业"),
            "abort": (["reason"], "中止作业（reason 可选，默认「远程手动停止」）"),
        },
    },
    "grind_region": {
        "desc": "框选作业区域",
        "cmds": {
            "publish": (["points"], "框选作业区域（points=[x,y] 或 [x,y,z] 顶点数组，≥3 个）"),
            "clear": ([], "清除作业区域"),
        },
    },
    "grind_path": {
        "desc": "路径方案",
        "cmds": {
            "set_variant": (["variant", "edge_sweep"], "路径方案（variant=0~23）"),
            "set_params": (["working_width", "robot_width"], "作业宽度 / 车体宽"),
        },
    },
    "grind_vfd": {
        "desc": "磨盘变频器",
        "cmds": {
            "start": ([], "变频器启动"),
            "stop": ([], "变频器停止"),
            "set_speed": (["speed"], "设定转速"),
            "set_freq": (["freq"], "设定频率（计划中）"),
        },
    },
    "grind_aux": {
        "desc": "辅助设备开关",
        "cmds": {
            "set": (["device", "on"], "辅助设备开关（device=grind_lift/water/fan/light，on=bool）"),
        },
    },
    "grind_motor": {
        "desc": "驱动电机复位",
        "cmds": {"reset": (["side"], "驱动电机复位（side=left/right/both）")},
    },
    "alert": {
        "desc": "告警操作",
        "cmds": {"list": ([], "告警列表")},
    },
    "selfcheck": {
        "desc": "自检",
        "cmds": {None: ([], "自检")},
    },
    "debug": {
        "desc": "调试脚本",
        "cmds": {None: ([], "调试脚本参数")},
    },
    "ad": {
        "desc": "待机广告变更通知",
        "cmds": {None: ([], "广告数据")},
    },
    "firmware": {
        "desc": "固件升级",
        "cmds": {
            "upgrade": (["op", "version", "source"], "固件升级开始（op=start）"),
            "apply": (["session"], "固件刷写"),
            "abort": (["session"], "中止升级"),
        },
    },
    "guard_host": {
        "desc": "楼宇回收扩展（lk 未注册，可忽略）",
        "cmds": {},
    },
    "guard_task": {
        "desc": "楼宇回收任务扩展（lk 未注册，可忽略）",
        "cmds": {},
    },
}

# 由 ACTION_SPEC 派生的中文说明（仅 action -> desc）
_ACTION_DESC = {k: v["desc"] for k, v in ACTION_SPEC.items()}

# type 指令的中文说明（协议清单 §3.1）
_TYPE_DESC = {
    "configRead": "读配置", "configWrite": "写配置", "dataRead": "读实时数据",
    "dataUpdate": "下发参数", "alarmClear": "清空报警", "subscribeList": "读订阅列表",
    "videoStart": "启动视频推流", "videoStop": "停止视频推流",
    "paramGet": "参数读取", "paramWrite": "参数写入", "logGet": "日志读取",
    "taskGet": "任务读取",
}


def parse_command(payload):
    """把下行指令 JSON 解析成结构化字段。

    返回 dict：
      {
        "kind":   "action" | "type" | "unknown",
        "action": action 名（kind=action 时）,
        "type":   type 名（kind=type 时）,
        "cmd":    cmd 字段（可能 None）,
        "op":     op 字段（可能 None）,
        "params": 除 kind/action/type/cmd/op 外的其余字段（原始参数）,
        "desc":   中文说明,
        "cmd_desc": cmd 子命令说明（kind=action 且有对应 cmd 时）,
      }
    """
    if not isinstance(payload, dict):
        return {"kind": "unknown", "raw": payload, "desc": "非 JSON 对象"}

    action = payload.get("action")
    if action:
        cmd = payload.get("cmd")
        op = payload.get("op")
        params = {k: v for k, v in payload.items()
                  if k not in ("action", "cmd", "op")}
        result = {
            "kind": "action",
            "action": str(action),
            "cmd": cmd,
            "op": op,
            "params": params,
            "desc": _ACTION_DESC.get(str(action), "未知动作"),
        }
        # 补充 cmd 子命令语义说明
        spec = ACTION_SPEC.get(str(action))
        if spec:
            cmd_key = cmd if cmd else None
            cmd_info = spec["cmds"].get(cmd_key)
            if cmd_info is not None:
                _, cmd_desc = cmd_info
                result["cmd_desc"] = cmd_desc
        return result

    t = payload.get("type")
    if t:
        params = {k: v for k, v in payload.items() if k != "type"}
        return {
            "kind": "type",
            "type": str(t),
            "cmd": None,
            "op": None,
            "params": params,
            "desc": _TYPE_DESC.get(str(t), "未知协议指令"),
        }

    return {"kind": "unknown", "raw": payload, "desc": "缺 action/type 字段"}


def format_command(cmd: dict) -> str:
    """把 parse_command 结果格式化成可读日志字符串。"""
    kind = cmd.get("kind")
    if kind == "action":
        s = f"[指令] {cmd.get('desc')} action={cmd.get('action')}"
        if cmd.get("cmd"):
            s += f" cmd={cmd['cmd']}"
        if cmd.get("op"):
            s += f" op={cmd['op']}"
        if cmd.get("cmd_desc"):
            s += f" ({cmd['cmd_desc']})"
    elif kind == "type":
        s = f"[指令] {cmd.get('desc')} type={cmd.get('type')}"
    else:
        s = f"[指令] {cmd.get('desc')}"
    params = cmd.get("params")
    if params:
        s += f" 参数={json.dumps(params, ensure_ascii=False)}"
    return s


# ============================================================
# 回执组装（对齐 sb 协议 07 规范）
# ============================================================
def action_error(action: str, cmd: str, code: int, message: str) -> dict:
    """失败回执：status=error + code + action/cmd 回显。"""
    return {
        "status": "error",
        "action": action,
        "cmd": cmd,
        "code": code,
        "message": message,
    }


def action_ok(action: str, cmd: str, extra: dict = None) -> dict:
    """成功回执：status=ok + action/cmd。"""
    out = {"status": "ok", "action": action, "cmd": cmd}
    if extra:
        out.update(extra)
    return out


def _clamp(value: float, cap: float) -> float:
    """限幅到 [-cap, cap]。"""
    return max(-cap, min(cap, value))


# 限幅上限（对齐 sb ros_config MAX_LINEAR / MAX_ANGULAR，可环境变量覆盖）
try:
    MAX_LINEAR = float(protocol.MAX_LINEAR)
except AttributeError:
    MAX_LINEAR = 1.0
try:
    MAX_ANGULAR = float(protocol.MAX_ANGULAR)
except AttributeError:
    MAX_ANGULAR = 0.8


# ============================================================
# 动作处理器（真解析参数 + 数值校验 + 限幅）
# ============================================================

# 底盘控制权 / ROS 下发接口（可选注入；未注入时仅解析+校验+限幅，不回执执行结果）
_twist_publisher = None          # set_twist(linear_x, 0.0, angular_z) -> bool
_robot_state = None              # set_command(linear, angular)
_actions = None                  # robot_actions 模块（发送 Action Goal）
_topic_pub = None                # topic_pub.TopicPublisher（话题直发）


def set_twist_publisher(pub):
    """注入底盘控制接口（可选）。"""
    global _twist_publisher
    _twist_publisher = pub


def set_robot_state(state):
    """注入 robot_state 缓存（可选）。"""
    global _robot_state
    _robot_state = state


def set_action_backend(actions):
    """注入 robot_actions 模块（发 Action Goal：slam/loc/nav/region）。"""
    global _actions
    _actions = actions


def set_topic_publisher(pub):
    """注入 topic_pub.TopicPublisher（话题直发：move/stop 速度等）。"""
    global _topic_pub
    _topic_pub = pub


def handle_control_command(payload: dict, topic: str = "") -> dict:
    """底盘控制类（move/stop/lift）：真解析参数 + 数值校验 + 限幅。"""
    action = str(payload.get("action", "")).strip().lower()
    cmd = str(payload.get("cmd", "")).strip().lower()

    if action == "move":
        try:
            linear_x = float(payload.get("linear_x", 0.0))
            angular_z = float(payload.get("angular_z", 0.0))
        except (TypeError, ValueError):
            return action_error(action, cmd, MqttErrorCode.INVALID_REQUEST,
                                "linear_x / angular_z 必须是数值")
        effective_linear = _clamp(linear_x, MAX_LINEAR)
        effective_angular = _clamp(angular_z, MAX_ANGULAR)
        accepted = True
        # 优先走话题直发（topic_pub）
        if _topic_pub is not None:
            try:
                _topic_pub.publish_twist(effective_linear, 0.0, effective_angular)
            except Exception:
                accepted = False
        elif _twist_publisher is not None:
            try:
                accepted = _twist_publisher.set_twist(
                    effective_linear, 0.0, effective_angular)
            except Exception:
                accepted = False
        if not accepted:
            return action_error(action, cmd, MqttErrorCode.GATE_REJECTED,
                                "底盘控制权被导航或作业持有，手动指令未下发")
        if _robot_state is not None:
            try:
                _robot_state.set_command(effective_linear, effective_angular)
            except Exception:
                pass
        return action_ok(action, cmd, {
            "linear_x": effective_linear,
            "angular_z": effective_angular,
        })

    if action == "stop":
        emergency = bool(payload.get("emergency", False))
        if _robot_state is not None:
            try:
                _robot_state.set_command(0.0, 0.0)
            except Exception:
                pass
        if _topic_pub is not None:
            try:
                _topic_pub.publish_stop()
            except Exception:
                pass
        elif _twist_publisher is not None:
            try:
                stop_manual = getattr(_twist_publisher, "stop_manual_control", None)
                if callable(stop_manual):
                    stop_manual(reason="emergency_stop" if emergency else "manual_stop")
                else:
                    _twist_publisher.set_twist(0.0, 0.0, 0.0)
            except Exception:
                pass
        return action_ok(action, cmd, {"emergency": emergency})

    if action == "lift":
        raw = payload.get("cmd")
        if not isinstance(raw, str) or raw.strip().lower() not in LIFT_COMMANDS:
            return action_error("lift", "" if raw is None else str(raw).strip().lower(),
                                MqttErrorCode.INVALID_REQUEST,
                                "cmd 必须是 stop / up / down")
        cmd = raw.strip().lower()
        if _robot_state is not None:
            try:
                _robot_state.lift_state = LIFT_COMMANDS[cmd]
            except Exception:
                pass
        return action_ok(action, cmd)

    return action_error(action, cmd, MqttErrorCode.INVALID_REQUEST,
                        f"未知控制指令: {action}")


def handle_action_command(payload: dict, topic: str = "") -> dict:
    """导航/定位类（nav/loc）：真解析参数 + 校验，并真正发 ROS2 Action Goal。

    若已注入 robot_actions（set_action_backend），则调用 send_nav_command /
    send_loc_command 真正下发（走 /nav_cmd_group、/loc_cmd_group 的 cmd_id）；
    否则退回占位回执（仅解析校验，不真正下发）。
    """
    action = str(payload.get("action", "")).strip().lower()
    cmd = str(payload.get("cmd", "")).strip().lower()

    if action == "nav":
        if cmd == "nav_goto":
            try:
                x = float(payload.get("x", 0.0))
                y = float(payload.get("y", 0.0))
                yaw = payload.get("yaw")
                yaw = None if yaw is None else float(yaw)
            except (TypeError, ValueError):
                return action_error(action, cmd, MqttErrorCode.INVALID_REQUEST,
                                    "x / y / yaw 必须是数值")
            # 真正下发（若已注入）
            if _actions is not None:
                res = _actions.send_nav_command("nav_goto", x=x, y=y, yaw=yaw)
                if res.get("status") != "success":
                    return action_error(action, cmd, MqttErrorCode.UNAVAILABLE,
                                        res.get("message", "导航下发失败"))
            extra = {"x": x, "y": y}
            if yaw is not None:
                extra["yaw"] = yaw
            return action_ok(action, cmd, extra)
        if cmd == "nav_stop":
            if _actions is not None:
                _actions.send_nav_command("nav_stop")
            return action_ok(action, cmd)
        return action_error(action, cmd, MqttErrorCode.INVALID_REQUEST,
                            f"未知导航指令: {cmd}")

    if action == "loc":
        if cmd == "loc_start":
            target = payload.get("target", {}) or {}
            if _actions is not None:
                res = _actions.send_loc_command("loc_start", target=target,
                                                map_name=payload.get("map_name"),
                                                map_path=payload.get("map_path"))
                if res.get("status") != "success":
                    return action_error(action, cmd, MqttErrorCode.UNAVAILABLE,
                                        res.get("message", "定位下发失败"))
            return action_ok(action, cmd)
        if cmd == "loc_cancel":
            if _actions is not None:
                _actions.send_loc_command("loc_cancel")
            return action_ok(action, cmd)
        if cmd == "loc_switch":
            raw_map = payload.get("map")
            if not isinstance(raw_map, str) or not raw_map.strip():
                return action_error(action, cmd, MqttErrorCode.INVALID_REQUEST,
                                    "loc_switch 必须携带 map（目标地图名）")
            map_name = raw_map.strip()
            if not _map_exists(map_name):
                return action_error(action, cmd, MqttErrorCode.MAP_MISSING,
                                    f"地图不存在: {map_name}")
            if _actions is not None:
                res = _actions.send_loc_command("loc_switch", map_name=map_name)
                if res.get("status") != "success":
                    return action_error(action, cmd, MqttErrorCode.UNAVAILABLE,
                                        res.get("message", "切图失败"))
            return action_ok(action, cmd, {"map": map_name})
        return action_error(action, cmd, MqttErrorCode.INVALID_REQUEST,
                            f"未知定位指令: {cmd}")

    return action_error(action, cmd, MqttErrorCode.INVALID_REQUEST,
                        f"未知动作指令: {action}")


def _map_exists(name: str) -> bool:
    """查询地图是否存在（当前未接地图服务，默认放行，业务侧可注入）。"""
    checker = _map_checker
    if checker is not None:
        try:
            return bool(checker(name))
        except Exception:
            return False
    return True


_map_checker = None


def set_map_checker(fn):
    """注入地图存在性检查函数 map_name -> bool（可选）。"""
    global _map_checker
    _map_checker = fn


# ============================================================
# 分发
# ============================================================
def _parse_topic(topic: str):
    """从主题解析出 device_no / msg_id。"""
    parts = topic.strip("/").split("/")
    device_no = parts[1] if len(parts) > 1 else None
    msg_id = parts[-1] if len(parts) > 1 else None
    return device_no, msg_id


def dispatch(topic: str, raw: str):
    """分发下行消息，返回回执 dict（无 handler 时返回 None）。

    对齐 sb dispatch_by_content 四路路由。
    """
    device_no, msg_id = _parse_topic(topic)

    try:
        payload = json.loads(raw)
    except Exception:
        payload = raw

    # 解析 + 打印结构化日志（联调观察用）
    parsed = parse_command(payload)
    print(format_command(parsed))
    if msg_id:
        print(f"        device_no={device_no} msg_id={msg_id}")

    if not isinstance(payload, dict):
        return {"status": "error", "code": MqttErrorCode.INVALID_REQUEST,
                "message": "payload 非 JSON 对象", "msg_id": msg_id}

    route = classify(payload)

    # ① PROTOCOL -> type 协议指令
    if route["kind"] == "protocol":
        t = payload.get("type")
        if t in _TYPE_HANDLERS:
            result = _TYPE_HANDLERS[t](payload)
            return _build_ack(msg_id, result)
        return _build_ack(msg_id, _type_unknown(payload))

    # ② ACTION 细分
    if route["kind"] == "action":
        action = route["action"]
        cmd = route["cmd"]
        # CONTROL 类：move/stop/lift -> 真解析 + 限幅
        if action in CONTROL_ACTIONS:
            return _build_ack(msg_id, handle_control_command(payload, topic))
        # ACTION 类：nav/loc -> 真解析 + 校验
        if action in ACTION_ACTIONS:
            return _build_ack(msg_id, handle_action_command(payload, topic))
        # 注册表类：其余 action -> handler（无 handler 用占位）
        if action in _ACTION_HANDLERS:
            result = _ACTION_HANDLERS[action](payload)
            return _build_ack(msg_id, result)
        return _build_ack(msg_id, action_error(
            action, cmd, MqttErrorCode.INVALID_REQUEST,
            f"未知动作指令: {action}"))

    # ③ UNKNOWN_TYPE
    if route["kind"] == "unknown_type":
        return _build_ack(msg_id, _type_unknown(payload))

    # ④ INVALID：缺 type/action
    return {"status": "error", "code": MqttErrorCode.INVALID_REQUEST,
            "message": "缺少 type 或 action 字段", "msg_id": msg_id}


def _type_unknown(payload):
    t = payload.get("type")
    return {"status": "error", "type": str(t),
            "code": MqttErrorCode.INVALID_REQUEST,
            "message": f"未知协议指令 type: {t}"}


def _build_ack(msg_id, result):
    """把 handler 结果包装成标准回执。"""
    if isinstance(result, dict):
        ack = dict(result)
    else:
        ack = {"message": str(result)}
    ack.setdefault("msg_id", msg_id)
    return ack


# ============================================================
# 默认 handler：占位回执（业务逻辑待扩展）
# ============================================================
def _placeholder(payload):
    """通用占位：返回「已受理」，并把指令字段带回执方便核对。"""
    ack = {"status": "accepted"}
    if "action" in payload:
        ack["action"] = payload["action"]
    if "cmd" in payload:
        ack["cmd"] = payload["cmd"]
    if "type" in payload:
        ack["type"] = payload["type"]
    return ack


# ---------- 内置 handler：firmware 固件升级 ----------
def _firmware_handler(payload):
    """固件升级会话维护（对齐 sb p09_firmware_handler）。

    真刷写由平台下载包到车机后调 deploy/ota/apply.sh 完成，本 handler 只维护
    会话状态供 App 升级弹窗读取 —— 与 sb 完全一致（sb 的 MQTT handler 也不
    直接刷写）。会话状态可通过 firmware_session.snapshot() 读取。
    """
    cmd = (payload.get("cmd") or "").lower()
    version = payload.get("version")
    session = payload.get("session")
    source = payload.get("source")
    # 平台把下载 URL 放 source.url；session 用 URL 作标识（sb 同款）
    if cmd == "upgrade" and payload.get("op", "start") == "start":
        sess = session or (source.get("url", "") if isinstance(source, dict) else "")
        firmware_session.set_state(
            "downloading", session=sess, from_version=version, to_version=version,
            percent=0.0)
        return {"status": "accepted", "state": "downloading", "version": version,
                "session": sess, "message": "固件升级指令已受理"}
    if cmd == "apply":
        firmware_session.set_state("flashing", session=session)
        return {"status": "accepted", "state": "flashing", "session": session}
    if cmd == "abort":
        firmware_session.reset()
        return {"status": "accepted", "state": "idle", "session": session,
                "message": "升级已中止"}
    return {"status": "unknown", "message": f"未知 firmware 指令: cmd={cmd} op={payload.get('op')}"}


register_action_handler("firmware", _firmware_handler)


# ---------- 内置 handler：grind_job 作业控制（远程启动作业 / 远程停止作业）----------
def _grind_job_handler(payload):
    """作业控制 handler。

    对齐平台接口：
      1. 远程启动作业  POST /app/robot/task/start   cmdAction=grind_job.start
         {"action":"grind_job","cmd":"start"}
      2. 远程停止作业  POST /app/robot/task/stop    cmdAction=grind_job.abort
         {"action":"grind_job","cmd":"abort","reason":"远程手动停止"}

    当前为解析 + 回执阶段（作业状态机/执行端未接），后续接执行端后在此下发。
    """
    action = "grind_job"
    cmd = str(payload.get("cmd", "")).strip().lower()

    if cmd == "start":
        # 启动作业：可携带可选参数（segment_from/segment_to 等），原样带回执
        extra = {}
        for k in ("segment_from", "segment_to", "map", "mode"):
            if k in payload:
                extra[k] = payload[k]
        return action_ok(action, cmd, {"state": "starting", **extra})

    if cmd == "abort":
        # 停止作业：reason 可选，默认「远程手动停止」
        reason = payload.get("reason", "远程手动停止")
        if not isinstance(reason, str):
            reason = str(reason)
        return action_ok(action, cmd, {"state": "stopping", "reason": reason})

    # pause / resume 等其它作业控制（协议清单 §3.2 提及，暂按占位受理）
    if cmd in ("pause", "resume"):
        return action_ok(action, cmd, {"state": cmd})

    return action_error(action, cmd, MqttErrorCode.INVALID_REQUEST,
                        f"未知作业指令: {cmd}")


register_action_handler("grind_job", _grind_job_handler)


# ---------- 内置 handler：slam 建图（真正发 ROS2 Action Goal 0x13xx）----------
def _slam_handler(payload):
    """建图 handler —— 真正发 Action Goal。

    对齐 sb action_slam：start_mapping(0x1301) / save_map(0x1302) / stop_mapping(0x1303)。
    若未注入 robot_actions（set_action_backend），退回占位回执。
    """
    action = "slam"
    cmd = str(payload.get("cmd", "")).strip().lower()

    if _actions is None:
        return _placeholder(payload)

    if cmd == "start_mapping":
        res = _actions.send_slam_command("start_mapping")
    elif cmd == "save_map":
        res = _actions.send_slam_command(
            "save_map",
            map_name=payload.get("name", ""),
            map_path=payload.get("map_path", ""))
    elif cmd == "stop_mapping":
        save = bool(payload.get("save", False))
        if save:
            res = _actions.send_slam_command("save_map",
                                             map_name=payload.get("name", ""))
        else:
            res = _actions.send_slam_command("stop_mapping")
    else:
        # list_maps / delete_map / rename_map / export_map 等台账操作，暂占位
        return _placeholder(payload)

    if res.get("status") == "success":
        out = action_ok(action, cmd, {"state": "mapping" if cmd == "start_mapping" else "idle"})
        if res.get("message"):
            out["message"] = res["message"]
        return out
    return action_error(action, cmd, MqttErrorCode.UNAVAILABLE,
                        res.get("message", "建图指令下发失败"))


register_action_handler("slam", _slam_handler)


# ---------- 内置 handler：grind_region 区域作业（真正发 Action Goal 0x15xx）----------
def _grind_region_handler(payload):
    """区域作业 handler —— 真正发 Action Goal。

    对齐 sb action_region：0x1501~0x1509。协议 §3.2 的 grind_region.publish/clear
    对应 region_publish(0x1501) / region_clear(0x1506)。
    """
    action = "grind_region"
    cmd = str(payload.get("cmd", "")).strip().lower()

    if _actions is None:
        return _placeholder(payload)

    # 协议 §3.2 的 cmd -> sb region cmd 映射
    cmd_map = {
        "publish": "region_publish",   # 框选区域 points
        "clear":   "region_clear",     # 清除作业区域
    }
    region_cmd = cmd_map.get(cmd, cmd)

    if region_cmd == "region_publish":
        res = _actions.send_region_command("region_publish",
                                           points=payload.get("points", []))
    elif region_cmd == "region_clear":
        res = _actions.send_region_command("region_clear")
    else:
        return _placeholder(payload)

    if res.get("status") == "success":
        out = action_ok(action, cmd)
        if res.get("message"):
            out["message"] = res["message"]
        return out
    return action_error(action, cmd, MqttErrorCode.UNAVAILABLE,
                        res.get("message", "作业区域指令下发失败"))


register_action_handler("grind_region", _grind_region_handler)


# ---------- 注册所有 type 协议指令（协议清单 §3.1） ----------
# 真 handler 集中在 type_handlers.py（12 个全覆盖）；这里只做注册。
# 若协议清单后续新增 type 而尚未写真 handler，兜底占位，避免静默丢失回执。
for _t, _h in type_handlers.HANDLERS.items():
    register_type_handler(_t, _h)
for _t in protocol.TYPE_COMMANDS:
    if _t not in type_handlers.HANDLERS:
        register_type_handler(_t, _placeholder)


# ---------- 注册所有 action 动作指令（协议清单 §3.2） ----------
# 注意：move/stop/lift/nav/loc 走 CONTROL/ACTION 真解析，不注册到占位表；
# firmware / grind_job / slam / grind_region 有专门 handler，也不覆盖；其余 action 走占位回执。
for _a in protocol.ACTION_COMMANDS:
    if _a in CONTROL_ACTIONS or _a in ACTION_ACTIONS or \
            _a in ("firmware", "grind_job", "slam", "grind_region"):
        continue
    register_action_handler(_a, _placeholder)


__all__ = [
    "parse_command",
    "format_command",
    "classify",
    "dispatch",
    "register_action_handler",
    "register_type_handler",
    "type_handlers",
    "MqttErrorCode",
    "CONTROL_ACTIONS",
    "ACTION_ACTIONS",
    "LIFT_COMMANDS",
    "ACTION_SPEC",
    "handle_control_command",
    "handle_action_command",
    "action_error",
    "action_ok",
    "set_twist_publisher",
    "set_robot_state",
    "set_map_checker",
    "set_action_backend",
    "set_topic_publisher",
]
