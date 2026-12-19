"""协议 05 的 12 个 type 指令真处理器（补齐 dispatcher 的占位符）。

对齐 sb 项目的 p04_map_ledger / p05_runtime_config / p08_alert_handler /
p13_debug_handler / p21_task_result 等专用处理器，回执统一用 sb 口径：
    {"type": <type>, "success": bool, "data": {...}}

设计原则：
  - 本模块只负责解析 + 回执 + 调注入的后端，不反向依赖 dispatcher（避免循环导入）；
  - 业务后端（告警 / 视频 / 参数 / 任务）通过 set_* 注入，未注入时返回「已受理但未接后端」
    而不是伪造成功，避免平台误判现场已生效；
  - configRead/configWrite/dataRead 这三个配置类指令共用 runtime_config 单一读出口，
    保证「平台写入」和「业务读取」看到的是同一份状态。
"""
from . import protocol
from . import runtime_config
from . import log_reader

# ============================================================
# 回执工具
# ============================================================
def _ok(type_name: str, **data):
    return {"type": type_name, "success": True, "data": data}


def _fail(type_name: str, message: str, code: int = 400):
    return {"type": type_name, "success": False, "code": code,
            "data": {"message": message}}


def _data(payload: dict) -> dict:
    """取 payload.data；非 dict 时按空字典处理（兼容平台不套 data 的形态）。"""
    d = payload.get("data")
    return d if isinstance(d, dict) else {}


def _payload_values(payload: dict) -> dict:
    """configWrite/paramWrite 的键值来源：优先 data，其次 payload 顶层除 type 外的键。"""
    d = _data(payload)
    if d:
        return d
    return {k: v for k, v in payload.items() if k != "type"}


# ============================================================
# 可注入后端（默认空，纯解析仍可测试）
# ============================================================
_config_writer = None          # fn(dict) -> None：configWrite 写回 config.yaml
_status_provider = None        # fn() -> dict：实时状态快照
_alarm_clearer = None          # fn(params) -> dict：清告警
_video_controller = None       # fn(enable: bool, params: dict) -> dict
_param_getter = None           # fn(keys: list) -> dict
_param_applier = None          # fn(values: dict) -> dict(applied, skipped, invalid)
_task_provider = None          # fn(params: dict) -> dict/list


def set_config_writer(fn):
    """注入 configWrite 的落盘回调 fn(values: dict)；未注入只更新内存态。"""
    global _config_writer
    _config_writer = fn


def set_status_provider(fn):
    """注入实时状态快照 provider fn() -> dict（dataRead 用）。"""
    global _status_provider
    _status_provider = fn


def set_alarm_clearer(fn):
    """注入清告警后端 fn(params) -> dict。"""
    global _alarm_clearer
    _alarm_clearer = fn


def set_video_controller(fn):
    """注入视频推流开关 fn(enable: bool, params: dict) -> dict。"""
    global _video_controller
    _video_controller = fn


def set_param_provider(getter, applier):
    """注入机型业务参数读写：getter(keys) -> dict / applier(values) -> dict。"""
    global _param_getter, _param_applier
    _param_getter, _param_applier = getter, applier


def set_task_provider(fn):
    """注入任务查询后端 fn(params) -> dict/list。"""
    global _task_provider
    _task_provider = fn


# ============================================================
# 配置类：configRead / configWrite / dataRead / dataUpdate
# ============================================================

# 改动后需要整机重启才生效的键（回执里回 restart_required=true）
_RESTART_KEYS = {"device_no", "robot_type", "lidar_type", "map_name"}


def config_read(payload: dict) -> dict:
    """configRead：读运行时配置（平台核对下发是否生效）。

    data.keys 可选，指定时只回这些键；不指定回全量快照。
    """
    t = "configRead"
    keys = _data(payload).get("keys")
    snap = runtime_config.snapshot()
    if isinstance(keys, list) and keys:
        wanted = {str(k): snap.get(str(k)) for k in keys}
    else:
        wanted = snap
    return _ok(t, robot_config=wanted, device_no=protocol.DEVICE_NO,
               keys=list(wanted.keys()))


def config_write(payload: dict) -> dict:
    """configWrite：写运行时配置 + 可选写回 config.yaml + 热生效提示。

    对齐 sb 协议 05：device_no / robot_type 这类键改动后回 restart_required=true，
    进程不主动打断，由平台或运维择机重启。
    """
    t = "configWrite"
    values = _payload_values(payload)
    if not values:
        return _fail(t, "configWrite 缺少配置键值", 400)

    # delete 语义：平台可下发 {"delete": ["key1", ...]}
    deleted = []
    deletes = _data(payload).get("delete")
    if isinstance(deletes, list) and deletes:
        deleted = runtime_config.delete([str(k) for k in deletes])

    updated = runtime_config.update(values)
    if _config_writer is not None:
        try:
            _config_writer(dict(values))
        except Exception as e:  # noqa: BLE001
            return _fail(t, f"配置写回文件失败: {e}", 500)

    restart = sorted(k for k in values if k in _RESTART_KEYS)
    out = _ok(t, updated=updated, deleted=deleted,
              restart_required=bool(restart),
              restart_keys=restart,
              robot_config=runtime_config.snapshot())
    if "device_no" in values:
        out["data"]["device_no"] = values["device_no"]
    return out


def data_read(payload: dict) -> dict:
    """dataRead：读实时数据快照（配置 + 状态 + 设备号）。"""
    t = "dataRead"
    d = _data(payload)
    keys = d.get("keys") if isinstance(d.get("keys"), list) else None

    status = {}
    if _status_provider is not None:
        try:
            status = _status_provider() or {}
        except Exception as e:  # noqa: BLE001
            return _fail(t, f"状态快照读取失败: {e}", 500)
    else:
        # 未注入时尝试读 lkmqtt 自带的 robot_state（未装 ROS 时返回空结构）
        try:
            from . import robot_state as _rs
            status = _rs.robot_state.snapshot()
        except Exception:
            status = {}

    snap = runtime_config.snapshot()
    data = {
        "device_no": protocol.DEVICE_NO,
        "robot_config": snap,
        "robot_state": status,
    }
    if keys:
        data = {k: data.get(k) for k in keys}
    return _ok(t, **data)


def data_update(payload: dict) -> dict:
    """dataUpdate：下发实时参数（与 configWrite 共用 runtime_config 单一读出口）。"""
    t = "dataUpdate"
    values = _payload_values(payload)
    if not values:
        return _fail(t, "dataUpdate 缺少参数键值", 400)
    updated = runtime_config.update(values)
    return _ok(t, updated=updated, keys=list(values.keys()),
               robot_config=runtime_config.snapshot())


# ============================================================
# 告警 / 订阅列表 / 视频
# ============================================================
def alarm_clear(payload: dict) -> dict:
    """alarmClear：清告警。未注入告警后端时明确返回「已受理未接后端」。"""
    t = "alarmClear"
    params = _data(payload)
    if _alarm_clearer is None:
        return _ok(t, cleared=0, applied=False,
                   note="未注入告警后端，仅受理未执行")
    try:
        result = _alarm_clearer(params)
    except Exception as e:  # noqa: BLE001
        return _fail(t, f"清告警失败: {e}", 500)
    if isinstance(result, dict):
        return _ok(t, **result)
    return _ok(t, cleared=bool(result))


def subscribe_list(payload: dict) -> dict:
    """subscribeList：回当前订阅入口 + 上行推送类型清单。"""
    return _ok("subscribeList",
               subscribe=list(protocol.SUBSCRIBE_FILTERS),
               push_types=[{"type": k, "desc": v}
                           for k, v in protocol.UPLINK_TYPES.items()],
               device_no=protocol.DEVICE_NO)


def video_start(payload: dict) -> dict:
    """videoStart：启动视频推流。"""
    t = "videoStart"
    if _video_controller is None:
        return _ok(t, streaming=False, applied=False,
                   note="未注入视频推流后端，仅受理未执行")
    try:
        result = _video_controller(True, _data(payload))
    except Exception as e:  # noqa: BLE001
        return _fail(t, f"启动视频推流失败: {e}", 500)
    return _ok(t, **(result if isinstance(result, dict) else {"streaming": bool(result)}))


def video_stop(payload: dict) -> dict:
    """videoStop：停止视频推流。"""
    t = "videoStop"
    if _video_controller is None:
        return _ok(t, streaming=False, applied=False,
                   note="未注入视频推流后端，仅受理未执行")
    try:
        result = _video_controller(False, _data(payload))
    except Exception as e:  # noqa: BLE001
        return _fail(t, f"停止视频推流失败: {e}", 500)
    return _ok(t, **(result if isinstance(result, dict) else {"streaming": bool(result)}))


# ============================================================
# 机型业务参数：paramGet / paramWrite
# ============================================================
def param_get(payload: dict) -> dict:
    """paramGet：读机型业务参数，返回扁平 key → value（对齐 sb 协议 05）。"""
    t = "paramGet"
    keys = _data(payload).get("keys")
    keys = [str(k) for k in keys] if isinstance(keys, list) else None
    if _param_getter is not None:
        try:
            result = _param_getter(keys)
        except Exception as e:  # noqa: BLE001
            return _fail(t, f"参数读取失败: {e}", 500)
        return _ok(t, **(result if isinstance(result, dict) else {"params": result}))
    # 未注入业务参数表时，退回 runtime_config（与 configRead 同源）
    snap = runtime_config.snapshot()
    if keys:
        return _ok(t, **{k: snap[k] for k in keys if k in snap})
    return _ok(t, **snap)


def param_write(payload: dict) -> dict:
    """paramWrite：按 key → value 写机型业务参数（对齐 sb 协议 05）。

    未注入业务参数表时退回 runtime_config；类型不匹配等校验交由注入的
    applier 完成，本模块不臆造业务规则。
    """
    t = "paramWrite"
    values = _payload_values(payload)
    if not values:
        return _fail(t, "paramWrite 缺少参数键值", 400)
    if _param_applier is not None:
        try:
            result = _param_applier(values)
        except Exception as e:  # noqa: BLE001
            return _fail(t, f"参数写入失败: {e}", 500)
        if isinstance(result, dict):
            return _ok(t, **result)
        return _ok(t, applied=list(values.keys()))
    runtime_config.update(values)
    return _ok(t, applied=list(values.keys()), skipped=[],
               note="未注入机型参数表，已写入 runtime_config")


# ============================================================
# 日志 / 任务
# ============================================================
def log_get(payload: dict) -> dict:
    """logGet：读本地日志（复用 lkmqtt.log_reader，与 HTTP 上报同一份数据）。"""
    t = "logGet"
    d = _data(payload)
    path = d.get("path")
    lines = d.get("lines")
    try:
        lines = max(1, min(int(lines), 2000)) if lines is not None else 200
    except (TypeError, ValueError):
        return _fail(t, "lines 必须是整数", 400)

    if path:
        content = log_reader.read_log_tail(str(path), max_lines=lines)
        if not content:
            return _fail(t, f"日志文件不存在或为空: {path}", 404)
        return _ok(t, path=str(path), lines=content, count=len(content))

    files = log_reader.list_log_files()
    return _ok(t, files=files, count=len(files))


def task_get(payload: dict) -> dict:
    """taskGet：查询作业任务（后端已改走 HTTP，未注入时返回空列表）。"""
    t = "taskGet"
    params = _data(payload)
    if _task_provider is None:
        return _ok(t, tasks=[], total=0, applied=False,
                   note="任务查询走 HTTP，未注入 MQTT 后端")
    try:
        result = _task_provider(params)
    except Exception as e:  # noqa: BLE001
        return _fail(t, f"任务查询失败: {e}", 500)
    if isinstance(result, list):
        return _ok(t, tasks=result, total=len(result))
    if isinstance(result, dict):
        return _ok(t, **result)
    return _ok(t, tasks=[], total=0)


# ============================================================
# 注册到 dispatcher
# ============================================================
HANDLERS = {
    "configRead": config_read,
    "configWrite": config_write,
    "dataRead": data_read,
    "dataUpdate": data_update,
    "alarmClear": alarm_clear,
    "subscribeList": subscribe_list,
    "videoStart": video_start,
    "videoStop": video_stop,
    "paramGet": param_get,
    "paramWrite": param_write,
    "logGet": log_get,
    "taskGet": task_get,
}


def install(dispatcher_module) -> int:
    """把全部 type handler 注册进 dispatcher，覆盖原来的 _placeholder。

    返回注册数量。由 dispatcher 在模块底部调用，避免循环导入。
    """
    for type_name, handler in HANDLERS.items():
        dispatcher_module.register_type_handler(type_name, handler)
    return len(HANDLERS)


__all__ = [
    "HANDLERS", "install",
    "set_config_writer", "set_status_provider", "set_alarm_clearer",
    "set_video_controller", "set_param_provider", "set_task_provider",
]
