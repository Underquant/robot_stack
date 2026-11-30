"""配置项 + 机型业务参数 → HTTP 全量快照上报（协议 10 § 参数上报）

**变更即报、全量快照、不分片**：任何一个来源（平台下发 / 本地 App 保存）改了 `config`
或 `params` 里的值，就把**整份**参数快照报一次；平台按幂等键 `(device_no)` 整体覆盖，
故设备侧**只留最新一份**（断线期间多次改参不逐条排队）。

本模块三件事：

1. `snapshot()`：组装报文体（公共信封 + `config` 块 + `params` 块），值一律**现读**；
2. `upload_loop()`：后台轮询 —— 把当前快照与**上次成功上报**的快照逐键比对，
   有差异即置「待上报」标记（`changed` = 差异键名），再串行上报；成功才清标记、推进基线；
3. 失败按退避重试、`401` 先重签、`4xx` 连续超限丢弃本次快照（协议 10 § 设备按响应决定推进还是重发）。

「待上报」标记与基线一起落盘 `data/config_report_state.json`，进程重启不丢；快照 24h 未报成功即丢弃。
轮询而非逐点埋钩子，是为了把「值变了没有」这件事只判一次（口径见 `_params_block`），
不必在每个写入口各写一遍、也不会漏掉未来新增的来源。

端点只配 `platform_http_host`（路径 `/api/RosDeviceConfig/report` 由协议固定）；
令牌与日志 / 任务上报**同一份**（platform_sign），签到由 log_upload.sign_loop 负责。
"""

import os
import time

from app.services.platform_http import endpoint, http_ready, post_json
from app.services.platform_sign import current_token, sign_token
from sbkit.common.resilience.async_worker import retry_upload_loop
from sbkit.common.resilience.backoff import ExponentialBackoff
from sbkit.common.io.json_io import read_json
from app.utils.platform_context import current_robot_name
from sbkit.common.io.upload import (
    UploadAttemptState,
    is_accepted_response,
    is_permanent_client_error,
    response_message,
)
from sbkit import get_config_int, log, fmt_datetime
from sbkit.ros import config as ros_config
from sbkit.ros import robot_state
from sbkit.ros.config import DATA_DIR, DEVICE_NO
from sbRosMqtt.src.atomic_json import atomic_write_json

# 上报端点路径（由协议固定，接在 platform_http_host 之后）
_CONFIG_REPORT_PATH = "/api/RosDeviceConfig/report"

# 「上次成功上报的快照 + 待上报标记」落盘处
_STATE_FILE = os.path.join(DATA_DIR, "config_report_state.json")

# 快照有效期：产生后 24h 仍未上报成功即丢弃（协议 10 § 离线队列）
_TTL_S = 24 * 3600

# 本批被 4xx 拒的次数（换一条快照即清零）及唯一一次 401 重签机会
_attempt = UploadAttemptState()

# 本次变化的来源提示（`platform` / `local`）—— 由 MQTT 链路在下发指令时置位，见 mark_source
_source_hint = {"value": ""}


# ══════════════════════════════════════════════════════════════
#  快照组装（协议 10 § 请求）
# ══════════════════════════════════════════════════════════════

def _config_block() -> dict:
    """通用配置项全量 —— **恒带全部 5 键**（协议 10 § 配置块 config）

    即 `configRead` / `dataRead` 的 `data.robot_config`（同一个读出口，见 p05_runtime_config.snapshot）。
    """
    from sbRosMqtt.src import p05_runtime_config
    return p05_runtime_config.snapshot()


def _typed_param(field_type: str, value) -> tuple:
    """参数页字段 → 协议 `(type, value)`（协议 10 § 参数块 params 的 `type` 枚举）

    `number` 一律给 `double`（参数页把数值型存档按精度取整为 float，类型不随存档抖动）；
    `boolean` → `bool`；`string` → `string`；`selection` 的取值随机型与存档而变
    （int / float / str 都有：`disc_count`=2、`publish_freq`=10.0、`log_level`="INFO"），按**值**判型。
    `type` 恒与 `value` 一致。
    """
    if field_type == "number":
        return "double", float(value or 0)
    if field_type == "boolean":
        return "bool", bool(value)
    if field_type == "string":
        return "string", "" if value is None else str(value)
    if isinstance(value, bool):
        return "bool", value
    if isinstance(value, int):
        return "int", value
    if isinstance(value, float):
        return "double", value
    if isinstance(value, (list, tuple)):
        return "array", list(value)
    return "string", "" if value is None else str(value)


def _with_sort(items: list) -> list:
    """给条目补组内位次 `sort`（自 0 起 = `list` 内的展示顺序，协议 10 § 参数块 params）"""
    for i, item in enumerate(items):
        item["sort"] = i
    return items


def _param_page_groups() -> list:
    """研磨参数页设置项全量（分区 → 分组 → 字段），分组数组形态

    分组键沿用参数页的分组键（`grinder_1_2_1` …）：已被 App 的 `_fieldMeta`、
    参数页存档（t_sys_param 表，老版本为 `{DATA_DIR}/grinder_params.json`）、
    `robot_param_apply.NODE_GROUPS` 引用，**不得改名**；
    组名取参数页分组中文名（如「建图和定位设置」）。值一律**现读**参数页存档
    （DB 镜像值 + 默认值合并，见 app/services/grinder_params.py），**只读展示字段**
    （`lidar_type` / `lidar_topic` 等现算值）同在参数页上可见，故一并上报。

    条目除 `key` / `type` / `value` 外还带**参数元信息**（协议 10 § 参数块 params）：
    `name` = 字段模板的显示名（中文，`label`）；`note` = 字段模板的说明（`note`，
    模板未写说明的字段——多数如此——整个省略）；`unit` = 字段模板的单位（`unit`，
    布尔 / 字符串 / 选择字段及未定义单位的字段省略）；
    `sort` = 字段在本组模板里的位次；
    `default_value` = 字段模板默认值（**只读展示 / 派生字段无默认值口径，省略**）；
    `lower_bound` / `upper_bound` = 字段模板的 `min` / `max`（无数值量程的字段省略）。
    元信息取自字段模板 `get_group_def`，值仍取自存档，两者按 `key` 对齐。
    """
    from app.services import grinder_params

    groups = []
    for group_key, fields in grinder_params.load_params().items():
        gdef = grinder_params.get_group_def(group_key) or {}
        metas = {f["key"]: (i, f) for i, f in enumerate(gdef.get("fields") or [])}
        items = []
        for key, value in fields.items():
            index, fdef = metas.get(key, (None, {}))
            ftype = fdef.get("type", "")
            ptype, pvalue = _typed_param(ftype, value)
            item = {"key": key, "type": ptype, "value": pvalue}
            if fdef.get("label"):
                item["name"] = fdef["label"]
            if fdef.get("note"):
                item["note"] = fdef["note"]
            if fdef.get("unit"):
                item["unit"] = fdef["unit"]
            if index is not None:
                item["sort"] = index
            if fdef and not fdef.get("derived"):
                item["default_value"] = _typed_param(ftype, fdef.get("default"))[1]
            if fdef.get("min") is not None:
                item["lower_bound"] = float(fdef["min"])
            if fdef.get("max") is not None:
                item["upper_bound"] = float(fdef["max"])
            items.append(item)
        groups.append({
            "group": group_key,
            "group_name": gdef.get("label") or group_key,
            "list": items,
        })
    return groups


def _params_block() -> list:
    """机型业务参数全量（协议 10 § 参数块 params）—— 「参数分组 + 参数列表」两段式

    全机型统一为**分组数组**：每项一个分组（`group` 分组键 + `group_name` 分组显示名），
    组内 `list` 是参数列表，条目为 `key` / `type` / `value` + 元信息
    （`name` / `note` / `unit` / `sort` / `default_value` / `lower_bound` / `upper_bound`，见 `_param_page_groups`）。

    研磨机型 = **参数页设置项全量**（19 组，见 `_param_page_groups`）
    **加**作业侧两组设定值（不在参数页内，由作业页 / 滑杆经 MQTT 设定）：

    - `grind_path` 路径方案与作业参数：`variant` / `edge_sweep` / `working_width` / `robot_width`
      （由 `set_variant` / `set_params` 写）；
    - `grind_vfd` 磨盘变频器：`speed_rpm` / `freq_hz`
      （由 `set_speed` / `set_freq` 写，取的是**设定值** `vfd_target_speed` / `vfd_target_freq`
      而非运行值 —— 协议 21 § grind_vfd 的 set_speed / set_freq 改的就是设定值，变频器按它转）。

    作业侧两组不在参数页、无镜像行，故条目带 `name`（对齐 App 作业页文案，如「工作宽度」
    「车体宽度」「研磨电机转速」）与 `sort`（组内位次），不带 `note` / `unit` / `default_value` / 量程。

    无业务参数的机型给**空数组** `[]`（不用 `null`）。
    """
    if ros_config.PARAMS_PREFIX != "grinder":
        return []
    groups = _param_page_groups()
    groups.append({
        "group": "grind_path",
        "group_name": "路径方案与作业参数",
        "list": _with_sort([
            {"key": "variant", "name": "路径方案", "type": "int",
             "value": int(robot_state.path_variant or 0)},
            {"key": "edge_sweep", "name": "贴边补扫", "type": "bool",
             "value": bool(robot_state.edge_sweep)},
            {"key": "working_width", "name": "工作宽度", "type": "double",
             "value": round(float(robot_state.working_width or 0.0), 3)},
            {"key": "robot_width", "name": "车体宽度", "type": "double",
             "value": round(float(robot_state.robot_width or 0.0), 3)},
        ]),
    })
    groups.append({
        "group": "grind_vfd",
        "group_name": "磨盘变频器",
        "list": _with_sort([
            {"key": "speed_rpm", "name": "研磨电机转速", "type": "double",
             "value": float(robot_state.vfd_target_speed or 0.0)},
            {"key": "freq_hz", "name": "频率设定", "type": "double",
             "value": float(robot_state.vfd_target_freq or 0.0)},
        ]),
    })
    return groups


def snapshot(source: str = "", changed: list = None) -> tuple:
    """→ `(报文体, 扁平比对字典)`

    `params` 是**分组数组**（协议 10 § 参数块 params）；扁平字典只用于与上次成功上报的
    快照**逐键比对** —— 取每个参数条目的 `key`（研磨机型即 `variant` / `speed_rpm` 等键名），
    config 块与 params 块的键名互不重叠（研磨机型如此），故不带前缀；
    `changed` 也就直接是这些键名（协议 10 § 公共信封）。
    """
    config = _config_block()
    params = _params_block()
    body = {
        "device_id": DEVICE_NO,
        "device_no": DEVICE_NO,
        "robot_name": current_robot_name(),
        "robot_type": ros_config.ROBOT_TYPE,
        "sent_at": fmt_datetime(),
        "source": str(source or "local"),
        "changed": list(changed or []),
        "config": config,
        "params": params,
    }
    flat = dict(config)
    for group in params:
        for item in group.get("list") or []:
            flat[item["key"]] = item.get("value")
    return body, flat


def mark_source(source: str) -> None:
    """记下本次变化的来源，供下一轮检测消费（**只由 MQTT 链路调用**）

    协议 10 的 `source` 枚举是 `platform`（平台下发）/ `local`（本地 App 或设备侧配置界面保存）
    / `startup`（开机对齐，本机未接入）。本机把「平台经 MQTT 下发指令改的参数」
    （configWrite、grind_path、grind_vfd）都算 `platform`；没被置过位的按 `local` 算 ——
    所以 REST 路由（本机界面保存）**不需要**调本函数。
    """
    _source_hint["value"] = str(source or "")


# ══════════════════════════════════════════════════════════════
#  状态落盘（基线快照 + 待上报标记）
# ══════════════════════════════════════════════════════════════

def _save_state(state: dict) -> None:
    """落盘（原子写）；失败只记本地日志 —— 本次快照会在下一轮重新检出"""
    try:
        atomic_write_json(_STATE_FILE, state, indent=2)
    except OSError as e:
        log("config_report", "WARN", f"参数上报状态落盘失败: {e}")


def _init_baseline() -> tuple:
    """首次运行（无状态文件）：把当前值当基线，**不补报一次**

    协议 10 § 参数上报的 `startup`（开机对齐补报）本机未接入，故开机不主动报；
    平台要现值可随时 configRead。返回 (state, flat)。

    当前值已直接当基线（等于「已上报」），故**顺手清掉来源提示** —— 否则启动期一次
    MQTT 改参留下的 `platform` 提示会赖到之后某次本地改参头上，被误标成平台下发。
    """
    _, flat = snapshot("", [])
    _source_hint["value"] = ""
    _save_state({"reported": flat, "pending": None})
    return {"reported": flat, "pending": None}, flat


# ══════════════════════════════════════════════════════════════
#  一轮检测 + 上报（协议 10 § 设备按响应决定推进还是重发）
# ══════════════════════════════════════════════════════════════

def _post_report(body: dict, token: str, connect_s: float, read_s: float):
    """POST 一份快照 → (HTTP 状态码, 响应 JSON 或 None)；连接 / 超时等异常抛 OSError"""
    return post_json(
        endpoint(_CONFIG_REPORT_PATH), body,
        headers={"Authorization": f"Bearer {token}", "X-Device-No": DEVICE_NO},
        connect_s=connect_s, read_s=read_s,
    )


def _send_once() -> str:
    """一轮：检出变化 → 置「待上报」→ 发一次

    返回 `sent`（已确认并推进基线）/ `empty`（无变化 / 期间又改回原值）/
    `no_token`（未签到，标记留着等补报）/ `retry` / `drop`（丢弃本次快照）。
    """
    data = read_json(_STATE_FILE, None)
    if not isinstance(data, dict):
        _init_baseline()
        return "empty"

    reported = data.get("reported") if isinstance(data.get("reported"), dict) else {}
    pending = data.get("pending") if isinstance(data.get("pending"), dict) else None

    _, flat = snapshot("", [])
    changed = [key for key in flat if flat.get(key) != reported.get(key)]

    if pending is not None:
        if time.time() - float(pending.get("since") or 0) > _TTL_S:
            # 超期未上报成功（协议 10 § 离线队列：24h）：丢弃本次快照，把当前值当新基线
            log("config_report", "WARN", "参数快照超期(>24h)未上报成功，已丢弃")
            data.update(reported=flat, pending=None)
            _save_state(data)
            return "drop"
        if not changed:
            # 期间又改回原值：平台侧与设备已一致，标记作废
            data["pending"] = None
            _save_state(data)
            return "empty"
        source = str(pending.get("source") or "local")
    else:
        if not changed:
            return "empty"
        source = _source_hint["value"] or "local"
        _source_hint["value"] = ""
        pending = {"source": source, "since": time.time()}
        data["pending"] = pending
        _save_state(data)
        log("config_report", "PENDING", f"参数变更待上报: {changed}（来源 {source}）")

    # **签到成功之前不存在上报**：未拿到令牌时一条都不发，标记留在盘上等 sign 成功
    token = current_token()
    if not token:
        return "no_token"

    # 真的发的时候按**当前值**现取（不是检出那一刻的）：全量快照发最新的最省事，
    # 也天然实现了协议 10「同一设备的快照只留最新」
    body, flat = snapshot(source, changed)

    key = pending.get("since")
    _attempt.begin(key)

    connect_s = max(1, get_config_int("config_upload_timeout_connect_s", 5))
    read_s = max(1, get_config_int("config_upload_timeout_read_s", 15))
    try:
        status, resp = _post_report(body, token, connect_s, read_s)
    except OSError as e:
        # 网络异常 / 超时：可自愈，不清标记，按退避重发
        log("config_report", "WARN", f"参数上报失败（网络异常）: {e}")
        return "retry"

    # 401 = 令牌已被后续签到轮换掉：先重新签到换一次再重发本次，**不计入** 4xx 次数；
    # 同一份快照只换一次 —— 换过仍 401 说明不是令牌过期，落回下面的 4xx 处置
    if status == 401 and _attempt.claim_resign():
        if sign_token(force=True):
            log("config_report", "WARN", "上报令牌已失效，已重新签到换发，本次快照重发")
            return "retry"

    if status == 200:
        if not is_accepted_response(status, resp):
            reason = response_message(resp, "响应非 JSON")
            log("config_report", "WARN", f"平台拒绝本次参数快照: {reason}")
            return "retry"
        data.update(reported=flat, pending=None)
        _save_state(data)
        log("config_report", "SENT", f"已上报参数快照（changed={changed}）")
        return "sent"

    if is_permanent_client_error(status):
        max_retry = max(1, get_config_int("config_upload_max_retry", 10))
        failures, exhausted = _attempt.record_rejection(max_retry)
        if exhausted:
            # 不可自愈的拒绝（路径错 / 凭据失效 / body 超限）：丢弃本次快照，下次变更再报
            reason = response_message(resp)
            log("config_report", "ERROR",
                f"参数上报连续 {max_retry} 次被拒(HTTP {status} {reason})，丢弃本次快照")
            data.update(reported=flat, pending=None)
            _save_state(data)
            return "drop"
        log("config_report", "WARN", f"参数上报被拒(HTTP {status})，第 {failures} 次重试")
        return "retry"

    # 429 / 5xx / 其余非 200：平台侧限流或故障，可自愈，无限重试
    log("config_report", "WARN", f"参数上报未受理(HTTP {status})，稍后重试")
    return "retry"


# ══════════════════════════════════════════════════════════════
#  后台任务
# ══════════════════════════════════════════════════════════════

async def upload_loop():
    """参数上报后台任务（协议 10 § 参数上报）

    轮询检测变化并串行上报（单条在途）；未签到成功时只检出变化、不发，等令牌就位后补报。
    """
    if not http_ready():
        return

    interval = max(1, get_config_int("config_upload_interval", 5))
    backoff_init = max(1, get_config_int("config_upload_backoff_initial_s", 5))
    backoff_max = max(backoff_init, get_config_int("config_upload_backoff_max_s", 300))

    log("config_report", "UPLOAD", f"参数上报已启动: {endpoint(_CONFIG_REPORT_PATH)}（检测间隔 {interval}s）")
    await retry_upload_loop(
        execute=_send_once,
        interval_seconds=interval,
        backoff=ExponentialBackoff(backoff_init, backoff_max),
        on_error=lambda exc: log(
            "config_report", "ERROR", f"参数上报任务异常: {exc}"
        ),
    )


__all__ = ["snapshot", "mark_source", "upload_loop"]
