"""机型业务参数下发 —— 参数页保存（HTTP PUT）与平台 `paramWrite`（MQTT）共用的那一份编排。

同一件事两个入口，逻辑只此一处：

* 参数页 `PUT /api/v1/config/params/{group_key}`（app/routes/sweep_params.py）—— 按**分组**整组保存；
* 平台 `paramWrite`（sbRosMqtt/src/p05_param_handler.py）—— 按 **key → value** 下发（协议 05 § paramWrite）。

两者落到车机的方式相同：**写参数页存档（t_sys_param 表）→ 该分区若需下发则渲染成车机
ROS 参数文件 / 雷达配置并重启对应节点**（保存即生效），见 grinder_params / robot_param_apply /
lidar_apply 各模块说明。故把「哪些分组要下发、下发前拦什么、怎么下发」收敛到本模块，
两个入口各自只负责自己的报文形态（整组 vs 逐键）。

本模块**不含**任何 HTTP / MQTT 依赖：`guard_apply` 用 `AppError` 表达拒绝（HTTP 侧直接抛给
全局异常处理器；MQTT 侧由 `write_by_key` 折算成协议业务码），其余函数返回结构化结果。
"""

import re

from app.services import grinder_params as gp
from app.services import lidar_apply, robot_param_apply
from app.utils import AppError
from sbkit import log
from sbkit.ros import robot_state
from sbkit.ros.config import SIMULATION_MODE

# 串口设备路径（/dev/ttyS3、/dev/ttyUSB0、/dev/ttyACM0 等）
_SERIAL_DEV_RE = re.compile(r"^/dev/[A-Za-z0-9._/-]+$")

# 下发会重启节点的分组，这些模式下等于中途打断任务，保存前拦掉（不重启节点的分组不受限）
APPLY_BUSY_MODES = {"job": "作业", "navigation": "导航", "mapping": "建图"}


def applier(group_key: str):
    """取该分组的下发实现；纯存档分组返回 None（改了只落盘、对车机无影响）"""
    if group_key in lidar_apply.LIDAR_GROUPS or group_key == lidar_apply.LIGHTNING_GROUP:
        return lidar_apply.apply_group
    if group_key in robot_param_apply.NODE_GROUPS:
        return robot_param_apply.apply_group
    if group_key == robot_param_apply.SIMPLE_MAPPER_GROUP:
        return robot_param_apply.apply_simple_mapper
    if group_key == robot_param_apply.FAST_LIO_GROUP:
        return robot_param_apply.apply_fast_lio
    if group_key == robot_param_apply.ODOM_FILTER_GROUP:
        return robot_param_apply.apply_odom_filter
    return None


# 会**重启节点**的分组（下发等于中断任务，见 guard_apply）。
# 建图投影高度（grinder_1_4_3）只落盘、不重启节点（simple_mapper 会话式，起建图才读），
# 故不在其列 —— 保存它不受作业/导航/建图状态限制。
# 3D 建图参数（grinder_1_4_6）同理：只按行替换 fast_lio.yaml、不重启节点（FAST-LIO 会话式，
# 起建图现读），同样不在其列。
# lightning 建图定位参数（grinder_1_5_3）同理：只写 lightning.yaml、不重启节点
# （建图下次开始生效，定位由 0x1405 重定位拉起/重启主控时重读），同样不在其列。
RESTART_GROUPS = frozenset(lidar_apply.LIDAR_GROUPS) | frozenset(robot_param_apply.NODE_GROUPS) | {robot_param_apply.ODOM_FILTER_GROUP}

# 需要下发的全部分组（恢复默认"全部"时逐个下发）
APPLY_GROUPS = (tuple(lidar_apply.LIDAR_GROUPS) + (lidar_apply.LIGHTNING_GROUP,)
                + tuple(robot_param_apply.NODE_GROUPS)
                + (robot_param_apply.SIMPLE_MAPPER_GROUP,
                   robot_param_apply.FAST_LIO_GROUP,
                   robot_param_apply.ODOM_FILTER_GROUP))


def guard_apply(group_keys) -> None:
    """运行态门禁 —— 作业 / 导航 / 建图中拒绝会重启节点的下发（拒绝以 `AppError` 抛出）

    HTTP 侧直接把 `AppError` 交给全局异常处理器；MQTT 侧由 `write_by_key` 折算成协议业务码
    4003（协议 05 § paramWrite 的门禁）。
    """
    if SIMULATION_MODE:
        return
    if not any(gk in RESTART_GROUPS for gk in group_keys):
        return
    mode = robot_state.robot_mode_str
    if mode in APPLY_BUSY_MODES:
        raise AppError(status_code=400,
                       message=f"当前处于{APPLY_BUSY_MODES[mode]}状态，"
                               f"下发参数会重启节点并中断任务，请先停止")


def validate_apply(group_key: str, values: dict) -> str | None:
    """下发前的格式校验（雷达分区校验配置，通讯设置校验串口设备路径）

    `values` 必须是**该组合并后的全量值** —— 跨字段约束（建图投影高度上界 > 下界）需要
    两个字段同时在；只给本次改动的字段会漏判。
    """
    if group_key in lidar_apply.LIDAR_GROUPS:
        return lidar_apply.validate(values)
    if group_key == "grinder_1_3_7":
        port = str(values.get("chassis_serial_port", "") or "").strip()
        if not port:
            return "底盘串口设备不能为空"
        if not _SERIAL_DEV_RE.match(port):
            return f"底盘串口设备路径不合法: {port}（应为 /dev/... 形式）"
    if group_key == robot_param_apply.SIMPLE_MAPPER_GROUP:
        # 单字段量程由 gp.save_group 校验；这里只管跨字段约束（上界必须大于下界），
        # 取值非数值时交给 save_group 按字段类型报错。
        try:
            z_min = float(values["map_z_min"])
            z_max = float(values["map_z_max"])
        except (KeyError, TypeError, ValueError):
            return None
        if z_min >= z_max:
            return "建图投影高度上界必须大于下界"
    return None


# ──────────────────────────────────────────────────────────
#  paramWrite：按 key → value 下发（协议 05 § paramWrite）
# ──────────────────────────────────────────────────────────

def _coerce(field: dict, raw) -> tuple[bool, object]:
    """按字段模板把平台下发值转成存档口径，返回 `(是否可接受, 值)`

    协议 05 § paramWrite：类型不匹配时**尝试转换**、失败则跳过。转换只做「文本 → 原生」的
    无损方向（`"1.2"` → 1.2、`"true"` → True、选项值按文本比对回原类型），不做裁剪。
    """
    t = field["type"]
    try:
        if t == "boolean":
            if isinstance(raw, bool):
                return True, raw
            if isinstance(raw, (int, float)) and raw in (0, 1):
                return True, bool(raw)
            if isinstance(raw, str):
                s = raw.strip().lower()
                if s in ("true", "1"):
                    return True, True
                if s in ("false", "0"):
                    return True, False
            return False, None
        if t == "number":
            if isinstance(raw, bool):
                return False, None
            if isinstance(raw, (int, float)):
                return True, raw
            if isinstance(raw, str):
                return True, float(raw)
            return False, None
        if t == "selection":
            for o in field.get("options") or []:
                if o["value"] == raw:
                    return True, o["value"]
            if isinstance(raw, str):
                for o in field.get("options") or []:
                    if str(o["value"]) == raw.strip():
                        return True, o["value"]
            return False, None
        if t == "string":
            if isinstance(raw, str):
                return True, raw
            if isinstance(raw, (int, float)) and not isinstance(raw, bool):
                return True, str(raw)
            return False, None
    except (TypeError, ValueError):
        return False, None
    return False, None


def write_by_key(data: dict) -> dict:
    """协议 05 § paramWrite：按 `key → value` 写机型业务参数。

    Returns `{"changed": [...], "restart_required": bool, "error": None | {code, message}}`：
    `changed` 只列**值确实变化**且已受理的键；跳过类键（不在本机型参数集内 / 只读派生 /
    类型转换失败 / 取值不合规 / 跨字段校验不过）一律不出现（协议 05 § paramWrite）。
    门禁拒绝返回 `error.code = 4003`；`data` 形态非法返回 `error.code = None`。
    """
    if not isinstance(data, dict) or not data:
        return {"changed": [], "restart_required": False,
                "error": {"code": None, "message": "data 字段为空或格式错误"}}

    current = gp.load_params()

    # 1) 逐键解析 + 过滤：命中字段 → 可编辑 → 类型转换 → 取值合规 → 值确有变化
    pending: dict[str, dict] = {}
    for key, raw in data.items():
        hit = gp.find_field(key)
        if hit is None:
            log("params", "PARAM_WRITE_SKIP", f"不在本机型参数集内: {key}")
            continue
        gk, field = hit
        if field.get("derived") or not field.get("editable", True):
            log("params", "PARAM_WRITE_SKIP", f"只读 / 派生键: {key}")
            continue
        ok, value = _coerce(field, raw)
        if not ok:
            log("params", "PARAM_WRITE_SKIP", f"类型不匹配: {key}={raw!r}")
            continue
        err = gp._validate_value(field, value)
        if err:
            log("params", "PARAM_WRITE_SKIP", f"取值不合规: {key} ({err})")
            continue
        if current.get(gk, {}).get(key) == value:
            continue
        pending.setdefault(gk, {})[key] = value

    if not pending:
        return {"changed": [], "restart_required": False, "error": None}

    # 2) 运行态门禁（整条请求级）—— 值确有变化的键里有需重启节点的即拒绝
    try:
        guard_apply(pending.keys())
    except AppError as e:
        return {"changed": [], "restart_required": False,
                "error": {"code": 4003, "message": e.detail}}

    # 3) 逐组：合并全量 → 跨字段校验 → 存档 → 下发（保存即生效）
    changed: list[str] = []
    restart_required = False
    for gk, changes in pending.items():
        merged = {**(current.get(gk) or {}), **changes}
        fmt_err = validate_apply(gk, merged)
        if fmt_err:
            log("params", "PARAM_WRITE_SKIP", f"{gk} 跨字段校验不过: {fmt_err}")
            continue
        saved, err = gp.save_group(gk, merged)
        if err is not None:
            log("params", "PARAM_WRITE_SKIP", f"{gk} 保存失败: {err}")
            continue
        changed.extend(changes.keys())
        fn = applier(gk)
        if fn is None:
            continue
        report = fn(gk, saved)
        if not report.get("ok"):
            # 存档已落（重启后仍是新值），但本次未能即时生效 → 提示需重启
            restart_required = True
            log("params", "PARAM_WRITE_APPLY_FAIL", f"{gk}: {report.get('detail')}")

    return {"changed": changed, "restart_required": restart_required, "error": None}


# ──────────────────────────────────────────────────────────
#  paramGet：读机型业务参数（协议 05 § paramGet）
# ──────────────────────────────────────────────────────────

def read_by_key(keys=None) -> dict:
    """协议 05 § paramGet：读机型业务参数，返回**扁平 `key → value`**。

    键空间与 [参数上报] 的 `params` **完全一致**（同一份 `_params_block`）：`key` 就是
    `params[].list[].key`，同机型内跨分组不重名，故**不带 `group`**；`value` 取上报口径的
    原生值（bool / int / float / str）。`keys` 给定时只回这些键（**缺省 / 空 = 全量**），
    未命中的键**静默省略**（口径同 `paramWrite` 的跳过）。无业务参数的机型返回空字典。
    """
    # app.* 一律函数内懒导入：本模块被参数页与 MQTT 两处引用，模块级导入 config_report 会成环
    from app.services import config_report

    flat: dict = {}
    for group in config_report._params_block():
        for item in group.get("list") or []:
            key = item.get("key")
            if key is None:
                continue
            flat[key] = item.get("value")
    if keys:
        wanted = {str(k) for k in keys}
        flat = {k: v for k, v in flat.items() if k in wanted}
    return flat
