"""业务模块的公共基础设施 — 响应组装、指令分派、模块自描述元数据

所有业务模块都只依赖本文件。

本文件是叶子依赖，**不得**反向 import dispatch / service 或任何业务模块，否则会形成导入环。

新增一个业务模块只需两步（dispatch.py、service.py、文档能力清单都不用改）：
  1. 新建一个模块文件，导出 MODULE = ModuleBase(...)
  2. 在调用方（上层工程）的 registry.register(...) 里登记其 action

subscribeList 能力清单、未知指令报错文案、action 归属判定全部由元数据派生。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

from ..common import log


@dataclass
class ModuleBase:
    """业务模块的自描述元数据

    name     模块注册名（唯一键），仅用于内部标识与元数据口径
    label    中文名，用于报错文案（未知{label}指令）与能力清单（{label}专用指令）
    summary  能力清单，拼进 subscribeList 的 commands.description
    example  subscribeList 的 commands 里的示例报文
    actions  action → 处理器；**键顺序即报错文案里"支持 …"列表的顺序**
    """

    name: str
    label: str
    summary: str
    example: str
    actions: dict[str, Callable[[dict], dict]]


# ══════════════════════════════════════════════════════════════
#  响应组装
# ══════════════════════════════════════════════════════════════

def ok(action: str, cmd: str, extra: dict | None = None) -> dict:
    """成功响应（裸结果，与基本协议指令同口径）"""
    out = {"status": "ok", "action": action, "cmd": cmd}
    if extra:
        out.update(extra)
    return out


def err(action: str, cmd: str, message: str, code: int | None = None) -> dict:
    """失败响应；日志不写死来源 —— 机器人专用与各业务模块共用本函数

    `code` 为协议业务码 / 通用码（见协议 07 § 错误码）：
      400 参数非法、403 无权限、404 资源不存在、409 冲突（资源被引用不可删 / 执行中编辑档案）、
      500 内部异常、503 执行端忙 / 离线，
      4xxx 各机型业务码。

    协议 07：`action` 类指令失败**一律**带 code（含未知 action / 未知 cmd → 400），
    并回显 `action` 与 `cmd`（无法确定 `cmd` 时填 `""`）。
    """
    log("mqtt", "WARN", f"机器人指令 {action}/{cmd} 失败: {message}")
    out = {"status": "error", "action": action, "cmd": cmd}
    if code is not None:
        out["code"] = code
    out["message"] = message
    return out


# ── 下层失败文案 → 协议错误码（协议 07 § 业务码）──
# 下层的 err_result 只给 message 不给 code，这里按文案归类；命中不了按 500。
_GATE_HINTS = ("非空闲", "进行中", "充电中", "不允许", "拒绝")
_UNAVAILABLE_HINTS = ("未初始化", "不可用")


def code_for_message(message: str) -> int:
    """下层 err_result 文案 → 协议错误码（门禁 4003 / 不可用 503 / 其它 500）

    4003 是跨模块**运行态门禁**码（协议 07），503 是执行端忙 / 离线。
    """
    text = str(message or "")
    for hint in _GATE_HINTS:
        if hint in text:
            return 4003
    for hint in _UNAVAILABLE_HINTS:
        if hint in text:
            return 503
    return 500


def action_of(payload: dict) -> str:
    return str(payload.get("action", "")).strip().lower()


def cmd_of(payload: dict) -> str:
    return str(payload.get("cmd", "")).strip().lower()


# ── 列表类口径（协议 03 § 机器人指令公共口径）──
# 全部 `*/list`（含 alert/list、firmware/list、slam/list_maps）共用同一套分页语义：
# 请求侧 offset 缺省 0 / limit 缺省 100、上限 1000；响应侧 count 恒带，
# 存在下一页（offset + count < total）时才另带 total + has_more 并回显 offset / limit。
PAGE_LIMIT_DEFAULT = 100
PAGE_LIMIT_MAX = 1000


def page_args(payload: dict) -> tuple[int, int]:
    """取列表类指令的 `offset` / `limit`；取值非法抛 ValueError（调用方转 code=400）"""
    offset = payload.get("offset", 0)
    limit = payload.get("limit", PAGE_LIMIT_DEFAULT)
    if isinstance(offset, bool) or not isinstance(offset, int) or offset < 0:
        raise ValueError("offset 必须是不小于 0 的整数")
    if isinstance(limit, bool) or not isinstance(limit, int) or limit < 1:
        raise ValueError("limit 必须是不小于 1 的整数")
    if limit > PAGE_LIMIT_MAX:
        raise ValueError(f"limit 不得超过 {PAGE_LIMIT_MAX}")
    return offset, limit


def merge_actions(*modules: ModuleBase) -> dict[str, Callable[[dict], dict]]:
    """把若干模块的 actions 合并成一张扁平分派表，**同名 action 立即报错**（注册期 fail-fast）

    协议 02 § action 命名空间：一个 `action` 名只能属于一个模块，同名即冲突。
    静默覆盖的故障表现是「指令打到错误的模块且无任何日志」，故在注册期直接抛出。
    """
    merged: dict[str, Callable[[dict], dict]] = {}
    owner: dict[str, str] = {}
    for m in modules:
        for action, fn in m.actions.items():
            if action in merged:
                raise RuntimeError(
                    f"action 名冲突: {action} 同时属于模块 {owner[action]} 与 {m.name}"
                    f"（协议要求 action 在一台机器人上全局唯一）")
            merged[action] = fn
            owner[action] = m.name
    return merged


def dispatch(payload: dict, topic: str, actions: dict, label: str) -> dict:
    """按 action 分派到具体处理器；label 只用于报错文案（业务模块名）"""
    action = action_of(payload)
    handler = actions.get(action)
    if handler is None:
        # 未知 action → 400（协议 07 § 错误响应：action 类失败一律带 code）
        return err(action or "unknown", cmd_of(payload),
                   f"未知{label}指令: {action}（支持 {'/'.join(actions)}）", code=400)
    try:
        return handler(payload)
    except Exception as e:
        log("mqtt", "ERROR", f"[{topic}] {action} 异常: {e}")
        return err(action, cmd_of(payload), f"指令执行异常: {e}", code=500)
