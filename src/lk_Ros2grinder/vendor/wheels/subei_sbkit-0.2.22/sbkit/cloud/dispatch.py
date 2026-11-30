"""RRPC action 分派骨架 —— 具体 action 由上层工程经 registry.register 注册。

唯一入口（`/sys/{device_no}/rrpc/request/{msg_id}`）按报文内容分派：带 `type` 的协议指令
与基本协议 action 由 service.py 处理，剩下的 action 全部落到本文件，按注册表分派。

本文件不含任何业务 action 表 —— 未注册的 action 回标准「不支持」应答并记 WARN，
上层工程少注册一个 action 时现场应立即从日志看出来。

响应口径：未注册 → 协议 07 § 错误响应的失败信封（带 code，不抛）。
"""

import inspect

from ..common import log
from ..commonIot import MqttResponse
from .registry import get, names

# ── 错误码（协议 07）──
_CODE_INVALID = 400          # 参数非法 / 未注册 action


def _unsupported(action: str) -> dict:
    """未注册 action 的标准「不支持」应答（不抛异常）

    协议 07 § 错误响应：失败一律带 code；未注册 action 属参数非法（400）。
    """
    return MqttResponse.failure(str(action) or "unknown",
                                f"不支持的 action：{action}", code=_CODE_INVALID)


async def handle_robot_command(action: str, payload: dict, ctx=None):
    """按 action 名分派到已注册的 handler。

    未注册 → 返回标准「不支持」应答（不抛），并记一条 WARN ——
    上层工程若少注册一个 action，现场应立即从日志看出来。

    handler 允许是**协程函数或普通函数**：本库自带的 `alert.handle_alert` /
    `firmware.handle_firmware` 都是同步实现，上层工程可直接注册，无需包一层 async。
    """
    handler = get(action)
    if handler is None:
        log("mqtt", "WARN", f"未注册的 action：{action}；已注册 {names()}")
        return _unsupported(action)
    result = handler(payload, ctx)
    if inspect.isawaitable(result):
        return await result
    return result
