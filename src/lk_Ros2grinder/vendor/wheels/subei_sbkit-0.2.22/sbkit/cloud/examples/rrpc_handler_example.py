"""业务 handler 参考 —— 库内不入库，仅保留最小可读示范。

新主控按本文件的形状实现自己的业务 action（库内**不注册任何业务 handler**）：

  1. `registry.register(name, handler)` —— `name` 为协议 action 名；同名重复注册 fail-fast；
  2. handler 约定为 `async def handler(payload, ctx)`，由 `dispatch.handle_robot_command`
     `await` 调用；`ctx` 由上层透传（框架自身传 RRPC 的 topic）；
  3. 应答口径二选一：
     - 协议指令（带 `type`）→ `MqttResponse.success/failure`（响应 type 与请求同名）；
     - action 类指令 → 裸结果，失败必带 `code` 并回显 `action` / `cmd`；
  4. 断线期间产生的一次性事件用 `outbox.enqueue(payload, idem)` 入队，重连后自动补发。

本示例刻意与机型、业务域无关：只有一个 `demo` action，按 `cmd=echo|boom` 演示
成功应答 / 失败应答 + 入队。
"""

from ..outbox import enqueue
from ..registry import register
from ...commonIot import MqttResponse

EXAMPLE_ACTION = "demo"


async def handle_demo(payload: dict, ctx=None) -> dict:
    """示例 handler：`{"action":"demo","cmd":"echo","text":"..."}`"""
    cmd = str(payload.get("cmd", "")).strip().lower()

    if cmd == "echo":
        return MqttResponse.success(EXAMPLE_ACTION, {"text": str(payload.get("text", ""))})

    if cmd == "boom":
        # 断线期间产生的一次性事件在此入队；幂等键由业务给（如 task_id / alert_id / session）
        enqueue({"type": "demoEvent", "detail": "示例事件"}, "demo-event-1")
        return MqttResponse.failure(EXAMPLE_ACTION, "示例失败：cmd=boom", code=400)

    return MqttResponse.failure(EXAMPLE_ACTION, f"未知 cmd: {cmd}", code=400)


def install() -> None:
    """上层工程在启动时调用一次 —— 注册即生效，新增 action 无需改 service.py"""
    register(EXAMPLE_ACTION, handle_demo)
