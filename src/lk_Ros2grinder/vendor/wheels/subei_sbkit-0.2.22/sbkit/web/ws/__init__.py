"""sbkit.web.ws —— WebSocket 端点、Action 分发与状态广播

对外公开名：
- `register_ws(app)`：把 `/ws` 端点与消息循环注册到 FastAPI 实例
- `WsAction` / `WsResponder`：消息动作枚举与统一回复封装
- `WsHandler` / `dispatch`：Action → Handler 注册表与分发
- `broadcast_status`：主动状态推送协程（WS 增量广播 + MQTT status）

注：设计文档 §4.7 提到的 `WsHub` 在本库中没有对应的独立类 —— 连接池与生命周期
挂在 `sbkit.ros.state.robot_state`（`add_client` / `remove_client` / `client_count`），
端点装配由 `register_ws(app)` 承担。见 `sbkit/web/README.md`「已知差异」。
"""

from .broadcast import (
    broadcast_status,
    clear_task_provider,
    collect_task,
    set_task_provider,
)
from .handlers import WsHandler, dispatch
from .hub import register_ws
from .responder import WsAction, WsResponder

__all__ = [
    'register_ws',
    'WsAction',
    'WsResponder',
    'WsHandler',
    'dispatch',
    'broadcast_status',
    'set_task_provider',
    'clear_task_provider',
    'collect_task',
]
