"""统一 API 返回格式工具 —— 响应格式 + 统一响应中间件

源：`Ros2/robot-controller/app/utils/response.py`（中间件部分**纯新增**，不改动下方
`ok_result` / `err_result` 等既有函数的语义）。
"""

import json
import time as _time
from typing import TYPE_CHECKING, Any

# fastapi / starlette 只在中间件实际运行时才需要 —— 放在模块顶层会让
# `from sbkit.common import log` 这类无关用法也付出 ~580ms 的导入代价
# （deploy 脚本、车机小工具、单测都受影响），故改为类型期导入 + 函数内延迟导入。
if TYPE_CHECKING:  # pragma: no cover —— 仅供类型检查器
    from fastapi import Request
    from starlette.responses import Response as StarResponse

from ..runtime.logging import log


def ok_result(data: Any = None, message: str = "success") -> dict:
    """返回成功结果: {"status": "success", "message": ..., "data": ...}"""
    resp = {"status": "success", "message": message}
    if data is not None:
        resp["data"] = data
    return resp


def err_result(message: str = "") -> dict:
    """返回错误结果: {"status": "error", "message": ...}"""
    return {"status": "error", "message": message}


def node_unavailable(name: str = "ROS2") -> dict:
    """ROS2 节点未初始化"""
    return err_result(f"{name} 节点未初始化")


def page_result(
    items: list,
    total: int,
    page: int = 1,
    page_size: int = 20,
    message: str = "success",
) -> dict:
    """返回分页结果: {"status": "success", "data": {"total": ..., "page": ..., "page_size": ..., "items": [...]}}"""
    return {
        "status": "success",
        "message": message,
        "data": {
            "total": total,
            "page": page,
            "page_size": page_size,
            "items": items,
        },
    }


# ══════════════════════════════════════════════════════════════════════
#  统一响应中间件 —— 自动包裹 JSON 为 {status, message, data?} + API 日志
#
#  响应体只消费一次，避免重复序列化/反序列化开销。
# ══════════════════════════════════════════════════════════════════════

async def unify_response_middleware(request: "Request", call_next):
    """自动包裹 JSON 响应为统一格式 {status, message, data?}，同时记录 API 日志

    延迟导入 fastapi / starlette：本函数是唯一真正需要它们的地方，
    且不走热路径（每次请求只多一次 `sys.modules` 命中，可忽略）。
    """
    from fastapi import Request
    from starlette.responses import Response as StarResponse

    # ── 请求阶段：记录用户信息和请求体 ──
    path = request.url.path
    is_api = path.startswith("/api/")

    if is_api:
        t0 = _time.time()
        client_ip = request.client.host if request.client else "-"
        method = request.method
        query = request.url.query

        user_info = "-"
        try:
            from .auth import get_current_user_safe as _get_user
            user = await _get_user(request)
            if user:
                user_info = f"{user.get('username', '?')}(uid:{user.get('id', '?')})"
        except Exception:
            pass

        req_body = b""
        if method in ("POST", "PUT", "PATCH"):
            try:
                req_body = await request.body()
                async def receive():
                    return {"type": "http.request", "body": req_body, "more_body": False}
                request = Request(request.scope, receive)
            except Exception:
                log.err("读取请求体失败", module="http")

    # ── 调用下游 ──
    response = await call_next(request)

    # ── 响应阶段：读取 body → 统一格式化 → 日志记录（共享同一份 body） ──
    ct = response.headers.get("content-type", "")
    bypass = (
        "json" not in ct
        or path in ("/openapi.json", "/docs", "/redoc", "/ws")
        or path.startswith(("/docs/", "/redoc/", "/ws"))
    )
    if bypass:
        if is_api:
            elapsed = (_time.time() - t0) * 1000
            _log_api_line(client_ip, user_info, method, path, query,
                          response.status_code, elapsed, req_body, b"")
        return response

    # 读取 body（只读一次）
    body_chunks = []
    async for chunk in response.body_iterator:
        body_chunks.append(chunk)
    body = b"".join(body_chunks)

    if not body:
        if is_api:
            elapsed = (_time.time() - t0) * 1000
            _log_api_line(client_ip, user_info, method, path, query,
                          response.status_code, elapsed, req_body, body)
        return response

    # 尝试解析 JSON
    try:
        data = json.loads(body)
    except (json.JSONDecodeError, UnicodeDecodeError):
        if is_api:
            elapsed = (_time.time() - t0) * 1000
            _log_api_line(client_ip, user_info, method, path, query,
                          response.status_code, elapsed, req_body, body)
        headers = dict(response.headers)
        headers.pop("content-length", None)
        return StarResponse(body, status_code=response.status_code,
                            headers=headers, media_type=response.media_type)

    # 已有统一格式 → 直接透传
    if isinstance(data, dict) and "status" in data:
        if is_api:
            elapsed = (_time.time() - t0) * 1000
            _log_api_line(client_ip, user_info, method, path, query,
                          response.status_code, elapsed, req_body, body)
        headers = dict(response.headers)
        headers.pop("content-length", None)
        return StarResponse(body, status_code=response.status_code,
                            headers=headers, media_type=response.media_type)

    # 包装为统一格式
    if response.status_code >= 400:
        msg = data.get("detail", str(data)) if isinstance(data, dict) else str(data)
        wrapped = err_result(msg)
    else:
        wrapped = ok_result(data)

    new_body = json.dumps(wrapped, ensure_ascii=False).encode("utf-8")
    headers = dict(response.headers)
    headers["content-length"] = str(len(new_body))

    if is_api:
        elapsed = (_time.time() - t0) * 1000
        _log_api_line(client_ip, user_info, method, path, query,
                      response.status_code, elapsed, req_body, new_body)

    return StarResponse(content=new_body, status_code=response.status_code,
                        headers=headers, media_type="application/json")


def _log_api_line(client_ip: str, user_info: str, method: str, path: str,
                  query: str, status: int, elapsed: float,
                  req_body: bytes, resp_body: bytes):
    """格式化并写入 API 日志"""
    try:
        addr = f"{path}?{query}" if query else path

        req_param = query or "-"
        if req_body:
            text = req_body.decode("utf-8", errors="replace")
            if len(text) > 500:
                text = text[:500] + "...(truncated)"
            req_param = text

        resp_text = "-"
        if resp_body:
            text = resp_body.decode("utf-8", errors="replace")
            if len(text) > 500:
                text = text[:500] + "...(truncated)"
            resp_text = text

        line = (
            f"\n"
            f"{client_ip} {user_info} {method} {addr} → {status} ({elapsed:.0f}ms)\n"
            f"  请求参数: {req_param}\n"
            f"  响应结果: {resp_text}\n"
        )
        log("http", "API", line, console=False)
    except Exception:
        log.err("写入API日志失败", module="http")
