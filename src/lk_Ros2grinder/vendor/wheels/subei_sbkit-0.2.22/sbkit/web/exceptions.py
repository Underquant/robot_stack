"""全局异常处理工具类 — 统一异常响应构造，未知错误仅写入 error.log 文件

提供 AppError 自定义异常和 AppErrorCode 错误码枚举。
用法:
    raise AppError(status_code=400, message="参数错误", error_code=AppErrorCode.VALIDATION)
"""

import traceback
from enum import Enum

from fastapi import Request, HTTPException
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse

from ..common import log, err_result


class AppErrorCode(Enum):
    """业务错误码 — 便于前端识别错误类型"""
    COMMON = 1000
    AUTH = 2000
    VALIDATION = 3000
    NOT_FOUND = 4000
    TASK = 5000
    SLAM = 6000
    MAP = 7000
    SYSTEM = 9000


class AppError(HTTPException):
    """业务异常 — 带 status_code + message + error_code

    用法:
        raise AppError(status_code=400, message="用户不存在")
        raise AppError(status_code=400, message="参数错误", error_code=AppErrorCode.VALIDATION)
    """

    def __init__(
        self,
        status_code: int = 400,
        message: str = "",
        error_code: AppErrorCode = AppErrorCode.COMMON,
    ):
        self.error_code = error_code.value if isinstance(error_code, AppErrorCode) else error_code
        super().__init__(status_code=status_code, detail=message)


class GlobalExceptionHandler:
    """全局异常处理器 — 统一异常日志记录、DB 入库、错误响应构造

    用法:
        handler = GlobalExceptionHandler()
        return await handler.handle(request, exc)
    """

    @staticmethod
    def _build_error_body(message: str, error_code: int = 1000) -> dict:
        body = err_result(message)          # 复用统一错误信封（status/message）
        body["error_code"] = error_code      # 异常响应额外带业务错误码
        return body

    @staticmethod
    async def handle(request: Request, exc: Exception) -> JSONResponse:
        """统一异常入口，按类型分发"""
        if isinstance(exc, AppError):
            return await GlobalExceptionHandler._app_error(request, exc)
        if isinstance(exc, RequestValidationError):
            return await GlobalExceptionHandler._validation(request, exc)
        if isinstance(exc, HTTPException):
            return await GlobalExceptionHandler._http(request, exc)
        return await GlobalExceptionHandler._fatal(request, exc)

    # ── 业务异常（AppError） ──

    @staticmethod
    async def _app_error(request: Request, exc: AppError) -> JSONResponse:
        log.warn(f"业务异常 {exc.status_code} {request.method} {request.url.path}: {exc.detail}")
        body = GlobalExceptionHandler._build_error_body(exc.detail, exc.error_code)
        return JSONResponse(status_code=exc.status_code, content=body)

    # ── 参数校验失败 422 ──

    @staticmethod
    async def _validation(request: Request, exc: RequestValidationError) -> JSONResponse:
        errors = exc.errors()
        detail = "; ".join(
            f"{'.'.join(str(p) for p in e.get('loc', []))}: {e.get('msg', '')}"
            for e in errors
        )
        log.warn(f"参数校验失败 {request.method} {request.url.path}: {detail}")
        body = GlobalExceptionHandler._build_error_body(f"参数校验失败: {detail}", AppErrorCode.VALIDATION.value)
        return JSONResponse(status_code=422, content=body)

    # ── HTTP 异常（如 404、403） ──

    @staticmethod
    async def _http(request: Request, exc: HTTPException) -> JSONResponse:
        log.warn(f"HTTP {exc.status_code} {request.method} {request.url.path}: {exc.detail}")
        if exc.status_code >= 500:
            # 5xx 是服务端自身问题, 除文件日志外还要进错误日志库 (App「错误日志」可见)
            await GlobalExceptionHandler._store_err(
                request, f"HTTP {exc.status_code}: {exc.detail}",
                error_type=f"HTTP{exc.status_code}")
        body = GlobalExceptionHandler._build_error_body(str(exc.detail), AppErrorCode.COMMON.value)
        return JSONResponse(status_code=exc.status_code, content=body)

    # ── 未捕获异常 500 ──

    @staticmethod
    async def _fatal(
        request: Request,
        exc: Exception,
    ) -> JSONResponse:
        """未捕获的致命异常 — 写入 error.log + sys_log_err + 500 响应

        日志输出:
          1. 控制台 → 即时告警
          2. error.log（每日）→ 按日归档
          3. sys_log_err → App「错误日志」页可查（含完整堆栈）
        """
        tb_str = traceback.format_exc()
        log.err(f"未捕获异常 {request.method} {request.url.path}: {exc}", traceback=tb_str)
        await GlobalExceptionHandler._store_err(
            request, f"{request.method} {request.url.path}: {exc}",
            error_type=type(exc).__name__, stack_trace=tb_str)
        body = GlobalExceptionHandler._build_error_body("服务器内部错误", AppErrorCode.SYSTEM.value)
        return JSONResponse(status_code=500, content=body)

    # ── 错误日志入库 ──

    @staticmethod
    def _module_of(path: str) -> str:
        """从请求路径推断日志 module (如 /api/v1/map/... → map)"""
        parts = [p for p in path.split("/") if p and p not in ("api", "v1")]
        return parts[0] if parts else "system"

    @staticmethod
    async def _store_err(request: Request, error_message: str,
                         error_type: str = "", stack_trace: str = None) -> None:
        """把服务端异常写入 sys_log_err（入库失败不影响异常响应）"""
        try:
            from .operation_log import log_error_async
            await log_error_async(
                module=GlobalExceptionHandler._module_of(request.url.path),
                error_message=error_message,
                error_type=error_type or None,
                stack_trace=stack_trace,
                level="ERROR",
                request=request,
            )
        except Exception:
            pass
