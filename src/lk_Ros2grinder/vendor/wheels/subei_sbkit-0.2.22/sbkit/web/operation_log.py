"""系统日志工具函数"""

import asyncio
import json
from typing import Optional

from fastapi import Request

from ..common import log
from ..commonDb import db, SysLogEntity, SysLogErrEntity


def log_operation(
    action_type: str,
    module: str,
    description: str,
    user_id: Optional[int] = None,
    username: Optional[str] = None,
    target_id: Optional[int] = None,
    target_name: Optional[str] = None,
    request: Optional[Request] = None,
    request_params: Optional[dict] = None,
    result: int = 0,
    error_message: Optional[str] = None,
) -> None:
    """记录系统日志

    Args:
        action_type: 操作类型 (CREATE/UPDATE/DELETE/EXECUTE/LOGIN/LOGOUT 等)
        module: 模块名称 (task/robot/map/system/user 等)
        description: 操作描述
        user_id: 用户ID
        username: 用户名
        target_id: 目标资源ID
        target_name: 目标资源名称
        request: Request对象（用于获取IP和User-Agent）
        request_params: 请求参数
        result: 操作结果 (0=成功, 1=失败)
        error_message: 错误信息
    """
    try:
        sys_log = SysLogEntity()
        sys_log.action_type = action_type
        sys_log.module = module
        sys_log.description = description
        sys_log.user_id = user_id
        sys_log.username = username
        sys_log.target_id = target_id
        sys_log.target_name = target_name
        sys_log.result = result
        sys_log.error_message = error_message

        if request:
            sys_log.request_method = request.method
            sys_log.request_path = str(request.url.path)
            sys_log.ip_address = request.client.host if request.client else None
            sys_log.user_agent = request.headers.get("user-agent", None)

        if request_params:
            try:
                sys_log.request_params = json.dumps(request_params, ensure_ascii=False)
            except Exception:
                sys_log.request_params = str(request_params)

        sys_log.before_insert()
        db().insert(sys_log)
        log("sys_log", "RECORD", f"{action_type} {module}: {description}")
    except Exception as e:
        log("sys_log", "ERROR", f"记录系统日志失败: {e}")


async def log_operation_async(
    action_type: str,
    module: str,
    description: str,
    user_id: Optional[int] = None,
    username: Optional[str] = None,
    target_id: Optional[int] = None,
    target_name: Optional[str] = None,
    request: Optional[Request] = None,
    request_params: Optional[dict] = None,
    result: int = 0,
    error_message: Optional[str] = None,
) -> None:
    """异步记录操作日志"""
    loop = asyncio.get_event_loop()
    await loop.run_in_executor(
        None,
        log_operation,
        action_type, module, description, user_id, username,
        target_id, target_name, request, request_params, result, error_message
    )


def log_error(
    module: str,
    error_message: str,
    error_type: Optional[str] = None,
    stack_trace: Optional[str] = None,
    level: str = "ERROR",
    request: Optional[Request] = None,
    request_params: Optional[dict] = None,
    user_id: Optional[int] = None,
    username: Optional[str] = None,
    extra_info: Optional[dict] = None,
) -> None:
    """记录系统错误日志

    Args:
        module: 模块名称
        error_message: 错误消息
        error_type: 错误类型（异常类名）
        stack_trace: 堆栈跟踪信息
        level: 错误级别 (DEBUG/INFO/WARN/ERROR/FATAL)
        request: Request对象
        request_params: 请求参数
        user_id: 用户ID
        username: 用户名
        extra_info: 额外信息（字典）
    """
    try:
        err_log = SysLogErrEntity()
        err_log.module = module
        err_log.error_message = error_message
        err_log.error_type = error_type
        err_log.stack_trace = stack_trace
        err_log.level = level
        err_log.user_id = user_id
        err_log.username = username

        if request:
            err_log.request_method = request.method
            err_log.request_path = str(request.url.path)
            err_log.ip_address = request.client.host if request.client else None
            err_log.user_agent = request.headers.get("user-agent", None)

        if request_params:
            try:
                err_log.request_params = json.dumps(request_params, ensure_ascii=False)
            except Exception:
                err_log.request_params = str(request_params)

        if extra_info:
            try:
                err_log.extra_info = json.dumps(extra_info, ensure_ascii=False)
            except Exception:
                err_log.extra_info = str(extra_info)

        err_log.before_insert()
        db().insert(err_log)
        log("sys_log_err", "RECORD", f"{level} {module}: {error_message}")
    except Exception as e:
        log("sys_log_err", "ERROR", f"记录错误日志失败: {e}")


async def log_error_async(
    module: str,
    error_message: str,
    error_type: Optional[str] = None,
    stack_trace: Optional[str] = None,
    level: str = "ERROR",
    request: Optional[Request] = None,
    request_params: Optional[dict] = None,
    user_id: Optional[int] = None,
    username: Optional[str] = None,
    extra_info: Optional[dict] = None,
) -> None:
    """异步记录系统错误日志"""
    loop = asyncio.get_event_loop()
    await loop.run_in_executor(
        None,
        log_error,
        module, error_message, error_type, stack_trace, level,
        request, request_params, user_id, username, extra_info
    )


class OperationLogger:
    """操作日志封装器 — 预填重复参数，减少路由中的重复代码

    用法:
        op_log = OperationLogger(current_user, request, module="robot", action_type="EXECUTE")
        await op_log("移动机器人: 线速度超出范围", result=1, error_message="...")
        await op_log(f"移动机器人: ({linear_x}, {angular_z})")

    对于匿名端点（如登录），user_id/username 可选:
        op_log = OperationLogger(None, request, module="user", action_type="LOGIN")
        await op_log("登录失败: 用户不存在", username=username, result=1, error_message="...")
    """

    def __init__(
        self,
        current_user: Optional[dict],
        request: Optional[Request],
        module: str,
        action_type: str,
    ):
        self._user_id = current_user.get("user_id") if current_user else None
        self._username = current_user.get("username") if current_user else None
        self._request = request
        self._module = module
        self._action_type = action_type

    async def __call__(
        self,
        description: str,
        *,
        result: int = 0,
        error_message: Optional[str] = None,
        user_id: Optional[int] = None,
        username: Optional[str] = None,
        target_id: Optional[int] = None,
        target_name: Optional[str] = None,
        request_params: Optional[dict] = None,
    ) -> None:
        """写一条操作日志"""
        await log_operation_async(
            action_type=self._action_type,
            module=self._module,
            description=description,
            user_id=user_id or self._user_id,
            username=username or self._username,
            target_id=target_id,
            target_name=target_name,
            request=self._request,
            request_params=request_params,
            result=result,
            error_message=error_message,
        )
