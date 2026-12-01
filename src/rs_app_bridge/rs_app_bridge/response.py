"""统一响应包装，对标参考实现（lk_Ros2grinder 的 sbkit.ok_result/err_result）的
返回形状，方便 App 端复用同一套解析逻辑：{"status": "ok"|"error", "data": ..., "message": ...}
"""
from typing import Any


def ok_result(data: Any = None, message: str = '') -> dict:
    return {'status': 'ok', 'data': data if data is not None else {}, 'message': message}


def err_result(message: str, data: Any = None) -> dict:
    return {'status': 'error', 'data': data if data is not None else {}, 'message': message}
