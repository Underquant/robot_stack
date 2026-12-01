"""统一响应格式 —— 与乙方 sbkit.common.api.response 逐字一致（App 按这个判断成功与否）：
  成功 {"status": "success", "message": "success"|..., "data": ...}   （data 为 None 时不带）
  失败 {"status": "error", "message": ...}
注意：成功必须是 "success"，不是 "ok"，否则 App 会当作失败/无响应。
"""
from typing import Any


def ok_result(data: Any = None, message: str = 'success') -> dict:
    resp = {'status': 'success', 'message': message or 'success'}
    if data is not None:
        resp['data'] = data
    return resp


def err_result(message: str = '', data: Any = None) -> dict:
    resp = {'status': 'error', 'message': message}
    if data is not None:
        resp['data'] = data
    return resp
