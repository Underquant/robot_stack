"""/api/v1/auth —— 账号密码登录（无 token，其他接口不做登录校验）。

  POST /api/v1/auth/login     {username, password} -> {user}
  PUT  /api/v1/auth/password  {username, old_password, new_password}

password 可以是明文，也可以是 MD5（32位十六进制），后端统一处理。
账号增删改用命令行：ros2 run rs_app_bridge user_admin --help
默认管理员 admin / admin。角色：1=管理员 2=操作员 3=只读。
"""
from fastapi import APIRouter
from fastapi.responses import JSONResponse

from ..auth_store import AuthStore, store
from ..response import err_result, ok_result

router = APIRouter(prefix='/api/v1/auth')


def _bad(msg, code=400):
    return JSONResponse(status_code=code, content=err_result(msg))


def _check(username, password):
    row = store().get_by_name((username or '').strip())
    if row is None or row['status'] != 1 or not store().check_password(row, password or ''):
        return None
    return row


@router.post('/login')
async def login(data: dict):
    row = _check(data.get('username'), data.get('password'))
    if row is None:
        return _bad('用户名或密码错误', 401)
    return ok_result({'user': AuthStore.to_dict(row)}, '登录成功')


@router.put('/password')
async def change_password(data: dict):
    row = _check(data.get('username'), data.get('old_password'))
    if row is None:
        return _bad('用户名或原密码错误', 401)
    if not data.get('new_password'):
        return _bad('新密码不能为空')
    store().update_user(row['id'], password=data['new_password'])
    return ok_result(message='密码已修改')
