"""Android login, account session and password operations."""
import secrets
import time

from fastapi import APIRouter, Header
from fastapi.responses import JSONResponse

from ..auth_store import AuthStore, store
from ..response import err_result, ok_result

router = APIRouter(prefix='/api/v1/auth')
_sessions = {}
_SESSION_SECONDS = 7 * 24 * 60 * 60


def _bad(msg, code=400):
    return JSONResponse(status_code=code, content=err_result(msg))


def _check(username, password):
    if not isinstance(username, str) or not isinstance(password, str) or not password:
        return None
    row = store().get_by_name(username.strip())
    if row is None or row['status'] != 1 or not store().check_password(row, password):
        return None
    return row


def _token(authorization):
    scheme, _, token = (authorization or '').partition(' ')
    return token if scheme.lower() == 'bearer' else ''


def _current_user(authorization):
    session = _sessions.get(_token(authorization))
    if session is None:
        return None
    user_id, expiry = session
    if time.monotonic() >= expiry:
        return None
    row = store().get(user_id)
    return row if row is not None and row['status'] == 1 else None


@router.post('/login')
async def login(data: dict):
    row = _check(data.get('username'), data.get('password'))
    if row is None:
        return _bad('用户名或密码错误', 401)
    now = time.monotonic()
    for key, (_, expiry) in list(_sessions.items()):
        if expiry <= now:
            del _sessions[key]
    token = secrets.token_urlsafe(32)
    _sessions[token] = (row['id'], now + _SESSION_SECONDS)
    return ok_result({'token': token, 'user': AuthStore.to_dict(row)})


@router.get('/me')
async def me(authorization: str | None = Header(default=None)):
    row = _current_user(authorization)
    if row is None:
        return _bad('请先登录', 401)
    return ok_result({'user': AuthStore.to_dict(row)})


@router.post('/logout')
async def logout(authorization: str | None = Header(default=None)):
    _sessions.pop(_token(authorization), None)
    return ok_result(message='已退出')


@router.put('/password')
async def change_password(data: dict, authorization: str | None = Header(default=None)):
    user = _current_user(authorization)
    username = user['username'] if user is not None else data.get('username')
    row = _check(username, data.get('old_password'))
    if row is None:
        return _bad('用户名或原密码错误', 401)
    password = data.get('new_password')
    if not isinstance(password, str) or not password:
        return _bad('新密码不能为空')
    store().update_user(row['id'], password=password)
    return ok_result(message='密码已修改')
