"""Android login, account session and password operations."""
import secrets
import time

from fastapi import APIRouter, Header
from fastapi.responses import JSONResponse
from ..auth_store import AuthStore, store, safety_password_ok
from ..response import err_result, ok_result

router = APIRouter(prefix='/api/v1/auth')
_sessions = {}
_SESSION_SECONDS = 7 * 24 * 60 * 60

# 管理口令二次确认（§2.5）：连续错误达上限锁定一段时间，防暴力尝试。
# 401 用 noKickOn401 语义（App 不踢登录），锁定用 429。
_SAFETY_MAX_FAILURES = 5
_SAFETY_LOCK_SECONDS = 60
_safety_failures = 0
_safety_locked_until = 0.0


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


@router.post('/verify-safety')
async def verify_safety(data: dict):
    """管理口令二次确认（§2.5）。默认口令 989898，App 传 MD5(明文)。

    独立于登录态，所有角色都要输；口令错误用 401（App noKickOn401 不踢登录），
    连续错误达上限锁定 60s 用 429。成功回 status=success。
    """
    global _safety_failures, _safety_locked_until
    now = time.monotonic()
    if now < _safety_locked_until:
        left = int(_safety_locked_until - now) + 1
        return _bad(f'口令错误次数过多，请 {left}s 后重试', 429)
    if not safety_password_ok(data.get('password')):
        _safety_failures += 1
        if _safety_failures >= _SAFETY_MAX_FAILURES:
            _safety_locked_until = now + _SAFETY_LOCK_SECONDS
            _safety_failures = 0
            return _bad(f'口令错误次数过多，已锁定 {_SAFETY_LOCK_SECONDS}s', 429)
        return _bad('管理口令错误', 401)
    _safety_failures = 0
    return ok_result(message='验证通过')
