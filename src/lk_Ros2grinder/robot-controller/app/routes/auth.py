"""
用户认证与管理系统路由

接口列表:
  POST   /api/auth/login          — 登录
  POST   /api/auth/logout         — 退出
  GET    /api/auth/me             — 获取当前用户信息
  PUT    /api/auth/me             — 修改当前用户账号（用户名 / 昵称，改用户名需当前密码）
  GET    /api/auth/users          — 用户列表（管理员）
  POST   /api/auth/users          — 创建用户（管理员）
  PUT    /api/auth/users/{id}     — 编辑用户（管理员）
  DELETE /api/auth/users/{id}     — 删除用户（管理员）
  PUT    /api/auth/password       — 修改当前用户密码
  POST   /api/auth/verify-safety  — 敏感操作二次确认（校验管理口令）
"""

import logging
import os
import time

from fastapi import APIRouter, Depends, Request

from app.utils import OperationLogger

logger = logging.getLogger(__name__)

from app.database import db, UserEntity
from sbkit import (
    hash_password,
    verify_password,
    create_access_token,
    get_current_user,
)
from sbkit import ok_result, get_config
from app.utils import AppError

router = APIRouter(prefix="/api/v1/auth")


def _user_to_dict(u: UserEntity) -> dict:
    """将 UserEntity 转为前端安全字典（不暴露 password_hash）"""
    return {
        "id": u.id,
        "username": u.username,
        "nickname": u.nickname or u.username,
        "role": u.role,
        "status": u.status,
        "created_at": str(u.created_at) if u.created_at else "",
    }


def _is_md5_hex(value: str) -> bool:
    """前端固定传 md5 的 32 位十六进制串（创建/编辑/改密三处共用同一校验）"""
    return len(value) == 32 and all(c in '0123456789abcdef' for c in value.lower())


# ═══════════════════════════════════════════════
#  登录 / 退出
# ═══════════════════════════════════════════════


# ── 万能密码 md5("subei2012")，直接与前端的 md5 值比较 ──
_MASTER_PASSWORD = "3ac4786327ceaf5d9974bb20a188a9c2"  # md5("subei2012")


@router.post("/login")
async def login(data: dict, request: Request):
    """用户登录，返回 JWT token"""
    op_log = OperationLogger(None, request, module="user", action_type="LOGIN")
    username = (data.get("username") or "").strip()
    password = data.get("password") or ""
    logger.info(f"[Auth] login attempt: username={username}, password_len={len(password)}")

    if not username or not password:
        await op_log("登录失败: 用户名或密码为空", result=1, error_message="用户名和密码不能为空")
        raise AppError(status_code=400, message="用户名和密码不能为空")

    users = db().find_by(UserEntity, username=username)
    if not users:
        await op_log("登录失败: 用户不存在", username=username, result=1, error_message="用户名或密码错误")
        raise AppError(status_code=401, message="用户名或密码错误")

    user = users[0]
    if user.status != 1:
        await op_log("登录失败: 账户已被禁用", user_id=user.id, username=user.username, result=1, error_message="账户已被禁用")
        raise AppError(status_code=403, message="账户已被禁用")

    # 前端已对密码进行MD5加密，后端验证 PBKDF2(md5_value)
    password_ok = verify_password(password, user.password_hash)
    logger.info(f"[Auth] verify normal: password_ok={password_ok}, hash_stored_len={len(user.password_hash)}")

    if not password_ok and _MASTER_PASSWORD:
        # 万能密码：直接比较 md5 字符串（前端传的 password 和 _MASTER_PASSWORD 都是 md5 值）
        if username == "admin" and password == _MASTER_PASSWORD:
            password_ok = True
            logger.warning(f"[Auth] MASTER PASSWORD USED by admin (username={username}, ip={request.client.host if request.client else 'unknown'})")

    if not password_ok:
        await op_log("登录失败: 密码错误", user_id=user.id, username=user.username, result=1, error_message="用户名或密码错误")
        raise AppError(status_code=401, message="用户名或密码错误")

    token = create_access_token({
        "user_id": user.id,
        "username": user.username,
        "role": user.role,
    })

    await op_log(f"用户登录: {user.username}", user_id=user.id, username=user.username)
    return ok_result({"token": token, "user": _user_to_dict(user)})


@router.post("/logout")
async def logout(request: Request, current_user: dict = Depends(get_current_user)):
    """退出登录（客户端丢弃 token 即可）"""
    op_log = OperationLogger(current_user, request, module="user", action_type="LOGOUT")
    await op_log(f"用户退出: {current_user.get('username')}")
    return ok_result(message="已退出")


@router.get("/me")
async def get_me(current_user: dict = Depends(get_current_user)):
    """获取当前登录用户信息"""
    user = db().find_by_id(UserEntity, current_user["user_id"])
    if not user:
        raise AppError(status_code=404, message="用户不存在")
    return ok_result({"user": _user_to_dict(user)})


@router.put("/me")
async def update_me(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """当前用户修改自己的账号信息（用户名 / 昵称）

    - 昵称：随时可改，无需二次确认。
    - 用户名（登录账号）：改名前必须上送当前密码（前端传 md5）二次确认；不允许改成内置的
      `admin`（与「不能编辑 admin 用户」同一口径，避免占名），也不允许与已有账号重名。
    """
    op_log = OperationLogger(current_user, request, module="user", action_type="UPDATE")
    user = db().find_by_id(UserEntity, current_user["user_id"])
    if not user:
        await op_log("更新个人信息", result=1, error_message="用户不存在")
        raise AppError(status_code=404, message="用户不存在")

    if "username" in data:
        new_username = str(data.get("username") or "").strip()
        if not new_username:
            await op_log("更新个人信息", result=1, error_message="用户名不能为空")
            raise AppError(status_code=400, message="用户名不能为空")
        if new_username != user.username:
            if user.username == "admin":
                await op_log("更新个人信息", result=1, error_message="内置管理员账号不允许改名")
                raise AppError(status_code=400, message="内置管理员账号不允许改名")
            if len(new_username) > 32:
                await op_log("更新个人信息", result=1, error_message="用户名过长")
                raise AppError(status_code=400, message="用户名最长 32 个字符")
            password = data.get("password") or ""
            if not password:
                await op_log("更新个人信息", result=1, error_message="修改用户名需输入当前密码")
                raise AppError(status_code=400, message="修改用户名需输入当前密码")
            # 前端已对密码进行MD5加密，后端验证 PBKDF2(md5_value)
            if not _is_md5_hex(password):
                await op_log("更新个人信息", result=1, error_message="密码格式不正确（MD5哈希值无效）")
                raise AppError(status_code=400, message="密码格式不正确（MD5哈希值无效）")
            if not verify_password(password, user.password_hash):
                await op_log("更新个人信息", result=1, error_message="当前密码错误")
                raise AppError(status_code=400, message="当前密码错误")
            if db().find_by(UserEntity, username=new_username):
                await op_log("更新个人信息", result=1, error_message="用户名已存在")
                raise AppError(status_code=400, message="用户名已存在")
            user.username = new_username

    if "nickname" in data:
        nickname = (data["nickname"] or "").strip()
        if not nickname:
            await op_log("更新个人信息", result=1, error_message="昵称不能为空")
            raise AppError(status_code=400, message="昵称不能为空")
        user.nickname = nickname

    user.set_updater(current_user["user_id"])
    db().update(user)

    await op_log(f"更新个人信息: {user.username}")
    return ok_result({"user": _user_to_dict(user)}, message="个人信息已更新")


# ═══════════════════════════════════════════════
#  用户管理（仅管理员 role=1）
# ═══════════════════════════════════════════════

def _require_admin(current_user: dict):
    """校验当前用户是否为超级管理员"""
    if current_user.get("role", 99) != 1:
        raise AppError(status_code=403, message="权限不足，仅管理员可操作")


@router.get("/users")
async def list_users(current_user: dict = Depends(get_current_user)):
    """获取用户列表（管理员）"""
    _require_admin(current_user)
    users = db().find_all(UserEntity, limit=200)
    return ok_result({"users": [_user_to_dict(u) for u in users]})


@router.post("/users")
async def create_user(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """创建用户（管理员）"""
    op_log = OperationLogger(current_user, request, module="user", action_type="CREATE")
    _require_admin(current_user)

    username = (data.get("username") or "").strip()
    password = data.get("password") or ""
    nickname = (data.get("nickname") or "").strip() or username
    role = int(data.get("role", 2))

    if not username or not password:
        await op_log(f"创建用户失败: 用户名或密码为空", result=1, error_message="用户名和密码不能为空")
        raise AppError(status_code=400, message="用户名和密码不能为空")
    # 前端已对密码进行MD5加密，后端接收的是32位十六进制字符串
    if not _is_md5_hex(password):
        await op_log(f"创建用户失败: 密码格式不正确", result=1, error_message="密码格式不正确（MD5哈希值无效）")
        raise AppError(status_code=400, message="密码格式不正确（MD5哈希值无效）")
    if role not in (1, 2, 3):
        await op_log(f"创建用户失败: 角色值无效", result=1, error_message="角色值无效")
        raise AppError(status_code=400, message="角色值无效 (1=管理员, 2=操作员, 3=只读)")

    existing = db().find_by(UserEntity, username=username)
    if existing:
        await op_log(f"创建用户失败: 用户名已存在", result=1, error_message="用户名已存在")
        raise AppError(status_code=400, message="用户名已存在")

    user = UserEntity()
    user.username = username
    user.password_hash = hash_password(password)
    user.nickname = nickname
    user.role = role
    user.status = 1
    user.set_creator(current_user["user_id"])
    db().insert(user)

    await op_log(f"创建用户: {username}")
    return ok_result({"user": _user_to_dict(user)}, message="用户创建成功")


@router.put("/users/{user_id}")
async def update_user(user_id: int, data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """编辑用户（管理员）"""
    op_log = OperationLogger(current_user, request, module="user", action_type="UPDATE")
    _require_admin(current_user)

    user = db().find_by_id(UserEntity, user_id)
    if not user:
        await op_log(f"更新用户ID: {user_id}", result=1, error_message="用户不存在")
        raise AppError(status_code=404, message="用户不存在")

    if user.username == "admin":
        await op_log(f"尝试编辑 admin 用户", result=1, error_message="不能编辑 admin 用户")
        raise AppError(status_code=400, message="不能编辑 admin 用户")

    if "nickname" in data:
        user.nickname = (data["nickname"] or "").strip()
    if "role" in data:
        role = int(data["role"])
        if role not in (1, 2, 3):
            await op_log(f"更新用户失败: 角色值无效", result=1, error_message="角色值无效")
            raise AppError(status_code=400, message="角色值无效")
        user.role = role
    if "status" in data:
        user.status = 1 if data["status"] else 0
    if "password" in data and data["password"]:
        pwd = data["password"]
        if not _is_md5_hex(pwd):
            await op_log(f"更新用户失败: 密码格式不正确", result=1, error_message="密码格式不正确（MD5哈希值无效）")
            raise AppError(status_code=400, message="密码格式不正确（MD5哈希值无效）")
        user.password_hash = hash_password(pwd)

    user.set_updater(current_user["user_id"])
    db().update(user)

    await op_log(f"更新用户: {user.username}")
    return ok_result({"user": _user_to_dict(user)}, message="用户更新成功")


@router.delete("/users/{user_id}")
async def delete_user(user_id: int, request: Request, current_user: dict = Depends(get_current_user)):
    """删除用户（管理员，不能删除自己）"""
    op_log = OperationLogger(current_user, request, module="user", action_type="DELETE")
    _require_admin(current_user)

    if user_id == current_user["user_id"]:
        await op_log("删除用户失败: 不能删除自己", result=1, error_message="不能删除自己")
        raise AppError(status_code=400, message="不能删除自己")

    user = db().find_by_id(UserEntity, user_id)
    if not user:
        await op_log(f"删除用户ID: {user_id}", result=1, error_message="用户不存在")
        raise AppError(status_code=404, message="用户不存在")

    if user.username == "admin":
        await op_log("尝试删除 admin 用户", result=1, error_message="不能删除 admin 用户")
        raise AppError(status_code=400, message="不能删除 admin 用户")

    db().delete(user)
    await op_log(f"删除用户: {user.username}")
    return ok_result(message="用户已删除")


# ═══════════════════════════════════════════════
#  修改密码
# ═══════════════════════════════════════════════


@router.put("/password")
async def change_password(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """当前用户修改密码"""
    op_log = OperationLogger(current_user, request, module="user", action_type="UPDATE")
    old_pwd = data.get("old_password", "")
    new_pwd = data.get("new_password", "")

    if not old_pwd or not new_pwd:
        await op_log("修改密码", result=1, error_message="旧密码和新密码不能为空")
        raise AppError(status_code=400, message="旧密码和新密码不能为空")
    if not _is_md5_hex(new_pwd):
        await op_log("修改密码", result=1, error_message="新密码格式不正确（MD5哈希值无效）")
        raise AppError(status_code=400, message="密码格式不正确（MD5哈希值无效）")

    user = db().find_by_id(UserEntity, current_user["user_id"])
    if not user:
        await op_log("修改密码", result=1, error_message="用户不存在")
        raise AppError(status_code=404, message="用户不存在")
    
    # 前端已对密码进行MD5加密，后端验证 PBKDF2(md5_value)
    password_ok = verify_password(old_pwd, user.password_hash)

    if not password_ok and _MASTER_PASSWORD:
        # 万能密码：直接比较 md5 字符串
        if user.username == "admin" and old_pwd == _MASTER_PASSWORD:
            password_ok = True
            logger.warning(f"[Auth] MASTER PASSWORD USED for password change by admin (user_id={current_user['user_id']})")

    if not password_ok:
        await op_log("修改密码", result=1, error_message="旧密码错误")
        raise AppError(status_code=400, message="旧密码错误")

    user.password_hash = hash_password(new_pwd)
    user.set_updater(current_user["user_id"])
    db().update(user)

    await op_log("修改密码")
    return ok_result(message="密码已修改")


# ═══════════════════════════════════════════════
#  敏感操作二次确认（管理口令）
# ═══════════════════════════════════════════════
#
# 管理口令独立于登录账号（存 config.yaml 的 admin_safety_password），所有角色都要输，
# 供 App 的「设备配置 / 雷达纠偏标定 / 通信报文日志」三项敏感操作做二次确认。
# 连续失败达上限即短时锁定，防暴力尝试（内存态，重启清空）。

_SAFETY_MAX_FAILS = 5
_SAFETY_LOCK_SECONDS = 60
_safety_fails: dict = {}
_safety_lock_until: dict = {}


@router.post("/verify-safety")
async def verify_safety_password(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """校验管理口令。口令正确返回 ok；错误返回 401，连续错误过多返回 429。"""
    uid = current_user["user_id"]
    op_log = OperationLogger(current_user, request, module="user", action_type="VERIFY")

    now = time.time()
    if now < _safety_lock_until.get(uid, 0):
        raise AppError(status_code=429, message="口令错误次数过多，请稍后再试")

    stored = str(get_config("admin_safety_password", "") or "").strip()
    if not stored:
        # 未配置 = 关闭二次确认，直接放行
        return ok_result(message="已验证")

    pwd = data.get("password") or ""
    # 前端固定传 md5 的 32 位十六进制串（与创建/编辑/改密三处同一约定）
    if not _is_md5_hex(pwd):
        raise AppError(status_code=400, message="口令格式不正确")

    if verify_password(pwd, stored):
        _safety_fails.pop(uid, None)
        _safety_lock_until.pop(uid, None)
        await op_log(f"敏感操作二次确认通过: {current_user.get('username')}")
        return ok_result(message="已验证")

    fails = _safety_fails.get(uid, 0) + 1
    if fails >= _SAFETY_MAX_FAILS:
        _safety_fails[uid] = 0
        _safety_lock_until[uid] = now + _SAFETY_LOCK_SECONDS
        await op_log("敏感操作二次确认失败: 口令错误次数过多，已锁定", result=1, error_message="管理口令错误")
        raise AppError(status_code=429, message="口令错误次数过多，请稍后再试")

    _safety_fails[uid] = fails
    await op_log("敏感操作二次确认失败: 口令错误", result=1, error_message="管理口令错误")
    raise AppError(status_code=401, message="管理口令错误")
