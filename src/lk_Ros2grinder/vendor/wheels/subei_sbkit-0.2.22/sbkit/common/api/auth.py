"""
认证工具模块 — 密码哈希 / JWT Token / FastAPI 依赖

密码存储格式: salt$pbkdf2_hmac_hex
Token 使用 PyJWT (HS256)，有效期 7 天
"""

import hashlib
import hmac
import os
from datetime import datetime, timedelta, timezone
from typing import Optional

import jwt
from fastapi import Depends, HTTPException
from fastapi.security import HTTPBearer, HTTPAuthorizationCredentials

# ── JWT 配置（可通过环境变量覆盖密钥）──
SECRET_KEY = os.environ.get("ROBOT_AUTH_SECRET", "robot-controller-secret-key-change-me")
ALGORITHM = "HS256"
ACCESS_TOKEN_EXPIRE_DAYS = 7

# FastAPI bearer 模式（Swagger 会自动弹出 Authorize 按钮）
security = HTTPBearer(auto_error=False)


# ═══════════════════════════════════════════════
#  密码处理
# ═══════════════════════════════════════════════

def hash_password(password: str) -> str:
    """将密码哈希为 salt$pbkdf2_hmac_hex 格式（存储用）"""
    salt = os.urandom(16).hex()
    h = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt.encode("utf-8"), 100000)
    return f"{salt}${h.hex()}"


def verify_password(password: str, stored_hash: str) -> bool:
    """验证明文密码是否匹配存储的 PBKDF2 哈希"""
    try:
        salt, h = stored_hash.split("$", 1)
        actual = hashlib.pbkdf2_hmac(
            "sha256", password.encode("utf-8"), salt.encode("utf-8"), 100000
        ).hex()
        return hmac.compare_digest(actual, h)
    except (ValueError, AttributeError, TypeError):
        return False


# ═══════════════════════════════════════════════
#  JWT Token
# ═══════════════════════════════════════════════

def create_access_token(data: dict) -> str:
    """创建 JWT access token"""
    to_encode = data.copy()
    now = datetime.now(timezone.utc)
    expire = now + timedelta(days=ACCESS_TOKEN_EXPIRE_DAYS)
    to_encode["exp"] = expire
    to_encode["iat"] = now
    return jwt.encode(to_encode, SECRET_KEY, algorithm=ALGORITHM)


def decode_token(token: str) -> Optional[dict]:
    """解码 JWT token，失败返回 None"""
    try:
        return jwt.decode(token, SECRET_KEY, algorithms=[ALGORITHM])
    except jwt.ExpiredSignatureError:
        return None
    except jwt.InvalidTokenError:
        return None


# ═══════════════════════════════════════════════
#  FastAPI 依赖（鉴权中间件）
# ═══════════════════════════════════════════════

async def get_current_user(
    credentials: Optional[HTTPAuthorizationCredentials] = Depends(security),
) -> dict:
    """强制鉴权 — 未登录或 token 过期返回 401"""
    if credentials is None:
        raise HTTPException(status_code=401, detail="未登录，请先登录")
    payload = decode_token(credentials.credentials)
    if payload is None:
        raise HTTPException(status_code=401, detail="登录已过期，请重新登录")
    return payload


async def get_optional_user(
    credentials: Optional[HTTPAuthorizationCredentials] = Depends(security),
) -> Optional[dict]:
    """可选鉴权 — 未登录时返回 None，不抛异常"""
    if credentials is None:
        return None
    return decode_token(credentials.credentials)


async def get_current_user_safe(request) -> Optional[dict]:
    """从 Request 对象安全获取当前用户（中间件用，不抛异常，失败返回 None）"""
    try:
        auth = request.headers.get("authorization", "")
        if not auth.startswith("Bearer "):
            return None
        token = auth[7:]
        return decode_token(token)
    except Exception:
        return None
