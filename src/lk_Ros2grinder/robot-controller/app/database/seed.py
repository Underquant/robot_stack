"""
数据库种子初始化 — 集中管理所有初始数据

新增种子数据时在此文件添加函数，并在 run_all() 中调用。
"""

import hashlib
from datetime import datetime

from app.database import db, UserEntity
from sbkit import hash_password
from sbkit import log


def _md5_hex(value: str) -> str:
    """前端传输前会对密码做 MD5，种子数据需按同一约定存储 PBKDF2(md5(明文))"""
    return hashlib.md5(value.encode("utf-8")).hexdigest()


def seed_default_admin():
    """初始化默认管理员 (admin / admin123) — 仅当没有任何管理员时创建"""
    try:
        existing = db().find_by(UserEntity, role=1) or db().find_by(UserEntity, username="admin")
        if existing:
            return

        user = UserEntity()
        user.username = "admin"
        user.password_hash = hash_password(_md5_hex("admin123"))
        user.nickname = "管理员"
        user.role = 1
        user.status = 1
        user.created_at = datetime.now()
        db().insert(user)

        log("database", "SEED", "默认管理员已创建 (admin / admin123)")
    except Exception as e:
        log("database", "SEED", f"创建默认管理员失败: {e}")


def seed_default_operator():
    """初始化默认操作员 (user / user123) — 仅当没有任何操作员时创建"""
    try:
        existing = db().find_by(UserEntity, role=2) or db().find_by(UserEntity, username="user")
        if existing:
            return

        user = UserEntity()
        user.username = "user"
        user.password_hash = hash_password(_md5_hex("user123"))
        user.nickname = "操作员"
        user.role = 2
        user.status = 1
        user.created_at = datetime.now()
        db().insert(user)

        log("database", "SEED", "默认操作员已创建 (user / user123)")
    except Exception as e:
        log("database", "SEED", f"创建默认操作员失败: {e}")


def run_all():
    """执行所有种子数据初始化"""
    log("database", "SEED", "开始初始化种子数据...")
    seed_default_admin()
    seed_default_operator()
    # ── 后续种子函数在此添加 ──
    log("database", "SEED", "种子数据初始化完成")
