"""账户存储：SQLite（标准库，无额外依赖）。

- 数据库路径：环境变量 RS_APP_BRIDGE_DB，默认 ~/.rs_app_bridge/users.db
- 密码：与参考实现一致，App 端先做 MD5（32位十六进制）再提交；后端对 MD5 值
  再做 PBKDF2-SHA256 加盐存储。为方便 curl 调试，登录时若收到的不是 MD5 串，
  会先在后端算一次 MD5（等价于前端做的那一步）。
- 角色：1=管理员 2=操作员 3=只读
- 首次启动且没有任何管理员时，自动创建默认管理员 admin / admin123（请尽快修改）。
  旧库里仍是历史弱密码 admin 的默认账户会在启动时自动升级；已自定义密码的不动。
"""
import hashlib
import hmac
import os
import re
import secrets
import sqlite3
import threading
import time

ROLE_ADMIN, ROLE_OPERATOR, ROLE_READONLY = 1, 2, 3
VALID_ROLES = (ROLE_ADMIN, ROLE_OPERATOR, ROLE_READONLY)
DEFAULT_ADMIN_USER = 'admin'
DEFAULT_ADMIN_PASSWORD = 'admin123'
_LEGACY_ADMIN_PASSWORD = 'admin'  # 历史默认值，仅用于识别需要升级的旧账户
_PBKDF2_ROUNDS = 100_000
_MD5_RE = re.compile(r'^[0-9a-fA-F]{32}$')


def md5_hex(s: str) -> str:
    return hashlib.md5(s.encode('utf-8')).hexdigest()


def normalize_password(pw: str) -> str:
    """统一成小写 MD5 串（App 已经做过 MD5 的原样使用）。"""
    return pw.lower() if _MD5_RE.match(pw or '') else md5_hex(pw or '')


def _hash(md5pw: str, salt: bytes = None) -> str:
    salt = salt or secrets.token_bytes(16)
    dk = hashlib.pbkdf2_hmac('sha256', md5pw.encode(), salt, _PBKDF2_ROUNDS)
    return f'pbkdf2${_PBKDF2_ROUNDS}${salt.hex()}${dk.hex()}'


def _verify(md5pw: str, stored: str) -> bool:
    try:
        _, rounds, salt, dk = stored.split('$')
        calc = hashlib.pbkdf2_hmac('sha256', md5pw.encode(), bytes.fromhex(salt), int(rounds))
        return hmac.compare_digest(calc.hex(), dk)
    except Exception:
        return False


class AuthStore:
    def __init__(self, path: str = None):
        self.path = path or os.environ.get(
            'RS_APP_BRIDGE_DB', os.path.expanduser('~/.rs_app_bridge/users.db'))
        if self.path != ':memory:':
            os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        self._lock = threading.Lock()
        self._db = sqlite3.connect(self.path, check_same_thread=False)
        self._db.row_factory = sqlite3.Row
        with self._lock, self._db:
            self._db.executescript('''
            CREATE TABLE IF NOT EXISTS users(
              id INTEGER PRIMARY KEY AUTOINCREMENT,
              username TEXT UNIQUE NOT NULL,
              password_hash TEXT NOT NULL,
              nickname TEXT,
              role INTEGER NOT NULL DEFAULT 2,
              status INTEGER NOT NULL DEFAULT 1,
              created_at REAL, updated_at REAL);
            ''')
        self.seed_default_admin()

    # ---------- users ----------
    def seed_default_admin(self) -> bool:
        """首次启动且没有管理员时创建默认管理员；返回是否新建。

        兼容旧库：若默认 admin 账户仍是历史弱密码 admin，自动升级到当前默认密码；
        用户已自定义密码则不覆盖。
        """
        with self._lock:
            row = self._db.execute(
                'SELECT * FROM users WHERE role=? OR username=?',
                (ROLE_ADMIN, DEFAULT_ADMIN_USER)).fetchone()
        if row:
            if row['username'] == DEFAULT_ADMIN_USER and self.check_password(row, _LEGACY_ADMIN_PASSWORD):
                self.update_user(row['id'], password=DEFAULT_ADMIN_PASSWORD)
            return False
        self.create_user(DEFAULT_ADMIN_USER, DEFAULT_ADMIN_PASSWORD, '管理员', ROLE_ADMIN)
        return True

    @staticmethod
    def to_dict(r) -> dict:
        return {'id': r['id'], 'user_id': r['id'], 'username': r['username'], 'nickname': r['nickname'],
                'role': r['role'], 'status': r['status'],
                'created_at': r['created_at'], 'updated_at': r['updated_at']}

    def get(self, user_id: int):
        with self._lock:
            return self._db.execute('SELECT * FROM users WHERE id=?', (user_id,)).fetchone()

    def get_by_name(self, username: str):
        with self._lock:
            return self._db.execute('SELECT * FROM users WHERE username=?', (username,)).fetchone()

    def list(self):
        with self._lock:
            return self._db.execute('SELECT * FROM users ORDER BY id').fetchall()

    def create_user(self, username, password, nickname=None, role=ROLE_OPERATOR):
        now = time.time()
        with self._lock, self._db:
            cur = self._db.execute(
                'INSERT INTO users(username,password_hash,nickname,role,status,created_at,updated_at)'
                ' VALUES(?,?,?,?,1,?,?)',
                (username, _hash(normalize_password(password)), nickname or username, role, now, now))
            return cur.lastrowid

    def update_user(self, user_id, **fields):
        sets, vals = [], []
        for k in ('nickname', 'role', 'status', 'username'):
            if k in fields and fields[k] is not None:
                sets.append(f'{k}=?'); vals.append(fields[k])
        if fields.get('password'):
            sets.append('password_hash=?'); vals.append(_hash(normalize_password(fields['password'])))
        if not sets:
            return
        sets.append('updated_at=?'); vals.append(time.time())
        with self._lock, self._db:
            self._db.execute(f'UPDATE users SET {",".join(sets)} WHERE id=?', (*vals, user_id))

    def delete_user(self, user_id):
        with self._lock, self._db:
            self._db.execute('DELETE FROM users WHERE id=?', (user_id,))

    def check_password(self, row, password) -> bool:
        return _verify(normalize_password(password), row['password_hash'])


# 管理口令（二次确认 /verify-safety）：独立于登录密码，默认明文 989898。
# 环境变量 RS_APP_BRIDGE_SAFETY_PASSWORD 可覆盖，值可以是明文或 MD5 串（normalize_password 统一处理）。
# App 按契约传 md5(明文)；curl 调试可直接传明文。
DEFAULT_SAFETY_PASSWORD = '989898'
_SAFETY_PASSWORD_ENV = 'RS_APP_BRIDGE_SAFETY_PASSWORD'


def safety_password_ok(password: str) -> bool:
    """校验管理口令：App 传 32 位 MD5 串，curl 可传明文，二者等价。"""
    if not isinstance(password, str) or not password:
        return False
    expected = os.environ.get(_SAFETY_PASSWORD_ENV, DEFAULT_SAFETY_PASSWORD)
    return hmac.compare_digest(normalize_password(password), normalize_password(expected))


_store = None


def store() -> AuthStore:
    global _store
    if _store is None:
        _store = AuthStore()
    return _store
