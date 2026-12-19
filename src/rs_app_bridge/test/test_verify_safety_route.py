"""管理口令二次确认 /auth/verify-safety 回归（api-usage.md §2.5）。

默认口令 989898；App 传 MD5(明文)，curl 可传明文。成功 status=success，
错误 401（noKickOn401 不踢登录），连续错误达上限锁定 60s 回 429。
"""
import pytest

pytest.importorskip('fastapi')
from fastapi import FastAPI  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402

from rs_app_bridge.auth_store import md5_hex  # noqa: E402
from rs_app_bridge.routes import auth  # noqa: E402


@pytest.fixture()
def client(tmp_path, monkeypatch):
    monkeypatch.setenv('RS_APP_BRIDGE_DB', str(tmp_path / 'u.db'))
    monkeypatch.delenv('RS_APP_BRIDGE_SAFETY_PASSWORD', raising=False)
    from rs_app_bridge import auth_store
    monkeypatch.setattr(auth_store, '_store', None)
    # 每个用例独立重置限流状态，避免相互干扰
    monkeypatch.setattr(auth, '_safety_failures', 0)
    monkeypatch.setattr(auth, '_safety_locked_until', 0.0)
    fa = FastAPI()
    fa.include_router(auth.router)
    return TestClient(fa)


def _post(client, password):
    return client.post('/api/v1/auth/verify-safety', json={'password': password})


def test_default_password_via_md5(client):
    """App 契约：明文 989898 做 MD5 提交，应验证通过。"""
    r = _post(client, md5_hex('989898'))
    assert r.status_code == 200
    assert r.json()['status'] == 'success'


def test_default_password_via_plaintext(client):
    """curl 调试：直接传明文 989898，也应通过（normalize_password 统一处理）。"""
    r = _post(client, '989898')
    assert r.status_code == 200
    assert r.json()['status'] == 'success'


def test_wrong_password_returns_401(client):
    r = _post(client, md5_hex('wrong'))
    assert r.status_code == 401
    assert r.json()['status'] == 'error'
    assert '管理口令错误' in r.json()['message']


def test_empty_password_returns_401(client):
    r = _post(client, '')
    assert r.status_code == 401
    assert r.json()['status'] == 'error'


def test_env_override(client, monkeypatch):
    """环境变量可覆盖默认口令；旧默认口令随之失效。"""
    monkeypatch.setenv('RS_APP_BRIDGE_SAFETY_PASSWORD', 'custom-pass')
    assert _post(client, md5_hex('custom-pass')).json()['status'] == 'success'
    assert _post(client, md5_hex('989898')).status_code == 401


def test_repeated_failures_lock_429(client, monkeypatch):
    """连续错误达上限锁定 60s，期间正确口令也被 429 拒绝。"""
    monkeypatch.setattr(auth, '_SAFETY_MAX_FAILURES', 3)
    # 前 2 次错误返回 401；第 3 次达到上限，触发锁定并返回 429
    for _ in range(2):
        assert _post(client, md5_hex('bad')).status_code == 401
    assert _post(client, md5_hex('bad')).status_code == 429
    # 锁定期内正确口令也被拒
    r = _post(client, md5_hex('989898'))
    assert r.status_code == 429
    assert r.json()['status'] == 'error'


def test_success_resets_failure_counter(client, monkeypatch):
    """输对一次后错误计数清零，不会因之前的零散错误被锁。"""
    monkeypatch.setattr(auth, '_SAFETY_MAX_FAILURES', 3)
    assert _post(client, md5_hex('bad')).status_code == 401
    assert _post(client, md5_hex('989898')).json()['status'] == 'success'
    # 清零后再错 2 次（未达上限 3），仍不锁，正确口令可过
    assert _post(client, md5_hex('bad')).status_code == 401
    assert _post(client, md5_hex('bad')).status_code == 401
    assert _post(client, md5_hex('989898')).json()['status'] == 'success'
