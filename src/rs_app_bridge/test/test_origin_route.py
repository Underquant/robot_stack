"""回归：POST /slam/origin —— 手动设原点后必须等真正定位成功才回成功。

要点：
  - 发布 /initialpose 后轮询 localization/status，TRACKING+ready 才回 status=success；
  - 超时（未进入 TRACKING）回 status=error，避免「后端没定位、App 已弹成功」的假成功；
  - 成功响应带契约字段 {localized, map_name, x, y, yaw, confidence, auto_searched, source}；
  - 无 initialpose 订阅者时立即报错，不进入等待；
  - hint 连续失败（localization/hint_failed=true，本轮新信号）立即返回失败并提示重新匹配；
  - 上一轮残留的 hint_failed=true（age 很大，早于本轮请求）不误判本轮失败。
"""
import asyncio
import types

import pytest

pytest.importorskip('fastapi')

from rs_app_bridge.routes import localization  # noqa: E402


def _fake_status(state, ready, confidence=95.0, source='gicp_tracking'):
    return types.SimpleNamespace(state=state, ready=ready,
                                 confidence=confidence, source=source)


def _make_node(status_states, subscriber_count=1, hint=None):
    """status_states: 依次被 get_latest('localization/status') 读到的 status 列表。
    hint: 可选 (data_bool, age_sec)，模拟 localization/hint_failed 缓存值。"""
    calls = {'published': 0, 'status_reads': 0}

    def get_latest(key, max_age=None):
        if key == 'localization/status':
            i = min(calls['status_reads'], len(status_states) - 1)
            calls['status_reads'] += 1
            return (status_states[i], 0.0)
        if key == 'localization/state':
            return None
        if key == 'localization/ready':
            return None
        if key == 'localization/hint_failed' and hint is not None:
            return (types.SimpleNamespace(data=hint[0]), hint[1])
        return None

    node = types.SimpleNamespace(
        count_subscribers=lambda _t: subscriber_count,
        initialpose_pub=types.SimpleNamespace(
            publish=lambda _m: calls.__setitem__('published', calls['published'] + 1)),
        get_latest=get_latest,
    )
    return node, calls


def _run(node, monkeypatch, timeout=0.01, poll=0.001):
    monkeypatch.setattr(localization, 'ORIGIN_WAIT_TIMEOUT_S', timeout)
    monkeypatch.setattr(localization, 'ORIGIN_WAIT_POLL_S', poll)
    monkeypatch.setattr(localization, 'ros_bridge',
                        types.SimpleNamespace(node=node))
    monkeypatch.setattr(localization.ms, 'selected', lambda: 'test_map')
    return asyncio.run(localization.set_origin(
        {'map_name': 'test_map', 'x': 1.0, 'y': 2.0, 'theta': 0.5}))


def test_origin_waits_for_tracking_then_succeeds(monkeypatch):
    # 前两次 INITIALIZING，第三次 TRACKING -> 应等到成功
    node, calls = _make_node([
        _fake_status('INITIALIZING', False, 0.0, 'none'),
        _fake_status('INITIALIZING', False, 0.0, 'none'),
        _fake_status('TRACKING', True, 95.0),
    ])
    resp = _run(node, monkeypatch, timeout=1.0, poll=0.001)
    assert resp['status'] == 'success'
    assert resp['data']['localized'] is True
    assert resp['data']['map_name'] == 'test_map'
    assert resp['data']['source'] == 'manual'
    assert resp['data']['confidence'] == 95.0
    assert calls['published'] == 1


def test_origin_timeout_returns_error(monkeypatch):
    node, calls = _make_node([_fake_status('INITIALIZING', False, 0.0, 'none')])
    resp = _run(node, monkeypatch, timeout=0.01, poll=0.001)
    assert resp['status'] == 'error'          # App 据此判失败，不弹「定位成功」
    assert resp['data']['localized'] is False
    assert 'INITIALIZING' in resp['message']
    assert calls['published'] == 1


def test_origin_no_subscriber_rejects_immediately(monkeypatch):
    node, calls = _make_node([_fake_status('TRACKING', True)], subscriber_count=0)
    resp = _run(node, monkeypatch)
    assert resp['status'] == 'error'
    assert calls['published'] == 0           # 没订阅者就不该发 initialpose


def test_origin_hint_failed_returns_fast(monkeypatch):
    # hint_failed=true 且在本轮请求之后到达（age=0）-> 立即失败，文案提示重新手动匹配
    node, calls = _make_node(
        [_fake_status('INITIALIZING', False, 0.0, 'none')], hint=(True, 0.0))
    resp = _run(node, monkeypatch, timeout=1.0, poll=0.001)
    assert resp['status'] == 'error'
    assert resp['data']['localized'] is False
    assert resp['data']['reason'] == 'hint_failed'
    assert '重新手动匹配' in resp['message']
    assert calls['published'] == 1


def test_origin_stale_hint_failed_not_misjudged(monkeypatch):
    # 上一轮残留的 hint_failed=true（age=100s，早于本轮请求）-> 不算本轮失败，
    # 应继续等到超时（reason=timeout），避免上一轮的失败信号误杀本轮
    node, calls = _make_node(
        [_fake_status('INITIALIZING', False, 0.0, 'none')], hint=(True, 100.0))
    resp = _run(node, monkeypatch, timeout=0.01, poll=0.001)
    assert resp['status'] == 'error'
    assert resp['data']['reason'] == 'timeout'
