"""基础健全性测试：确认路由模块能正常 import（不需要真的起 ROS 节点）。
真正的集成测试（起 rclpy 节点 + TestClient 打接口）留给有 ROS 环境的 CI。
"""
import importlib


def test_modules_importable():
    for name in (
        'rs_app_bridge.response',
        'rs_app_bridge.msg_convert',
    ):
        importlib.import_module(name)


def test_ok_err_result_shape():
    from rs_app_bridge.response import err_result, ok_result
    ok = ok_result({'a': 1}, message='done')
    assert ok == {'status': 'ok', 'data': {'a': 1}, 'message': 'done'}
    err = err_result('bad')
    assert err['status'] == 'error'
    assert err['message'] == 'bad'
