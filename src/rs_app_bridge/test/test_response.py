from rs_app_bridge.response import err_result, ok_result


def test_shape_matches_vendor():
    assert ok_result({'a': 1}, 'done') == {'status': 'success', 'message': 'done', 'data': {'a': 1}}
    assert ok_result() == {'status': 'success', 'message': 'success'}
    assert err_result('x') == {'status': 'error', 'message': 'x'}
