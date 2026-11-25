from rs_safety.guard_logic import Limits, limit, autonomy_allowed


def test_limit_accel():
    v, w = limit(2.0, 0.0, 0.0, 0.0, 0.1, Limits())
    assert abs(v - 0.1) < 1e-9 and w == 0.0


def test_gate():
    assert not autonomy_allowed(False, False, True, False, False)
    assert autonomy_allowed(True, False, False, False, False)
    assert not autonomy_allowed(True, True, True, True, False)
