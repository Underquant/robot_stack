from rs_safety.guard_logic import autonomy_allowed


def test_gate():
    assert not autonomy_allowed(False, False, True, False, False)
    assert autonomy_allowed(True, False, False, False, False)
    assert not autonomy_allowed(True, True, True, True, False)
