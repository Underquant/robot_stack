"""Turn-aware body-center pose hold contract."""

from __future__ import annotations

import importlib.util
from pathlib import Path


MODULE_PATH = (
    Path(__file__).resolve().parents[1]
    / ".."
    / "hl_ws"
    / "boustrophedon_navigation"
    / "boustrophedon_navigation"
    / "pose_smoothing.py"
).resolve()


def _helper():
    spec = importlib.util.spec_from_file_location("pose_smoothing_test", MODULE_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module.should_hold_turn_pose


def _decide(should_hold_turn_pose, **overrides):
    values = {
        "enabled": True,
        "running": True,
        "state": "TURN",
        "state_age_s": 0.1,
        "state_timeout_s": 2.0,
        "wheel_linear_mps": 0.0,
        "wheel_age_s": 0.1,
        "wheel_timeout_s": 2.0,
        "wheel_linear_max_mps": 0.04,
    }
    values.update(overrides)
    return should_hold_turn_pose(**values)


def test_holds_all_in_place_turn_states():
    fn = _helper()
    for state in ("GO_TURN", "TURN", "TURN_SETTLE", "TURN_WAIT"):
        assert _decide(fn, state=state) is True


def test_follow_and_manual_idle_are_never_held():
    fn = _helper()
    assert _decide(fn, state="FOLLOW") is False
    assert _decide(fn, state="IDLE", running=False) is False
    assert _decide(fn, enabled=False) is False


def test_stale_execution_state_releases_pose():
    fn = _helper()
    assert _decide(fn, state_age_s=2.1) is False


def test_fresh_wheel_translation_vetoes_hold():
    fn = _helper()
    assert _decide(fn, wheel_linear_mps=0.10) is False
    assert _decide(fn, wheel_linear_mps=0.03) is True


def test_missing_or_stale_wheel_feedback_does_not_disable_state_hold():
    fn = _helper()
    assert _decide(fn, wheel_linear_mps=0.50, wheel_age_s=3.0) is True
