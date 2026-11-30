from pathlib import Path

from robot_actions.loc_health import (
    LOC_FAIL,
    LOC_FOLLOWING_DR,
    LOC_GOOD,
    STATE_DEGRADED,
    STATE_HEALTHY,
    STATE_LOST,
    assess_localization,
)


def assess(**overrides):
    values = {
        "confidence_percent": 30,
        "confidence_time": 9.5,
        "loc_status": LOC_GOOD,
        "loc_status_time": 9.5,
        "now": 10.0,
        "min_confidence_percent": 50,
    }
    values.update(overrides)
    return assess_localization(**values)


def test_lightning_fail_remains_lost():
    health = assess(confidence_percent=95, loc_status=LOC_FAIL)
    assert health.state == STATE_LOST
    assert health.reason == "loc_fail"
    assert not health.can_start


def test_stale_lightning_status_remains_lost():
    health = assess(
        confidence_percent=95,
        confidence_time=9.9,
        loc_status_time=5.0,
    )
    assert health.state == STATE_LOST
    assert health.reason == "loc_status_stale"
    assert not health.can_start


def test_missing_lightning_signals_remain_lost():
    health = assess(
        confidence_percent=0,
        confidence_time=0.0,
        loc_status=None,
        loc_status_time=0.0,
    )
    assert health.state == STATE_LOST
    assert health.reason == "signals_stale"
    assert not health.can_start


def test_good_status_does_not_override_low_task_confidence():
    health = assess()
    assert health.state == STATE_DEGRADED
    assert health.reason == "confidence_low"
    assert not health.can_start


def test_following_dr_is_degraded_not_healthy():
    health = assess(confidence_percent=95, loc_status=LOC_FOLLOWING_DR)
    assert health.state == STATE_DEGRADED
    assert health.source == "dr"


def test_fail_is_lost_even_with_high_cached_confidence():
    health = assess(confidence_percent=95, loc_status=LOC_FAIL)

    assert health.state == STATE_LOST
    assert health.reason == "loc_fail"


def test_stale_loc_status_is_lost_even_with_high_cached_confidence():
    health = assess(
        confidence_percent=95,
        confidence_time=9.9,
        loc_status_time=5.0,
    )

    assert health.state == STATE_LOST
    assert health.reason == "loc_status_stale"


def test_legacy_lightning_falls_back_to_fresh_confidence():
    health = assess(
        confidence_percent=80,
        loc_status=None,
        loc_status_time=0.0,
    )
    assert health.state == STATE_HEALTHY
    assert health.source == "lidar_legacy"


def test_stale_confidence_does_not_make_good_status_healthy():
    health = assess(confidence_time=5.0)

    assert health.state != STATE_HEALTHY


def test_wall_matching_is_not_in_the_control_pose_chain():
    root = Path(__file__).resolve().parents[1]
    common = root.parents[1] / "Common/python/sbkit/ros"
    odom_offset = (
        root.parent
        / "hl_ws/boustrophedon_navigation/boustrophedon_navigation/odom_offset.py"
    ).read_text(encoding="utf-8")
    robot_ops = (common / "utils/robot_ops.py").read_text(encoding="utf-8")
    robot_utils = (common / "state/robot_utils.py").read_text(encoding="utf-8")

    assert "/wall_loc/pose" not in odom_offset
    assert "wall_loc_enabled" not in odom_offset
    assert "wall_loc_ok" not in robot_ops
    assert "wall_loc_ok" not in robot_utils
    assert "wall_loc" not in robot_utils
