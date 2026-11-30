import pytest

from sbkit.common.resilience.backoff import ExponentialBackoff


def test_backoff_grows_caps_and_resets():
    policy = ExponentialBackoff(initial_seconds=5, maximum_seconds=20)

    assert policy.next_delay(retry=True, success_interval=10) == 5
    assert policy.next_delay(retry=True, success_interval=10) == 10
    assert policy.next_delay(retry=True, success_interval=10) == 20
    assert policy.next_delay(retry=True, success_interval=10) == 20

    assert policy.next_delay(retry=False, success_interval=7) == 7
    assert policy.next_delay(retry=True, success_interval=10) == 5


def test_backoff_rejects_invalid_configuration():
    with pytest.raises(ValueError):
        ExponentialBackoff(initial_seconds=0, maximum_seconds=10)
    with pytest.raises(ValueError):
        ExponentialBackoff(initial_seconds=10, maximum_seconds=5)
    with pytest.raises(ValueError):
        ExponentialBackoff(initial_seconds=1, maximum_seconds=5, factor=1)
