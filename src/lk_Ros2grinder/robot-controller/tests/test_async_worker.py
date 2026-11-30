import asyncio

from sbkit.common.resilience.async_worker import retry_upload_loop
from sbkit.common.resilience.backoff import ExponentialBackoff


def test_retry_upload_loop_handles_results_and_exceptions():
    results = iter(["retry", RuntimeError("network"), "sent"])
    errors = []
    waits = []

    def execute():
        item = next(results)
        if isinstance(item, Exception):
            raise item
        return item

    async def fake_sleep(seconds):
        waits.append(seconds)

    backoff = ExponentialBackoff(initial_seconds=5, maximum_seconds=20)
    asyncio.run(
        retry_upload_loop(
            execute=execute,
            interval_seconds=10,
            backoff=backoff,
            on_error=errors.append,
            sleep=fake_sleep,
            max_rounds=3,
        )
    )

    assert waits == [5, 10, 10]
    assert len(errors) == 1
    assert isinstance(errors[0], RuntimeError)
