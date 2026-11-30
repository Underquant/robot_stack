from sbkit.common.runtime.durable_json_queue import DurableJsonQueue


class Clock:
    def __init__(self, now: float = 1000.0):
        self.now = now

    def __call__(self) -> float:
        return self.now


def make_queue(tmp_path, *, max_items=10, ttl_seconds=100, clock=None):
    logs = []
    queue = DurableJsonQueue(
        str(tmp_path / "queue.json"),
        name="测试",
        max_items=max_items,
        ttl_seconds=ttl_seconds,
        log_fn=lambda level, message: logs.append((level, message)),
        clock=clock or Clock(),
    )
    return queue, logs


def test_enqueue_is_idempotent_and_persistent(tmp_path):
    clock = Clock()
    queue, _ = make_queue(tmp_path, clock=clock)

    assert queue.enqueue("a", {"value": 1})
    assert not queue.enqueue("a", {"value": 2})
    assert queue.count() == 1
    assert queue.peek()["payload"] == {"value": 1}

    restored, _ = make_queue(tmp_path, clock=clock)
    assert restored.count() == 1
    assert restored.peek()["idem"] == "a"


def test_pop_only_matching_head(tmp_path):
    queue, _ = make_queue(tmp_path)
    queue.enqueue("a", {"value": 1})
    queue.enqueue("b", {"value": 2})

    assert not queue.pop_if_head("b")
    assert queue.pop_if_head("a")
    assert queue.peek()["idem"] == "b"


def test_overflow_drops_oldest(tmp_path):
    queue, logs = make_queue(tmp_path, max_items=2)
    queue.enqueue("a", {"value": 1})
    queue.enqueue("b", {"value": 2})
    queue.enqueue("c", {"value": 3})

    assert queue.count() == 2
    assert queue.peek()["idem"] == "b"
    assert any("丢弃最旧" in message for _, message in logs)


def test_expired_entries_are_removed_and_saved(tmp_path):
    clock = Clock()
    queue, logs = make_queue(tmp_path, ttl_seconds=10, clock=clock)
    queue.enqueue("old", {"value": 1})
    clock.now += 11
    queue.enqueue("new", {"value": 2})

    restored, _ = make_queue(tmp_path, ttl_seconds=10, clock=clock)
    assert restored.count() == 1
    assert restored.peek()["idem"] == "new"
    assert any("丢弃超期" in message for _, message in logs)
