from app.services import debug_report


class Queue:
    def __init__(self):
        self.item = {"idem": "DBG1", "payload": {"report_id": "DBG1"}}
        self.popped = []

    def peek(self):
        return self.item

    def pop_if_head(self, report_id):
        self.popped.append(report_id)
        self.item = None
        return True


def test_debug_report_posts_and_acknowledges(monkeypatch):
    queue = Queue()
    monkeypatch.setattr(debug_report, "_queue", queue)
    monkeypatch.setattr(debug_report, "current_token", lambda: "token")
    monkeypatch.setattr(debug_report, "_attempt", debug_report.UploadAttemptState())
    monkeypatch.setattr(
        debug_report,
        "_post_report",
        lambda body, token: (200, {"success": True}),
    )

    assert debug_report._send_once() == "sent"
    assert queue.popped == ["DBG1"]
