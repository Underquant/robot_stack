from datetime import datetime, timezone

from sbkit.common.io.json_io import json_object, json_value
from sbkit.common.runtime.time_utils import to_local_iso


def test_json_value_handles_valid_invalid_and_non_text():
    assert json_value('{"a": 1}', {}) == {"a": 1}
    assert json_value("[1, 2]", []) == [1, 2]
    assert json_value("bad json", {"fallback": True}) == {"fallback": True}
    assert json_value("", {"fallback": True}) == {"fallback": True}
    assert json_value({"raw": True}, {}) == {"raw": True}
    assert json_value(b'{"raw": true}', {}) == {"raw": True}


def test_json_object_requires_object_result():
    assert json_object('{"a": 1}') == {"a": 1}
    assert json_object("[1, 2]", {"fallback": True}) == {"fallback": True}
    assert json_object("bad", {"fallback": True}) == {"fallback": True}


def test_to_local_iso_handles_datetime_and_invalid_text():
    value = datetime(2026, 10, 21, 8, 9, 10, 123456, tzinfo=timezone.utc)
    assert to_local_iso(value) == "2026-10-21T08:09:10.123+00:00"
    assert to_local_iso("not-a-time") == "not-a-time"
    assert to_local_iso("") == ""
