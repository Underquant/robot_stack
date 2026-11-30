"""One job record file per completed job, while pause/resume keeps one file."""

from __future__ import annotations

import importlib.util
import io
import json
import sys
import types
from datetime import datetime as RealDateTime
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = (
    ROOT
    / "sbRosPackage"
    / "robot_path_follower"
    / "robot_path_follower"
    / "job_recorder.py"
)


def _load_module():
    package = types.ModuleType("robot_actions")
    package.__path__ = []
    paths = types.ModuleType("robot_actions.paths")
    paths.logs_dir = lambda: str(ROOT / "unused")
    previous_package = sys.modules.get("robot_actions")
    previous_paths = sys.modules.get("robot_actions.paths")
    sys.modules["robot_actions"] = package
    sys.modules["robot_actions.paths"] = paths
    try:
        spec = importlib.util.spec_from_file_location(
            "test_job_recorder_module", MODULE_PATH
        )
        module = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(module)
        return module
    finally:
        if previous_package is None:
            sys.modules.pop("robot_actions", None)
        else:
            sys.modules["robot_actions"] = previous_package
        if previous_paths is None:
            sys.modules.pop("robot_actions.paths", None)
        else:
            sys.modules["robot_actions.paths"] = previous_paths


def _recorder(module):
    class Recorder(module.JobRecorderMixin):
        pass

    recorder = Recorder()
    recorder._rec_fp = None
    recorder._rec_path = None
    recorder._rec_seq = 0
    recorder._rec_pts = 0
    recorder._rec_warned = False
    return recorder


def _events(path):
    return [
        json.loads(line)
        for line in Path(path).read_text(encoding="utf-8").splitlines()
        if line
    ]


def test_footer_write_failure_is_not_reported_as_success(
        tmp_path, monkeypatch, capsys):
    module = _load_module()
    recorder = _recorder(module)
    recorder._rec_path = str(tmp_path / "job.jsonl")
    recorder._rec_fp = io.StringIO()
    monkeypatch.setattr(recorder, "_rec_write", lambda obj: False)

    recorder._rec_close("cmd=stop")

    self_output = capsys.readouterr().out
    assert "[REC] 收尾" not in self_output
    assert recorder._rec_fp is None


def test_pause_and_resume_append_to_the_same_job_file(tmp_path, monkeypatch):
    module = _load_module()
    monkeypatch.setattr(module, "_REC_DIR", str(tmp_path))
    recorder = _recorder(module)

    recorder._rec_open("full_path")
    original = recorder._rec_path
    recorder._rec_plan([[0, 0], [1, 0]], "/full_path")
    recorder._rec_close("cmd=stop")
    recorder._rec_open("cmd=start")

    assert recorder._rec_path == original
    assert [event["t"] for event in _events(original)] == ["plan", "pause"]


def test_completed_job_is_sealed_even_after_pause_then_next_job_is_new_file(
    tmp_path, monkeypatch
):
    module = _load_module()
    monkeypatch.setattr(module, "_REC_DIR", str(tmp_path))

    moments = iter(
        (
            RealDateTime(2026, 10, 31, 8, 27, 18),
            RealDateTime(2026, 10, 31, 8, 46, 1),
        )
    )

    class FakeDateTime:
        @classmethod
        def now(cls):
            return next(moments)

    monkeypatch.setattr(module, "datetime", FakeDateTime)
    recorder = _recorder(module)

    recorder._rec_open("full_path")
    first = recorder._rec_path
    recorder._rec_plan([[0, 0], [1, 0]], "/full_path")
    recorder._rec_pts = 42
    recorder._rec_close("cmd=stop")

    # Completion arrives after the stop footer; an end marker must still be appended.
    recorder._rec_close("job_completed", reset=True)
    assert [event["t"] for event in _events(first)] == [
        "plan",
        "pause",
        "end",
    ]

    recorder._rec_open("full_path")
    assert recorder._rec_path != first
    assert recorder._rec_seq == 0
    assert recorder._rec_pts == 0
