import importlib.util
import json
import os

_HERE = os.path.dirname(os.path.abspath(__file__))
_PACKAGE_ROOT = os.path.join(
    os.path.dirname(_HERE), "sbRosPackage", "robot_actions", "robot_actions"
)


def load_module(name, filename):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(_PACKAGE_ROOT, filename)
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_atomic_io = load_module("test_robot_actions_atomic_io", "atomic_io.py")
_json_codec = load_module("test_robot_actions_json_codec", "json_codec.py")

atomic_write_json = _atomic_io.atomic_write_json
atomic_write_text = _atomic_io.atomic_write_text
dumps_json = _json_codec.dumps_json
loads_object = _json_codec.loads_object
read_json_file = _json_codec.read_json_file


def test_atomic_write_text_replaces_without_leaving_temp(tmp_path):
    target = tmp_path / "state.txt"
    target.write_text("old", encoding="utf-8")

    atomic_write_text(str(target), "new")

    assert target.read_text(encoding="utf-8") == "new"
    assert not (tmp_path / "state.txt.tmp").exists()


def test_atomic_write_json_is_utf8_and_readable(tmp_path):
    target = tmp_path / "state.json"
    atomic_write_json(str(target), {"name": "研磨机", "ok": True}, indent=2)

    assert json.loads(target.read_text(encoding="utf-8")) == {
        "name": "研磨机",
        "ok": True,
    }
    assert "研磨机" in target.read_text(encoding="utf-8")
    assert read_json_file(str(target)) == {"name": "研磨机", "ok": True}


def test_json_codec_handles_invalid_and_non_object_values(tmp_path):
    assert loads_object('{"from": 2}') == {"from": 2}
    assert loads_object("bad", {"fallback": True}) == {"fallback": True}
    assert loads_object("[1, 2]", {"fallback": True}) == {"fallback": True}

    bad_file = tmp_path / "bad.json"
    bad_file.write_text("{", encoding="utf-8")
    assert read_json_file(str(bad_file), {"fallback": True}) == {"fallback": True}
    assert dumps_json({"name": "研磨机"}) == '{"name": "研磨机"}'
