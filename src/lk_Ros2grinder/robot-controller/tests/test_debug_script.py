import hashlib
import hmac
import json
import time

from app.services import debug_script
from sbRosMqtt.src.p13_debug_handler import handle_debug


def write_script(root, script_id="echo", body="print('hello')", timeout=5):
    directory = root
    directory.mkdir(parents=True, exist_ok=True)
    (directory / f"{script_id}.py").write_text(body, encoding="utf-8")
    (directory / "manifest.json").write_text(
        json.dumps({
            "version": 1,
            "scripts": [{
                "id": script_id,
                "file": f"{script_id}.py",
                "interpreter": "python",
                "timeout_s": timeout,
                "description": "test",
            }],
        }),
        encoding="utf-8",
    )
    return {
        "id": script_id,
        "file": f"{script_id}.py",
        "interpreter": "python",
        "timeout_s": timeout,
        "description": "test",
    }


def test_debug_script_allowlisted_execution(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOT_DEBUG_SCRIPT_DIR", str(tmp_path))
    row = write_script(tmp_path)

    assert debug_script.list_scripts() == [{
        "id": "echo",
        "description": "test",
        "timeout_s": 5,
    }]

    report = debug_script.execute_script(row, report_id="DBG1", request_id="mqtt-1")
    assert report["status"] == "success", report
    assert report["exit_code"] == 0
    assert report["stdout"].strip() == "hello"
    assert report["report_id"] == "DBG1"
    assert report["mqtt_request_id"] == "mqtt-1"


def test_debug_script_redacts_secrets(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOT_DEBUG_SCRIPT_DIR", str(tmp_path))
    row = write_script(
        tmp_path,
        body="print('platform_mqtt_pass: topsecret')\nprint('Authorization: Bearer abc123')",
    )

    report = debug_script.execute_script(row, report_id="DBG2")
    assert "topsecret" not in report["stdout"]
    assert "abc123" not in report["stdout"]
    assert "***" in report["stdout"]


def test_debug_script_rejects_manifest_path_escape(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOT_DEBUG_SCRIPT_DIR", str(tmp_path / "scripts"))
    (tmp_path / "scripts").mkdir()
    outside = tmp_path / "outside.sh"
    outside.write_text("printf outside\n", encoding="utf-8")
    row = {
        "id": "bad",
        "file": "../outside.sh",
        "interpreter": "bash",
        "timeout_s": 5,
    }

    script, _ = debug_script._resolve_script(row) or (None, None)
    assert script is None


def test_debug_mqtt_list_and_unknown_run(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOT_DEBUG_SCRIPT_DIR", str(tmp_path))
    write_script(tmp_path)

    listed = handle_debug(
        {"action": "debug", "cmd": "list"},
        "/sys/900879527817206/rrpc/request/mqtt-1",
    )
    assert listed["status"] == "ok"
    assert listed["scripts"][0]["id"] == "echo"

    missing = handle_debug(
        {"action": "debug", "cmd": "run", "script": "not-found"},
        "/sys/900879527817206/rrpc/request/mqtt-2",
    )
    assert missing["status"] == "error"
    assert missing["code"] == 400


def sign_custom(secret, script_type, content, timestamp, nonce):
    digest = hashlib.sha256(content.encode()).hexdigest()
    message = f"{script_type}\n{timestamp}\n{nonce}\n{digest}"
    return hmac.new(secret.encode(), message.encode(), hashlib.sha256).hexdigest()


def test_custom_script_hmac_and_replay_guard(monkeypatch):
    monkeypatch.setattr(debug_script, "custom_enabled", lambda: True)
    monkeypatch.setenv("ROBOT_DEBUG_SCRIPT_CUSTOM_SECRET", "test-secret")
    timestamp = int(time.time())
    nonce = "nonce-12345678"
    content = "print('custom')"
    signature = sign_custom("test-secret", "python", content, timestamp, nonce)

    assert debug_script.verify_custom_request(
        script_type="python",
        content=content,
        timestamp=timestamp,
        nonce=nonce,
        signature=signature,
    ) == (True, "")
    valid, message = debug_script.verify_custom_request(
        script_type="python",
        content=content,
        timestamp=timestamp,
        nonce=nonce,
        signature=signature,
    )
    assert not valid
    assert "nonce" in message


def test_custom_script_rejects_bad_signature(monkeypatch):
    monkeypatch.setattr(debug_script, "custom_enabled", lambda: True)
    monkeypatch.setenv("ROBOT_DEBUG_SCRIPT_CUSTOM_SECRET", "test-secret")
    valid, message = debug_script.verify_custom_request(
        script_type="bash",
        content="echo hi",
        timestamp=int(time.time()),
        nonce="nonce-abcdefgh",
        signature="bad",
    )
    assert not valid
    assert "signature" in message


def test_custom_script_executes_from_temporary_file(monkeypatch, tmp_path):
    monkeypatch.setenv("ROBOT_DEBUG_SCRIPT_DIR", str(tmp_path))
    row = {
        "id": "custom",
        "interpreter": "python",
        "timeout_s": 5,
        "content": "print('temporary custom')",
    }
    report = debug_script.execute_script(row, report_id="DBG-CUSTOM")
    assert report["status"] == "success", report
    assert report["script"] == "custom"
    assert report["script_sha256"]
    assert "temporary custom" in report["stdout"]
