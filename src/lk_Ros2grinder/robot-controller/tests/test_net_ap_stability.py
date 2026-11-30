"""Contracts for the field WiFi stability controls in deploy/net_ap.sh."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
NET_AP = ROOT / "deploy" / "net_ap.sh"


def _function_body(name: str) -> str:
    text = NET_AP.read_text(encoding="utf-8")
    start = text.index(f"{name}() {{")
    end = text.index("\n}\n", start) + len("\n}\n")
    return text[start:end]


def test_station_and_ap_disable_powersave_and_retry_forever():
    text = NET_AP.read_text(encoding="utf-8")

    assert "802-11-wireless.powersave 2" in text
    assert "connection.autoconnect-retries 0" in text
    assert "_sta_cmp_head 802-11-wireless.powersave \"2\"" in text
    assert '_cmp_head 802-11-wireless.powersave "2"' in text


def test_dhcp_recovery_waits_before_disrupting_the_link():
    body = _function_body("ensure_sta_ipv4")

    assert 'STA_IPV4_REAPPLY_AFTER="3"' in NET_AP.read_text(encoding="utf-8")
    assert "nmcli device reapply" in body
    assert "STA_IPV4_RECONNECT_AFTER" in body
    assert body.index("nmcli device reapply") < body.index('nmcli con down "$con"')
    assert "STA_IPV4_RECONNECT_COOLDOWN" in body


def test_ap_channel_rebuilds_are_serialized():
    dispatcher = _function_body("ap_follow_dispatcher_content")

    assert "flock -n 9" in dispatcher
    assert "sb-ap-reconfigure.lock" in dispatcher
    assert "obs_ch" in dispatcher


def test_script_has_valid_bash_syntax():
    bash = shutil.which("bash")
    if bash is None:
        pytest.skip("bash unavailable on this test host")
    if "WindowsApps" in bash:
        pytest.skip("WindowsApps bash stub cannot validate shell syntax")
    completed = subprocess.run(
        [bash, "-n", str(NET_AP)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
