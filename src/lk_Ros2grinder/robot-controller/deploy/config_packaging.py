"""Sanitize runtime configuration before it enters a distributable package."""

from __future__ import annotations

import re
from pathlib import Path

import yaml


# Values that must never be inherited by a newly installed device.
SECRET_CONFIG_KEYS = (
    "platform_mqtt_user",
    "platform_mqtt_pass",
    "platform_device_secret",
    "platform_log_token",
)

# Generic factory values. Product defaults such as robot_type, lidar_type,
# network endpoints, lidar addressing and the product-wide AMap key remain
# untouched so WiFi fallback positioning keeps working out of the box.
GENERIC_CONFIG_VALUES = {
    "device_id": '"car_001"',
    "device_no": '""',
    "robot_name": '"研磨机器人"',
    "robot_model": '"SB-AGV-001"',
    **{key: '""' for key in SECRET_CONFIG_KEYS},
}

GENERIC_CONFIG_DEFAULTS = {
    "device_id": "car_001",
    "device_no": "",
    "robot_name": "研磨机器人",
    "robot_model": "SB-AGV-001",
}


def _replace_yaml_scalar(text: str, key: str, replacement: str) -> tuple[str, bool]:
    pattern = re.compile(
        rf"(?m)^(?P<prefix>[ \t]*{re.escape(key)}[ \t]*:[ \t]*)(?!\n)"
        rf"(?P<value>[^\r\n#]*?)(?P<suffix>[ \t]*(?:#.*)?)$"
    )
    match = pattern.search(text)
    if not match:
        return text, False
    updated = text[: match.start("value")] + replacement + text[match.end("value") :]
    return updated, updated != text


def sanitize_config_file(path: str | Path) -> list[str]:
    """Reset device identity and secrets while preserving comments/formatting."""

    config_path = Path(path)
    text = config_path.read_text(encoding="utf-8")
    changed = []
    for key, replacement in GENERIC_CONFIG_VALUES.items():
        text, did_change = _replace_yaml_scalar(text, key, replacement)
        if did_change:
            changed.append(key)
    config_path.write_text(text, encoding="utf-8", newline="\n")
    return changed


def find_nonempty_secret_values(path_or_bytes) -> list[str]:
    """Return secret key names that still contain values."""

    if isinstance(path_or_bytes, (bytes, bytearray)):
        raw = bytes(path_or_bytes)
    else:
        raw = Path(path_or_bytes).read_bytes()
    config = yaml.safe_load(raw) or {}
    return [key for key in SECRET_CONFIG_KEYS if config.get(key)]


def find_non_generic_identity_values(path_or_bytes) -> list[str]:
    """Return identity keys that were not reset to factory defaults."""

    if isinstance(path_or_bytes, (bytes, bytearray)):
        raw = bytes(path_or_bytes)
    else:
        raw = Path(path_or_bytes).read_bytes()
    config = yaml.safe_load(raw) or {}
    return [
        key
        for key, expected in GENERIC_CONFIG_DEFAULTS.items()
        if str(config.get(key, "") or "") != expected
    ]
