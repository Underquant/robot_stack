"""Location primitives shared by robot controllers.

This module owns NMEA parsing, provider fallback and NetworkManager scan
normalisation. Modem AT commands and cloud-provider keys remain application
configuration.
"""

from __future__ import annotations

import logging
import math
import re
import subprocess
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Any

logger = logging.getLogger(__name__)

_MAC_PATTERN = r"(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}"


@dataclass(frozen=True)
class LocationFix:
    latitude: float
    longitude: float
    source: str = ""

    @property
    def tuple(self) -> tuple[float, float]:
        return self.latitude, self.longitude


def valid_coordinate(latitude: float, longitude: float) -> bool:
    return (
        -90 <= latitude <= 90
        and -180 <= longitude <= 180
        and not (latitude == 0 and longitude == 0)
    )


def _nmea_degrees(raw: str, digits: int) -> float:
    text = str(raw or "").strip()
    if not text or len(text) <= digits:
        raise ValueError("NMEA 经纬度字段不完整")
    return float(text[:digits]) + float(text[digits:]) / 60.0


def _nmea_checksum_ok(body: str, expected: str) -> bool:
    value = 0
    for char in body:
        value ^= ord(char)
    return expected.strip().upper() == f"{value:02X}"


def _nmea_latlon(
    lat_raw: str,
    north_south: str,
    lon_raw: str,
    east_west: str,
) -> tuple[float, float] | None:
    north_south = north_south.strip().upper()
    east_west = east_west.strip().upper()
    if north_south not in ("N", "S") or east_west not in ("E", "W"):
        return None
    try:
        latitude = _nmea_degrees(lat_raw, 2)
        longitude = _nmea_degrees(lon_raw, 3)
    except ValueError:
        return None
    if north_south == "S":
        latitude = -latitude
    if east_west == "W":
        longitude = -longitude
    return (latitude, longitude) if valid_coordinate(latitude, longitude) else None


def parse_nmea_fix(line: str | bytes) -> LocationFix | None:
    """Parse a valid GGA or RMC sentence."""

    if isinstance(line, bytes):
        text = line.decode("ascii", "ignore").strip()
    else:
        text = str(line).strip()
    if not text.startswith("$"):
        return None
    body, separator, checksum = text[1:].partition("*")
    if separator and not _nmea_checksum_ok(body, checksum):
        return None
    fields = body.split(",")
    kind = fields[0][2:] if len(fields[0]) >= 5 else ""
    if kind == "RMC" and len(fields) >= 7:
        if fields[2].strip().upper() != "A":
            return None
        position = _nmea_latlon(fields[3], fields[4], fields[5], fields[6])
        return (
            LocationFix(position[0], position[1], "nmea_rmc")
            if position is not None
            else None
        )
    if kind == "GGA" and len(fields) >= 7:
        if fields[6].strip() in ("", "0"):
            return None
        position = _nmea_latlon(fields[2], fields[3], fields[4], fields[5])
        return (
            LocationFix(position[0], position[1], "nmea_gga")
            if position is not None
            else None
        )
    return None


def split_nmcli_line(line: str) -> list[str]:
    fields: list[str] = []
    current: list[str] = []
    escaped = False
    for char in line:
        if escaped:
            current.append(char)
            escaped = False
        elif char == "\\":
            escaped = True
        elif char == ":":
            fields.append("".join(current))
            current = []
        else:
            current.append(char)
    fields.append("".join(current))
    return fields


def wifi_signal_to_dbm(raw: str | int | float) -> int:
    """Convert nmcli 0..100 quality to the dBm range expected by location APIs."""

    try:
        percent = float(raw)
    except (TypeError, ValueError, OverflowError):
        percent = 0.0
    if not math.isfinite(percent):
        percent = 100.0 if percent > 0 else 0.0
    percent = min(100.0, max(0.0, percent))
    dbm = int(round(percent / 2.0 - 100))
    return max(-100, min(-30, dbm))


def scan_wifi_access_points(
    *,
    iface: str = "",
    timeout: float = 6.0,
    runner: Callable[..., Any] | None = None,
) -> tuple[str, list[str]]:
    """Scan nearby APs and return ``(current, others)`` provider-ready entries."""

    command = ["nmcli", "-t", "-f", "IN-USE,BSSID,SIGNAL,SSID", "dev", "wifi", "list"]
    if iface:
        command.extend(("ifname", iface))
    try:
        if runner is None:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=timeout,
            )
        else:
            result = runner(command, timeout)
    except (OSError, subprocess.SubprocessError) as exc:
        logger.debug("WiFi 扫描失败，跳过网络定位: %s", exc)
        return "", []
    if hasattr(result, "returncode"):
        returncode = getattr(result, "returncode")
        stdout = getattr(result, "stdout", "")
    else:
        returncode, stdout = result[0], result[1]
    if returncode != 0:
        logger.debug("WiFi 扫描异常退出: %s", returncode)
        return "", []

    mac_re = re.compile(rf"^{_MAC_PATTERN}$")
    current = ""
    others: list[str] = []
    for line in str(stdout).splitlines():
        fields = split_nmcli_line(line)
        if len(fields) < 4 or not mac_re.match(fields[1]):
            continue
        entry = f"{fields[1]},{wifi_signal_to_dbm(fields[2])},{fields[3]},0"
        if fields[0].strip():
            current = entry
        else:
            others.append(entry)
    return current, others


class LocationResolver:
    """Try ordered providers and return the first valid coordinate."""

    def __init__(
        self,
        providers: Sequence[tuple[str, Callable[[], tuple[float, float] | None]]],
    ) -> None:
        self.providers = tuple(providers)

    def resolve(self) -> LocationFix | None:
        for source, provider in self.providers:
            try:
                position = provider()
            except Exception:
                logger.warning("定位源 %s 执行失败", source, exc_info=True)
                continue
            if not position:
                continue
            try:
                latitude, longitude = float(position[0]), float(position[1])
            except (IndexError, TypeError, ValueError):
                continue
            if valid_coordinate(latitude, longitude):
                return LocationFix(latitude, longitude, source)
        return None


__all__ = [
    "LocationFix",
    "LocationResolver",
    "parse_nmea_fix",
    "scan_wifi_access_points",
    "split_nmcli_line",
    "valid_coordinate",
    "wifi_signal_to_dbm",
]
