"""Coordinate conversion and GPSD parsing shared by robot sign-in flows."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

_A = 6378245.0
_EE = 0.00669342162296594323
_EARTH_RADIUS_METERS = 6_371_008.8


def _finite(value: Any, name: str) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


@dataclass(frozen=True)
class GeoPoint:
    latitude: float
    longitude: float

    def __post_init__(self) -> None:
        latitude = _finite(self.latitude, "latitude")
        longitude = _finite(self.longitude, "longitude")
        if not -90.0 <= latitude <= 90.0:
            raise ValueError("latitude must be in -90..90")
        if not -180.0 <= longitude <= 180.0:
            raise ValueError("longitude must be in -180..180")
        object.__setattr__(self, "latitude", latitude)
        object.__setattr__(self, "longitude", longitude)

    def as_tuple(self) -> tuple[float, float]:
        return self.latitude, self.longitude


def is_in_china(point: GeoPoint) -> bool:
    return (
        73.66 < point.longitude < 135.05
        and 3.86 < point.latitude < 53.55
    )


def _transform_latitude(x: float, y: float) -> float:
    result = (
        -100.0
        + 2.0 * x
        + 3.0 * y
        + 0.2 * y * y
        + 0.1 * x * y
        + 0.2 * math.sqrt(abs(x))
    )
    result += (
        20.0 * math.sin(6.0 * x * math.pi)
        + 20.0 * math.sin(2.0 * x * math.pi)
    ) * 2.0 / 3.0
    result += (
        20.0 * math.sin(y * math.pi)
        + 40.0 * math.sin(y / 3.0 * math.pi)
    ) * 2.0 / 3.0
    result += (
        160.0 * math.sin(y / 12.0 * math.pi)
        + 320.0 * math.sin(y * math.pi / 30.0)
    ) * 2.0 / 3.0
    return result


def _transform_longitude(x: float, y: float) -> float:
    result = (
        300.0
        + x
        + 2.0 * y
        + 0.1 * x * x
        + 0.1 * x * y
        + 0.1 * math.sqrt(abs(x))
    )
    result += (
        20.0 * math.sin(6.0 * x * math.pi)
        + 20.0 * math.sin(2.0 * x * math.pi)
    ) * 2.0 / 3.0
    result += (
        20.0 * math.sin(x * math.pi)
        + 40.0 * math.sin(x / 3.0 * math.pi)
    ) * 2.0 / 3.0
    result += (
        150.0 * math.sin(x / 12.0 * math.pi)
        + 300.0 * math.sin(x / 30.0 * math.pi)
    ) * 2.0 / 3.0
    return result


def wgs84_to_gcj02(point: GeoPoint) -> GeoPoint:
    """Convert GPS coordinates to the GCJ-02 coordinates used by AMap."""

    if not is_in_china(point):
        return point
    latitude = point.latitude
    longitude = point.longitude
    delta_latitude = _transform_latitude(longitude - 105.0, latitude - 35.0)
    delta_longitude = _transform_longitude(longitude - 105.0, latitude - 35.0)
    radians = latitude / 180.0 * math.pi
    magic = 1.0 - _EE * math.sin(radians) ** 2
    sqrt_magic = math.sqrt(magic)
    delta_latitude = (
        delta_latitude * 180.0
        / ((_A * (1.0 - _EE)) / (magic * sqrt_magic) * math.pi)
    )
    delta_longitude = (
        delta_longitude * 180.0
        / (_A / sqrt_magic * math.cos(radians) * math.pi)
    )
    return GeoPoint(latitude + delta_latitude, longitude + delta_longitude)


def gcj02_to_wgs84(point: GeoPoint, *, iterations: int = 3) -> GeoPoint:
    """Convert AMap GCJ-02 coordinates to the protocol's WGS-84 coordinates."""

    if not is_in_china(point):
        return point
    if iterations < 1:
        raise ValueError("iterations must be >= 1")
    estimate = point
    for _ in range(iterations):
        predicted = wgs84_to_gcj02(estimate)
        estimate = GeoPoint(
            estimate.latitude + point.latitude - predicted.latitude,
            estimate.longitude + point.longitude - predicted.longitude,
        )
    return estimate


def distance_meters(first: GeoPoint, second: GeoPoint) -> float:
    """Great-circle distance using the haversine formula."""

    lat1 = math.radians(first.latitude)
    lat2 = math.radians(second.latitude)
    delta_lat = lat2 - lat1
    delta_lon = math.radians(second.longitude - first.longitude)
    value = (
        math.sin(delta_lat / 2.0) ** 2
        + math.cos(lat1) * math.cos(lat2) * math.sin(delta_lon / 2.0) ** 2
    )
    return _EARTH_RADIUS_METERS * 2.0 * math.asin(min(1.0, math.sqrt(value)))


def parse_gpsd_tpv(message: str | bytes | Mapping[str, Any]) -> GeoPoint | None:
    """Parse one GPSD TPV frame; invalid or no-fix frames return ``None``."""

    try:
        data = (
            json.loads(message.decode("utf-8", "ignore") if isinstance(message, bytes) else message)
            if not isinstance(message, Mapping)
            else dict(message)
        )
    except (UnicodeError, ValueError, TypeError):
        return None
    if not isinstance(data, Mapping) or data.get("class") != "TPV":
        return None
    try:
        mode = int(data.get("mode") or 0)
        if mode < 2 or data.get("lat") is None or data.get("lon") is None:
            return None
        point = GeoPoint(float(data["lat"]), float(data["lon"]))
    except (TypeError, ValueError, OverflowError):
        return None
    if point.latitude == 0.0 and point.longitude == 0.0:
        return None
    return point


__all__ = [
    "GeoPoint",
    "distance_meters",
    "gcj02_to_wgs84",
    "is_in_china",
    "parse_gpsd_tpv",
    "wgs84_to_gcj02",
]
