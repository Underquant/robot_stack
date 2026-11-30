"""Wireless network and location utilities."""

import importlib

_EXPORTS = {
    "LocationFix": ".location",
    "LocationResolver": ".location",
    "parse_nmea_fix": ".location",
    "scan_wifi_access_points": ".location",
    "split_nmcli_line": ".location",
    "valid_coordinate": ".location",
    "wifi_signal_to_dbm": ".location",
    "NetworkManagerWifi": ".wifi",
    "WifiManagerError": ".wifi",
}

__all__ = [*_EXPORTS]


def __getattr__(name: str):
    module_name = _EXPORTS.get(name)
    if module_name is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

    module = importlib.import_module(module_name, __name__)
    value = getattr(module, name)
    globals()[name] = value
    return value


def __dir__():
    return sorted(set(globals()) | set(__all__))
