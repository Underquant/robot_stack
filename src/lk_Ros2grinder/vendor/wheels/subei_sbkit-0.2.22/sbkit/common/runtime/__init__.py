"""Logging, time, process and durable runtime utilities."""

import importlib

_EXPORTS = {
    "DurableJsonQueue": ".durable_json_queue",
    "log": ".logging",
    "log_exception": ".logging",
    "find_matching_processes": ".process_probe",
    "DATETIME_FMT": ".time_utils",
    "fmt_datetime": ".time_utils",
    "to_local_iso": ".time_utils",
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
