"""Declarative parameter and value schemas."""

import importlib

_EXPORTS = {
    "ParameterCompletion": ".parameters",
    "ParameterCompleter": ".parameters",
    "ParameterIssue": ".parameters",
    "coerce_parameter_value": ".parameters",
    "validate_parameter_value": ".parameters",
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
