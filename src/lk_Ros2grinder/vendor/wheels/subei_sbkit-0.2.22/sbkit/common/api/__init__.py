"""Authentication and API response contracts."""

import importlib

_EXPORTS = {
    "err_result": ".response",
    "node_unavailable": ".response",
    "ok_result": ".response",
    "page_result": ".response",
    "hash_password": ".auth",
    "verify_password": ".auth",
    "create_access_token": ".auth",
    "decode_token": ".auth",
    "get_current_user": ".auth",
    "get_optional_user": ".auth",
    "get_current_user_safe": ".auth",
}

__all__ = [*_EXPORTS]


def __getattr__(name: str):
    """Resolve a public API only when it is first requested."""

    module_name = _EXPORTS.get(name)
    if module_name is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

    module = importlib.import_module(module_name, __name__)
    value = getattr(module, name)
    globals()[name] = value
    return value


def __dir__():
    return sorted(set(globals()) | set(__all__))
