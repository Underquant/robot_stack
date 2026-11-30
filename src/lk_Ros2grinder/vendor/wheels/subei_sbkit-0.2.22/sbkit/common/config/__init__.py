"""Configuration loading and package metadata."""

import importlib

_EXPORTS = {
    "CONFIG_FILE_ENV": ".config_utils",
    "ConfigError": ".config_utils",
    "current_config_path": ".config_utils",
    "get_config": ".config_utils",
    "get_config_bool": ".config_utils",
    "get_config_float": ".config_utils",
    "get_config_int": ".config_utils",
    "get_config_path": ".config_utils",
    "get_config_path_relative": ".config_utils",
    "get_project_root": ".config_utils",
    "read_config_file": ".config_utils",
    "reload_config": ".config_utils",
    "reset_config_cache": ".config_utils",
    "set_config_file": ".config_utils",
    "set_project_root": ".config_utils",
    "LOCK_SCHEMA_VERSION": ".version_lock",
    "build_version_lock": ".version_lock",
    "check_version_lock": ".version_lock",
    "sha256_file": ".version_lock",
    "sha256_tree": ".version_lock",
    "write_version_lock": ".version_lock",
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
