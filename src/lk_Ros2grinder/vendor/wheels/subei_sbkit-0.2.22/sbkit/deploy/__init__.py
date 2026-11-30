"""Deployment helpers, including comment-preserving OTA config migration."""

__all__ = [
    "OtaParameterMigrator",
    "OtaMigrationBundleResult",
    "OtaMigrationFailure",
    "OtaMigrationSpec",
    "ParameterMigrationResult",
    "load_ota_manifest",
    "merge_env",
    "merge_flat_yaml",
    "merge_nested_yaml",
    "migrate_ota_manifest",
]


def __getattr__(name):
    if name not in __all__:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    from . import ota_parameters

    value = getattr(ota_parameters, name)
    globals()[name] = value
    return value


def __dir__():
    return sorted(set(globals()) | set(__all__))
