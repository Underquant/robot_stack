"""JSON, HTTP, upload and cache primitives."""

import importlib

_EXPORTS = {
    "ResponseCacheEntry": ".http_cache",
    "accepts_gzip": ".http_cache",
    "build_response_cache_entry": ".http_cache",
    "DEFAULT_CONNECT_TIMEOUT": ".http_client",
    "DEFAULT_READ_TIMEOUT": ".http_client",
    "build_multipart": ".http_client",
    "endpoint": ".http_client",
    "http_ready": ".http_client",
    "post_json": ".http_client",
    "post_multipart": ".http_client",
    "put_bytes": ".http_client",
    "request_json": ".http_client",
    "atomic_write_json": ".json_io",
    "atomic_write_text": ".json_io",
    "json_object": ".json_io",
    "json_value": ".json_io",
    "read_json": ".json_io",
    "write_json": ".json_io",
    "ProtectedHttpClient": ".protected_http",
    "RetryableHttpStatus": ".protected_http",
    "is_idempotent_http_method": ".protected_http",
    "UploadAttemptState": ".upload",
    "accepted_all": ".upload",
    "is_accepted_response": ".upload",
    "is_permanent_client_error": ".upload",
    "is_retryable_http_status": ".upload",
    "response_message": ".upload",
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
