"""Retry, rate limiting, circuit breaking and protected calls."""

import importlib

_EXPORTS = {
    "retry_upload_loop": ".async_worker",
    "ExponentialBackoff": ".backoff",
    "CircuitBreaker": ".circuit_breaker",
    "CircuitOpenError": ".circuit_breaker",
    "CircuitSnapshot": ".circuit_breaker",
    "CircuitState": ".circuit_breaker",
    "ProtectedCaller": ".protected_call",
    "ProtectedCallSnapshot": ".protected_call",
    "RateLimitSnapshot": ".rate_limit",
    "RateLimitTimeout": ".rate_limit",
    "TokenBucket": ".rate_limit",
    "RetryPolicy": ".retry",
    "retry_async": ".retry",
    "retry_sync": ".retry",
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
