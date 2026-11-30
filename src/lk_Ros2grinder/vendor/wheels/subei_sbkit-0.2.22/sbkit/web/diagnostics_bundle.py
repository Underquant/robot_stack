"""Create a redacted diagnostic ZIP for offline field support."""

from __future__ import annotations

import argparse
import asyncio
import hashlib
import json
import os
import re
import tempfile
import zipfile
from pathlib import Path
from typing import Any, Iterable, Mapping

import yaml

from .observability import collect_runtime_metrics
from .readiness import ReadinessRegistry, install_runtime_probes

_SECRET_KEY = re.compile(
    r"(?i)(password|passwd|secret|token|api[_-]?key|authorization|credential)"
)
_SECRET_TEXT = re.compile(
    r"(?i)((?:password|passwd|secret|token|api[_-]?key|authorization)"
    r"\s*[:=]\s*)(\"[^\"]*\"|'[^']*'|[^\s,;]+)"
)
_BEARER = re.compile(r"(?i)(bearer\s+)[A-Za-z0-9._~+/\-=]+")


def redact_text(text: str) -> str:
    value = _BEARER.sub(r"\1***REDACTED***", str(text))
    return _SECRET_TEXT.sub(r"\1***REDACTED***", value)


def redact(value: Any, *, key: str = "") -> Any:
    if key and _SECRET_KEY.search(key):
        return "***REDACTED***"
    if isinstance(value, Mapping):
        return {str(k): redact(v, key=str(k)) for k, v in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [redact(item) for item in value]
    if isinstance(value, str):
        return redact_text(value)
    return value


def _json_bytes(value: Any) -> bytes:
    return (
        json.dumps(redact(value), ensure_ascii=False, indent=2) + "\n"
    ).encode("utf-8")


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _add_bytes(
    archive: zipfile.ZipFile,
    manifest: list[dict],
    name: str,
    data: bytes,
) -> None:
    archive.writestr(name, data)
    manifest.append({
        "path": name,
        "size": len(data),
        "sha256": _sha256_bytes(data),
    })


def _log_files(project_root: Path, limit: int) -> list[Path]:
    logs_root = project_root / "logs"
    if not logs_root.is_dir():
        return []
    files = [
        path for path in logs_root.rglob("*")
        if path.is_file() and path.suffix.lower() in {".log", ".txt", ".jsonl"}
    ]
    files.sort(key=lambda path: path.stat().st_mtime, reverse=True)
    return files[: max(0, int(limit))]


async def create_diagnostic_bundle(
    output: str | os.PathLike[str],
    *,
    project_root: str | os.PathLike[str],
    databases: Iterable[str | os.PathLike[str]] = (),
    readiness: ReadinessRegistry | None = None,
    include_logs: bool = True,
    max_log_files: int = 20,
    max_log_bytes: int = 5 * 1024 * 1024,
) -> Path:
    root = Path(project_root).resolve()
    target = Path(output).resolve()
    target.parent.mkdir(parents=True, exist_ok=True)
    registry = readiness or install_runtime_probes(ReadinessRegistry())
    readiness_report = await registry.snapshot()
    metrics = collect_runtime_metrics(registry, readiness_report=readiness_report)

    from ..commonDb import database_report

    manifest: list[dict] = []
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{target.name}.", suffix=".tmp", dir=str(target.parent)
    )
    os.close(descriptor)
    temporary = Path(temporary_name)
    try:
        with zipfile.ZipFile(
            temporary, "w", compression=zipfile.ZIP_DEFLATED
        ) as archive:
            _add_bytes(
                archive,
                manifest,
                "readiness.json",
                _json_bytes(readiness_report.as_dict()),
            )

            config_path = root / "config" / "config.yaml"
            if config_path.is_file():
                config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
                _add_bytes(
                    archive,
                    manifest,
                    "config/config.redacted.json",
                    _json_bytes(config or {}),
                )

            db_reports = []
            for index, database in enumerate(databases):
                try:
                    report = database_report(database)
                except Exception as exc:
                    report = {
                        "database": str(database),
                        "ok": False,
                        "error": f"{type(exc).__name__}: {exc}",
                    }
                db_reports.append(report)
                _add_bytes(
                    archive,
                    manifest,
                    f"database/report-{index}.json",
                    _json_bytes(report),
                )
            metrics["databases"] = db_reports
            _add_bytes(archive, manifest, "runtime.json", _json_bytes(metrics))

            if include_logs and max_log_bytes > 0:
                remaining = int(max_log_bytes)
                for path in _log_files(root, max_log_files):
                    if remaining <= 0:
                        break
                    raw = path.read_bytes()
                    data = raw[-remaining:]
                    remaining -= len(data)
                    text = redact_text(data.decode("utf-8", errors="replace"))
                    relative = path.relative_to(root).as_posix()
                    _add_bytes(
                        archive,
                        manifest,
                        f"logs/{relative}",
                        text.encode("utf-8"),
                    )

            _add_bytes(
                archive,
                manifest,
                "manifest.json",
                _json_bytes({
                    "schema_version": 1,
                    "created_at": readiness_report.checked_at,
                    "project_root": str(root),
                    "files": manifest,
                }),
            )
        os.replace(temporary, target)
    finally:
        if temporary.exists():
            temporary.unlink()
    return target


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--database", action="append", default=[])
    parser.add_argument("--no-logs", action="store_true")
    parser.add_argument("--max-log-files", type=int, default=20)
    parser.add_argument("--max-log-bytes", type=int, default=5 * 1024 * 1024)
    args = parser.parse_args(argv)
    output = asyncio.run(
        create_diagnostic_bundle(
            args.output,
            project_root=args.project_root,
            databases=args.database,
            include_logs=not args.no_logs,
            max_log_files=args.max_log_files,
            max_log_bytes=args.max_log_bytes,
        )
    )
    print(str(output))
    return 0


__all__ = [
    "create_diagnostic_bundle",
    "redact",
    "redact_text",
]


if __name__ == "__main__":
    raise SystemExit(main())
