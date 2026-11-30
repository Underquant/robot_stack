"""SQLite backup, restore and integrity utilities.

Restore is intended to run while the robot-controller process is stopped or
from an offline maintenance command.  The function closes in-process database
connections and writes an automatic pre-restore safety copy.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import sqlite3
import tempfile
import time
from contextlib import closing
from pathlib import Path
from typing import Any


def _connect_readonly(path: Path) -> sqlite3.Connection:
    if not path.is_file():
        raise FileNotFoundError(str(path))
    return sqlite3.connect(f"file:{path.as_posix()}?mode=ro", uri=True)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _temporary_path(parent: Path, name: str) -> Path:
    descriptor, raw_path = tempfile.mkstemp(
        prefix=f".{name}.",
        suffix=".tmp",
        dir=str(parent),
    )
    os.close(descriptor)
    return Path(raw_path)


def database_report(path: str | os.PathLike[str]) -> dict[str, Any]:
    database = Path(path).resolve()
    with closing(_connect_readonly(database)) as connection:
        integrity = str(
            connection.execute("PRAGMA integrity_check").fetchone()[0]
        )
        user_version = int(
            connection.execute("PRAGMA user_version").fetchone()[0]
        )
        page_count = int(
            connection.execute("PRAGMA page_count").fetchone()[0]
        )
        page_size = int(
            connection.execute("PRAGMA page_size").fetchone()[0]
        )
        tables = [
            str(row[0])
            for row in connection.execute(
                "SELECT name FROM sqlite_master "
                "WHERE type='table' AND name NOT LIKE 'sqlite_%' ORDER BY name"
            )
        ]
    stat = database.stat()
    return {
        "database": str(database),
        "ok": integrity == "ok",
        "integrity": integrity,
        "user_version": user_version,
        "size_bytes": stat.st_size,
        "sha256": _sha256(database),
        "page_count": page_count,
        "page_size": page_size,
        "tables": tables,
        "modified_at": stat.st_mtime,
    }


def backup_database(
    database: str | os.PathLike[str],
    output: str | os.PathLike[str],
    *,
    overwrite: bool = False,
) -> dict[str, Any]:
    """Create a consistent SQLite backup while the source may be open."""
    source_path = Path(database).resolve()
    output_path = Path(output).resolve()
    if source_path == output_path:
        raise ValueError("backup output must differ from the source database")
    if output_path.exists() and not overwrite:
        raise FileExistsError(str(output_path))
    output_path.parent.mkdir(parents=True, exist_ok=True)

    temporary = _temporary_path(output_path.parent, output_path.name)
    try:
        with closing(_connect_readonly(source_path)) as source:
            with closing(sqlite3.connect(temporary)) as destination:
                source.backup(destination)
                destination.commit()
        report = database_report(temporary)
        if not report["ok"]:
            raise RuntimeError(
                f"backup integrity check failed: {report['integrity']}"
            )
        os.replace(temporary, output_path)
        return {
            **report,
            "database": str(source_path),
            "backup": str(output_path),
        }
    finally:
        if temporary.exists():
            temporary.unlink()


def restore_database(
    backup: str | os.PathLike[str],
    database: str | os.PathLike[str],
    *,
    create_safety_backup: bool = True,
) -> dict[str, Any]:
    """Atomically restore a verified backup."""
    backup_path = Path(backup).resolve()
    database_path = Path(database).resolve()
    if backup_path == database_path:
        raise ValueError("backup and restore target must differ")
    source_report = database_report(backup_path)
    if not source_report["ok"]:
        raise RuntimeError("backup failed integrity check")

    database_path.parent.mkdir(parents=True, exist_ok=True)
    safety_path = None
    from .core.manager import DatabaseManager

    DatabaseManager.close_all()
    if database_path.exists() and create_safety_backup:
        safety_path = database_path.with_name(
            f"{database_path.name}.pre-restore-{int(time.time())}"
        )
        backup_database(database_path, safety_path)

    temporary = _temporary_path(database_path.parent, database_path.name)
    try:
        with closing(_connect_readonly(backup_path)) as source:
            with closing(sqlite3.connect(temporary)) as destination:
                source.backup(destination)
                destination.commit()
        restored = database_report(temporary)
        if not restored["ok"]:
            raise RuntimeError("restored database failed integrity check")
        os.replace(temporary, database_path)
    finally:
        if temporary.exists():
            temporary.unlink()

    return {
        "database": str(database_path),
        "restored_from": str(backup_path),
        "safety_backup": str(safety_path) if safety_path else "",
        "report": database_report(database_path),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    verify = sub.add_parser("verify")
    verify.add_argument("database")

    backup = sub.add_parser("backup")
    backup.add_argument("database")
    backup.add_argument("output")
    backup.add_argument("--overwrite", action="store_true")

    restore = sub.add_parser("restore")
    restore.add_argument("backup")
    restore.add_argument("database")
    restore.add_argument("--no-safety-backup", action="store_true")

    args = parser.parse_args(argv)
    if args.command == "verify":
        result = database_report(args.database)
    elif args.command == "backup":
        result = backup_database(
            args.database, args.output, overwrite=args.overwrite
        )
    else:
        result = restore_database(
            args.backup,
            args.database,
            create_safety_backup=not args.no_safety_backup,
        )
    import json

    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result.get("ok", result.get("report", {}).get("ok", True)) else 1


__all__ = [
    "backup_database",
    "database_report",
    "restore_database",
]


if __name__ == "__main__":
    raise SystemExit(main())
