"""OTA-safe configuration key completion.

The package template is the source of truth for *keys*, while the existing
on-device file is the source of truth for *values*. Migration only inserts
missing keys and never rewrites an existing key, comment, or value.

Supported formats:

* ``yaml``: flat top-level ``key: value`` files such as ``config.yaml``;
* ``nested``: indentation-based YAML maps such as ROS parameter files;
* ``env``: ``KEY=value`` files used by systemd/environment templates.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import stat
import tempfile
from collections.abc import Mapping
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any


_TOP_KEY_RE = re.compile(r"^(?P<key>[A-Za-z_][\w-]*)\s*:")
_ENTRY_RE = re.compile(
    r"^(?P<indent>[ ]*)(?P<key>(?:'[^']+'|\"[^\"]+\"|[^\s#][^:#]*?))"
    r"\s*:(?=\s|$)"
)
_ENV_RE = re.compile(r"^(?P<key>[A-Za-z_][A-Za-z0-9_]*)=")
_BANNER = "# ── 以下配置键由 OTA 升级自动补齐（模版有、现场缺；只增不改）──"


@dataclass(frozen=True)
class ParameterMigrationResult:
    mode: str
    template: str
    target: str
    added: tuple[str, ...]
    changed: bool
    dry_run: bool
    backup: str = ""

    def as_dict(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "template": self.template,
            "target": self.target,
            "added": list(self.added),
            "changed": self.changed,
            "dry_run": self.dry_run,
            "backup": self.backup,
        }


def _read_text(path: Path) -> str:
    if not path.is_file():
        return ""
    return path.read_text(encoding="utf-8-sig")


def _atomic_write_bytes(
    path: Path,
    data: bytes,
    *,
    default_mode: int = 0o644,
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    existing = path.stat() if path.is_file() else None
    mode = stat.S_IMODE(existing.st_mode) if existing is not None else default_mode
    fd, temporary = tempfile.mkstemp(
        dir=str(path.parent), prefix=f".{path.name}.", suffix=".tmp"
    )
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        os.chmod(temporary, mode)
        if existing is not None and hasattr(os, "chown"):
            try:
                os.chown(temporary, existing.st_uid, existing.st_gid)
            except PermissionError:
                pass
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


def _atomic_write(path: Path, text: str, *, default_mode: int = 0o644) -> None:
    _atomic_write_bytes(path, text.encode("utf-8"), default_mode=default_mode)


@dataclass(frozen=True)
class _FileSnapshot:
    path: Path
    data: bytes | None
    mode: int = 0
    uid: int | None = None
    gid: int | None = None


def _snapshot_file(path: Path) -> _FileSnapshot:
    if not path.is_file():
        return _FileSnapshot(path=path, data=None)
    info = path.stat()
    return _FileSnapshot(
        path=path,
        data=path.read_bytes(),
        mode=stat.S_IMODE(info.st_mode),
        uid=getattr(info, "st_uid", None),
        gid=getattr(info, "st_gid", None),
    )


def _restore_file(snapshot: _FileSnapshot) -> None:
    if snapshot.data is None:
        try:
            snapshot.path.unlink()
        except FileNotFoundError:
            pass
        return
    _atomic_write_bytes(
        snapshot.path,
        snapshot.data,
        default_mode=snapshot.mode,
    )
    os.chmod(snapshot.path, snapshot.mode)
    if (
        snapshot.uid is not None
        and snapshot.gid is not None
        and hasattr(os, "chown")
    ):
        try:
            os.chown(snapshot.path, snapshot.uid, snapshot.gid)
        except PermissionError:
            pass


def _yaml_blocks(text: str) -> dict[str, str]:
    lines = text.splitlines()
    rows = [index for index, line in enumerate(lines) if _TOP_KEY_RE.match(line)]
    blocks: dict[str, str] = {}
    for row in rows:
        match = _TOP_KEY_RE.match(lines[row])
        assert match is not None
        key = match.group("key")
        start = row
        while start > 0 and lines[start - 1].lstrip().startswith("#"):
            start -= 1
        end = row + 1
        while end < len(lines) and lines[end].startswith((" ", "\t")):
            end += 1
        blocks.setdefault(key, "\n".join(lines[start:end]).rstrip())
    return blocks


def merge_flat_yaml(template: str, target: str) -> tuple[str, tuple[str, ...]]:
    template_blocks = _yaml_blocks(template)
    present = {
        match.group("key")
        for line in target.splitlines()
        if (match := _TOP_KEY_RE.match(line))
    }
    missing = [key for key in template_blocks if key not in present]
    if not missing:
        return target, ()
    body = "\n\n".join(template_blocks[key] for key in missing)
    prefix = target if target.endswith("\n") or not target else target + "\n"
    return f"{prefix}\n{_BANNER}\n{body}\n", tuple(missing)


def _indent(line: str) -> int:
    return len(line) - len(line.lstrip(" "))


def _yaml_entries(
    lines: list[str],
) -> list[tuple[int, str, tuple[str, ...], int]]:
    entries: list[tuple[int, str, tuple[str, ...], int]] = []
    stack: list[tuple[int, str]] = []
    for row, line in enumerate(lines):
        match = _ENTRY_RE.match(line)
        if not match:
            continue
        indent = len(match.group("indent"))
        raw_key = match.group("key")
        key = (
            raw_key[1:-1]
            if len(raw_key) >= 2 and raw_key[0] == raw_key[-1] and raw_key[0] in "'\""
            else raw_key.strip()
        )
        while stack and stack[-1][0] >= indent:
            stack.pop()
        path = tuple(item[1] for item in stack) + (key,)
        entries.append((indent, key, path, row))
        stack.append((indent, key))
    return entries


def _path_exists(
    entries: list[tuple[int, str, tuple[str, ...], int]],
    path: tuple[str, ...],
) -> bool:
    return any(entry[2] == path for entry in entries)


def _block_end(
    lines: list[str],
    entries: list[tuple[int, str, tuple[str, ...], int]],
    position: int,
) -> int:
    indent, _key, _path, row = entries[position]
    end = len(lines)
    for next_indent, _next_key, _next_path, next_row in entries[position + 1:]:
        if next_indent <= indent:
            end = next_row
            break
    while end - 1 > row:
        text = lines[end - 1].strip()
        if not text or (text.startswith("#") and _indent(lines[end - 1]) <= indent):
            end -= 1
        else:
            break
    return end


def _entry_block(
    lines: list[str],
    entries: list[tuple[int, str, tuple[str, ...], int]],
    position: int,
) -> list[str]:
    indent, _key, _path, row = entries[position]
    start = row
    while start > 0:
        previous = lines[start - 1]
        if previous.strip().startswith("#") and _indent(previous) >= indent:
            start -= 1
        else:
            break
    return lines[start:_block_end(lines, entries, position)]


def merge_nested_yaml(template: str, target: str) -> tuple[str, tuple[str, ...]]:
    template_lines = template.splitlines()
    template_entries = _yaml_entries(template_lines)
    lines = target.splitlines()
    added: list[str] = []
    previous_top: tuple[str, ...] | None = None

    for position, (_indent_value, _key, path, _row) in enumerate(template_entries):
        entries = _yaml_entries(lines)
        if _path_exists(entries, path):
            if len(path) == 1:
                previous_top = path
            continue
        parent = path[:-1]
        if parent and not _path_exists(entries, parent):
            continue
        block = _entry_block(template_lines, template_entries, position)
        if not block:
            continue
        if parent:
            parent_position = next(
                index for index, entry in enumerate(entries) if entry[2] == parent
            )
            insert_at = _block_end(lines, entries, parent_position)
        else:
            previous_position = next(
                (
                    index
                    for index, entry in enumerate(entries)
                    if entry[2] == previous_top
                ),
                None,
            )
            insert_at = (
                _block_end(lines, entries, previous_position)
                if previous_position is not None
                else len(lines)
            )
            if insert_at > 0 and lines[insert_at - 1].strip():
                block = [""] + block
        lines[insert_at:insert_at] = block
        if len(path) == 1:
            previous_top = path
        added.append(".".join(path))

    if not added:
        return target, ()
    new_entries = _yaml_entries(lines)
    missing = [
        ".".join(path)
        for _indent_value, _key, path, _row in template_entries
        if not _path_exists(new_entries, path)
    ]
    if missing:
        raise RuntimeError(f"post-merge validation failed: {missing[:5]}")
    return "\n".join(lines) + "\n", tuple(added)


def _env_template(text: str, no_fill_marker: str) -> dict[str, str]:
    entries: dict[str, str] = {}
    comments: list[str] = []
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped:
            comments = []
            continue
        if stripped.startswith("#"):
            comments.append(stripped)
            continue
        match = _ENV_RE.match(line)
        if match and not any(no_fill_marker in item for item in comments):
            entries.setdefault(match.group("key"), line.rstrip())
        comments = []
    return entries


def merge_env(
    template: str,
    target: str,
    *,
    no_fill_marker: str = "@no-fill",
) -> tuple[str, tuple[str, ...]]:
    template_entries = _env_template(template, no_fill_marker)
    present = {
        match.group("key")
        for line in target.splitlines()
        if (match := _ENV_RE.match(line))
    }
    missing = [key for key in template_entries if key not in present]
    if not missing:
        return target, ()
    prefix = target if target.endswith("\n") or not target else target + "\n"
    body = "\n".join(template_entries[key] for key in missing)
    banner = "# ── 以下环境变量由 OTA 升级自动补齐（模版有、现场缺；只增不改）──"
    return f"{prefix}\n{banner}\n{body}\n", tuple(missing)


class OtaParameterMigrator:
    """Preserve field values while adding new keys from the OTA template."""

    MODES = frozenset({"yaml", "nested", "env"})

    def __init__(
        self,
        template: str | os.PathLike[str],
        target: str | os.PathLike[str],
        *,
        mode: str = "yaml",
        no_fill_marker: str = "@no-fill",
        backup: bool = True,
        file_mode: int | None = None,
    ) -> None:
        if mode not in self.MODES:
            raise ValueError(f"unsupported migration mode: {mode}")
        self.template = Path(template)
        self.target = Path(target)
        self.mode = mode
        self.no_fill_marker = no_fill_marker
        self.backup = bool(backup)
        if file_mode is None:
            file_mode = 0o600 if mode == "env" else 0o644
        if not 0 <= int(file_mode) <= 0o777:
            raise ValueError("file_mode must be between 0o000 and 0o777")
        self.file_mode = int(file_mode)

    def preview(self) -> ParameterMigrationResult:
        return self.migrate(dry_run=True)

    def _prepare(self) -> tuple[str, tuple[str, ...], bool]:
        if not self.template.is_file():
            raise FileNotFoundError(f"template not found: {self.template}")
        template = _read_text(self.template)
        target = _read_text(self.target)
        if not target:
            new_text, added = template, (
                tuple(
                    match.group("key")
                    for line in template.splitlines()
                    if (match := _TOP_KEY_RE.match(line))
                )
                if self.mode == "yaml"
                else tuple(
                    ".".join(entry[2])
                    for entry in _yaml_entries(template.splitlines())
                )
                if self.mode == "nested"
                else tuple(_env_template(template, self.no_fill_marker))
            )
        elif self.mode == "yaml":
            new_text, added = merge_flat_yaml(template, target)
        elif self.mode == "nested":
            new_text, added = merge_nested_yaml(template, target)
        else:
            new_text, added = merge_env(
                template, target, no_fill_marker=self.no_fill_marker
            )
        changed = bool(added) and new_text != target
        return new_text, added, changed

    def _write(self, new_text: str) -> str:
        backup_path = ""
        if self.backup and self.target.is_file():
            backup = self.target.with_name(self.target.name + ".pre-ota")
            shutil.copy2(self.target, backup)
            backup_path = str(backup)
        _atomic_write(self.target, new_text, default_mode=self.file_mode)
        return backup_path

    def migrate(self, *, dry_run: bool = False) -> ParameterMigrationResult:
        new_text, added, changed = self._prepare()
        backup_path = ""
        if changed and not dry_run:
            backup_path = self._write(new_text)
        return ParameterMigrationResult(
            mode=self.mode,
            template=str(self.template),
            target=str(self.target),
            added=added,
            changed=changed,
            dry_run=dry_run,
            backup=backup_path,
        )


@dataclass(frozen=True)
class OtaMigrationSpec:
    name: str
    template: Path
    target: Path
    mode: str = "yaml"
    required: bool = True
    backup: bool = True
    no_fill_marker: str = "@no-fill"
    file_mode: int | None = None


@dataclass
class _PreparedMigration:
    spec: OtaMigrationSpec
    migrator: OtaParameterMigrator
    text: str
    result: ParameterMigrationResult


@dataclass(frozen=True)
class OtaMigrationFailure:
    name: str
    template: str
    target: str
    required: bool
    error: str

    def as_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "template": self.template,
            "target": self.target,
            "required": self.required,
            "error": self.error,
        }


@dataclass(frozen=True)
class OtaMigrationBundleResult:
    results: tuple[ParameterMigrationResult, ...]
    failures: tuple[OtaMigrationFailure, ...]
    dry_run: bool

    @property
    def ok(self) -> bool:
        return not any(failure.required for failure in self.failures)

    def as_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "dry_run": self.dry_run,
            "results": [result.as_dict() for result in self.results],
            "failures": [failure.as_dict() for failure in self.failures],
        }


_VARIABLE_RE = re.compile(r"\{([A-Za-z_][A-Za-z0-9_]*)\}")


def _expand_path_template(
    value: str,
    variables: Mapping[str, str],
) -> str:
    def replace(match: re.Match[str]) -> str:
        key = match.group(1)
        if key not in variables:
            raise ValueError(f"unknown manifest variable: {key}")
        return str(variables[key])

    return _VARIABLE_RE.sub(replace, value)


def _manifest_bool(
    item: Mapping[str, Any],
    key: str,
    default: bool,
    name: str,
) -> bool:
    value = item.get(key, default)
    if not isinstance(value, bool):
        raise ValueError(f"manifest {name}.{key} must be boolean")
    return value


def _parse_file_mode(value: Any, name: str) -> int | None:
    if value is None:
        return None
    if isinstance(value, bool):
        raise ValueError(f"manifest {name}.file_mode must be an integer or octal string")
    if isinstance(value, int):
        mode = value
    elif isinstance(value, str) and re.fullmatch(r"0?[0-7]{3,4}", value.strip()):
        mode = int(value.strip(), 8)
    else:
        raise ValueError(f"manifest {name}.file_mode must be an integer or octal string")
    if not 0 <= mode <= 0o777:
        raise ValueError(f"manifest {name}.file_mode must be between 0o000 and 0o777")
    return mode


def load_ota_manifest(
    manifest: str | os.PathLike[str],
    *,
    root: str | os.PathLike[str] | None = None,
    variables: Mapping[str, str] | None = None,
) -> tuple[OtaMigrationSpec, ...]:
    """Load and validate a JSON OTA migration manifest."""

    path = Path(manifest)
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or not isinstance(data.get("files"), list):
        raise ValueError("OTA manifest must contain a files array")
    base = Path(root) if root is not None else path.parent
    values = {key: str(value) for key, value in (variables or {}).items()}
    required_modes = OtaParameterMigrator.MODES
    seen_names: set[str] = set()
    seen_targets: set[str] = set()
    specs: list[OtaMigrationSpec] = []
    for index, item in enumerate(data["files"]):
        if not isinstance(item, dict):
            raise ValueError(f"manifest files[{index}] must be an object")
        name = str(item.get("name") or f"file-{index + 1}").strip()
        if not name or name in seen_names:
            raise ValueError(f"duplicate or empty manifest name: {name!r}")
        seen_names.add(name)
        mode = str(item.get("mode") or "yaml").strip().lower()
        if mode not in required_modes:
            raise ValueError(f"unsupported mode for {name}: {mode}")
        raw_template = str(item.get("template") or "").strip()
        raw_target = str(item.get("target") or "").strip()
        if not raw_template or not raw_target:
            raise ValueError(f"manifest entry {name} requires template and target")
        raw_template = _expand_path_template(raw_template, values)
        raw_target = _expand_path_template(raw_target, values)
        template = Path(raw_template)
        target = Path(raw_target)
        if not template.is_absolute():
            template = base / template
        if not target.is_absolute():
            target = base / target
        target_key = os.path.normcase(os.path.abspath(target))
        if target_key in seen_targets:
            raise ValueError(f"duplicate manifest target: {target}")
        seen_targets.add(target_key)
        file_mode = _parse_file_mode(item.get("file_mode"), name)
        specs.append(
            OtaMigrationSpec(
                name=name,
                template=template,
                target=target,
                mode=mode,
                required=_manifest_bool(item, "required", True, name),
                backup=_manifest_bool(item, "backup", True, name),
                no_fill_marker=str(item.get("no_fill_marker") or "@no-fill"),
                file_mode=file_mode,
            )
        )
    return tuple(specs)


def migrate_ota_manifest(
    manifest: str | os.PathLike[str],
    *,
    root: str | os.PathLike[str] | None = None,
    variables: Mapping[str, str] | None = None,
    dry_run: bool = False,
) -> OtaMigrationBundleResult:
    specs = load_ota_manifest(manifest, root=root, variables=variables)
    results: list[ParameterMigrationResult] = []
    failures: list[OtaMigrationFailure] = []
    prepared: list[_PreparedMigration] = []

    # Phase 1 is read-only. Every required file must be parseable and mergeable
    # before any on-device file is touched.
    for spec in specs:
        try:
            migrator = OtaParameterMigrator(
                spec.template,
                spec.target,
                mode=spec.mode,
                no_fill_marker=spec.no_fill_marker,
                backup=spec.backup,
                file_mode=spec.file_mode,
            )
            new_text, added, changed = migrator._prepare()
            result = ParameterMigrationResult(
                mode=migrator.mode,
                template=str(migrator.template),
                target=str(migrator.target),
                added=added,
                changed=changed,
                dry_run=True,
            )
            results.append(result)
            prepared.append(
                _PreparedMigration(
                    spec=spec,
                    migrator=migrator,
                    text=new_text,
                    result=result,
                )
            )
        except (OSError, RuntimeError, TypeError, ValueError) as exc:
            failures.append(
                OtaMigrationFailure(
                    name=spec.name,
                    template=str(spec.template),
                    target=str(spec.target),
                    required=spec.required,
                    error=f"{type(exc).__name__}: {exc}",
                )
            )

    required_failed = any(failure.required for failure in failures)
    if dry_run or required_failed:
        return OtaMigrationBundleResult(
            results=tuple(results),
            failures=tuple(failures),
            dry_run=True,
        )

    # Phase 2 commits the already validated text. If any commit fails, restore
    # every target touched by this bundle before reporting the failure.
    snapshots: list[_FileSnapshot] = []
    for index, item in enumerate(prepared):
        if not item.result.changed:
            continue
        snapshots.append(_snapshot_file(item.migrator.target))
        try:
            backup = item.migrator._write(item.text)
            results[index] = replace(
                item.result,
                dry_run=False,
                backup=backup,
            )
        except (OSError, RuntimeError, TypeError, ValueError) as exc:
            failures.append(
                OtaMigrationFailure(
                    name=item.spec.name,
                    template=str(item.spec.template),
                    target=str(item.spec.target),
                    # A commit failure forces the whole bundle to roll back,
                    # so it is fatal even when the individual item is optional.
                    required=True,
                    error=f"{type(exc).__name__}: {exc}",
                )
            )
            rollback_errors: list[str] = []
            for snapshot in reversed(snapshots):
                try:
                    _restore_file(snapshot)
                except OSError as rollback_exc:
                    rollback_errors.append(
                        f"{snapshot.path}: {type(rollback_exc).__name__}: "
                        f"{rollback_exc}"
                    )
            if rollback_errors:
                failures.append(
                    OtaMigrationFailure(
                        name="rollback",
                        template="",
                        target=", ".join(
                            str(snapshot.path) for snapshot in snapshots
                        ),
                        required=True,
                        error="; ".join(rollback_errors),
                    )
                )
            return OtaMigrationBundleResult(
                results=tuple(
                    replace(result, dry_run=True, backup="")
                    for result in results
                ),
                failures=tuple(failures),
                dry_run=True,
            )

    results = [
        replace(result, dry_run=False, backup=result.backup)
        for result in results
    ]
    return OtaMigrationBundleResult(
        results=tuple(results),
        failures=tuple(failures),
        dry_run=False,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="OTA 配置参数补齐：只增缺失键，现场已有值不改"
    )
    parser.add_argument("--template", help="包内新版本配置模板")
    parser.add_argument("--target", help="车机现场配置")
    parser.add_argument("--manifest", help="批量迁移 JSON 清单")
    parser.add_argument("--root", help="清单相对路径根目录（默认清单所在目录）")
    parser.add_argument(
        "--var",
        action="append",
        default=[],
        metavar="NAME=VALUE",
        help="替换清单中的 {NAME} 占位符，可重复",
    )
    parser.add_argument(
        "--mode", choices=sorted(OtaParameterMigrator.MODES), default="yaml"
    )
    parser.add_argument("--no-fill-marker", default="@no-fill")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    variables: dict[str, str] = {}
    for item in args.var:
        key, separator, value = item.partition("=")
        if not separator or not key:
            print(f"[ERROR] invalid --var: {item!r}")
            return 2
        variables[key] = value
    try:
        if args.manifest:
            if args.template or args.target:
                parser.error("--manifest cannot be combined with --template/--target")
            bundle = migrate_ota_manifest(
                args.manifest,
                root=args.root,
                variables=variables,
                dry_run=args.dry_run,
            )
            if args.json:
                print(json.dumps(bundle.as_dict(), ensure_ascii=False))
            else:
                for result in bundle.results:
                    print(
                        f"[OK] {result.target}: "
                        f"{len(result.added)} key(s)"
                        + (f", backup={result.backup}" if result.backup else "")
                    )
                for failure in bundle.failures:
                    print(
                        f"[FAIL] {failure.name}: {failure.error}",
                    )
            return 0 if bundle.ok else 1
        if not args.template or not args.target:
            parser.error("use --manifest or both --template and --target")
        result = OtaParameterMigrator(
            args.template,
            args.target,
            mode=args.mode,
            no_fill_marker=args.no_fill_marker,
        ).migrate(dry_run=args.dry_run)
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"[ERROR] {exc}")
        return 1
    if args.json:
        print(json.dumps(result.as_dict(), ensure_ascii=False))
    elif result.added:
        action = "将补" if result.dry_run else "已补"
        print(
            f"[OK] {action} {len(result.added)} 个键: {', '.join(result.added)}"
            + (f"; backup={result.backup}" if result.backup else "")
        )
    else:
        print("[OK] 现场配置已包含模板全部键")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = [
    "OtaMigrationBundleResult",
    "OtaMigrationFailure",
    "OtaMigrationSpec",
    "OtaParameterMigrator",
    "ParameterMigrationResult",
    "load_ota_manifest",
    "merge_env",
    "merge_flat_yaml",
    "merge_nested_yaml",
    "migrate_ota_manifest",
]
