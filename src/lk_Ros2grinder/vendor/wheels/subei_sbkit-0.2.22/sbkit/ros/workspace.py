"""Static validation for ROS 2 package workspaces.

Validation is intentionally read-only and does not source ROS or build
packages. It catches package metadata problems and Python console-script
targets that point at missing modules before ``colcon build`` or deployment.
"""

from __future__ import annotations

import ast
import argparse
import json
import os
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any

_SKIP_DIRS = {"build", "install", "log", ".git", "__pycache__", ".pytest_cache"}


@dataclass(frozen=True)
class RosPackageInfo:
    name: str
    path: str
    version: str
    build_type: str

    def as_dict(self) -> dict[str, str]:
        return {
            "name": self.name,
            "path": self.path,
            "version": self.version,
            "build_type": self.build_type,
        }


@dataclass(frozen=True)
class RosWorkspaceIssue:
    package: str
    code: str
    message: str
    path: str = ""
    severity: str = "error"

    def as_dict(self) -> dict[str, str]:
        return {
            "package": self.package,
            "code": self.code,
            "message": self.message,
            "path": self.path,
            "severity": self.severity,
        }


@dataclass(frozen=True)
class RosWorkspaceReport:
    valid: bool
    packages: tuple[RosPackageInfo, ...]
    issues: tuple[RosWorkspaceIssue, ...] = ()

    @property
    def errors(self) -> tuple[RosWorkspaceIssue, ...]:
        return tuple(issue for issue in self.issues if issue.severity == "error")

    @property
    def warnings(self) -> tuple[RosWorkspaceIssue, ...]:
        return tuple(issue for issue in self.issues if issue.severity == "warning")

    def as_dict(self) -> dict[str, Any]:
        return {
            "valid": self.valid,
            "packages": [pkg.as_dict() for pkg in self.packages],
            "errors": [issue.as_dict() for issue in self.errors],
            "warnings": [issue.as_dict() for issue in self.warnings],
        }


def discover_package_files(root: str | os.PathLike[str]) -> tuple[Path, ...]:
    """Find ``package.xml`` files while ignoring build/output directories."""

    root_path = Path(root).resolve()
    if not root_path.is_dir():
        return ()
    found: list[Path] = []
    for current, dirs, files in os.walk(root_path):
        dirs[:] = sorted(name for name in dirs if name not in _SKIP_DIRS)
        if "package.xml" in files:
            found.append(Path(current) / "package.xml")
    return tuple(sorted(found))


def _setup_call(tree: ast.AST) -> ast.Call | None:
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        name = (
            getattr(func, "id", None)
            or getattr(func, "attr", None)
        )
        if name == "setup":
            return node
    return None


def _console_scripts(setup_py: Path) -> list[str] | None:
    try:
        tree = ast.parse(setup_py.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, SyntaxError):
        return None
    call = _setup_call(tree)
    if call is None:
        return []
    entry_value = None
    for keyword in call.keywords:
        if keyword.arg == "entry_points":
            entry_value = keyword.value
            break
    if not isinstance(entry_value, ast.Dict):
        return []
    scripts: list[str] = []
    for key, value in zip(entry_value.keys, entry_value.values):
        try:
            group = ast.literal_eval(key) if key is not None else None
            items = ast.literal_eval(value)
        except (ValueError, TypeError):
            continue
        if group == "console_scripts" and isinstance(items, (list, tuple)):
            scripts.extend(str(item) for item in items)
    return scripts


def _module_exists(package_root: Path, module: str) -> bool:
    parts = module.split(".")
    relative = package_root.joinpath(*parts)
    return relative.with_suffix(".py").is_file() or (relative / "__init__.py").is_file()


def _entrypoint_issues(
    package_name: str,
    package_root: Path,
    setup_py: Path,
    *,
    severity: str,
) -> list[RosWorkspaceIssue]:
    issues: list[RosWorkspaceIssue] = []
    scripts = _console_scripts(setup_py)
    if scripts is None:
        return [
            RosWorkspaceIssue(
                package_name,
                "setup_py_invalid",
                "cannot parse setup.py",
                str(setup_py),
                "error",
            )
        ]
    names: set[str] = set()
    for entry in scripts:
        script_name, separator, target = entry.partition("=")
        script_name = script_name.strip()
        target = target.strip()
        module = target.partition(":")[0].strip()
        if not separator or not script_name or not module:
            issues.append(
                RosWorkspaceIssue(
                    package_name,
                    "entrypoint_invalid",
                    f"invalid console script: {entry}",
                    str(setup_py),
                    "error",
                )
            )
            continue
        if script_name in names:
            issues.append(
                RosWorkspaceIssue(
                    package_name,
                    "entrypoint_duplicate",
                    f"duplicate console script: {script_name}",
                    str(setup_py),
                    "error",
                )
            )
        names.add(script_name)
        if not _module_exists(package_root, module):
            issues.append(
                RosWorkspaceIssue(
                    package_name,
                    "entrypoint_module_missing",
                    f"console script {script_name} targets missing module {module}",
                    str(setup_py),
                    severity,
                )
            )
    return issues


def validate_ros_workspace(
    root: str | os.PathLike[str],
    *,
    strict_entrypoints: bool = False,
) -> RosWorkspaceReport:
    """Validate ROS package metadata and Python console-script targets.

    Missing console-script modules are warnings by default because template
    workspaces may intentionally leave server implementations for the target
    project. Set ``strict_entrypoints=True`` to make them validation errors.
    """

    packages: list[RosPackageInfo] = []
    issues: list[RosWorkspaceIssue] = []
    names: dict[str, str] = {}
    for package_xml in discover_package_files(root):
        package_root = package_xml.parent
        try:
            document = ET.parse(package_xml).getroot()
        except (OSError, ET.ParseError) as exc:
            issues.append(
                RosWorkspaceIssue(
                    package_root.name, "package_xml_invalid",
                    f"cannot parse package.xml: {exc}", str(package_xml),
                )
            )
            continue
        if document.tag != "package":
            issues.append(
                RosWorkspaceIssue(
                    package_root.name,
                    "package_xml_invalid",
                    "package.xml root element must be <package>",
                    str(package_xml),
                )
            )
            continue
        name = (document.findtext("name") or "").strip()
        version = (document.findtext("version") or "").strip()
        build_type = (document.findtext("export/build_type") or "").strip()
        display = name or package_root.name
        if not name:
            issues.append(
                RosWorkspaceIssue(display, "package_name_missing", "package.xml lacks <name>", str(package_xml))
            )
        elif name in names:
            issues.append(
                RosWorkspaceIssue(
                    display, "package_name_duplicate",
                    f"duplicate package name also used by {names[name]}", str(package_xml),
                )
            )
        else:
            names[name] = str(package_xml)
        for tag in ("version", "maintainer", "license"):
            if not (document.findtext(tag) or "").strip():
                issues.append(
                    RosWorkspaceIssue(
                        display, f"package_{tag}_missing",
                        f"package.xml lacks <{tag}>", str(package_xml),
                    )
                )
        if not build_type:
            issues.append(
                RosWorkspaceIssue(
                    display, "build_type_missing",
                    "package.xml lacks export/build_type", str(package_xml),
                )
            )
        package = RosPackageInfo(name or package_root.name, str(package_root), version, build_type)
        packages.append(package)

        if build_type == "ament_python":
            setup_py = package_root / "setup.py"
            resource = package_root / "resource" / (name or package_root.name)
            if not setup_py.is_file():
                issues.append(
                    RosWorkspaceIssue(display, "setup_py_missing", "ament_python package lacks setup.py", str(package_root))
                )
            else:
                issues.extend(
                    _entrypoint_issues(
                        display,
                        package_root,
                        setup_py,
                        severity="error" if strict_entrypoints else "warning",
                    )
                )
            if not resource.is_file():
                issues.append(
                    RosWorkspaceIssue(
                        display, "ament_resource_missing",
                        f"missing resource/{name or package_root.name}", str(package_root),
                    )
                )
        elif build_type == "ament_cmake":
            if not (package_root / "CMakeLists.txt").is_file():
                issues.append(
                    RosWorkspaceIssue(
                        display, "cmakelists_missing",
                        "ament_cmake package lacks CMakeLists.txt", str(package_root),
                    )
                )
        elif build_type:
            issues.append(
                RosWorkspaceIssue(
                    display, "build_type_unsupported",
                    f"unsupported build type: {build_type}", str(package_xml),
                    "warning",
                )
            )

    if not packages and not issues:
        issues.append(
            RosWorkspaceIssue("", "packages_missing", "no package.xml found", str(Path(root).resolve()))
        )
    errors = [issue for issue in issues if issue.severity == "error"]
    return RosWorkspaceReport(
        valid=bool(packages) and not errors,
        packages=tuple(sorted(packages, key=lambda pkg: pkg.name)),
        issues=tuple(issues),
    )


def main(argv: list[str] | None = None) -> int:
    """CLI: validate a ROS workspace and print a JSON report."""

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", help="ROS source workspace or package directory")
    parser.add_argument(
        "--strict-entrypoints",
        action="store_true",
        help="treat missing console-script targets as errors",
    )
    args = parser.parse_args(argv)
    report = validate_ros_workspace(
        args.root,
        strict_entrypoints=args.strict_entrypoints,
    )
    print(json.dumps(report.as_dict(), ensure_ascii=False, indent=2))
    return 0 if report.valid else 1


if __name__ == "__main__":
    sys.exit(main())


__all__ = [
    "RosPackageInfo",
    "RosWorkspaceIssue",
    "RosWorkspaceReport",
    "discover_package_files",
    "main",
    "validate_ros_workspace",
]
