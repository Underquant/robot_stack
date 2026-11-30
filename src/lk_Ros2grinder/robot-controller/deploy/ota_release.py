#!/usr/bin/env python3
"""Build, validate, and publish a robot-controller release.

一条命令同时产出并上传两条通道（内容相同，只是分发方式不同）：

- **升级包**：``dist/robot-controller-v<版本>.tar.gz``（+ ``.sha256`` / ``.sig``），
  登记到平台 OTA（只登记，不调用 ``/upgrade``，从不下发车机）。
- **一键安装包**：同一个 ``tar.gz`` 套上自解压引导头得到 ``.run``，
  由 ``deploy/installer/publish.sh`` 组装成 ``dist/installer/publish/``
  （``.bin`` / ``.sha256.txt`` / ``bootstrap.sh`` / ``latest.txt``），
  再由 ``deploy/installer/publish_sftp.py`` 上传到静态站。

Vehicle dispatch remains a separate, explicit operator action in
``deploy/prebuild_so.py --ota-upgrade``.

Typical use from ``Ros2/robot-controller``:

    python tools/publish_ota.py --bump patch --device-no 900000000000001 --dry-run
    # 密码走环境变量，避免进 shell 历史
    set RC_SFTP_PASSWORD=******        # Linux/macOS: export RC_SFTP_PASSWORD=******
    python tools/publish_ota.py --bump patch --device-no 900000000000001
    python tools/publish_ota.py --status --device-no 900000000000001

发版是全量的：升级包与一键包一起产出、一起上传，没有「只发一半」的开关。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import tarfile
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from collections.abc import Iterable
from datetime import datetime, timezone
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))
# deploy/ 不是包（没有 __init__.py），同目录模块按脚本目录导入
_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))
import ws_fingerprint  # noqa: E402

_SEMVER_RE = re.compile(r"^(0|[1-9]\d*)\.(0|[1-9]\d*)\.(0|[1-9]\d*)$")
_DEVICE_NO_RE = re.compile(r"^90\d{13}$")
_VALID_BUMPS = ("major", "minor", "patch")
_PLATFORM_PATH = "/api/RosDeviceOta"
_ALLOWED_PLATFORM_OPERATIONS = frozenset({"check", "upload"})
_UPLOAD_ATTEMPTS = 3
_UPLOADED_STATES = {"uploaded", "verified", "uploaded_unverified", "already_registered"}
_PENDING_STATES = {"building", "built", "uploaded_unverified"}
_REQUIRED_PACKAGE_FILES = (
    "robot-controller/VERSION",
    "firmware_manifest.json",
    "robot-controller/main.py",
    "robot-controller/start.sh",
    "robot-controller/stop.sh",
    "robot-controller/deploy/update.sh",
    "robot-controller/deploy/ota/apply.sh",
    "robot-controller/deploy/lightning/default_livox.yaml",
    "robot-controller/deploy/installer/preflight.sh",
    "robot-controller/deploy/headless.sh",
    "robot-controller/deploy/ros2/cython_build_ros.py",
    "robot-controller/MANIFEST.json",
)
# 可选根级成员：hl_ws/install 成品（build.py --ws-payload / dist/ws-payload 清单）
_WS_PAYLOAD_MEMBER = "ros-ws-payload.tar.gz"

# 一键安装包静态站：publish.sh 用它烘焙 bootstrap.sh 的固定基址，
# publish_sftp.py 用它把 dist/installer/publish/ 传到 IIS 目录。
# 换站点时用 --base-url / --sftp-* 覆盖；密码只走环境变量 RC_SFTP_PASSWORD。
_DEFAULT_BASE_URL = "https://z2.subei88.com/Upload/RobotController"
_DEFAULT_SFTP_HOST = "iot.subei88.com"
_DEFAULT_SFTP_USER = "Administrator"
_DEFAULT_SFTP_REMOTE_DIR = (
    "/E:/subei_app/subei_iot_app_z02/wwwroot/Upload/RobotController"
)


class PublishError(RuntimeError):
    """A release precondition or validation failure suitable for user output."""


def configure_stdio() -> None:
    """Keep Chinese diagnostics readable when run from the Windows build host."""

    if os.name != "nt":
        return
    for stream in (sys.stdout, sys.stderr):
        reconfigure = getattr(stream, "reconfigure", None)
        if reconfigure is not None:
            try:
                reconfigure(encoding="utf-8")
            except (AttributeError, OSError, ValueError):
                pass


def log(message: str) -> None:
    print(f"[ota] {message}", flush=True)


def _utc_now() -> str:
    # timezone.utc is intentional: the device/tool environment still includes Python 3.10.
    return datetime.now(timezone.utc).isoformat(timespec="seconds")  # noqa: UP017


def _read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8").strip()
    except OSError as exc:
        raise PublishError(f"无法读取 {path}: {exc}") from exc


def read_version(root: Path = PROJECT_ROOT) -> str:
    version = _read_text(root / "VERSION")
    parse_version(version)
    return version


def parse_version(version: str) -> tuple[int, int, int]:
    match = _SEMVER_RE.fullmatch(str(version).strip())
    if not match:
        raise PublishError(
            f"版本号必须是纯 semver（如 2.1.50），当前为 {version!r}；"
            "带后缀会造成平台版本比较异常"
        )
    return tuple(int(part) for part in match.groups())


def bump_version(version: str, part: str) -> str:
    if part not in _VALID_BUMPS:
        raise PublishError(f"未知版本自增类型: {part}")
    major, minor, patch = parse_version(version)
    if part == "major":
        major, minor, patch = major + 1, 0, 0
    elif part == "minor":
        minor, patch = minor + 1, 0
    else:
        patch += 1
    return f"{major}.{minor}.{patch}"


def validate_device_no(value: str) -> str:
    device_no = str(value or "").strip()
    if not _DEVICE_NO_RE.fullmatch(device_no):
        raise PublishError(
            f"设备号格式错误: {device_no!r}；平台 deviceNo 必须是 90 开头的 15 位纯数字"
        )
    return device_no


def validate_platform_host(host: str) -> str:
    value = str(host or "").strip().rstrip("/")
    parsed = urllib.parse.urlsplit(value)
    if (
        parsed.scheme != "https"
        or not parsed.hostname
        or parsed.path not in ("", "/")
        or parsed.query
        or parsed.fragment
        or parsed.username
        or parsed.password
    ):
        raise PublishError(
            "platform_http_host 必须是 https://域名（可带端口），不能含路径、查询串或凭据；"
            f"当前为 {host!r}"
        )
    return value


def read_platform_host(root: Path = PROJECT_ROOT) -> str:
    config_path = root / "config" / "config.yaml"
    try:
        text = config_path.read_text(encoding="utf-8", errors="replace")
    except OSError as exc:
        raise PublishError(f"无法读取平台配置 {config_path}: {exc}") from exc
    match = re.search(r"(?m)^\s*platform_http_host\s*:\s*(.*)$", text)
    raw = match.group(1).split("#", 1)[0].strip() if match else ""
    if len(raw) >= 2 and raw[0] == raw[-1] and raw[0] in "\"'":
        raw = raw[1:-1]
    if not raw:
        raise PublishError(
            "config/config.yaml 未配置 platform_http_host；留空表示平台 HTTP 能力关闭，"
            "不能上传 OTA"
        )
    return validate_platform_host(raw)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    try:
        with path.open("rb") as handle:
            for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                digest.update(chunk)
    except OSError as exc:
        raise PublishError(f"无法读取文件 {path}: {exc}") from exc
    return digest.hexdigest()


def platform_url(platform_host: str, operation: str) -> str:
    """Build only the read-only check or registration-upload endpoint.

    Rejecting every other operation makes "build/upload never dispatches" an
    executable invariant rather than merely a documentation promise.
    """

    if operation not in _ALLOWED_PLATFORM_OPERATIONS:
        raise PublishError(f"发布工具不允许调用平台 OTA 操作: {operation}")
    return f"{platform_host}{_PLATFORM_PATH}/{operation}"


def _package_paths(root: Path, version: str) -> tuple[Path, Path, Path]:
    package = root / "dist" / f"robot-controller-v{version}.tar.gz"
    return package, Path(f"{package}.sha256"), Path(f"{package}.sig")


def _prebuilt_dir(root: Path, version: str) -> Path:
    return root / "dist" / "prebuilt-so" / version


def _ws_payload_sidecar(root: Path, version: str) -> Path:
    return root / "dist" / "ws-payload" / f"v{version}.json"


def _ws_payload_dir(root: Path) -> Path:
    return root / "dist" / "ws-payload"


def _state_dir(root: Path) -> Path:
    return root / "dist" / "ota-state"


def _state_path(root: Path, version: str) -> Path:
    return _state_dir(root) / f"v{version}.json"


def load_release_state(root: Path, version: str) -> dict:
    path = _state_path(root, version)
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise PublishError(f"发布状态文件损坏: {path}: {exc}") from exc
    if not isinstance(data, dict) or data.get("version") != version:
        raise PublishError(f"发布状态文件内容无效: {path}")
    return data


def save_release_state(root: Path, version: str, state: dict) -> Path:
    path = _state_path(root, version)
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {"schema": 1, "version": version, **state, "updated_at": _utc_now()}
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
        newline="\n",
    )
    os.replace(temporary, path)
    return path


def find_pending_release(root: Path) -> dict:
    """Return the newest incomplete local release, if any.

    This makes a rerun after a compile/package/upload interruption resume the
    same version instead of silently incrementing again.
    """

    directory = _state_dir(root)
    if not directory.is_dir():
        return {}
    candidates = []
    for path in directory.glob("v*.json"):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if not isinstance(data, dict) or data.get("status") not in _PENDING_STATES:
            continue
        version = str(data.get("version", ""))
        if _SEMVER_RE.fullmatch(version):
            candidates.append((path.stat().st_mtime, data))
    return max(candidates, default=(0.0, {}), key=lambda item: item[0])[1]


def _default_protected_modules(root: Path) -> set[str]:
    try:
        from deploy.cython_build import all_protected_modules

        return set(all_protected_modules(str(root)))
    except Exception as exc:
        raise PublishError(
            f"无法读取受保护模块清单: {type(exc).__name__}: {exc}"
        ) from exc


def validate_prebuilt(
    root: Path,
    version: str,
    expected_modules: Iterable[str] | None = None,
) -> int:
    directory = _prebuilt_dir(root, version)
    manifest_path = directory / "PREBUILD.json"
    if not directory.is_dir() or not manifest_path.is_file():
        raise PublishError(
            f"预编产物缺失: {directory}/PREBUILD.json；请先完成车机预编译"
        )
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise PublishError(f"预编清单损坏: {manifest_path}: {exc}") from exc
    if manifest.get("version") != version:
        raise PublishError(
            f"预编清单版本 {manifest.get('version')!r} 与目标版本 {version} 不一致"
        )
    files = manifest.get("files")
    if not isinstance(files, dict) or not files:
        raise PublishError(f"预编清单未记录任何模块: {manifest_path}")

    expected = set(expected_modules or _default_protected_modules(root))
    missing = sorted(expected - set(files))
    if missing:
        raise PublishError(
            f"预编产物缺少 {len(missing)} 个受保护模块: {', '.join(missing[:8])}"
            + (" ..." if len(missing) > 8 else "")
        )

    for module, details in sorted(files.items()):
        if not isinstance(details, dict) or not details.get("so"):
            raise PublishError(f"预编清单条目无效: {module}")
        artifact = directory / Path(module).parent / str(details["so"])
        if not artifact.is_file():
            raise PublishError(f"预编产物缺失: {artifact}")
        if artifact.stat().st_size != int(details.get("size", -1)):
            raise PublishError(f"预编产物大小不符: {artifact}")
        if sha256_file(artifact) != details.get("sha256"):
            raise PublishError(f"预编产物 SHA256 不符: {artifact}")
    return len(files)


def validate_signing(root: Path = PROJECT_ROOT) -> None:
    signing = root / "deploy" / "signing"
    private = signing / "private.pem"
    public = signing / "public.pem"
    if not private.is_file() or not public.is_file():
        raise PublishError(
            f"签名密钥缺失: 需要 {private} 和 {public}；先确认受控密钥已就位"
        )
    try:
        from cryptography.hazmat.primitives import serialization

        private_key = serialization.load_pem_private_key(
            private.read_bytes(), password=None
        )
        public_key = serialization.load_pem_public_key(public.read_bytes())
        private_public = private_key.public_key().public_bytes(
            serialization.Encoding.DER,
            serialization.PublicFormat.SubjectPublicKeyInfo,
        )
        shipped_public = public_key.public_bytes(
            serialization.Encoding.DER,
            serialization.PublicFormat.SubjectPublicKeyInfo,
        )
    except Exception as exc:
        raise PublishError(f"签名密钥无法加载: {type(exc).__name__}: {exc}") from exc
    if private_public != shipped_public:
        raise PublishError("deploy/signing/private.pem 与 public.pem 不是同一密钥对")


def _verify_signature(package: Path, signature_path: Path, root: Path) -> None:
    try:
        from cryptography.hazmat.primitives import hashes, serialization
        from cryptography.hazmat.primitives.asymmetric import padding

        public_key = serialization.load_pem_public_key(
            (root / "deploy" / "signing" / "public.pem").read_bytes()
        )
        public_key.verify(
            signature_path.read_bytes(),
            package.read_bytes(),
            padding.PKCS1v15(),
            hashes.SHA256(),
        )
    except Exception as exc:
        raise PublishError(f"OTA 包签名校验失败: {type(exc).__name__}: {exc}") from exc


def validate_package(root: Path, version: str) -> dict:
    """Fully validate the OTA tarball, sidecar hash, signature, and version."""

    package, checksum_path, signature_path = _package_paths(root, version)
    for path in (package, checksum_path, signature_path):
        if not path.is_file() or path.stat().st_size == 0:
            raise PublishError(f"OTA 三件套不完整，缺少或为空: {path}")

    actual_sha = sha256_file(package)
    checksum_text = _read_text(checksum_path)
    if not checksum_text:
        raise PublishError(f"SHA256 文件为空: {checksum_path}")
    expected_sha = checksum_text.split()[0].lower()
    if not re.fullmatch(r"[0-9a-f]{64}", expected_sha) or actual_sha != expected_sha:
        raise PublishError(
            f"OTA 包 SHA256 不符: 实际 {actual_sha}，校验文件 {expected_sha}"
        )

    _verify_signature(package, signature_path, root)

    try:
        with tarfile.open(package, "r:gz") as archive:
            members = {
                member.name.lstrip("./"): member for member in archive.getmembers()
            }
            missing = [name for name in _REQUIRED_PACKAGE_FILES if name not in members]
            if missing:
                raise PublishError(
                    f"OTA 包缺少 {len(missing)} 个关键件: {', '.join(missing)}"
                )
            package_version = archive.extractfile(
                members["robot-controller/VERSION"]
            ).read()
            if package_version.decode("utf-8", "replace").strip() != version:
                raise PublishError(f"包内 VERSION 与目标版本 {version} 不一致")
            firmware = json.loads(
                archive.extractfile(members["firmware_manifest.json"])
                .read()
                .decode("utf-8")
            )
            if firmware.get("version") != version:
                raise PublishError(
                    f"firmware_manifest.json 版本 {firmware.get('version')!r} "
                    f"与目标版本 {version} 不一致"
                )
            manifest = json.loads(
                archive.extractfile(members["robot-controller/MANIFEST.json"])
                .read()
                .decode("utf-8")
            )
            errors = []
            for entry in manifest.get("files", []):
                relative = str(entry.get("path", "")).lstrip("./")
                member = members.get(f"robot-controller/{relative}")
                if member is None or not member.isfile():
                    errors.append(f"{relative}: 缺失")
                    continue
                digest = hashlib.sha256(archive.extractfile(member).read()).hexdigest()
                if digest != entry.get("sha256"):
                    errors.append(f"{relative}: 哈希不符")
            if errors:
                raise PublishError(
                    f"包内 MANIFEST 校验失败（{len(errors)} 项）: "
                    + "; ".join(errors[:8])
                )
    except (OSError, tarfile.TarError, KeyError, ValueError) as exc:
        if isinstance(exc, PublishError):
            raise
        raise PublishError(f"OTA 包自检失败: {type(exc).__name__}: {exc}") from exc

    return {
        "package": str(package),
        "size": package.stat().st_size,
        "sha256": actual_sha,
        "manifest_files": len(manifest.get("files", [])),
        "ws_payload": _WS_PAYLOAD_MEMBER in members,
    }


def validate_remote_idle_state(state: dict) -> None:
    if not isinstance(state, dict) or not state:
        raise PublishError("车机未提供 state.json，无法确认空闲模式")
    mode = str(state.get("robot_mode", "")).strip().lower()
    nav_active = bool(state.get("nav_active", False))
    job_state = str(state.get("job_state", "idle")).strip().lower()
    if mode != "idle" or nav_active or job_state in {"running", "paused"}:
        raise PublishError(
            "车机不是空闲状态，拒绝发布："
            f"robot_mode={mode or '未知'} nav_active={nav_active} job_state={job_state}"
        )


def _read_remote_state(
    prebuild,
    ssh,
    robot: dict,
    *,
    require_idle: bool = True,
) -> dict:
    candidates = (
        f"{robot['data_dir']}/state.json",
        f"{robot['install_dir']}/data/state.json",
    )
    for path in candidates:
        out, _err, rc = prebuild._exec(ssh, f"cat {shlex.quote(path)}")
        if rc == 0 and out.strip():
            try:
                data = json.loads(out)
            except ValueError as exc:
                raise PublishError(
                    f"车机状态文件不是合法 JSON ({path}): {exc}"
                ) from exc
            if require_idle:
                validate_remote_idle_state(data)
            return data
    raise PublishError(
        "未能在车机上读到 state.json；无法确认空闲模式。检查路径: "
        + ", ".join(candidates)
    )


def remote_preflight(
    root: Path,
    robot_name: str,
    device_no: str | None,
    *,
    require_idle: bool = True,
) -> dict:
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    try:
        from deploy import prebuild_so as prebuild
    except Exception as exc:
        raise PublishError(
            f"无法加载现有预编译流程: {type(exc).__name__}: {exc}"
        ) from exc

    try:
        robot = getattr(prebuild._config, robot_name)
    except AttributeError as exc:
        raise PublishError(f"未知编译机配置: {robot_name}") from exc

    log(f"连接编译/目标车机 {robot['user']}@{robot['host']}:{robot['port']} ...")
    try:
        ssh = prebuild._connect(robot)
    except SystemExit as exc:
        raise PublishError("SSH 连接失败，无法执行设备号与空闲模式前置检查") from exc
    try:
        remote_device_no = prebuild._read_device_no(ssh, robot)
        if device_no:
            validate_device_no(device_no)
            if remote_device_no and remote_device_no != device_no:
                raise PublishError(
                    f"指定设备号 {device_no} 与车机 data/.device_no {remote_device_no} 不一致"
                )
        else:
            device_no = validate_device_no(remote_device_no)
        if not remote_device_no:
            raise PublishError(
                "车机没有 data/.device_no；请显式指定 --device-no，并确认目标车辆已建档"
            )
        state = _read_remote_state(prebuild, ssh, robot, require_idle=require_idle)
        car_version = prebuild._read_device_version(ssh, robot)
        parse_version(car_version)
    except SystemExit as exc:
        raise PublishError("车机前置检查失败") from exc
    finally:
        ssh.close()
    log(
        f"车机检查通过: deviceNo={device_no} current={car_version} "
        f"mode={state.get('robot_mode')} job_state={state.get('job_state', 'idle')}"
    )
    return {
        "robot": robot_name,
        "device_no": device_no,
        "car_version": car_version,
        "robot_mode": state.get("robot_mode"),
        "job_state": state.get("job_state", "idle"),
    }


def _http_json(
    url: str, method: str = "GET", data: bytes | None = None, timeout: int = 60
):
    request = urllib.request.Request(
        url,
        data=data if data is not None else (b"" if method == "POST" else None),
        method=method,
    )
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return json.loads(response.read().decode("utf-8", "replace")), None, ""
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode("utf-8", "replace")[:400]
        return None, exc.code, f"HTTP {exc.code} {detail}"
    except Exception as exc:  # noqa: BLE001
        return None, None, f"{type(exc).__name__}: {exc}"


def platform_check(platform_host: str, device_no: str, car_version: str) -> dict:
    url = (
        f"{platform_url(platform_host, 'check')}?"
        f"{urllib.parse.urlencode({'deviceNo': device_no, 'version': car_version})}"
    )
    reason = ""
    for method in ("GET", "POST"):
        for attempt in range(1, _UPLOAD_ATTEMPTS + 1):
            payload, code, reason = _http_json(url, method=method)
            if payload is not None:
                # 平台成功信封用 `status`，部分接口用 `success`，两个都认；只认 success 会把
                # 「发现新版本」这种正常结果误判成拒绝（msg_code=Success 时 status=true）。
                ok = payload.get("success")
                if ok is None:
                    ok = payload.get("status")
                if ok:
                    return payload.get("data") or {}
                message = str(payload.get("msg") or payload.get("message") or "")
                if any(
                    marker in message
                    for marker in ("没有新版本", "无新版本", "已是最新", "已为最新", "发现新版本", "有新版本")
                ):
                    data = payload.get("data") or {}
                    return {**data, "message": message}
                raise PublishError(f"平台拒绝 OTA 状态查询: {message}")
            if code == 404:
                raise PublishError(f"平台 OTA 接口不存在（404）: {url}")
            if code == 405:
                break
            if attempt < _UPLOAD_ATTEMPTS:
                time.sleep(2)
    raise PublishError(f"平台 OTA 状态查询失败: {reason or '未知错误'}")


def _upload_package(
    root: Path, version: str, device_no: str, platform_host: str
) -> dict:
    package, checksum_path, signature_path = _package_paths(root, version)
    boundary = "----sbota" + uuid.uuid4().hex
    body = bytearray()

    def part_header(disposition: str) -> None:
        body.extend(f"--{boundary}\r\n{disposition}\r\n\r\n".encode())

    part_header('Content-Disposition: form-data; name="deviceNo"')
    body.extend(device_no.encode() + b"\r\n")
    for path in (package, checksum_path, signature_path):
        part_header(
            f'Content-Disposition: form-data; name="files"; filename="{path.name}"\r\n'
            "Content-Type: application/octet-stream"
        )
        body.extend(path.read_bytes())
        body.extend(b"\r\n")
    body.extend(f"--{boundary}--\r\n".encode())

    url = platform_url(platform_host, "upload")
    log(f"上传登记（只登记，不下发）: {url}")
    log(f"deviceNo={device_no} version={version} payload={len(body) / 1048576:.1f} MB")
    reason = ""
    payload = None
    for attempt in range(1, _UPLOAD_ATTEMPTS + 1):
        request = urllib.request.Request(
            url,
            data=bytes(body),
            method="POST",
            headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
        )
        try:
            with urllib.request.urlopen(request, timeout=600) as response:
                payload = json.loads(response.read().decode("utf-8", "replace"))
            break
        except urllib.error.HTTPError as exc:
            reason = f"HTTP {exc.code} {exc.read().decode('utf-8', 'replace')[:300]}"
        except Exception as exc:  # noqa: BLE001
            reason = f"{type(exc).__name__}: {exc}"
        log(f"上传第 {attempt}/{_UPLOAD_ATTEMPTS} 次失败: {reason}")
        if attempt < _UPLOAD_ATTEMPTS:
            time.sleep(5)
    if payload is None:
        raise PublishError(f"平台上传失败（已重试 {_UPLOAD_ATTEMPTS} 次）: {reason}")
    if not payload.get("success"):
        raise PublishError(
            f"平台拒绝上传登记: {payload.get('message') or payload.get('msg')}"
        )

    data = payload.get("data") or {}
    local_sha = sha256_file(package)
    platform_sha = data.get("packageSha256")
    if platform_sha and platform_sha != local_sha:
        raise PublishError(
            f"平台接收的 SHA256 与本地不一致: 平台 {platform_sha} / 本地 {local_sha}"
        )
    target_version = data.get("targetVersion")
    if target_version and target_version != version:
        raise PublishError(
            f"平台登记目标版本异常: 返回 {target_version}，预期 {version}"
        )
    return data


def _compare_platform_target(status: dict, version: str) -> str:
    target = str(status.get("targetVersion") or "").strip()
    if not target or not _SEMVER_RE.fullmatch(target):
        return "absent"
    if target == version:
        return "same"
    if parse_version(target) > parse_version(version):
        return "ahead"
    return "behind"


def _verify_platform_registration(
    platform_host: str,
    device_no: str,
    car_version: str,
    version: str,
) -> dict:
    last = {}
    for attempt in range(1, _UPLOAD_ATTEMPTS + 1):
        last = platform_check(platform_host, device_no, car_version)
        if str(last.get("targetVersion") or "") == version and bool(
            last.get("hasUpgrade")
        ):
            return last
        if attempt < _UPLOAD_ATTEMPTS:
            time.sleep(2)
    raise PublishError(
        "上传已返回成功，但平台 /check 未确认目标版本；"
        f"已记录为 uploaded_unverified，禁止重复上传。平台返回: {json.dumps(last, ensure_ascii=False)}"
    )


def _run_checked(command: list[str], description: str) -> None:
    log(description)
    result = subprocess.run(command, check=False, cwd=PROJECT_ROOT)
    if result.returncode != 0:
        raise PublishError(f"{description}失败（exit {result.returncode}）")


def _payload_has_livox_sdk(path: Path) -> bool:
    """载荷是否带了 Livox-SDK2 运行库（usr-local/lib/liblivox_lidar_sdk_shared.so）。

    livox_ros_driver2 是运行期 dlopen 它（不是 DT_NEEDED，ldd 查不出来）。缺这个库的载荷
    （2.2.5 及更早的 prebuild 产物只打两个工作区）在卸载重装/裸板首装后驱动秒退、
    点云与定位全哑，故复用旧归档前必须先判，缺了就回落重新从车机打包。
    """
    try:
        with tarfile.open(path, "r:gz") as tar:
            return any(
                name.lstrip("./") == "usr-local/lib/liblivox_lidar_sdk_shared.so"
                for name in tar.getnames()
            )
    except (OSError, tarfile.TarError):
        return False


def _latest_local_payload(root: Path) -> tuple[Path, dict] | None:
    """取 dist/ws-payload 里最新一份可用载荷（json、同名 tar.gz 与 Livox-SDK2 都在才算数）"""
    payload_dir = _ws_payload_dir(root)
    if not payload_dir.is_dir():
        return None
    candidates: list[tuple[tuple[int, ...], Path]] = []
    for path in payload_dir.glob("v*.json"):
        try:
            candidates.append((_semver_key(path.stem[1:]), path))
        except ValueError:
            continue
    for _, sidecar in sorted(candidates, reverse=True):
        try:
            meta = json.loads(sidecar.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        tar = payload_dir / str(meta.get("file") or "")
        if not (tar.is_file() and meta.get("sha256")):
            continue
        if not _payload_has_livox_sdk(tar):
            log(f"跳过 {tar.name}：载荷不含 Livox-SDK2（usr-local/lib/liblivox_lidar_sdk_shared.so）")
            continue
        return tar, meta
    return None


def _reuse_ws_payload(version: str) -> bool:
    """工作区没改动时，把本地最近一份载荷登记成本次版本（不连车机、不重新打包）。

    车机上的 ~/hl_ws/install、~/ws_livox/install 会随重编、现场标定回填而变化，
    不能当作发版基准；只有 dist/ws-payload/v<版本>.tar.gz 是带 sha256 的不可变副本。
    所以这里只从 dist/ 取：拷一份改名为新版本，重算 size/sha256 写进清单。
    """
    payload_dir = _ws_payload_dir(PROJECT_ROOT)
    sidecar = _ws_payload_sidecar(PROJECT_ROOT, version)
    dst_tar = payload_dir / f"v{version}.tar.gz"
    if sidecar.is_file() and dst_tar.is_file():
        if _payload_has_livox_sdk(dst_tar):
            log(f"复用本次已拉回的载荷: {dst_tar.name}")
            return True
        log(f"WARNING: {dst_tar.name} 不含 Livox-SDK2，不复用（回落到从车机重新打包）")
        return False

    found = _latest_local_payload(PROJECT_ROOT)
    if found is None:
        return False
    src_tar, meta = found
    if src_tar.resolve() != dst_tar.resolve():
        if dst_tar.exists():
            dst_tar.unlink()
        shutil.copy2(src_tar, dst_tar)
    reused = {
        **meta,
        "version": version,
        "file": dst_tar.name,
        "size": dst_tar.stat().st_size,
        "sha256": sha256_file(dst_tar),
        "reused_from": src_tar.name,
    }
    sidecar.write_text(
        json.dumps(reused, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    log(
        f"工作区无改动：复用 {src_tar.name} 作为 v{version} 载荷"
        f"（{reused['size'] / 1048576:.1f} MB, sha256={reused['sha256'][:12]}…）"
    )
    return True


def _build_prebuilt(version: str, args: argparse.Namespace, pending: bool) -> None:
    current = read_version(PROJECT_ROOT)
    command = [
        sys.executable,
        "-B",
        str(PROJECT_ROOT / "deploy" / "prebuild_so.py"),
        "--no-pack",
    ]
    if current != version:
        command.extend(["--bump", args.bump])
    command.extend(
        [
            "--robot",
            args.robot,
            "--jobs",
            str(args.jobs),
            "--timeout",
            str(args.timeout),
        ]
    )
    if args.keep:
        command.append("--keep")
    if args.with_hl_ws:
        # 载荷一律以本地 dist/ws-payload 的带校验副本为准（车机 install 会随重编、
        # 现场标定回填而变，不能当发版基准）。按源码指纹判断：
        #   有改动 → 只在车机重编改动过的那一份；prebuild 只从车上取这一份成品，
        #            没重编的那份从上一版归档取成员（不从车上捞，保证可复现）
        #   无改动 → 直接复用最近一份归档，不连车机、不重新打包
        #   没改动且无归档 → 拒绝发版（要求的可复现来源不存在）
        targets, reason = ws_fingerprint.decide(PROJECT_ROOT)
        log(f"工作区编译范围: {','.join(targets) or '无'}（{reason}）")
        if targets:
            _run_checked(
                [
                    sys.executable,
                    "-B",
                    str(PROJECT_ROOT / "deploy" / "rebuild_ws.py"),
                    "--robot",
                    args.robot,
                ],
                f"在车机重编改动过的工作区 {','.join(targets)}",
            )
            # 只把真正重编过的那份从编译机取成品，另一份由 prebuild 从上一版归档取
            rebuilt = []
            if "hl_ws" in targets:
                rebuilt.append("hl_ws")
            if "livox" in targets:
                rebuilt.append("ws_livox")
            command.extend(["--with-hl-ws", "--rebuilt", ",".join(rebuilt)])
        elif _reuse_ws_payload(version):
            pass  # 已在 dist 里登记好本次载荷，prebuild_so.py 只管后端 .so
        else:
            raise PublishError(
                "工作区源码没有改动，但 dist/ws-payload 里没有可复用的归档（首次发版或归档被清）。"
                "拒绝从编译机现场目录取未重编的成品（那样发出去的包不可复现）。"
                "先重编两个工作区再发版: python deploy/rebuild_ws.py --all"
            )
    action = "续跑" if pending else "开始"
    _run_checked(command, f"{action}车机预编译，目标版本 {version}")
    if read_version(PROJECT_ROOT) != version:
        raise PublishError(
            f"预编完成后本地 VERSION={read_version(PROJECT_ROOT)}，与目标版本 {version} 不一致"
        )


def _build_package(version: str, args: argparse.Namespace) -> None:
    if args.with_hl_ws and not _ws_payload_sidecar(PROJECT_ROOT, version).is_file():
        # 预编产物已存在时不会重跑 prebuild_so.py → hl_ws 载荷没拉过；build.py 只会打一行
        # 「本次 OTA 包不含 hl_ws 成品」继续打包，这里显式拦住（别发出去才发现包里没有）
        raise PublishError(
            f"未找到 v{version} 的 hl_ws 载荷清单（dist/ws-payload/v{version}.json）；"
            "先跑 python deploy/prebuild_so.py --with-hl-ws 拉回载荷再发布"
        )
    # --offline：同一次构建顺带产出离线一键安装包（dist/installer/*.run）。
    # 它与 OTA tar.gz 用的是同一份包体，只是套了自解压引导头 —— 两条通道内容一致。
    command = [
        sys.executable,
        "-B",
        str(PROJECT_ROOT / "build.py"),
        "--offline",
    ]
    if args.legacy_model:
        command.extend(["--legacy-model", args.legacy_model])
    _run_checked(command, f"构建 OTA 包 + 一键安装包 {version}")
    _record_source_fingerprints(version)


def _record_source_fingerprints(version: str) -> None:
    """把本次两个工作区的源码指纹写进载荷清单，下次发版据此决定要编哪个。

    必须在 build.py 之后写：清单先被 build.py 读走（内嵌载荷），这里只追加字段，
    不影响已经打好的包。
    """
    sidecar = _ws_payload_sidecar(PROJECT_ROOT, version)
    if not sidecar.is_file():
        return
    try:
        meta = json.loads(sidecar.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        log(f"WARNING: 载荷清单不可读，本次未记录源码指纹: {exc}")
        return
    meta["source_fingerprints"] = {
        ws: ws_fingerprint.fingerprint(PROJECT_ROOT, ws) for ws in ws_fingerprint.WS_ROOTS
    }
    sidecar.write_text(
        json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    log("已记录源码指纹（下次发版按它判断要重编哪个工作区）")


def _installer_run_path(root: Path, version: str) -> Path:
    return (
        root
        / "dist"
        / "installer"
        / f"robot-controller-installer-v{version}.run"
    )


def _find_bash() -> str | None:
    """定位 bash：PATH 优先，Windows 上回退到 Git for Windows 的默认安装路径。

    打包机是 Windows、而 publish.sh 是 bash 脚本；Git Bash 通常不在 PATH 里，
    这里按常见安装位置兜底，避免发版卡在「找不到 bash」。
    """
    found = shutil.which("bash")
    if found:
        return found
    if os.name == "nt":
        for candidate in (
            r"C:\Program Files\Git\bin\bash.exe",
            r"C:\Program Files (x86)\Git\bin\bash.exe",
            os.path.expandvars(r"%LOCALAPPDATA%\Programs\Git\bin\bash.exe"),
        ):
            if os.path.isfile(candidate):
                return candidate
    return None


def _publish_installer(version: str) -> None:
    """组装一键安装包发布物（publish.sh）并上传静态站（publish_sftp.py）。

    发版是全量的：升级包与一键包一起出去，任何一步缺失都算发布未完成。
    """
    run_path = _installer_run_path(PROJECT_ROOT, version)
    if not run_path.is_file():
        raise PublishError(
            f"缺少离线一键安装包 {run_path.name}；"
            "build.py --offline 未产出，请检查 dist/installer/"
        )

    bash = _find_bash()
    if not bash:
        raise PublishError(
            "找不到 bash，无法运行 deploy/installer/publish.sh；"
            "Windows 请安装 Git for Windows，或把 Git 的 bin 目录加入 PATH"
        )

    _run_checked(
        [
            bash,
            # 必须给 POSIX 路径：Windows 上把 `d:\...` 原样交给 Git Bash，反斜杠会被当转义，
            # bash 打不开脚本直接 exit 1（且不打印任何错误），表现为「组装失败」。
            (PROJECT_ROOT / "deploy" / "installer" / "publish.sh").as_posix(),
            "--base-url",
            _DEFAULT_BASE_URL,
        ],
        f"组装一键安装包发布物 v{version}",
    )

    if not os.environ.get("RC_SFTP_PASSWORD") and not os.environ.get("RC_SFTP_KEY"):
        raise PublishError(
            "未提供静态站凭据：设置 RC_SFTP_KEY（私钥路径，免密）或 RC_SFTP_PASSWORD（密码）"
        )

    _run_checked(
        [
            sys.executable,
            "-B",
            str(PROJECT_ROOT / "deploy" / "installer" / "publish_sftp.py"),
            "--host",
            _DEFAULT_SFTP_HOST,
            "--port",
            "22",
            "--user",
            _DEFAULT_SFTP_USER,
            "--remote-dir",
            _DEFAULT_SFTP_REMOTE_DIR,
            "--local-dir",
            str(PROJECT_ROOT / "dist" / "installer" / "publish"),
        ],
        f"上传一键安装包 v{version} 到静态站",
    )


# 全量重编的编译工作区（rebuild_ws.py 上传源码到车机后的落点）。
# install 成品已由 rebuild_ws.sh 落位到 ~/hl_ws、~/ws_livox，并被打进 OTA 包根级的
# ros-ws-payload.tar.gz；发版成功后它就只剩日志价值，留着每轮多占 100MB 级空间。
_WS_FULL_DIR = "/home/linaro/ws_full"


def _cleanup_ws_full(robot_name: str) -> None:
    """发版成功后删除车机上的编译工作区，回收磁盘。

    只做清理，失败不终止发版：包已经上传、OTA 已经登记，删不掉只是下次多占点空间。
    """
    sys.path.insert(0, str(PROJECT_ROOT))
    try:
        from deploy import prebuild_so as prebuild
    except Exception as exc:  # noqa: BLE001 - 清理属附属动作，任何异常都不该影响发版结论
        log(f"跳过清理编译工作区（无法加载预编译流程: {type(exc).__name__}）")
        return
    try:
        robot = getattr(prebuild._config, robot_name)
    except AttributeError:
        log(f"跳过清理编译工作区（未知编译机配置: {robot_name}）")
        return
    try:
        ssh = prebuild._connect(robot)
    except SystemExit:
        log(f"跳过清理编译工作区（SSH 连不上 {_WS_FULL_DIR} 所在车机）")
        return
    try:
        out, _err, _rc = prebuild._exec(ssh, f"du -sh {_WS_FULL_DIR} 2>/dev/null")
        size = out.strip().split("\t")[0].strip() if out.strip() else "不存在"
        if size == "不存在":
            log(f"编译工作区 {_WS_FULL_DIR} 已不存在，无需清理")
            return
        _out, _err2, rc = prebuild._exec(ssh, f"rm -rf {_WS_FULL_DIR}")
        if rc == 0:
            log(f"已清理编译工作区 {_WS_FULL_DIR}（释放 {size}）")
        else:
            log(f"WARNING 清理编译工作区失败（rc={rc}），可手工执行 rm -rf {_WS_FULL_DIR}")
    finally:
        ssh.close()


# 发版成功后 dist/ 只留当前版本：每个版本在 dist 里占 5 份（包 / .run / 预编 .so /
# 工作区载荷 / 登记状态），单份 30MB 级，攒十几轮就是几 GB。旧版本线上和平台都已归档，
# 车机也早升上去了，本地留着没有回滚价值。
_DIST_KEEP_VERSIONS = 1


def _semver_key(version: str) -> tuple[int, ...]:
    return tuple(int(part) for part in version.split("."))


def _path_size(path: Path) -> int:
    if path.is_file():
        return path.stat().st_size
    return sum(item.stat().st_size for item in path.rglob("*") if item.is_file())


def _remove_path(path: Path) -> None:
    if path.is_dir():
        shutil.rmtree(path, ignore_errors=True)
        return
    try:
        path.unlink()
    except OSError:
        pass


def _dist_versions(dist: Path) -> set[str]:
    """dist 里出现过的所有版本号（任一子目录留下痕迹就算它还占着位置）。

    只看顶层 tar.gz 会漏：包先被人工删掉、状态文件却还在的版本永远清不掉。
    """
    pattern = re.compile(r"v?(\d+\.\d+\.\d+)")
    versions: set[str] = set()
    for sub, suffixes in (
        ("", ("robot-controller-v*.tar.gz", "robot-controller-v*.tar.gz.sha256", "robot-controller-v*.tar.gz.sig")),
        ("installer", ("robot-controller-installer-v*.run", "robot-controller-installer-v*.run.sha256")),
        ("installer/publish", ("*v*.bin", "*v*.tar.gz")),
        ("ws-payload", ("v*.tar.gz", "v*.json")),
        ("ota-state", ("v*.json",)),
    ):
        for suffix in suffixes:
            for path in (dist / sub).glob(suffix):
                match = pattern.search(path.name)
                if match:
                    versions.add(match.group(1))
    prebuilt = dist / "prebuilt-so"
    if prebuilt.is_dir():
        for path in prebuilt.iterdir():
            if path.is_dir() and re.fullmatch(r"\d+\.\d+\.\d+", path.name):
                versions.add(path.name)
    return versions


def _prune_dist(root: Path, version: str, keep: int = _DIST_KEEP_VERSIONS) -> None:
    """发版结束后清掉 dist 里超过 keep 个的旧版本产物（本次版本始终保留）。

    只做清理，失败不终止发版：包已上传、OTA 已登记，删不掉只是本地多占点空间。
    """
    dist = root / "dist"
    found = _dist_versions(dist)
    found.add(version)
    survivors = set(sorted(found, key=_semver_key)[-keep:]) | {version}
    stale = sorted(found - survivors, key=_semver_key)
    if not stale:
        log(f"dist 只保留最近 {keep} 个版本，无需清理")
        return
    freed = 0
    removed = 0
    for old in stale:
        candidates = [
            dist / f"robot-controller-v{old}.tar.gz",
            dist / f"robot-controller-v{old}.tar.gz.sha256",
            dist / f"robot-controller-v{old}.tar.gz.sig",
            dist / "installer" / f"robot-controller-installer-v{old}.run",
            dist / "installer" / f"robot-controller-installer-v{old}.run.sha256",
            dist / "prebuilt-so" / old,
            dist / "ws-payload" / f"v{old}.tar.gz",
            dist / "ws-payload" / f"v{old}.json",
            dist / "ota-state" / f"v{old}.json",
        ]
        for path in candidates:
            if not path.exists():
                continue
            freed += _path_size(path)
            _remove_path(path)
            removed += 1
        # 静态站暂存目录里残留的同版本文件（.bin / 三件套副本）
        for path in sorted((dist / "installer" / "publish").glob(f"*v{old}*")):
            freed += _path_size(path)
            _remove_path(path)
            removed += 1
    for log_path in dist.glob("*.log"):
        if any(old in log_path.name for old in stale):
            freed += _path_size(log_path)
            _remove_path(log_path)
            removed += 1
    log(
        f"dist 已清理 {removed} 项旧版本产物（释放 {freed / 1048576:.1f} MB），"
        f"保留 {', '.join(sorted(survivors, key=_semver_key))}"
    )


def _resolve_target(root: Path, bump: str | None) -> tuple[str, dict]:
    pending = find_pending_release(root)
    if pending:
        version = str(pending["version"])
        current = read_version(root)
        allowed = {version, str(pending.get("base_version") or "")}
        if current not in allowed:
            raise PublishError(
                f"发现旧发布状态 v{version}，但当前 VERSION 已是 {current}；"
                "请先核对 dist/ota-state/，避免误续旧版本"
            )
        log(
            f"发现未完成发布 v{version}（状态 {pending.get('status')}），将续跑同一版本"
        )
        return version, pending
    if not bump:
        raise PublishError("新发布必须显式指定 --bump major|minor|patch，避免误改版本")
    current = read_version(root)
    version = bump_version(current, bump)
    return version, {"base_version": current, "bump": bump, "status": "new"}


def _print_platform_status(status: dict) -> None:
    if status.get("message"):
        log(f"平台状态消息: {status['message']}")
    log(
        "平台 OTA 状态: "
        f"deviceNo={status.get('deviceNo')} current={status.get('currentVersion')} "
        f"target={status.get('targetVersion')} hasUpgrade={status.get('hasUpgrade')} "
        f"otaNo={status.get('otaNo')} upgradeStatus={status.get('upgradeStatus')}"
    )
    if status.get("packageName") or status.get("sha256"):
        log(f"平台包: {status.get('packageName')} sha256={status.get('sha256')}")


def _print_local_state(root: Path, version: str) -> None:
    state = load_release_state(root, version)
    if state:
        log(
            f"本地发布状态: v{version} status={state.get('status')} "
            f"otaNo={state.get('ota_no', '')} uploaded_at={state.get('uploaded_at', '')}"
        )
    else:
        log(f"本地发布状态: v{version} 尚无记录")


def _status_command(args: argparse.Namespace) -> int:
    platform_host = read_platform_host(PROJECT_ROOT)
    device_no = validate_device_no(args.device_no) if args.device_no else None
    remote = remote_preflight(PROJECT_ROOT, args.robot, device_no, require_idle=False)
    status = platform_check(platform_host, remote["device_no"], remote["car_version"])
    _print_platform_status(status)
    return 0


def run(args: argparse.Namespace) -> int:
    if args.status:
        if args.bump or args.dry_run or args.check or args.local_only:
            raise PublishError(
                "--status 不能与 --bump / --dry-run / --check / --local-only 同用"
            )
        return _status_command(args)
    if args.check:
        args.dry_run = True
    if args.local_only and not args.dry_run:
        raise PublishError("--local-only 只允许与 --dry-run 同用；真实发布必须检查车机")
    if args.local_only and not args.device_no:
        raise PublishError("--local-only dry-run 仍需 --device-no 以校验设备号")

    platform_host = read_platform_host(PROJECT_ROOT)
    validate_signing(PROJECT_ROOT)
    log(f"平台域名检查通过: {platform_host}")

    version, state = _resolve_target(PROJECT_ROOT, args.bump)
    log(f"发布计划: {read_version(PROJECT_ROOT)} -> {version}（升级包 + 一键安装包）")

    prior_state = load_release_state(PROJECT_ROOT, version)
    if prior_state.get("status") in _UPLOADED_STATES:
        _print_local_state(PROJECT_ROOT, version)
        # uploaded_unverified 属于「已上传、只差核对」：这里补一次 /check，
        # 通过就收敛成 verified（否则它会一直挂在 _PENDING_STATES 里，后续续跑都卡死）
        if prior_state.get("status") == "uploaded_unverified":
            device_no = str(prior_state.get("device_no") or args.device_no or "")
            car_version = str(prior_state.get("car_version") or "")
            if device_no and car_version:
                try:
                    status = _verify_platform_registration(
                        platform_host, device_no, car_version, version
                    )
                except PublishError as exc:
                    log(f"补核对未通过: {exc}")
                else:
                    save_release_state(
                        PROJECT_ROOT,
                        version,
                        {
                            **prior_state,
                            "status": "verified",
                            "platform_status": status,
                            "verify_error": "",
                        },
                    )
                    log("平台登记核对通过，发布状态已收敛为 verified")
        log("该版本已上传登记，跳过重复上传；如需新发布请显式使用 --bump")
        # 升级包已登记；本地若有一键安装包就补发一次（幂等），避免半发布状态
        _publish_installer(version)
        return 0

    remote = None
    if args.local_only:
        validate_device_no(args.device_no)
        log("dry-run: 已按要求跳过车机 SSH 前置检查（仅限本地预演，不能用于真实发布）")
    else:
        remote = remote_preflight(PROJECT_ROOT, args.robot, args.device_no)
        if parse_version(version) <= parse_version(remote["car_version"]):
            raise PublishError(
                f"目标版本 {version} 不高于车机当前版本 {remote['car_version']}，拒绝构建"
            )

    prebuilt_exists = _prebuilt_dir(PROJECT_ROOT, version).is_dir()
    package, _, _ = _package_paths(PROJECT_ROOT, version)
    package_exists = package.is_file()

    if package_exists:
        package_info = validate_package(PROJECT_ROOT, version)
        log(
            f"复用已自检 OTA 包: {package_info['size'] / 1048576:.1f} MB "
            f"sha256={package_info['sha256']}"
        )
        if args.with_hl_ws and not package_info["ws_payload"]:
            # 上次中断留下的中间产物（不含工作区载荷的半成品）：复用它会发出
            # 「新后端 + 老定位/老雷达驱动」的包。这里直接删掉按当前状态重建，
            # 不让操作员手工清理 —— 续跑应当只是一条命令的事。
            log(f"已有 v{version} 包不含工作区载荷，判定为上次中断的中间产物，删除后重建")
            for stale in _package_paths(PROJECT_ROOT, version):
                if stale.is_file():
                    stale.unlink()
            package_exists = False
    elif prebuilt_exists:
        files = validate_prebuilt(PROJECT_ROOT, version)
        log(f"复用已自检预编产物: {files} 个模块")
    elif args.local_only:
        log("dry-run: 预编产物不存在，真实执行时将先调用 deploy/prebuild_so.py")
    else:
        log("预编产物不存在，真实执行时将先调用 deploy/prebuild_so.py")

    if args.dry_run:
        if args.with_hl_ws:
            targets, reason = ws_fingerprint.decide(PROJECT_ROOT)
            if targets:
                scope = ",".join(targets)
            elif _latest_local_payload(PROJECT_ROOT) is not None:
                scope = "无（复用 dist/ws-payload 里最新一份归档，不连车机重打）"
            else:
                scope = "无（本地没有可用归档，真实执行时会拒绝发版，要求先重编）"
            log(f"工作区编译范围: {scope}（{reason}）")
        if remote:
            status = platform_check(
                platform_host, remote["device_no"], remote["car_version"]
            )
            _print_platform_status(status)
        log("dry-run 完成：未修改版本、未编译、未上传、未下发")
        return 0

    if remote is None:
        raise PublishError("内部错误：真实发布缺少车机前置检查结果")
    status = platform_check(platform_host, remote["device_no"], remote["car_version"])
    _print_platform_status(status)
    target_relation = _compare_platform_target(status, version)
    if target_relation == "same":
        save_release_state(
            PROJECT_ROOT,
            version,
            {
                "status": "already_registered",
                "device_no": remote["device_no"],
                "car_version": remote["car_version"],
                "ota_no": status.get("otaNo"),
                "platform_status": status,
            },
        )
        log("平台已有同版本登记，跳过重复上传")
        # 本地若已有一键安装包，仍补一次静态站发布（幂等：同名 .bin 覆盖、latest.txt 最后翻），
        # 避免「升级包已登记、一键包没传」这种半发布状态。
        _publish_installer(version)
        return 0
    if target_relation == "ahead":
        raise PublishError(
            f"平台目标版本 {status.get('targetVersion')} 已高于待发布 {version}；"
            "请基于最新版本重新自增"
        )

    if not package_exists:
        if not state:
            state = {"base_version": read_version(PROJECT_ROOT), "bump": args.bump}
        save_release_state(
            PROJECT_ROOT,
            version,
            {
                **state,
                "status": "building",
                "device_no": remote["device_no"],
                "car_version": remote["car_version"],
                "started_at": state.get("started_at", _utc_now()),
            },
        )
        if not _prebuilt_dir(PROJECT_ROOT, version).is_dir():
            _build_prebuilt(
                version,
                args,
                pending=state.get("status") == "building" and version in str(state),
            )
        files = validate_prebuilt(PROJECT_ROOT, version)
        log(f"预编自检通过: {files} 个模块")
        _build_package(version, args)
        package_info = validate_package(PROJECT_ROOT, version)
    else:
        package_info = validate_package(PROJECT_ROOT, version)

    save_release_state(
        PROJECT_ROOT,
        version,
        {
            **state,
            "status": "built",
            "device_no": remote["device_no"],
            "car_version": remote["car_version"],
            "package_sha256": package_info["sha256"],
        },
    )
    data = _upload_package(PROJECT_ROOT, version, remote["device_no"], platform_host)
    uploaded_state = {
        **state,
        "status": "uploaded",
        "device_no": remote["device_no"],
        "car_version": remote["car_version"],
        "package_sha256": package_info["sha256"],
        "uploaded_at": _utc_now(),
        "ota_no": data.get("otaNo"),
        "package_url": data.get("packageUrl"),
        "upgrade_status": data.get("upgradeStatusName") or data.get("upgradeStatus"),
        "response": data,
    }
    save_release_state(PROJECT_ROOT, version, uploaded_state)
    log(
        f"上传登记成功: otaNo={data.get('otaNo')} target={data.get('targetVersion')} "
        f"status={data.get('upgradeStatusName') or data.get('upgradeStatus')} isNew={data.get('isNew')}"
    )

    try:
        verified = _verify_platform_registration(
            platform_host,
            remote["device_no"],
            remote["car_version"],
            version,
        )
    except PublishError as exc:
        save_release_state(
            PROJECT_ROOT,
            version,
            {
                **uploaded_state,
                "status": "uploaded_unverified",
                "verify_error": str(exc),
            },
        )
        log(str(exc))
        return 1

    save_release_state(
        PROJECT_ROOT,
        version,
        {
            **uploaded_state,
            "status": "verified",
            "verified_at": _utc_now(),
            "platform_status": verified,
        },
    )
    _print_platform_status(verified)
    # 升级包已登记并核对通过，接着把同一份包的一键安装包发布到静态站。
    # 失败会以非 0 退出（此时平台上已有可用升级包，重跑会走「已登记」分支补传，不会重复登记）。
    _publish_installer(version)
    # 包已上传、OTA 已登记 → 车机上的全量编译工作区没用了，当次就删掉
    _cleanup_ws_full(args.robot)
    # 本地产物同步收敛：dist 只留当前版本
    _prune_dist(PROJECT_ROOT, version)
    log("发布完成：升级包已登记、一键安装包已上传静态站；未下发车机")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="robot-controller 一条命令发版：升级包（平台 OTA 登记）"
        " + 一键安装包（静态站上传）；默认不下发车机"
    )
    parser.add_argument("--bump", choices=_VALID_BUMPS, help="版本自增类型；新发布必填")
    parser.add_argument("--device-no", help="目标平台设备号（90 开头 15 位）")
    parser.add_argument(
        "--robot",
        default="CURRENT_ROBOT",
        help="deploy/config.py 中的编译/目标车机配置名（默认 CURRENT_ROBOT）",
    )
    parser.add_argument("--jobs", type=int, default=4, help="远端并行编译度（默认 4）")
    parser.add_argument(
        "--timeout", type=int, default=1800, help="远端编译空闲超时秒数"
    )
    parser.add_argument("--keep", action="store_true", help="保留车机远端编译目录")
    parser.add_argument(
        "--with-hl-ws",
        action="store_true",
        help="把 hl_ws（lightning 定位）install 成品一起打进 OTA 包根级 ros-ws-payload.tar.gz，"
        "车机升级时整份覆盖 ~/hl_ws/install（旧目录先备份、失败随主包回滚）",
    )
    parser.add_argument("--legacy-model", help="透传给 build.py 的旧固件兼容机型")
    parser.add_argument(
        "--dry-run", action="store_true", help="只做检查与计划，不修改/不构建/不上传"
    )
    parser.add_argument("--check", action="store_true", help="--dry-run 的别名")
    parser.add_argument(
        "--local-only",
        action="store_true",
        help="仅供 --dry-run 的本机预演；跳过 SSH 检查，禁止用于真实发布",
    )
    parser.add_argument("--status", action="store_true", help="只读查询平台 OTA 状态")
    return parser


def main(argv: list[str] | None = None) -> int:
    configure_stdio()
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return run(args)
    except PublishError as exc:
        print(f"[ERROR] {exc}", file=sys.stderr, flush=True)
        return 2
    except KeyboardInterrupt:
        print("[ERROR] 用户中断", file=sys.stderr, flush=True)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
