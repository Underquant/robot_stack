"""Firmware package download, chunk assembly and verification."""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import tarfile
import threading
import time
import urllib.request

from ..common import log
from ..ros import APP_VERSION, get_chassis_fb
from ..ros import config as ros_config
from ..ros.config import FIRMWARE_MIN_BATTERY_PCT, FIRMWARE_MIN_FREE_MB
from . import firmware_state as state

DOWNLOAD_CHUNK = 1 << 20
HTTP_TIMEOUT_SECONDS = 30


def version_key(version: str):
    numbers = re.findall(r"\d+", str(version or ""))
    return tuple(int(number) for number in numbers) if numbers else None


def version_allowed(current: str, target: str, force: bool) -> bool:
    current_key = version_key(current)
    target_key = version_key(target)
    if current_key is None or target_key is None:
        return False
    if target_key == current_key:
        return False
    if target_key < current_key:
        return bool(force)
    return True


def battery_pct() -> float | None:
    try:
        bms = (get_chassis_fb() or {}).get("bms_fb") or {}
        if float(bms.get("voltage") or 0.0) <= 0:
            return None
        return float(bms.get("soc") or 0)
    except Exception as exc:
        log("mqtt", "WARN", f"读取电量失败: {exc}")
        return None


def free_mb() -> float:
    try:
        os.makedirs(state.ota_dir(), exist_ok=True)
        return shutil.disk_usage(state.ota_dir()).free / (1024.0 * 1024.0)
    except Exception as exc:
        log("mqtt", "WARN", f"读取可用空间失败: {exc}")
        return 0.0


def package_path(session_id: str) -> str:
    return os.path.join(state.ota_dir(), f"{session_id}.bin")


def parts_dir(session_id: str) -> str:
    return os.path.join(state.ota_dir(), f"{session_id}.parts")


def progress(session_id: str, percent: float) -> None:
    with state.LOCK:
        current = state.session
        if (
            not current
            or current.get("session") != session_id
            or current.get("state") != "downloading"
        ):
            return
        if abs(percent - float(current.get("percent") or 0.0)) < 1.0:
            return
        current["percent"] = round(float(percent), 1)
        current["last_progress_at"] = time.time()
        state.save_session_locked()


def start_download() -> None:
    with state.LOCK:
        if state.downloading:
            return
        state.downloading = True
    threading.Thread(
        target=download_worker,
        name="fw-download",
        daemon=True,
    ).start()


def download_worker() -> None:
    session_id = ""
    try:
        with state.LOCK:
            current = state.session
            if (
                not current
                or current.get("state") != "downloading"
                or current.get("source_kind") != "url"
            ):
                return
            session_id = current["session"]
            source = current.get("source") or {}
            url = source.get("url", "")
            total = int(source.get("size") or 0)
            package = current.get("package_path") or package_path(session_id)
        if not url or total <= 0:
            state.fail_session(
                session_id,
                state.CODE_VERIFY,
                "取包参数不完整（url / size）",
            )
            return

        os.makedirs(os.path.dirname(package), exist_ok=True)
        done = os.path.getsize(package) if os.path.exists(package) else 0
        if done > total:
            done = 0
        headers = {"User-Agent": "subei-robot/1.0"}
        if done:
            headers["Range"] = f"bytes={done}-"
        request = urllib.request.Request(url, headers=headers)
        with urllib.request.urlopen(
            request,
            timeout=HTTP_TIMEOUT_SECONDS,
        ) as response:
            if done and response.status != 206:
                log("mqtt", "FW", "服务端不支持 Range，整包重下")
                done = 0
            with open(package, "ab" if done else "wb") as handle:
                while True:
                    chunk = response.read(DOWNLOAD_CHUNK)
                    if not chunk:
                        break
                    handle.write(chunk)
                    done += len(chunk)
                    progress(
                        session_id,
                        min(99.0, done * 100.0 / total),
                    )
        with state.LOCK:
            current = state.session
            if not current or current.get("session") != session_id:
                return
            current["state"] = "verifying"
            current["percent"] = 99.0
            current["last_progress_at"] = time.time()
            state.save_session_locked()
        log("mqtt", "FW", f"取包完成（{done} 字节），开始校验")
        run_verify(session_id)
    except Exception as exc:
        state.fail_session(
            session_id,
            state.CODE_VERIFY,
            f"取包失败: {exc}",
        )
    finally:
        with state.LOCK:
            state.downloading = False


def commit_parts(session_id: str, part_count: int) -> bool:
    source_dir = parts_dir(session_id)
    package = package_path(session_id)
    try:
        os.makedirs(os.path.dirname(package), exist_ok=True)
        with open(package, "wb") as output:
            for index in range(part_count):
                part = os.path.join(source_dir, f"{index}.bin")
                with open(part, "rb") as handle:
                    shutil.copyfileobj(handle, output)
        return True
    except Exception as exc:
        log("mqtt", "WARN", f"分片拼装失败: {exc}")
        return False


def received_parts(session_id: str) -> list[int]:
    source_dir = parts_dir(session_id)
    result = []
    try:
        for name in os.listdir(source_dir):
            if name.endswith(".bin") and name[:-4].isdigit():
                result.append(int(name[:-4]))
    except OSError:
        pass
    result.sort()
    return result


def sha256_file(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(DOWNLOAD_CHUNK), b""):
            digest.update(block)
    return digest.hexdigest()


def read_manifest(path: str) -> dict | None:
    try:
        with tarfile.open(path, "r:gz") as archive:
            for member in archive.getmembers():
                if (
                    member.isfile()
                    and member.name.lstrip("./") == state.MANIFEST_NAME
                ):
                    handle = archive.extractfile(member)
                    if handle is None:
                        return None
                    with handle:
                        data = json.loads(
                            handle.read(64 * 1024).decode("utf-8")
                        )
                    return data if isinstance(data, dict) else None
    except Exception as exc:
        log("mqtt", "WARN", f"读取包内声明失败: {exc}")
    return None


def declared_models(declared) -> list[str]:
    if not isinstance(declared, dict):
        return []
    models = []
    single = str(declared.get("robot_type") or "").strip()
    if single:
        models.append(single)
    listed = declared.get("robot_types")
    if isinstance(listed, list):
        models.extend(
            str(model).strip()
            for model in listed
            if str(model).strip()
        )
    return list(dict.fromkeys(models))


def run_verify(session_id: str) -> None:
    with state.LOCK:
        current = state.session
        if not current or current.get("session") != session_id:
            return
        package = current.get("package_path") or package_path(session_id)
        source = dict(current.get("source") or {})
        target_version = str(current.get("to_version") or "")

    code, message = 0, ""
    try:
        if not os.path.exists(package):
            code, message = state.CODE_VERIFY, "固件包不存在"
        else:
            actual = os.path.getsize(package)
            expected = int(source.get("size") or 0)
            if actual != expected:
                code, message = (
                    state.CODE_VERIFY,
                    f"包大小不符（实收 {actual} != 声明 {expected}）",
                )
            elif sha256_file(package) != str(source.get("sha256") or ""):
                code, message = state.CODE_VERIFY, "sha256 校验失败"
            else:
                declared = read_manifest(package)
                models = declared_models(declared)
                if declared is None:
                    code, message = (
                        state.CODE_VERIFY,
                        f"固件包缺少包内声明（{state.MANIFEST_NAME}）",
                    )
                elif str(declared.get("version") or "") != target_version:
                    code, message = (
                        state.CODE_VERIFY,
                        f"包内版本 {declared.get('version')} "
                        f"与请求版本 {target_version} 不一致",
                    )
                elif ros_config.ROBOT_TYPE not in models:
                    code, message = (
                        state.CODE_MODEL,
                        f"固件包与设备型号不匹配"
                        f"（包声明 {','.join(models) or '空'}，"
                        f"本机 {ros_config.ROBOT_TYPE}）",
                    )
    except Exception as exc:
        code, message = state.CODE_VERIFY, f"校验异常: {exc}"

    if code:
        state.fail_session(session_id, code, message)
        return
    with state.LOCK:
        current = state.session
        if not current or current.get("session") != session_id:
            return
        current["state"] = "ready"
        current["percent"] = 0.0
        current["error"] = None
        current["last_progress_at"] = time.time()
        state.save_session_locked()
    log("mqtt", "FW", f"固件包已就绪（{target_version}），等待 apply")


__all__ = [
    "battery_pct",
    "commit_parts",
    "declared_models",
    "download_worker",
    "free_mb",
    "package_path",
    "parts_dir",
    "progress",
    "read_manifest",
    "received_parts",
    "run_verify",
    "sha256_file",
    "start_download",
    "version_allowed",
    "version_key",
]
