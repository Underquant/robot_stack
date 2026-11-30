"""Shared camera capture service for the App live-view endpoints.

The backend owns one capture session per process. All HTTP clients read the
same latest encoded frame, so opening several App pages never competes for the
same V4L2 device.
"""

from __future__ import annotations

import glob
import re
import subprocess
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

from sbkit import get_config, get_config_bool, get_config_int, log
from app.services.camera_recognition import CameraFrameRecognizer, RecognitionSnapshot

MAX_CONSECUTIVE_READ_FAILURES = 20
MAX_FRAME_AGE_S = 3.0


@dataclass(frozen=True)
class CameraSettings:
    enabled: bool
    device: str
    width: int
    height: int
    fps: int
    quality: int
    codec: str
    retry_delay_s: float


@dataclass(frozen=True)
class CameraFrame:
    sequence: int
    jpeg: bytes
    width: int
    height: int
    captured_at: float


def load_settings() -> CameraSettings:
    """Read camera settings from the normal config/env precedence chain."""
    return CameraSettings(
        enabled=get_config_bool("camera_enabled", True),
        device=str(get_config("camera_device", "auto") or "auto").strip(),
        width=max(0, get_config_int("camera_width", 1280)),
        height=max(0, get_config_int("camera_height", 720)),
        fps=max(1, min(30, get_config_int("camera_fps", 15))),
        quality=max(20, min(95, get_config_int("camera_jpeg_quality", 84))),
        codec=str(get_config("camera_codec", "MJPG") or "").strip(),
        retry_delay_s=max(1.0, float(get_config_int("camera_retry_delay_s", 3))),
    )


def resolve_camera_device(configured: str) -> str:
    """Resolve ``auto`` to a physical UVC capture node.

    RK3588 boards expose many virtual video nodes and the USB camera often
    appears as ``video20``/``video21``. Prefer the highest-numbered UVC
    ``index=0`` node instead of assuming ``/dev/video0``.
    """
    configured = (configured or "").strip()
    if configured and configured.lower() != "auto":
        return configured

    preferred = sorted(
        glob.glob("/dev/v4l/by-id/*-video-index0"),
        key=lambda value: ("usb" not in value.lower(), value),
    )
    if preferred:
        return preferred[0]

    candidates: list[tuple[int, str]] = []
    ignored = ("rkisp", "rkcif", "statistics", "metadata", "meta")
    for path in glob.glob("/dev/video*"):
        match = re.fullmatch(r"/dev/video(\d+)", path)
        if not match:
            continue
        node = f"video{match.group(1)}"
        sys_dir = Path("/sys/class/video4linux") / node
        try:
            index = int((sys_dir / "index").read_text(encoding="utf-8").strip())
            name = (sys_dir / "name").read_text(
                encoding="utf-8", errors="replace"
            ).strip().lower()
        except (OSError, ValueError):
            continue
        if index != 0 or any(token in name for token in ignored):
            continue
        candidates.append((int(match.group(1)), path))

    if candidates:
        return max(candidates)[1]
    return configured or "/dev/video0"


class CameraStreamService:
    """Lazy, thread-safe latest-frame cache backed by one capture worker."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._stop_event = threading.Event()
        self._worker: Optional[threading.Thread] = None
        self._latest: Optional[CameraFrame] = None
        self._latest_raw = None
        self._raw_sequence = 0
        self._error = ""
        self._next_start_at = 0.0
        self._recognition_stop = threading.Event()
        self._recognition_worker: Optional[threading.Thread] = None
        self._recognizer = CameraFrameRecognizer()
        self._recognition = RecognitionSnapshot()

    def settings(self) -> CameraSettings:
        return load_settings()

    def _device_available(self, settings: CameraSettings) -> bool:
        device = resolve_camera_device(settings.device)
        return bool(device) and Path(device).exists()

    def status(self) -> dict:
        settings = self.settings()
        device = resolve_camera_device(settings.device)
        with self._condition:
            latest = self._latest
            worker_alive = self._worker is not None and self._worker.is_alive()
            age_s = (
                max(0.0, time.monotonic() - latest.captured_at)
                if latest is not None
                else None
            )
            streaming = worker_alive and age_s is not None and age_s <= MAX_FRAME_AGE_S
            return {
                "enabled": settings.enabled,
                "available": settings.enabled and self._device_available(settings),
                "streaming": streaming,
                "device": device,
                "width": latest.width if latest else settings.width,
                "height": latest.height if latest else settings.height,
                "fps": settings.fps,
                "frame_age_ms": round(age_s * 1000) if age_s is not None else None,
                "error": self._error,
            }

    def _set_error(self, message: str) -> None:
        with self._condition:
            self._error = message
            self._next_start_at = time.monotonic() + self.settings().retry_delay_s
            self._condition.notify_all()

    def _ensure_started(self) -> tuple[bool, str]:
        settings = self.settings()
        device = resolve_camera_device(settings.device)
        if not settings.enabled:
            return False, "后台摄像头功能未启用（config.yaml: camera_enabled）"
        if not device or not Path(device).exists():
            return False, f"后台未检测到摄像头设备: {settings.device}"

        now = time.monotonic()
        with self._condition:
            if self._worker is not None and self._worker.is_alive():
                return True, ""
            if now < self._next_start_at:
                return False, self._error or "摄像头正在重启，请稍后重试"
            self._error = ""
            self._stop_event.clear()
            self._worker = threading.Thread(
                target=self._capture_loop,
                args=(settings, device),
                name="camera-capture",
                daemon=True,
            )
            self._worker.start()
            return True, ""

    def trigger_focus(self) -> tuple[bool, str]:
        """Trigger continuous autofocus when the camera exposes it."""
        device = resolve_camera_device(self.settings().device)
        if not device or not Path(device).exists():
            return False, "未检测到摄像头"
        try:
            controls = subprocess.run(
                ["v4l2-ctl", "-d", device, "--list-ctrls"],
                capture_output=True,
                text=True,
                timeout=3,
                check=False,
            ).stdout.lower()
        except Exception as exc:
            return False, f"读取摄像头对焦能力失败: {exc}"
        if not any(
            name in controls
            for name in ("focus_automatic_continuous", "focus_auto", "focus_absolute")
        ):
            return False, "当前摄像头为定焦镜头，不支持对焦控制"
        command = (
            "focus_automatic_continuous=1"
            if "focus_automatic_continuous" in controls
            else "focus_auto=1"
            if "focus_auto" in controls
            else "focus_absolute=0"
        )
        try:
            result = subprocess.run(
                ["v4l2-ctl", "-d", device, "--set-ctrl", command],
                capture_output=True,
                text=True,
                timeout=3,
                check=False,
            )
            if result.returncode != 0:
                return False, (result.stderr or result.stdout).strip() or "对焦失败"
            log("camera", "FOCUS", f"已触发摄像头对焦: {device}")
            return True, "已触发摄像头对焦"
        except Exception as exc:
            return False, f"对焦失败: {exc}"

    def recognition(self) -> dict:
        with self._condition:
            result = self._recognition.to_dict()
        result["model_download"] = self._recognizer.model_download_state()
        return result

    def recognition_settings(self) -> dict:
        result = {
            "recognition": self._recognizer.config(),
            "available_classes": self._recognizer.available_classes(),
            "model_profiles": self._recognizer.available_profiles(),
            "recognition_types": self._recognizer.available_recognition_types(),
        }
        result.update(self._recognizer.model_status())
        return result

    def update_recognition_settings(self, values: dict) -> dict:
        with self._condition:
            self._recognizer.configure(values)
            self._recognition = RecognitionSnapshot()
            self._raw_sequence += 1
            self._condition.notify_all()
        return self.recognition_settings()

    def start_model_install(self) -> bool:
        return self._recognizer.start_model_install()

    def _ensure_recognition_worker(self) -> None:
        with self._condition:
            if self._recognition_worker is not None and self._recognition_worker.is_alive():
                return
            self._recognition_stop.clear()
            self._recognition_worker = threading.Thread(
                target=self._recognition_loop,
                name="camera-recognition",
                daemon=True,
            )
            self._recognition_worker.start()

    def _recognition_loop(self) -> None:
        last_sequence = 0
        last_run_at = 0.0
        while not self._recognition_stop.is_set():
            with self._condition:
                while (
                    not self._recognition_stop.is_set()
                    and self._raw_sequence <= last_sequence
                ):
                    self._condition.wait(timeout=0.5)
                if self._recognition_stop.is_set():
                    return
                frame = self._latest_raw
                sequence = self._raw_sequence
            now = time.monotonic()
            if (
                frame is None
                or now - last_run_at < self._recognizer.recognition_interval_s()
            ):
                self._recognition_stop.wait(0.15)
                continue
            last_sequence = sequence
            last_run_at = now
            try:
                snapshot = self._recognizer.recognize(frame.copy())
            except Exception as exc:
                snapshot = RecognitionSnapshot(
                    updated_at=time.time(),
                    error=f"{type(exc).__name__}: {exc}",
                )
            with self._condition:
                self._recognition = snapshot
                self._condition.notify_all()

    def _capture_loop(self, settings: CameraSettings, device: str) -> None:
        camera = None
        failures = 0
        frame_interval = 1.0 / settings.fps
        try:
            import cv2

            camera = (
                cv2.VideoCapture(device, cv2.CAP_V4L2)
                if device.startswith("/dev/video")
                else cv2.VideoCapture(device)
            )
            if settings.codec:
                camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*settings.codec))
            if settings.width:
                camera.set(cv2.CAP_PROP_FRAME_WIDTH, settings.width)
            if settings.height:
                camera.set(cv2.CAP_PROP_FRAME_HEIGHT, settings.height)
            camera.set(cv2.CAP_PROP_FPS, settings.fps)
            camera.set(cv2.CAP_PROP_CONTRAST, 40)
            camera.set(cv2.CAP_PROP_SHARPNESS, 3)
            if not camera.isOpened():
                self._set_error(f"摄像头打开失败: {device}")
                return

            log("camera", "START", f"摄像头取流已启动: {device}")
            self._ensure_recognition_worker()
            while not self._stop_event.is_set():
                loop_started = time.monotonic()
                ok, frame = camera.read()
                if not ok or frame is None:
                    failures += 1
                    if failures >= MAX_CONSECUTIVE_READ_FAILURES:
                        self._set_error("连续读取摄像头画面失败，请检查设备连接或占用")
                        return
                else:
                    failures = 0
                    with self._condition:
                        self._latest_raw = frame
                        self._raw_sequence += 1
                        self._condition.notify_all()
                    ok, encoded = cv2.imencode(
                        ".jpg",
                        frame,
                        [cv2.IMWRITE_JPEG_QUALITY, settings.quality],
                    )
                    if not ok:
                        failures += 1
                    else:
                        height, width = frame.shape[:2]
                        with self._condition:
                            previous = self._latest
                            self._latest = CameraFrame(
                                sequence=(previous.sequence + 1) if previous else 1,
                                jpeg=encoded.tobytes(),
                                width=int(width),
                                height=int(height),
                                captured_at=time.monotonic(),
                            )
                            self._error = ""
                            self._condition.notify_all()

                elapsed = time.monotonic() - loop_started
                self._stop_event.wait(max(0.0, frame_interval - elapsed))
        except ImportError:
            self._set_error("后台缺少 OpenCV，无法读取摄像头")
        except Exception as exc:
            log("camera", "ERROR", f"摄像头采集异常: {type(exc).__name__}: {exc}")
            self._set_error(f"摄像头采集异常: {exc}")
        finally:
            if camera is not None:
                camera.release()
            with self._condition:
                self._worker = None
                self._next_start_at = time.monotonic() + settings.retry_delay_s
                self._condition.notify_all()
            log("camera", "STOP", "摄像头取流已停止")

    def wait_for_frame(
        self,
        after_sequence: int = 0,
        timeout_s: float = 5.0,
    ) -> Optional[CameraFrame]:
        """Wait for a frame newer than ``after_sequence`` and return it.

        ``after_sequence=0`` returns the latest cached frame immediately.
        """
        ok, reason = self._ensure_started()
        if not ok:
            with self._condition:
                if (
                    self._latest is not None
                    and time.monotonic() - self._latest.captured_at <= MAX_FRAME_AGE_S
                ):
                    return self._latest
                self._error = reason
            return None

        deadline = time.monotonic() + max(0.1, timeout_s)
        with self._condition:
            while True:
                frame = self._latest
                if (
                    frame is not None
                    and frame.sequence > after_sequence
                    and time.monotonic() - frame.captured_at <= MAX_FRAME_AGE_S
                ):
                    return frame
                if self._error and self._worker is None:
                    return None
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._condition.wait(min(remaining, 0.5))

    def stop(self) -> None:
        self._stop_event.set()
        self._recognition_stop.set()
        with self._condition:
            worker = self._worker
            self._condition.notify_all()
        if worker is not None and worker.is_alive():
            worker.join(timeout=2.0)


camera_stream = CameraStreamService()
