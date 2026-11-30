"""Camera endpoints for the currently installed v2.2.29 controller.

This compatibility module is mounted by /opt/robot-controller/main.py. The
repository implementation remains app/routes/camera.py for the Common build.
Retire it after the v2.2.29 installation is upgraded to the Common backend.
"""

from __future__ import annotations

import asyncio
import glob
import re
import subprocess
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

from fastapi import APIRouter, Depends, HTTPException, Request
from fastapi.responses import Response, StreamingResponse

from app.routes.auth import get_current_user
from camera_recognition import CameraFrameRecognizer, RecognitionSnapshot


router = APIRouter(prefix="/api/v1/camera")
MAX_CONSECUTIVE_READ_FAILURES = 20


@dataclass(frozen=True)
class Frame:
    sequence: int
    jpeg: bytes
    width: int
    height: int
    captured_at: float


def resolve_device() -> str:
    matches = sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))
    if matches:
        return matches[0]
    candidates = []
    for path in glob.glob("/dev/video*"):
        m = re.fullmatch(r"/dev/video(\d+)", path)
        if not m:
            continue
        node = f"video{m.group(1)}"
        sys_dir = Path("/sys/class/video4linux") / node
        try:
            index = int((sys_dir / "index").read_text().strip())
            name = (sys_dir / "name").read_text(errors="replace").strip().lower()
        except (OSError, ValueError):
            continue
        if index == 0 and not any(
            token in name
            for token in ("rkisp", "rkcif", "statistics", "metadata", "meta")
        ):
            candidates.append((int(m.group(1)), path))
    return max(candidates)[1] if candidates else "/dev/video0"


class Capture:
    def __init__(self):
        self.condition = threading.Condition()
        self.stop_event = threading.Event()
        self.worker: Optional[threading.Thread] = None
        self.latest: Optional[Frame] = None
        self.latest_raw = None
        self.raw_sequence = 0
        self.error = ""
        self.retry_at = 0.0
        self.device = resolve_device()
        self.recognition_stop = threading.Event()
        self.recognition_worker: Optional[threading.Thread] = None
        self.recognizer = CameraFrameRecognizer()
        self.recognition_snapshot = RecognitionSnapshot()

    def status(self) -> dict:
        self.device = resolve_device()
        with self.condition:
            frame = self.latest
            alive = self.worker is not None and self.worker.is_alive()
            age = time.monotonic() - frame.captured_at if frame else None
            return {
                "enabled": True,
                "available": Path(self.device).exists(),
                "streaming": bool(alive and age is not None and age <= 3),
                "device": self.device,
                "width": frame.width if frame else 1280,
                "height": frame.height if frame else 720,
                "fps": 15,
                "frame_age_ms": round(age * 1000) if age is not None else None,
                "error": self.error,
            }

    def ensure_started(self) -> Optional[str]:
        self.device = resolve_device()
        if not Path(self.device).exists():
            return f"后台未检测到摄像头设备: {self.device}"
        with self.condition:
            if self.worker is not None and self.worker.is_alive():
                return None
            if time.monotonic() < self.retry_at:
                return self.error or "摄像头正在重启，请稍后重试"
            self.error = ""
            self.stop_event.clear()
            self.worker = threading.Thread(
                target=self.run,
                name="camera-capture",
                daemon=True,
            )
            self.worker.start()
        return None

    def set_error(self, message: str) -> None:
        with self.condition:
            self.error = message
            self.retry_at = time.monotonic() + 3
            self.condition.notify_all()

    def run(self) -> None:
        camera = None
        failures = 0
        try:
            import cv2

            camera = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
            camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            camera.set(cv2.CAP_PROP_FPS, 15)
            camera.set(cv2.CAP_PROP_CONTRAST, 40)
            camera.set(cv2.CAP_PROP_SHARPNESS, 3)
            if not camera.isOpened():
                self.set_error(f"摄像头打开失败: {self.device}")
                return
            self.ensure_recognition_worker()
            while not self.stop_event.is_set():
                started = time.monotonic()
                ok, image = camera.read()
                if not ok or image is None:
                    failures += 1
                    if failures >= MAX_CONSECUTIVE_READ_FAILURES:
                        self.set_error("连续读取摄像头画面失败")
                        return
                else:
                    failures = 0
                    with self.condition:
                        self.latest_raw = image
                        self.raw_sequence += 1
                        self.condition.notify_all()
                    encoded_ok, encoded = cv2.imencode(
                        ".jpg",
                        image,
                        [cv2.IMWRITE_JPEG_QUALITY, 84],
                    )
                    if encoded_ok:
                        height, width = image.shape[:2]
                        with self.condition:
                            previous = self.latest
                            self.latest = Frame(
                                sequence=previous.sequence + 1 if previous else 1,
                                jpeg=encoded.tobytes(),
                                width=int(width),
                                height=int(height),
                                captured_at=time.monotonic(),
                            )
                            self.error = ""
                            self.condition.notify_all()
                elapsed = time.monotonic() - started
                self.stop_event.wait(max(0.0, 1 / 15 - elapsed))
        except Exception as exc:
            self.set_error(f"摄像头采集异常: {exc}")
        finally:
            if camera is not None:
                camera.release()
            with self.condition:
                self.worker = None
                self.retry_at = time.monotonic() + 3
                self.condition.notify_all()

    def wait_frame(self, after: int = 0, timeout: float = 5.0) -> Optional[Frame]:
        start_error = self.ensure_started()
        if start_error:
            return None
        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                frame = self.latest
                if frame and frame.sequence > after:
                    return frame
                if self.error and self.worker is None:
                    return None
                remain = deadline - time.monotonic()
                if remain <= 0:
                    return None
                self.condition.wait(min(remain, 0.5))

    def trigger_focus(self) -> tuple[bool, str]:
        self.device = resolve_device()
        if not Path(self.device).exists():
            return False, "未检测到摄像头"
        try:
            controls = subprocess.run(
                ["v4l2-ctl", "-d", self.device, "--list-ctrls"],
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
        result = subprocess.run(
            ["v4l2-ctl", "-d", self.device, "--set-ctrl", command],
            capture_output=True,
            text=True,
            timeout=3,
            check=False,
        )
        if result.returncode != 0:
            return False, (result.stderr or result.stdout).strip() or "对焦失败"
        return True, "已触发摄像头对焦"

    def recognition(self) -> dict:
        with self.condition:
            return self.recognition_snapshot.to_dict()

    def recognition_settings(self) -> dict:
        result = {
            "recognition": self.recognizer.config(),
            "available_classes": self.recognizer.available_classes(),
        }
        result.update(self.recognizer.model_status())
        return result

    def update_recognition_settings(self, values: dict) -> dict:
        with self.condition:
            self.recognizer.configure(values)
            self.recognition_snapshot = RecognitionSnapshot()
            self.raw_sequence += 1
            self.condition.notify_all()
        return self.recognition_settings()

    def start_model_install(self) -> bool:
        return self.recognizer.start_model_install()

    def ensure_recognition_worker(self) -> None:
        with self.condition:
            if self.recognition_worker is not None and self.recognition_worker.is_alive():
                return
            self.recognition_stop.clear()
            self.recognition_worker = threading.Thread(
                target=self.recognition_loop,
                name="camera-recognition",
                daemon=True,
            )
            self.recognition_worker.start()

    def recognition_loop(self) -> None:
        last_sequence = 0
        last_run_at = 0.0
        while not self.recognition_stop.is_set():
            with self.condition:
                while (
                    not self.recognition_stop.is_set()
                    and self.raw_sequence <= last_sequence
                ):
                    self.condition.wait(timeout=0.5)
                if self.recognition_stop.is_set():
                    return
                frame = self.latest_raw
                sequence = self.raw_sequence
            now = time.monotonic()
            if (
                frame is None
                or now - last_run_at < self.recognizer.recognition_interval_s()
            ):
                self.recognition_stop.wait(0.15)
                continue
            last_sequence = sequence
            last_run_at = now
            try:
                snapshot = self.recognizer.recognize(frame.copy())
            except Exception as exc:
                snapshot = RecognitionSnapshot(
                    updated_at=time.time(),
                    error=f"{type(exc).__name__}: {exc}",
                )
            with self.condition:
                self.recognition_snapshot = snapshot
                self.condition.notify_all()


capture = Capture()


@router.get("/status")
async def camera_status(current_user: dict = Depends(get_current_user)):
    return {"status": "success", "message": "success", "data": capture.status()}


@router.get("/snapshot")
async def camera_snapshot(current_user: dict = Depends(get_current_user)):
    frame = await asyncio.to_thread(capture.wait_frame, 0, 5.0)
    if frame is None:
        raise HTTPException(
            status_code=503,
            detail=capture.error or "摄像头画面暂不可用，请检查设备连接",
        )
    return Response(
        frame.jpeg,
        media_type="image/jpeg",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate",
            "Pragma": "no-cache",
            "X-Camera-Width": str(frame.width),
            "X-Camera-Height": str(frame.height),
        },
    )


@router.post("/focus")
async def camera_focus(current_user: dict = Depends(get_current_user)):
    ok, message = await asyncio.to_thread(capture.trigger_focus)
    if not ok:
        raise HTTPException(status_code=409, detail=message)
    return {"status": "success", "message": message}


@router.get("/recognition")
async def camera_recognition(current_user: dict = Depends(get_current_user)):
    return {
        "status": "success",
        "message": "success",
        "data": await asyncio.to_thread(capture.recognition),
    }


@router.get("/settings")
async def camera_settings(current_user: dict = Depends(get_current_user)):
    return {
        "status": "success",
        "message": "success",
        "data": await asyncio.to_thread(capture.recognition_settings),
    }


@router.post("/settings")
async def update_camera_settings(
    data: dict,
    current_user: dict = Depends(get_current_user),
):
    return {
        "status": "success",
        "message": "success",
        "data": await asyncio.to_thread(
            capture.update_recognition_settings,
            data,
        ),
    }


@router.post("/models/install")
async def install_camera_models(current_user: dict = Depends(get_current_user)):
    return {
        "status": "success",
        "message": "success",
        "data": {
            "started": await asyncio.to_thread(capture.start_model_install),
        },
    }


@router.get("/stream")
async def camera_live_stream(
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    first = await asyncio.to_thread(capture.wait_frame, 0, 5.0)
    if first is None:
        raise HTTPException(status_code=503, detail=capture.error or "摄像头画面暂不可用")

    async def body():
        sequence = first.sequence
        while not await request.is_disconnected():
            frame = await asyncio.to_thread(capture.wait_frame, sequence, 2.0)
            if frame is None:
                continue
            sequence = frame.sequence
            yield (
                b"--frame\r\nContent-Type: image/jpeg\r\n"
                + f"Content-Length: {len(frame.jpeg)}\r\n\r\n".encode()
                + frame.jpeg
                + b"\r\n"
            )

    return StreamingResponse(body(), media_type="multipart/x-mixed-replace; boundary=frame")
