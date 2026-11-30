import asyncio
import time

from app.routes import camera as camera_route
from app.services.camera_stream import (
    CameraFrame,
    CameraSettings,
    CameraStreamService,
    resolve_camera_device,
)


def _settings(**overrides):
    values = {
        "enabled": True,
        "device": "/dev/video-does-not-exist",
        "width": 1280,
        "height": 720,
        "fps": 12,
        "quality": 72,
        "codec": "MJPG",
        "retry_delay_s": 3.0,
    }
    values.update(overrides)
    return CameraSettings(**values)


def test_camera_status_reports_missing_device(monkeypatch):
    service = CameraStreamService()
    monkeypatch.setattr(service, "settings", lambda: _settings())

    state = service.status()

    assert state["enabled"] is True
    assert state["available"] is False
    assert state["streaming"] is False
    assert state["error"] == ""
    assert service.wait_for_frame(timeout_s=0.1) is None


def test_explicit_camera_device_is_not_auto_detected():
    assert resolve_camera_device("/dev/video20") == "/dev/video20"


def test_snapshot_route_returns_jpeg_frame(monkeypatch):
    jpeg = b"\xff\xd8camera-frame\xff\xd9"

    class FakeCameraStream:
        def wait_for_frame(self, after_sequence=0, timeout_s=0):
            return CameraFrame(7, jpeg, 1280, 720, 1.0)

        def status(self):
            return {}

    monkeypatch.setattr(camera_route, "camera_stream", FakeCameraStream())
    response = asyncio.run(camera_route.camera_snapshot({}))

    assert response.body == jpeg
    assert response.media_type == "image/jpeg"
    assert response.headers["cache-control"].startswith("no-store")
    assert response.headers["x-camera-width"] == "1280"
    assert response.headers["x-camera-height"] == "720"


def test_wait_for_frame_does_not_return_a_stale_cached_frame(monkeypatch):
    service = CameraStreamService()
    with service._condition:
        service._latest = CameraFrame(
            3,
            b"\xff\xd8stale\xff\xd9",
            1280,
            720,
            time.monotonic() - 10.0,
        )
    monkeypatch.setattr(service, "_ensure_started", lambda: (False, "camera stopped"))

    assert service.wait_for_frame(timeout_s=0.05) is None
