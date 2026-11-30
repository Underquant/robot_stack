"""Camera live-view routes.

GET /api/v1/camera/status    camera availability and current stream state
GET /api/v1/camera/snapshot  latest JPEG frame (used by the Android App)
GET /api/v1/camera/stream    shared multipart/x-mixed-replace MJPEG stream
"""

from __future__ import annotations

import asyncio

from fastapi import APIRouter, Depends, Request
from fastapi.responses import Response, StreamingResponse

from app.services.camera_stream import camera_stream
from app.utils import AppError
from sbkit import get_current_user, ok_result


router = APIRouter(prefix="/api/v1/camera")


@router.get("/status")
async def camera_status(current_user: dict = Depends(get_current_user)):
    """Return camera availability without opening the device."""
    return ok_result(await asyncio.to_thread(camera_stream.status))


@router.get("/snapshot")
async def camera_snapshot(current_user: dict = Depends(get_current_user)):
    """Return one JPEG frame with cache disabled."""
    frame = await asyncio.to_thread(camera_stream.wait_for_frame, 0, 5.0)
    if frame is None:
        state = await asyncio.to_thread(camera_stream.status)
        raise AppError(
            status_code=503,
            message=state.get("error") or "摄像头画面暂不可用，请检查设备连接",
        )
    return Response(
        content=frame.jpeg,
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
    """Trigger autofocus when supported; fixed-focus cameras return 409."""
    ok, message = await asyncio.to_thread(camera_stream.trigger_focus)
    if not ok:
        raise AppError(status_code=409, message=message)
    return ok_result(message=message)


@router.get("/recognition")
async def camera_recognition(current_user: dict = Depends(get_current_user)):
    """Latest OCR/barcode results computed on the industrial PC."""
    return ok_result(await asyncio.to_thread(camera_stream.recognition))


@router.get("/settings")
async def camera_settings(current_user: dict = Depends(get_current_user)):
    """Recognition switches and platform model-file status."""
    return ok_result(await asyncio.to_thread(camera_stream.recognition_settings))


@router.post("/settings")
async def update_camera_settings(
    data: dict,
    current_user: dict = Depends(get_current_user),
):
    return ok_result(
        await asyncio.to_thread(camera_stream.update_recognition_settings, data)
    )


@router.post("/models/install")
async def install_camera_models(current_user: dict = Depends(get_current_user)):
    started = await asyncio.to_thread(camera_stream.start_model_install)
    return ok_result({"started": started})


@router.get("/stream")
async def camera_stream_view(
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    """Stream the shared latest frame as MJPEG for browser clients."""
    first = await asyncio.to_thread(camera_stream.wait_for_frame, 0, 5.0)
    if first is None:
        state = await asyncio.to_thread(camera_stream.status)
        raise AppError(
            status_code=503,
            message=state.get("error") or "摄像头画面暂不可用，请检查设备连接",
        )

    async def frames():
        sequence = first.sequence
        while not await request.is_disconnected():
            frame = await asyncio.to_thread(
                camera_stream.wait_for_frame,
                sequence,
                2.0,
            )
            if frame is None:
                continue
            sequence = frame.sequence
            yield (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n"
                + f"Content-Length: {len(frame.jpeg)}\r\n\r\n".encode("ascii")
                + frame.jpeg
                + b"\r\n"
            )

    return StreamingResponse(
        frames(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate",
            "Pragma": "no-cache",
        },
    )
