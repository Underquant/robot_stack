"""Grinder controller WiFi station and hot-spot management API."""

import asyncio

from fastapi import APIRouter, Depends, Request
from pydantic import BaseModel

from app.utils import AppError, OperationLogger
from sbkit import (
    NetworkManagerWifi,
    WifiManagerError,
    get_current_user,
    get_optional_user,
    ok_result,
)

router = APIRouter(prefix="/api/v1/system/wifi")

AP_IFACE = "wlan0"
STA_IFACE = "wlan1"
CON_PREFIX = "sb-sta-"

wifi = NetworkManagerWifi(
    ap_iface=AP_IFACE,
    sta_iface=STA_IFACE,
    connection_prefix=CON_PREFIX,
    hotspot_pattern=r"^hl_\d{15}$",
)


class WifiConnectBody(BaseModel):
    ssid: str
    password: str = ""
    hidden: bool = False


class WifiDisconnectBody(BaseModel):
    ssid: str = ""
    forget: bool = False


class UplinkPrefBody(BaseModel):
    mode: str = "auto"


def _app_error(exc: WifiManagerError) -> AppError:
    return AppError(status_code=exc.status_code, message=str(exc))


@router.get("/status")
async def wifi_status(current_user: dict = Depends(get_optional_user)):
    return ok_result(await asyncio.to_thread(wifi.status))


@router.get("/scan")
async def wifi_scan(
    rescan: bool = True,
    current_user: dict = Depends(get_optional_user),
):
    try:
        return ok_result(await asyncio.to_thread(wifi.scan, rescan=rescan))
    except WifiManagerError as exc:
        raise _app_error(exc) from exc


@router.post("/connect")
async def wifi_connect(
    body: WifiConnectBody,
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    op_log = OperationLogger(
        current_user,
        request,
        module="system",
        action_type="EXECUTE",
    )
    try:
        name = await asyncio.to_thread(
            wifi.connect,
            body.ssid,
            body.password,
            hidden=body.hidden,
        )
    except WifiManagerError as exc:
        app_error = _app_error(exc)
        await op_log(
            f"连接现场 WiFi（{body.ssid}）",
            result=1,
            error_message=str(app_error.detail),
        )
        raise app_error from exc
    await op_log(f"连接现场 WiFi（{body.ssid}）")
    return ok_result(
        await asyncio.to_thread(wifi.status),
        message=f"已连接 {body.ssid}",
    )


@router.post("/disconnect")
async def wifi_disconnect(
    body: WifiDisconnectBody,
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    op_log = OperationLogger(
        current_user,
        request,
        module="system",
        action_type="EXECUTE",
    )
    try:
        name = await asyncio.to_thread(
            wifi.disconnect,
            body.ssid,
            forget=body.forget,
        )
    except WifiManagerError as exc:
        app_error = _app_error(exc)
        await op_log("断开现场 WiFi", result=1, error_message=str(app_error.detail))
        raise app_error from exc
    await op_log(
        "断开现场 WiFi"
        if not body.forget
        else f"删除现场 WiFi 配置（{name}）"
    )
    return ok_result(
        await asyncio.to_thread(wifi.status),
        message="已删除该 WiFi 配置" if body.forget else "已断开现场 WiFi",
    )


@router.post("/uplink")
async def wifi_uplink(
    body: UplinkPrefBody,
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    """Switch the outbound route preference without restarting the hotspot."""
    op_log = OperationLogger(
        current_user,
        request,
        module="system",
        action_type="EXECUTE",
    )
    labels = {"auto": "自动", "wifi": "现场 WiFi", "4g": "4G"}
    label = labels.get(body.mode, body.mode)
    try:
        await asyncio.to_thread(wifi.set_uplink_pref, body.mode)
    except WifiManagerError as exc:
        app_error = _app_error(exc)
        await op_log(
            f"切换出网策略（{label}）",
            result=1,
            error_message=str(app_error.detail),
        )
        raise app_error from exc
    await op_log(f"切换出网策略（{label}）")
    return ok_result(
        await asyncio.to_thread(wifi.status),
        message=f"出网策略已切换为{label}",
    )
