"""
地图分区（map_areas.json）路由
"""

import os
import uuid

from fastapi import APIRouter, Depends, Request

from app.utils import AppError

from sbkit.ros.config import MapAreasFileName, MapAreaType
from app.utils import OperationLogger
from sbkit.common.io.json_io import read_json, write_json
from sbkit.ros.utils.map_dir import get_map_dir as _get_map_dir
from sbkit.ros import update_map_cache_counts
from sbkit import get_current_user
from sbkit import ok_result, err_result

area_router = APIRouter(prefix="/api/v1/map")


def _get_area_file(map_name: str) -> str:
    return os.path.join(_get_map_dir(map_name), MapAreasFileName)


def _load_areas_data(map_name: str) -> dict:
    """加载 map_areas.json 完整数据，文件不存在时返回默认结构"""
    data = read_json(_get_area_file(map_name))
    if not isinstance(data, dict):
        return {"map_name": map_name, "areas": []}
    data.setdefault("areas", [])
    return data


def _save_areas_data(map_name: str, data: dict):
    """保存 map_areas.json 完整数据"""
    data["map_name"] = map_name
    write_json(_get_area_file(map_name), data)


def _get_areas(map_name: str) -> list:
    return _load_areas_data(map_name).get("areas", [])


def _set_areas(map_name: str, areas: list):
    data = _load_areas_data(map_name)
    data["areas"] = areas
    _save_areas_data(map_name, data)


def _find_area(areas: list, area_id: str):
    for idx, a in enumerate(areas):
        if a.get("id") == area_id:
            return idx, a
    return -1, None


def _get_area_or_404(map_name: str, area_id: str):
    if not os.path.isdir(_get_map_dir(map_name)):
        raise AppError(status_code=404, message=f"地图 {map_name} 不存在")
    areas = _get_areas(map_name)
    idx, a = _find_area(areas, area_id)
    if a is None:
        raise AppError(status_code=404, message="分区不存在")
    return areas, idx, a


@area_router.get("/areas")
async def list_areas(
    map_name: str,
    current_user: dict = Depends(get_current_user),
):
    """获取分区列表：data 直接是分区数组，无分区时为 []（不暴露文件内部备注/map_info）"""
    if not os.path.isdir(_get_map_dir(map_name)):
        raise AppError(status_code=404, message=f"地图 {map_name} 不存在")
    return ok_result(_get_areas(map_name))


@area_router.get("/areas/{area_id}")
async def get_area(
    area_id: str,
    map_name: str,
    current_user: dict = Depends(get_current_user),
):
    """获取单个分区"""
    _, _, a = _get_area_or_404(map_name, area_id)
    return ok_result({"area": a})


@area_router.post("/areas")
async def create_area(
    data: dict,
    map_name: str,
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    """新增分区"""
    op_log = OperationLogger(current_user, request, module="map", action_type="CREATE")
    if not os.path.isdir(_get_map_dir(map_name)):
        await op_log(f"创建区域: {data.get('name', '')}", result=1, error_message=f"地图 {map_name} 不存在")
        raise AppError(status_code=404, message=f"地图 {map_name} 不存在")

    name = (data.get("name") or "").strip()
    if not name:
        await op_log(f"创建区域: {data.get('name', '')}", result=1, error_message="分区名称不能为空")
        raise AppError(status_code=400, message="分区名称不能为空")

    area_type = data.get("type", "CUSTOM")
    valid_types = {MapAreaType.FORBIDDEN, MapAreaType.WORKING, MapAreaType.CHARGING, MapAreaType.PARKING, MapAreaType.CUSTOM}
    if area_type not in valid_types:
        await op_log(f"创建区域: {data.get('name', '')}", result=1, error_message=f"无效的分区类型: {area_type}")
        raise AppError(status_code=400, message=f"无效的分区类型: {area_type}")

    points = data.get("points", [])
    if not isinstance(points, list) or len(points) < 3:
        await op_log(f"创建区域: {data.get('name', '')}", result=1, error_message="分区至少需要 3 个顶点")
        raise AppError(status_code=400, message="分区至少需要 3 个顶点")

    full = _load_areas_data(map_name)
    areas = full.get("areas", [])

    area = {
        "id": str(uuid.uuid4()),
        "name": name,
        "type": area_type,
        "points": points,
        "visible": bool(data.get("visible", True)),
    }

    areas.append(area)
    full["areas"] = areas
    _save_areas_data(map_name, full)
    update_map_cache_counts(map_name, area_count=len(areas))

    await op_log(f"创建区域: {data.get('name', '')}")
    return ok_result({"area": area})


@area_router.put("/areas/{area_id}")
async def update_area(
    area_id: str,
    data: dict,
    map_name: str,
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    """编辑分区"""
    op_log = OperationLogger(current_user, request, module="map", action_type="UPDATE")
    areas, idx, a = _get_area_or_404(map_name, area_id)

    if "name" in data:
        name = (data.get("name") or "").strip()
        if not name:
            await op_log(f"更新区域: {area_id}", result=1, error_message="分区名称不能为空")
            raise AppError(status_code=400, message="分区名称不能为空")
        a["name"] = name
    if "type" in data:
        area_type = data["type"]
        valid_types = {MapAreaType.FORBIDDEN, MapAreaType.WORKING, MapAreaType.CHARGING, MapAreaType.PARKING, MapAreaType.CUSTOM}
        if area_type not in valid_types:
            await op_log(f"更新区域: {area_id}", result=1, error_message=f"无效的分区类型: {area_type}")
            raise AppError(status_code=400, message=f"无效的分区类型: {area_type}")
        a["type"] = area_type
    if "points" in data:
        points = data["points"]
        if not isinstance(points, list) or len(points) < 3:
            await op_log(f"更新区域: {area_id}", result=1, error_message="分区至少需要 3 个顶点")
            raise AppError(status_code=400, message="分区至少需要 3 个顶点")
        a["points"] = points
    if "visible" in data:
        a["visible"] = bool(data["visible"])

    areas[idx] = a
    _set_areas(map_name, areas)

    await op_log(f"更新区域: {area_id}")
    return ok_result({"area": a})


@area_router.delete("/areas/{area_id}")
async def delete_area(
    area_id: str,
    map_name: str,
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    """删除分区"""
    op_log = OperationLogger(current_user, request, module="map", action_type="DELETE")
    areas, idx, _ = _get_area_or_404(map_name, area_id)
    areas.pop(idx)
    _set_areas(map_name, areas)
    update_map_cache_counts(map_name, area_count=len(areas))
    await op_log(f"删除区域: {area_id}")
    return ok_result(message="分区已删除")
