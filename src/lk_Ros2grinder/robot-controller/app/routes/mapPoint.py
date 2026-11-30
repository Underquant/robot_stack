"""
定位点标注（map_points.json）路由
"""

import json
import os
import time
from typing import Optional

from fastapi import APIRouter, Depends, Query, Request

from app.utils import AppError

from sbkit.ros.config import MapPointsFileName, MapPointType
from app.utils import OperationLogger
from sbkit.common.io.json_io import read_json, write_json
from sbkit.ros.utils.map_dir import get_map_dir as _get_map_dir
from sbkit.ros import update_map_cache_counts
from sbkit import get_current_user
from sbkit import ok_result, err_result, page_result

point_router = APIRouter(prefix="/api/v1/map")


# ═══════════════════════════════════════════════════════════
#  地图标注点（landmarks.json）
# ═══════════════════════════════════════════════════════════


def _get_landmark_file(map_name: str) -> str:
    return os.path.join(_get_map_dir(map_name), MapPointsFileName)


def _load_landmarks(map_name: str) -> list:
    """加载标注点（从 map_points.json）"""
    fpath = _get_landmark_file(map_name)
    if not os.path.isfile(fpath):
        return []
    try:
        with open(fpath, "r", encoding="utf-8") as f:
            data = json.load(f)
        points = data.get("loc_points", []) if isinstance(data, dict) else []
        return points if isinstance(points, list) else []
    except (json.JSONDecodeError, IOError):
        return []


def _save_landmarks(map_name: str, landmarks: list):
    """保存标注点（loc_points.json 格式）"""
    _set_loc_points(map_name, landmarks)


def _next_id(landmarks: list) -> int:
    if not landmarks:
        return 1
    return max((l.get("id", 0) for l in landmarks), default=0) + 1


def _find_landmark(landmarks: list, landmark_id: int):
    for idx, l in enumerate(landmarks):
        if l.get("id") == landmark_id:
            return idx, l
    return -1, None


def _get_or_404(map_name: str, landmark_id: int):
    if not os.path.isdir(_get_map_dir(map_name)):
        raise AppError(status_code=404, message=f"地图 {map_name} 不存在")
    landmarks = _load_landmarks(map_name)
    idx, lm = _find_landmark(landmarks, landmark_id)
    if lm is None:
        raise AppError(status_code=404, message="标注点不存在")
    return landmarks, idx, lm


@point_router.get("/landmarks")
async def list_landmarks(
    map_name: str,
    page: int = Query(1, ge=1),
    page_size: int = Query(20, ge=1, le=200),
    landmark_type: Optional[int] = Query(None),
    keyword: Optional[str] = Query(None),
    current_user: dict = Depends(get_current_user),
):
    """标注点列表（分页+筛选）"""
    if not os.path.isdir(_get_map_dir(map_name)):
        raise AppError(status_code=404, message=f"地图 {map_name} 不存在")

    landmarks = _load_landmarks(map_name)

    if landmark_type is not None:
        landmarks = [l for l in landmarks if l.get("landmark_type") == landmark_type]

    if keyword:
        kw = keyword.lower()
        landmarks = [l for l in landmarks if kw in (l.get("name") or "").lower()]

    landmarks.sort(key=lambda l: -(l.get("id") or 0))
    total = len(landmarks)
    start = (page - 1) * page_size
    page_landmarks = landmarks[start:start + page_size]

    return page_result(
        items=page_landmarks,
        total=total,
        page=page,
        page_size=page_size,
    )


@point_router.get("/landmarks/{landmark_id}")
async def get_landmark(
    landmark_id: int,
    map_name: str,
    current_user: dict = Depends(get_current_user),
):
    """标注点详情"""
    _, _, lm = _get_or_404(map_name, landmark_id)
    return ok_result({"landmark": lm})


@point_router.post("/landmarks")
async def create_landmark(
    data: dict,
    map_name: str,
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    """新增标注点"""
    op_log = OperationLogger(current_user, request, module="map", action_type="CREATE")
    if not os.path.isdir(_get_map_dir(map_name)):
        await op_log(f"创建标点: {data.get('name', '')}", result=1, error_message=f"地图 {map_name} 不存在")
        raise AppError(status_code=404, message=f"地图 {map_name} 不存在")

    name = (data.get("name") or "").strip()
    if not name:
        await op_log(f"创建标点: {data.get('name', '')}", result=1, error_message="标注点名称不能为空")
        raise AppError(status_code=400, message="标注点名称不能为空")

    landmarks = _load_landmarks(map_name)
    new_id = _next_id(landmarks)
    now = int(time.time())

    landmark = {
        "id": new_id,
        "name": name,
        "map_name": map_name,
        "x": float(data.get("x", 0)),
        "y": float(data.get("y", 0)),
        "theta": float(data.get("theta", 0)),
        "landmark_type": int(data.get("landmark_type", MapPointType.POI)),
        "speed": int(data.get("speed", 100)),
        "priority": int(data.get("priority", 1)),
        "is_enabled": bool(data.get("is_enabled", True)),
        "params": data.get("params", ""),
        "description": data.get("description", ""),
        "created_at": now,
        "updated_at": now,
    }

    landmarks.append(landmark)
    _save_landmarks(map_name, landmarks)
    update_map_cache_counts(map_name, landmark_count=len(landmarks))

    await op_log(f"创建标点: {data.get('name', '')}")
    return ok_result({"landmark": landmark})


@point_router.put("/landmarks/{landmark_id}")
async def update_landmark(
    landmark_id: int,
    data: dict,
    map_name: str,
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    """编辑标注点"""
    op_log = OperationLogger(current_user, request, module="map", action_type="UPDATE")
    landmarks, idx, lm = _get_or_404(map_name, landmark_id)

    if "name" in data:
        lm["name"] = (data["name"] or "").strip()
    if "x" in data:
        lm["x"] = float(data["x"])
    if "y" in data:
        lm["y"] = float(data["y"])
    if "theta" in data:
        lm["theta"] = float(data["theta"])
    if "landmark_type" in data:
        lm["landmark_type"] = int(data["landmark_type"])
    if "speed" in data:
        lm["speed"] = int(data["speed"])
    if "priority" in data:
        lm["priority"] = int(data["priority"])
    if "is_enabled" in data:
        lm["is_enabled"] = bool(data["is_enabled"])
    if "params" in data:
        lm["params"] = data.get("params", "")
    if "description" in data:
        lm["description"] = data.get("description", "")

    lm["updated_at"] = int(time.time())
    landmarks[idx] = lm
    _save_landmarks(map_name, landmarks)

    await op_log(f"更新标点: {landmark_id}")
    return ok_result({"landmark": lm})


@point_router.delete("/landmarks/{landmark_id}")
async def delete_landmark(
    landmark_id: int,
    map_name: str,
    request: Request,
    current_user: dict = Depends(get_current_user),
):
    """删除标注点"""
    op_log = OperationLogger(current_user, request, module="map", action_type="DELETE")
    landmarks, idx, _ = _get_or_404(map_name, landmark_id)
    landmarks.pop(idx)
    _save_landmarks(map_name, landmarks)
    update_map_cache_counts(map_name, landmark_count=len(landmarks))
    await op_log(f"删除标点: {landmark_id}")
    return ok_result(message="标注点已删除")


# ═══════════════════════════════════════════════════════════
#  数据持久化（map_points.json — 供 landmarks 共用）
# ═══════════════════════════════════════════════════════════


def _load_loc_points_data(map_name: str) -> dict:
    """加载 map_points.json 完整数据"""
    data = read_json(_get_landmark_file(map_name))
    if not isinstance(data, dict):
        return {"map_name": map_name, "loc_points": []}
    data.setdefault("loc_points", [])
    return data


def _save_loc_points_data(map_name: str, data: dict):
    """保存 map_points.json 完整数据"""
    data["map_name"] = map_name
    write_json(_get_landmark_file(map_name), data)


def _set_loc_points(map_name: str, points: list):
    """替换 map_points.json 中的 loc_points 数据"""
    data = _load_loc_points_data(map_name)
    data["loc_points"] = points
    _save_loc_points_data(map_name, data)
