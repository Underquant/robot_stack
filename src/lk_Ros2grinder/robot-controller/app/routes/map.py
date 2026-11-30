"""
SLAM 地图数据路由（列表、加载、选中、导航、边界信息、自动生成JSON）
"""

import asyncio
import base64
import logging
import os
from collections import OrderedDict

from fastapi import APIRouter, Depends, Request
from fastapi.responses import Response

from app.utils import AppError

from sbkit.ros import list_maps, load_map_from_file, delete_map, rename_map
from app.services.robot_stack import select_map
from sbkit.ros import MAP_SAVE_DIR
from sbkit.ros.config import MapPointsFileName, MapAreasFileName, MapBoundaryFileName
from sbkit.ros import (
    parse_pgm,
    pgm_to_occupancy,
    encode_occupancy,
    run_post_gen,
    fit_occupancy_size,
    generate_thumbnail,
)
from sbkit.ros.utils.map_erase import erase_map_pgm
from sbkit.ros import parse_origin, parse_map_yaml, DEFAULT_MAP_RESOLUTION
from sbkit import ok_result, err_result, get_current_user
from sbkit.ros import robot_state, RobotMode
from business.map_points import add_start_end_points
from app.utils import OperationLogger
from app.utils.robot_helpers import mode_label
from sbkit.common.io.json_io import read_json
from sbkit.common.io.http_cache import (
    ResponseCacheEntry as NavResponseCacheEntry,
    accepts_gzip,
    build_response_cache_entry as build_nav_response_cache_entry,
)
from sbkit.ros.utils.map_dir import get_map_dir as _get_map_dir, get_map_root
from app.services.map_pointcloud import build_map_pointcloud_preview

logger = logging.getLogger(__name__)

router = APIRouter(prefix="/api/v1/slam")


def _validate_map_name(name: str) -> str:
    """校验地图名称，防止路径遍历攻击"""
    if not name or not name.strip():
        raise AppError(status_code=400, message="地图名称不能为空")
    # 拒绝路径分隔符、..、空字节等危险字符
    if '/' in name or '\\' in name or '..' in name or '\x00' in name:
        raise AppError(status_code=400, message="地图名称包含非法字符")
    return name.strip()


# ── /map/nav 结果缓存 ──
# App 切图时会对同一张图并发发起多个 /map/nav；而单次转换要解析 22.7M 像素的 PGM
# 并逐格生成占据栅格（纯 Python，约 2 s，持 GIL），并发请求只能互相排队，
# 表现为"切图有时快有时慢"。这里按 (地图名, map.pgm 的 mtime/size) 缓存已编码好的
# 响应体：同图请求直接复用，另加每张图一把 asyncio.Lock 做单飞，避免并发首个请求
# 同时各算一遍。地图被擦除/重存后 mtime 变化，缓存自动失效。
_NAV_CACHE_MAX = 4
_nav_cache: "OrderedDict[tuple, dict]" = OrderedDict()  # 仅在事件循环线程访问
_nav_http_cache: "OrderedDict[tuple, NavResponseCacheEntry]" = OrderedDict()
_nav_locks: "dict[str, asyncio.Lock]" = {}
_pointcloud_preview_cache: "OrderedDict[tuple, bytes]" = OrderedDict()
_POINTCLOUD_CACHE_MAX = 3


def _nav_cache_key(name: str, map_dir: str):
    """地图文件指纹；文件缺失返回 None，交给主流程走原有错误分支"""
    for path in (
        os.path.join(map_dir, name, "map.pgm"),
        os.path.join(map_dir, f"{name}.pgm"),
    ):
        if os.path.isfile(path):
            st = os.stat(path)
            return (name, st.st_mtime_ns, st.st_size)
    return None


def _build_nav_payload(name: str, map_dir: str):
    """读图 → 占据栅格 → 降采样 → base64（耗时约 2 s，放线程池执行）

    返回 (payload, error)；成功时 error 为 None。
    """
    result = load_map_from_file(name, map_dir)
    if result.get("status") not in ("ok", "success"):
        return None, result.get("message", "加载失败")

    info = result.get("data") or result.get("result", {})
    meta = info.get("meta", {})
    pgm_bytes = base64.b64decode(info.get("pgm_base64", ""))
    w, h, pixels = parse_pgm(pgm_bytes)
    occ = pgm_to_occupancy(pixels, w, h, meta)

    # 超大占据栅格降采样：限制响应体积（畸形大地图如吊装漂移扩出的
    # 4400x6510, occ base64 达 38MB, 会撑爆 App 内存导致 OOM 崩溃）
    # 上限 2M 像素：App 渲染需要 IntArray+Bitmap 约 8 字节/格，
    # 2M 格约 16MB，留足余量；22.7M 的超大地图会降到 1.42M（0.2m/格）
    h_native = h
    res_native = meta.get("resolution", DEFAULT_MAP_RESOLUTION)
    occ, w, h, dscale = fit_occupancy_size(occ, w, h, 2_000_000)
    occ_b64 = encode_occupancy(occ)
    res_eff = res_native * dscale

    # origin_y 必须跟着降采样走：App 用 origin_y + (h-1-row)*res 反算世界坐标，
    # 若仍返回原生 origin_y，栅格整体比真实世界低 (scale-1)*res_native，
    # 改图提交的 rect 便落在原生格的下一行 → 擦除"提示成功但底图不变"。
    # （scale==1 时该式与原生 origin_y 逐位相等，普通地图行为不变）
    origin = parse_origin(meta)
    origin_y_ds = origin[1] + (h_native - 1) * res_native - (h - 1) * res_eff

    return {
        "available": True,
        "width": w,
        "height": h,
        "resolution": res_eff,
        "origin_x": origin[0],
        "origin_y": origin_y_ds,
        "data": occ_b64,
        "name": name,
    }, None


async def _get_or_build_nav_cache(
    name: str,
    map_dir: str,
) -> tuple[NavResponseCacheEntry | None, str | None]:
    """读取或构建地图响应缓存；同图并发请求只进行一次 PGM 转换。"""
    cache_key = await asyncio.to_thread(_nav_cache_key, name, map_dir)
    entry = _nav_http_cache.get(cache_key) if cache_key else None
    if entry is not None:
        _nav_http_cache.move_to_end(cache_key)
        return entry, None

    lock = _nav_locks.setdefault(name, asyncio.Lock())
    async with lock:
        # 等锁期间可能已有其他请求完成转换，二次检查避免重复工作。
        entry = _nav_http_cache.get(cache_key) if cache_key else None
        if entry is not None:
            _nav_http_cache.move_to_end(cache_key)
            return entry, None

        payload = _nav_cache.get(cache_key) if cache_key else None
        if payload is None:
            payload, error = await asyncio.to_thread(_build_nav_payload, name, map_dir)
            if payload is None:
                return None, error
            if cache_key:
                _nav_cache[cache_key] = payload
                while len(_nav_cache) > _NAV_CACHE_MAX:
                    _nav_cache.popitem(last=False)

        entry = await asyncio.to_thread(build_nav_response_cache_entry, payload)
        if cache_key:
            _nav_http_cache[cache_key] = entry
            while len(_nav_http_cache) > _NAV_CACHE_MAX:
                _nav_http_cache.popitem(last=False)
        return entry, None


async def prewarm_nav_cache(name: str | None = None) -> bool:
    """后台预生成指定/当前地图的压缩响应，避免用户首次打开地图承担 2s 转换。"""
    target = name or robot_state.selected_map
    if not target:
        return False
    target = _validate_map_name(target)
    entry, error = await _get_or_build_nav_cache(target, MAP_SAVE_DIR)
    if entry is None:
        logger.warning(f"[map/nav] 预生成缓存失败: {target}: {error}")
        return False
    logger.info(f"[map/nav] 预生成缓存完成: {target}")
    return True


@router.get("/maps")
async def slam_list_maps(current_user: dict = Depends(get_current_user)):
    return await asyncio.to_thread(list_maps)


@router.get("/map/select")
async def slam_map_select(name: str, current_user: dict = Depends(get_current_user)):
    """选中地图（记录 selected_map，同时缓存地图元数据）"""
    name = _validate_map_name(name)
    maps = await asyncio.to_thread(list_maps)
    names = {m["name"] for m in maps.get("maps", [])}
    if name not in names:
        return err_result(f"地图 {name} 不存在")
    map_entry = next((m for m in maps.get("maps", []) if m.get("name") == name), {})
    switched = await asyncio.to_thread(select_map, name)
    if switched["status"] == "error":
        return switched
    robot_state.set_selected_map(name, display_name=map_entry.get("display_name", ""))

    # 缓存地图元数据，供 nav_set_goal 验证使用
    result = await asyncio.to_thread(load_map_from_file, name, MAP_SAVE_DIR)
    if result.get("status") in ("ok", "success"):
        info = result.get("data") or result.get("result", {})
        meta = info.get("meta", {})
        pgm_b64 = info.get("pgm_base64", "")
        if pgm_b64:
            pgm_bytes = base64.b64decode(pgm_b64)
            w, h, _ = await asyncio.to_thread(parse_pgm, pgm_bytes)
            origin = parse_origin(meta)
            robot_state.set_map_metadata(
                width=w,
                height=h,
                resolution=meta.get("resolution", DEFAULT_MAP_RESOLUTION),
                origin_x=origin[0],
                origin_y=origin[1],
            )

    return ok_result({"name": name})


@router.get("/map/nav")
async def slam_map_nav(
    request: Request,
    name: str = None,
    current_user: dict = Depends(get_current_user),
):
    """可导航的全量地图 — 加载已保存地图转为占据栅格格式返回"""
    if not name:
        name = robot_state.selected_map
        if not name:
            # 取最新的地图
            maps_data = await asyncio.to_thread(list_maps)
            all_maps = maps_data.get("maps", [])
            if all_maps:
                name = all_maps[0]["name"]

            else:
                return err_result("未选中地图，请在界面选择或保存地图")

    name = _validate_map_name(name)
    map_dir = MAP_SAVE_DIR

    # 记录为当前选中的地图（仅在真正切换地图时更新选中状态并重置原点标记，
    # 否则 App 每次连接/刷新 loadSavedMap 都会把已标定的原点重置掉，重新弹"没标原点"）
    if name != robot_state.selected_map:
        switched = await asyncio.to_thread(select_map, name)
        if switched["status"] == "error":
            return switched

    # 命中缓存直接返回；未命中则单飞转换（并发同图请求只算一次）
    cache_key = await asyncio.to_thread(_nav_cache_key, name, map_dir)
    payload = _nav_cache.get(cache_key) if cache_key else None
    if payload is not None:
        _nav_cache.move_to_end(cache_key)
    else:
        lock = _nav_locks.setdefault(name, asyncio.Lock())
        async with lock:
            # 等锁期间可能已有别的请求算好并写入缓存，二次检查
            payload = _nav_cache.get(cache_key) if cache_key else None
            if payload is not None:
                _nav_cache.move_to_end(cache_key)
            else:
                payload, error = await asyncio.to_thread(
                    _build_nav_payload, name, map_dir
                )
                if payload is None:
                    return err_result(error)
                if cache_key:
                    _nav_cache[cache_key] = payload
                    while len(_nav_cache) > _NAV_CACHE_MAX:
                        _nav_cache.popitem(last=False)

    # 缓存地图元数据到 robot_state（用于后端验证目标点是否在地图内）
    entry, error = await _get_or_build_nav_cache(name, map_dir)
    if entry is None:
        return err_result(error)
    payload = entry.payload

    robot_state.set_map_metadata(
        width=payload["width"],
        height=payload["height"],
        resolution=payload["resolution"],
        origin_x=payload["origin_x"],
        origin_y=payload["origin_y"],
    )

    headers = {
        "ETag": entry.etag,
        "Cache-Control": "private, no-cache",
        "Vary": "Accept-Encoding",
    }
    if request.headers.get("if-none-match") == entry.etag:
        return Response(status_code=304, headers=headers)

    if accepts_gzip(request.headers.get("accept-encoding")):
        headers["Content-Encoding"] = "gzip"
        content = entry.gzip_body
    else:
        content = entry.json_body
    return Response(
        content=content,
        status_code=200,
        headers=headers,
        media_type="application/json",
    )


@router.get("/map/boundary")
async def slam_map_boundary(name: str = None, current_user: dict = Depends(get_current_user)):
    """获取地图边界信息（面积、四个角点坐标等）"""
    if not name:
        name = robot_state.selected_map
        if not name:
            return err_result("请先选择地图")

    name = _validate_map_name(name)
    map_dir = _get_map_dir(name)
    if not os.path.isdir(map_dir):
        return err_result(f"地图 {name} 不存在")

    boundary_path = os.path.join(map_dir, "map_boundary.json")
    if not os.path.isfile(boundary_path):
        return err_result(f"地图边界文件不存在: {boundary_path}")

    data = read_json(boundary_path)
    if data is None:
        return err_result(f"读取地图边界文件失败: {boundary_path}")
    return ok_result(data)


@router.get("/map/pointcloud")
async def slam_map_pointcloud(name: str, current_user: dict = Depends(get_current_user)):
    """返回 App 用的轻量 SB3D 点云预览（体素降采样，二进制 float32 XYZ）。"""
    name = _validate_map_name(name)
    map_dir = _get_map_dir(name)
    pcd_path = os.path.join(map_dir, "global.pcd")
    if not os.path.isfile(pcd_path):
        raise AppError(status_code=404, message=f"地图 {name} 没有 global.pcd")

    stat = os.stat(pcd_path)
    cache_key = (name, stat.st_mtime_ns, stat.st_size)
    payload = _pointcloud_preview_cache.get(cache_key)
    if payload is None:
        try:
            payload = await asyncio.to_thread(build_map_pointcloud_preview, pcd_path)
        except Exception as exc:
            logger.exception("[map-pointcloud] %s preview failed", name)
            raise AppError(status_code=500, message=f"3D点云预处理失败: {exc}")
        _pointcloud_preview_cache[cache_key] = payload
        _pointcloud_preview_cache.move_to_end(cache_key)
        while len(_pointcloud_preview_cache) > _POINTCLOUD_CACHE_MAX:
            _pointcloud_preview_cache.popitem(last=False)

    return Response(
        content=payload,
        media_type="application/octet-stream",
        headers={
            "Cache-Control": "private, max-age=300",
            "Content-Disposition": f'inline; filename="{name}-preview.sb3d"',
        },
    )


@router.post("/map/auto-gen")
async def slam_map_auto_gen(name: str, num_loc_points: int = 1, request: Request = None, current_user: dict = Depends(get_current_user)):
    """根据地图 PGM+YAML 自动生成 map_points.json、map_areas.json、map_boundary.json"""
    op_log = OperationLogger(current_user, request, module="slam", action_type="EXECUTE")
    name = _validate_map_name(name)
    map_dir = _get_map_dir(name)
    if not os.path.isdir(map_dir):
        await op_log(f"自动生成地图JSON: {name}", result=1, error_message=f"地图 {name} 不存在")
        raise AppError(status_code=404, message=f"地图 {name} 不存在")

    # 检查必要文件
    yaml_path = os.path.join(map_dir, "map.yaml")
    if not os.path.isfile(yaml_path):
        await op_log(f"自动生成地图JSON: {name}", result=1, error_message="map.yaml 不存在，无法自动生成")
        raise AppError(status_code=400, message="map.yaml 不存在，无法自动生成")

    try:
        success = await asyncio.to_thread(run_post_gen, name, map_dir, num_loc_points=num_loc_points)
    except Exception as e:
        logger.error(f"[auto-gen] 地图 {name} 自动生成失败: {e}")
        await op_log(f"自动生成地图JSON: {name}", result=1, error_message=str(e))
        raise AppError(status_code=500, message=f"自动生成失败: {str(e)}")

    if not success:
        await op_log(f"自动生成地图JSON: {name}", result=1, error_message="自动生成失败，请检查地图文件是否有效")
        raise AppError(status_code=500, message="自动生成失败，请检查地图文件是否有效")

    # 自动补加「起点」「终点」标点（旧地图无建图位姿记录，默认放在地图原点）
    try:
        meta = parse_map_yaml(yaml_path)
        origin = meta.get("origin") or [0.0, 0.0, 0.0]
        ox, oy, oth = float(origin[0]), float(origin[1]), float(origin[2]) if len(origin) > 2 else 0.0
        await asyncio.to_thread(add_start_end_points, name, map_dir,
                                start_x=ox, start_y=oy, start_yaw=oth,
                                end_x=ox, end_y=oy, end_yaw=oth)
    except Exception as e:
        logger.warning(f"[auto-gen] 地图 {name} 自动添加起点/终点标点失败: {e}")

    # 读取生成的文件摘要返回
    result = {"map_name": name, "files": []}
    for fname in ("map_points.json", "map_areas.json", "map_boundary.json"):
        fpath = os.path.join(map_dir, fname)
        if os.path.isfile(fpath):
            data = read_json(fpath, {})
            summary = {"file": fname, "exists": True}
            if fname == "map_points.json":
                summary["loc_points_count"] = len(data.get("loc_points", []))
            elif fname == "map_areas.json":
                summary["areas_count"] = len(data.get("areas", []))
            result["files"].append(summary)

    await op_log(f"自动生成地图JSON: {name}")
    return ok_result(result, message="地图 JSON 自动生成完成")


@router.post("/map/add-start-end")
async def slam_map_add_start_end(name: str, request: Request = None, current_user: dict = Depends(get_current_user)):
    """为已有地图补加「起点」「终点」两个标点（不影响已有其他标点）

    旧地图无建图位姿记录，起点/终点默认放在地图原点 (origin)，
    用户可在 App 标点编辑中手动调整位置。
    已存在的起点/终点标点会被覆盖更新。
    """
    op_log = OperationLogger(current_user, request, module="slam", action_type="UPDATE")
    name = _validate_map_name(name)
    map_dir = _get_map_dir(name)
    if not os.path.isdir(map_dir):
        await op_log(f"补加起点/终点标点: {name}", result=1, error_message=f"地图 {name} 不存在")
        raise AppError(status_code=404, message=f"地图 {name} 不存在")

    yaml_path = os.path.join(map_dir, "map.yaml")
    if not os.path.isfile(yaml_path):
        await op_log(f"补加起点/终点标点: {name}", result=1, error_message="map.yaml 不存在")
        raise AppError(status_code=400, message="map.yaml 不存在，无法获取地图原点")

    try:
        meta = parse_map_yaml(yaml_path)
        origin = meta.get("origin") or [0.0, 0.0, 0.0]
        ox = float(origin[0]) if len(origin) > 0 else 0.0
        oy = float(origin[1]) if len(origin) > 1 else 0.0
        oth = float(origin[2]) if len(origin) > 2 else 0.0
        await asyncio.to_thread(add_start_end_points, name, map_dir,
                                start_x=ox, start_y=oy, start_yaw=oth,
                                end_x=ox, end_y=oy, end_yaw=oth)
    except Exception as e:
        logger.error(f"[add-start-end] 地图 {name} 补加起点/终点标点失败: {e}")
        await op_log(f"补加起点/终点标点: {name}", result=1, error_message=str(e))
        raise AppError(status_code=500, message=f"补加起点/终点标点失败: {str(e)}")

    # 返回写入的两个标点
    point_path = os.path.join(map_dir, MapPointsFileName)
    data = read_json(point_path, {})
    loc_points = data.get("loc_points", []) if isinstance(data, dict) else []
    start_end = [p for p in loc_points if p.get("landmark_type") in (6, 7)]

    await op_log(f"补加起点/终点标点: {name}")
    return ok_result({"map_name": name, "points": start_end},
                     message="起点/终点标点已添加（默认在地图原点，可在标点编辑中调整）")


@router.post("/map/erase")
async def slam_map_erase(data: dict, request: Request = None, current_user: dict = Depends(get_current_user)):
    """擦除地图障碍 / 反向设置障碍区（手动改图，覆盖当前地图）

    - shapes 内的黑色障碍像素擦成空闲(254)并写回 map.pgm；
    - paint_rects 内的空闲像素反向涂成障碍(0)（"设置障碍区"）；
    - 写盘前自动备份 map.pgm → map.pgm.bak_<时间戳>。

    shapes 元素:
      {"type":"circle", "x":.., "y":.., "radius":..}         擦除圆
      {"type":"rect",   "x0":..,"y0":..,"x1":..,"y1":..}     擦除矩形
      {"type":"polygon","points":[[x,y],...]}                擦除多边形
    paint_rects 元素（矩形，对角线两点即可）:
      {"x0":..,"y0":..,"x1":..,"y1":..}
    可选 erase_unknown: true 时未知(205)一并处理（擦除擦掉 / 涂障涂黑）。
    """
    op_log = OperationLogger(current_user, request, module="slam", action_type="UPDATE")
    payload = data or {}
    name = payload.get("name") or robot_state.selected_map
    if not name:
        await op_log("擦除地图", result=1, error_message="未指定地图")
        return err_result("未指定地图，请先选择地图")
    name = _validate_map_name(name)
    shapes = payload.get("shapes") or []
    paint_rects = payload.get("paint_rects") or []
    if not isinstance(shapes, list) or not isinstance(paint_rects, list):
        await op_log(f"擦除地图: {name}", result=1, error_message="参数格式错误")
        return err_result("shapes / paint_rects 必须是列表")
    if not shapes and not paint_rects:
        await op_log(f"擦除地图: {name}", result=1, error_message="缺少擦除/涂障区域")
        return err_result("缺少擦除或涂障区域")
    erase_unknown = bool(payload.get("erase_unknown", False))

    # 建图/导航/作业进行中禁止改文件（会与保存/加载冲突）
    mode = robot_state.robot_mode_str
    if mode in (RobotMode.MAPPING.value, RobotMode.NAVIGATION.value, RobotMode.JOB.value):
        msg = f"机器人{mode_label()}中，请先停止后再编辑地图"
        await op_log(f"擦除地图: {name}", result=1, error_message=msg)
        return err_result(msg)

    map_dir = _get_map_dir(name)
    if not os.path.isdir(map_dir):
        msg = f"地图 {name} 不存在"
        await op_log(f"擦除地图: {name}", result=1, error_message=msg)
        return err_result(msg)
    if not os.path.isfile(os.path.join(map_dir, "map.pgm")) or \
            not os.path.isfile(os.path.join(map_dir, "map.yaml")):
        msg = f"地图 {name} 文件不完整（缺 map.pgm/map.yaml）"
        await op_log(f"擦除地图: {name}", result=1, error_message=msg)
        return err_result(msg)

    try:
        result = await asyncio.to_thread(
            erase_map_pgm, map_dir, shapes,
            paint_rects=paint_rects, erase_unknown=erase_unknown, backup=True,
        )
    except (ValueError, OSError) as e:
        msg = f"改图失败: {e}"
        logger.error(f"[map/erase] {msg}")
        await op_log(f"擦除地图: {name}", result=1, error_message=msg)
        return err_result(msg)

    # 刷新缩略图 + 失效地图列表缓存（modified 以 pgm mtime 为准，需重建）
    try:
        await asyncio.to_thread(
            generate_thumbnail,
            os.path.join(map_dir, "map.pgm"), os.path.join(map_dir, "thumb.png"),
        )
    except Exception as e:
        logger.warning(f"[map/erase] 刷新缩略图失败: {e}")
    try:
        cache_path = os.path.join(get_map_root(), "map_list.json")
        if os.path.isfile(cache_path):
            os.remove(cache_path)
    except OSError as e:
        # 删不掉不致命（下次整表重扫会覆盖），但必须留痕：否则「改图后列表/缩略图
        # 没更新」在日志里查不到任何原因
        logger.warning(f"[map/erase] 失效地图列表缓存失败: {e}")

    erased_n = result["erased"]
    painted_n = result["painted"]
    parts = []
    if erased_n:
        parts.append(f"擦除 {erased_n} 个像素")
    if painted_n:
        parts.append(f"设置障碍 {painted_n} 个像素")
    summary = "、".join(parts) if parts else "地图已更新（无实际变化）"
    await op_log(f"擦除地图: {name}（{summary}）")
    return ok_result({
        "erased": erased_n,
        "painted": painted_n,
        "width": result["width"],
        "height": result["height"],
        "backup": result.get("backup"),
        "shapes": result.get("shapes", 0),
        "paint_rects": result.get("paint_rects", 0),
        "name": name,
    }, message=f"{summary}")


@router.delete("/map")
async def slam_delete_map(name: str, request: Request = None, current_user: dict = Depends(get_current_user)):
    """删除地图"""
    op_log = OperationLogger(current_user, request, module="slam", action_type="DELETE")
    name = _validate_map_name(name)
    result = await asyncio.to_thread(delete_map, name)
    if result.get("status") == "error":
        await op_log(f"删除地图: {name}", result=1, error_message=result.get("message", ""))
    else:
        await op_log(f"删除地图: {name}")
    return result


@router.put("/map/rename")
async def slam_rename_map(old_name: str, new_name: str, request: Request = None, current_user: dict = Depends(get_current_user)):
    """重命名地图"""
    op_log = OperationLogger(current_user, request, module="slam", action_type="UPDATE")
    old_name = _validate_map_name(old_name)
    new_name = _validate_map_name(new_name)
    result = await asyncio.to_thread(rename_map, old_name, new_name)
    if result.get("status") == "error":
        await op_log(f"重命名地图: {old_name} → {new_name}", result=1, error_message=result.get("message", ""))
    else:
        await op_log(f"重命名地图: {old_name} → {new_name}")
    return result


@router.get("/map/thumbnail")
async def slam_map_thumbnail(
    name: str, kind: str = "2d",
    current_user: dict = Depends(get_current_user),
):
    """获取地图缩略图 PNG 文件"""
    from fastapi.responses import FileResponse
    name = _validate_map_name(name)
    map_dir = _get_map_dir(name)
    if kind == "3d":
        thumb_path = os.path.join(map_dir, "thumb_3d.png")
    else:
        thumb_path = os.path.join(map_dir, "thumb_2d.png")
        if not os.path.isfile(thumb_path):
            thumb_path = os.path.join(map_dir, "thumb.png")
    if not os.path.isfile(thumb_path):
        raise AppError(status_code=404, message="缩略图不存在")
    return FileResponse(thumb_path, media_type="image/png")


@router.get("/map/detail")
async def slam_map_detail(name: str = None, current_user: dict = Depends(get_current_user)):
    """一次性获取地图详情：地图信息 + 边界 + 分区(分列) + 标点列表"""
    if not name:
        name = robot_state.selected_map
        if not name:
            return err_result("请先选择地图")

    name = _validate_map_name(name)
    map_dir = _get_map_dir(name)
    if not os.path.isdir(map_dir):
        return err_result(f"地图 {name} 不存在")

    result = {
        "map_name": name,
        "available": True,
    }

    # 1. 地图边界信息
    boundary_path = os.path.join(map_dir, MapBoundaryFileName)
    result["boundary"] = read_json(boundary_path) if os.path.isfile(boundary_path) else None

    # 2. 标点列表
    points_path = os.path.join(map_dir, MapPointsFileName)
    points_data = read_json(points_path) if os.path.isfile(points_path) else None
    if points_data:
        result["loc_points"] = points_data.get("loc_points", [])
        result["map_info"] = points_data.get("map_info")
    else:
        result["loc_points"] = []

    # 3. 分区/分列
    areas_path = os.path.join(map_dir, MapAreasFileName)
    areas_data = read_json(areas_path) if os.path.isfile(areas_path) else None
    result["areas"] = areas_data.get("areas", []) if areas_data else []

    return ok_result(result)


@router.post("/map/generate-all-thumbnails")
async def slam_generate_all_thumbnails(request: Request = None, current_user: dict = Depends(get_current_user)):
    """为所有地图生成缩略图"""
    op_log = OperationLogger(current_user, request, module="slam", action_type="EXECUTE")
    try:
        from sbkit.ros import generate_all_thumbnails
        map_path = get_map_root()
        count = await asyncio.to_thread(generate_all_thumbnails, map_path)
        cache_path = os.path.join(map_path, "map_list.json")
        if os.path.isfile(cache_path):
            os.remove(cache_path)
        await op_log("生成所有地图缩略图")
        return ok_result({"generated": count}, message=f"成功生成 {count} 个缩略图")
    except Exception as e:
        import traceback
        logging.error(f"生成缩略图失败: {e}\n{traceback.format_exc()}")
        await op_log("生成所有地图缩略图", result=1, error_message=str(e))
        return err_result(f"生成缩略图失败: {str(e)}")
