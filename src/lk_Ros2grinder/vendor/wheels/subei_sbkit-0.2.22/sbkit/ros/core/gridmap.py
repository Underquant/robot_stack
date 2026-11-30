"""gridmap — /map 栅格地图实时订阅与增量推送（对齐 Ros1 gridmap 模块）

Ros1 参考（docs/日志参考-建图定位导航与地图通讯.md 第六节）:
- 订阅 /map (nav_msgs/OccupancyGrid)，收到首帧确认建图工具在线
- broadcast_status 每 0.5s：建图中 → 推送 map_diff（增量变化）；非建图 → 不推送
- 前端在 full=True 时通过 GET /api/slam/map 拉取全量

v2.0 实现说明:
- 本模块订阅 /map 后把栅格帧存内存，/slam/map 优先读内存（实时），
  无数据时回退读 auto_map.pgm/.yaml 文件（原有文件链路保持不变）。
- diff 仅在建图时由 ws_broadcast 消费；非建图不推送（与 Ros1 一致）。
"""

from __future__ import annotations

import hashlib
import threading
import time

from ...common import log

# 帧尺寸变化（地图重建）时不允许增量，直接 full
_frame_lock = threading.RLock()

# ── 最新一帧 ──
_w: int = 0
_h: int = 0
_res: float = 0.0
_ox: float = 0.0
_oy: float = 0.0
_data: bytes = b""
_frame_count: int = 0
_first_frame: bool = True
_last_frame_ts: float = 0.0
_last_frame_md5: str = ""
_seq: int = 0

# ── 最近一次生成的增量 diff（无新变化时为 None）──
_last_diff: dict | None = None

# 增量条数超过该值改为全量推送（避免超大 WS 包）
_MAX_DIFF = 20000
# 逐块比较的块大小（字节）
_DIFF_STEP = 1024

# 诊断：帧统计日志节流（秒），便于现场确认 /map 是否含障碍格
_STATS_LOG_INTERVAL = 5.0
_last_stats_log: float = 0.0

# ── 建图会话新鲜度基线（看门狗用；每次开始建图时重置，避免沿用上一会话旧帧）──
_session_start_ts: float = 0.0

# ── 最近一帧的格统计缓存（按帧序号缓存，供建图进度推送按 1s 节拍取用）──
_stats_cache: dict | None = None
_stats_seq: int = -1


def reset_baseline() -> None:
    """建图会话开始：重置 /map 新鲜度基线，防上一会话的旧帧被误判为超时"""
    global _session_start_ts
    with _frame_lock:
        _session_start_ts = time.time()


def last_frame_age() -> float:
    """最近一帧 /map 距今秒数；无帧或本会话尚未收到新帧时返回 -1（不判定）"""
    with _frame_lock:
        if _frame_count == 0 or _last_frame_ts < _session_start_ts:
            return -1.0
        return time.time() - _last_frame_ts


def attach_subscription(node) -> None:
    """在 TwistPublisher 节点上创建 /map 订阅（RELIABLE，depth=1）

    Args:
        node: rclpy Node 实例（ros_twist.TwistPublisher）
    """
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from nav_msgs.msg import OccupancyGrid

    _qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    node.create_subscription(OccupancyGrid, "/map", _on_gridmap, _qos)
    log.info("订阅成功 /map（gridmap 实时栅格）")


def _on_gridmap(msg) -> None:
    """/map 回调：存储最新帧并生成增量 diff"""
    global _w, _h, _res, _ox, _oy, _data, _frame_count, _first_frame
    global _last_frame_md5, _last_frame_ts, _seq, _last_diff

    with _frame_lock:
        try:
            w = int(msg.info.width)
            h = int(msg.info.height)
            res = float(msg.info.resolution)
            ox = float(msg.info.origin.position.x)
            oy = float(msg.info.origin.position.y)
            # OccupancyGrid.data 为 int8(-1=unknown, 0=free, 1~100=occ)
            # 转为 0~255 字节：-1 → 255(unknown)，与 map_converter 语义一致
            data = bytes(v & 0xFF for v in msg.data)
        except Exception as e:
            log("gridmap", "ERROR", f"解析 /map 帧失败: {e}")
            return

        # 尺寸/原点变化（地图重建）→ 强制全量
        full = _first_frame or (w, h, res, ox, oy) != (_w, _h, _res, _ox, _oy)
        md5 = hashlib.md5(data).hexdigest()

        changed = None
        if md5 == _last_frame_md5 and not full:
            # 内容无变化，不生成 diff（ws 不推）
            _last_diff = None
        else:
            if full:
                # 首帧/重建：full=True，前端经 /slam/map 拉全量
                changed = []
            elif len(_data) == len(data):
                changed = _diff_data(_data, data)
                if len(changed) > _MAX_DIFF:
                    # 增量过大改全量
                    changed = []
                    full = True
            else:
                changed = []
                full = True

            _last_diff = {
                "w": w, "h": h, "res": res, "ox": ox, "oy": oy,
                "full": full, "changed": changed, "seq": _seq + 1,
            }

        # 诊断：节流打印帧统计 + 最近 diff 统计，确认 /map 是否含障碍格
        global _last_stats_log
        now = time.time()
        if now - _last_stats_log >= _STATS_LOG_INTERVAL:
            _last_stats_log = now
            occ = sum(1 for b in data if 0 < b < 255)
            free = sum(1 for b in data if b == 0)
            unk = len(data) - occ - free
            log("gridmap", "INFO",
                f"帧 {w}x{h} occ={occ} free={free} unk={unk}"
                + (f" diff={len(changed)} diff_occ={sum(1 for _, v in changed if 0 < v < 255)}"
                   if changed is not None else "")
                + (f" full={full}" if full else ""))

        _w, _h, _res, _ox, _oy = w, h, res, ox, oy
        _data = data
        _last_frame_md5 = md5
        _last_frame_ts = time.time()
        _seq += 1
        _frame_count += 1
        _first_frame = False

        if _frame_count == 1:
            log("gridmap", "INFO", f"收到 /map 数据，建图工具已在线 ({w}x{h} res={res})")


def _diff_data(old: bytes, new: bytes) -> list:
    """逐块比较两帧，返回 [[idx, val], ...] 增量列表"""
    changes: list = []
    n = len(new)
    i = 0
    while i < n:
        j = min(i + _DIFF_STEP, n)
        if old[i:j] != new[i:j]:
            for k in range(i, j):
                if old[k] != new[k]:
                    changes.append([k, new[k]])
        i = j
    return changes


def get_map_diff() -> dict | None:
    """获取最近一次增量 diff（供 ws_broadcast 建图时推送）

    Returns:
        无数据 / 无新变化时返回 None；有变化返回:
        {w,h,res,ox,oy,full,changed,seq}
    """
    with _frame_lock:
        if _last_diff is None:
            return None
        return dict(_last_diff)


def get_api_frame() -> dict | None:
    """获取最新一帧完整数据（供 GET /api/slam/map 实时接口）

    Returns:
        无数据时返回 None；有数据返回与 /slam/map 文件版一致的字段格式。
    """
    with _frame_lock:
        if _frame_count == 0:
            return None
        from ..utils.map_converter import encode_occupancy
        return {
            "available": True,
            "width": _w,
            "height": _h,
            "resolution": _res,
            "origin_x": _ox,
            "origin_y": _oy,
            "data": encode_occupancy(_data),
        }


def get_map_stats() -> dict | None:
    """最新一帧的格统计 —— 供建图进度（status.data.mapping）估算面积与覆盖率

    Returns:
        无帧返回 None；否则 {"free","occ","unknown","resolution","seq"}。
        按帧序号缓存：同一帧重复取不再遍历（/map 帧率通常低于 1Hz 推送节拍）。
    """
    global _stats_cache, _stats_seq
    with _frame_lock:
        if _frame_count == 0:
            return None
        if _stats_seq == _seq and _stats_cache is not None:
            return dict(_stats_cache)
        free = occ = 0
        for b in _data:
            if b == 0:
                free += 1
            elif b != 255:
                occ += 1
        _stats_cache = {
            "free": free,
            "occ": occ,
            "unknown": len(_data) - free - occ,
            "resolution": _res,
            "seq": _seq,
        }
        _stats_seq = _seq
        return dict(_stats_cache)
