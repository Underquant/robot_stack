"""模拟数据生成器 — 仅 SIMULATION_MODE 时由 lifespan 启动

在没有真实设备时，让前端能看到"活"的模拟数据：
  1. NDT 置信度平滑波动（真实传感器读数在 0~3.5 之间缓慢游走）
  2. 段进度推进（导航中 progress 递增，文本 "3/12 已完成 25%"）
  3. VFD 运行状态动态（fwd 时转速/电流/母线电压轻微波动）
  4. full_path / segment_labels 生成（基于框选区域 + path_variant 生成弓字形路径）

由 app/lifespan.py 直接 asyncio.create_task(sim_data_loop()) 启动。
"""

import asyncio
import collections
import math
import random
import threading
import time

from sbkit import log
from sbkit.ros import robot_state
from sbkit.ros.vendors.grinder.vfd_hw import VFD_SPEED_MAX
from sbkit.ros.vendors.grinder.job_utils import parse_segment_progress, segment_progress_text

# 轮询周期（秒）
_TICK_SEC = 1.0

# 浮点坐标精度（米为单位时 2 位小数 = 1cm 精度，足够路径显示）
_COORD_ROUND = 2

# NDT 置信度游走参数（raw 分 0~5，典型好定位 2.0~3.0）
_NDT_IDLE = 2.46         # 空闲时固定值（93% 置信度，允许开始导航）
_NDT_STEP = 0.05

# 导航中置信度维持区间（保证 >=80% 允许开始导航）
_NDT_NAV_MIN = 2.2
_NDT_NAV_MAX = 2.7

# ─────────────────────────── 内部实现 ───────────────────────────

def _region_frame(polygon: list):
    """区域自身坐标系 (原点, u, v) — 与主控 coverage_geom._region_axes 同一约定

    u 沿首边 p0→p1, v 与 u 正交且指向 p2 一侧。矩形区域旋转后这两个轴跟着一起转,
    扫描行因此与区域的边平行, 模拟预览与真机路径口径一致;
    轴对齐矩形得到 u=(1,0)、v=(0,1), 与旧的轴对齐包围盒结果完全相同。
    """
    pts = [(float(p[0]), float(p[1])) for p in polygon]
    if len(pts) < 3:
        return (0.0, 0.0), (1.0, 0.0), (0.0, 1.0)
    p0, p1 = pts[0], pts[1]
    ux, uy = p1[0] - p0[0], p1[1] - p0[1]
    n = math.hypot(ux, uy)
    if n < 1e-9:
        ux, uy = 1.0, 0.0
    else:
        ux, uy = ux / n, uy / n
    p2 = pts[2]
    vx, vy = -uy, ux
    if (p2[0] - p0[0]) * vx + (p2[1] - p0[1]) * vy < 0:
        vx, vy = -vx, -vy
    return p0, (ux, uy), (vx, vy)


def _region_extent(polygon: list):
    """多边形在自身坐标系下的范围 (a0, a1, b0, b1) — a 沿 u, b 沿 v"""
    (ox, oy), u, v = _region_frame(polygon)
    a_min = a_max = b_min = b_max = 0.0
    for p in polygon[1:]:
        dx, dy = float(p[0]) - ox, float(p[1]) - oy
        a = dx * u[0] + dy * u[1]
        b = dx * v[0] + dy * v[1]
        a_min, a_max = min(a_min, a), max(a_max, a)
        b_min, b_max = min(b_min, b), max(b_max, b)
    return a_min, a_max, b_min, b_max


def _gen_boustrophedon(polygon: list, variant: int, working_width: float, stagger: bool = False) -> list:
    """根据区域自身坐标系下的包围盒 + variant 生成弓字形扫描路径点 [[x,y],...]

    与主控路径规划同思路（简化版）：
      - 取多边形在**自身坐标系**下的包围盒（u 沿区域首边、v 与之正交）：
        区域旋转后扫描行与区域的边保持平行，与真机路径口径一致
      - 按 variant：v<4 横向扫描（沿 u 扫、沿 v 推进）、v>=4 纵向扫描（沿 v 扫、沿 u 推进）
      - 起点角落按 v%4：0左下 1右下 2右上 3左上
    stagger=True（错位交错光栅 16~23）：行/列间距减半（行间偏移半磨盘宽，50% 重叠），
    消除相邻行规则磨纹。
    """
    if not polygon or len(polygon) < 3:
        return []
    a0, a1, b0, b1 = _region_extent(polygon)
    o, u, v = _region_frame(polygon)

    def world(a, b):
        return [o[0] + a * u[0] + b * v[0], o[1] + a * u[1] + b * v[1]]

    w = max(0.02, working_width or 2.0)
    if (a1 - a0) < 0.05 and (b1 - b0) < 0.05:
        return []
    # 错位交错：行/列间距减半
    step = w * (0.5 if stagger else 1.0)

    corner = int(variant) % 4
    horizontal = int(variant) < 4  # v<4 横向扫描（错位 16~19 横 / 20~23 纵由调用方保证）

    # 起点角落（主控 names=["左下","右下","右上","左上"]）：
    #   corner=0 左下 | 1 右下 | 2 右上 | 3 左上
    pts: list = []
    if horizontal:
        # 横向扫描：行沿 v 方向推进
        span = b1 - b0
        # 减 1e-9：局部坐标由投影得出，恰为 step 整数倍的 span 会带上浮点余量
        # （旋转区域的 3.0000000000000004），否则会凭空多出一行
        n_rows = max(1, int(math.ceil(span / step - 1e-9)))
        # 行距均分为 span/n_rows（<= step）：末行正好落在 b1，不会越出选区
        step_b = span / n_rows
        # 起始行：左下/右下 → 从 b0 开始；右上/左上 → 从 b1 开始（向下推进）
        start_bottom = corner in (0, 1)
        # 第一行方向：左下/左上 → 沿 u 正方向；右下/右上 → 沿 u 负方向
        go_neg = corner in (1, 2)
        for i in range(n_rows + 1):
            bb = b0 + i * step_b if start_bottom else b1 - i * step_b
            if go_neg:
                aa, ab = a1, a0
            else:
                aa, ab = a0, a1
            # 每行反向（弓字形往返）
            if i % 2 == 1:
                aa, ab = ab, aa
            pts.append(world(aa, bb))
            pts.append(world(ab, bb))
    else:
        # 纵向扫描：列沿 u 方向推进
        span = a1 - a0
        n_cols = max(1, int(math.ceil(span / step - 1e-9)))
        # 列距均分为 span/n_cols（<= step）：末列正好落在 a1，不会越出选区
        step_a = span / n_cols
        # 起始列：左下/左上 → 从 a0 开始；右下/右上 → 从 a1 开始（向 a 负方向推进）
        start_left = corner in (0, 3)
        # 第一列方向：左下/右下 → 沿 v 正方向；右上/左上 → 沿 v 负方向
        go_down = corner in (2, 3)
        for i in range(n_cols + 1):
            aa = a0 + i * step_a if start_left else a1 - i * step_a
            if go_down:
                ba, bb2 = b1, b0
            else:
                ba, bb2 = b0, b1
            # 每列反向（弓字形往返）
            if i % 2 == 1:
                ba, bb2 = bb2, ba
            pts.append(world(aa, ba))
            pts.append(world(aa, bb2))
    return [[round(p[0], _COORD_ROUND), round(p[1], _COORD_ROUND)] for p in pts]


def _gen_edge_sweep(polygon: list, working_width: float, corner: int = 0) -> list:
    """生成贴边补扫路径：沿区域四边向内偏移半磨盘宽，闭合环绕一圈（顺时针）

    作为主路径完成后的收尾段，解决墙角漏磨。corner 指定起点角（0左下 1右下 2右上 3左上）。
    内缩方向取区域自身坐标系，旋转区域上补扫圈跟着一起转，不会跑到区域外面。
    """
    if not polygon or len(polygon) < 3:
        return []
    a0, a1, b0, b1 = _region_extent(polygon)
    o, u, v = _region_frame(polygon)

    def world(a, b):
        return [o[0] + a * u[0] + b * v[0], o[1] + a * u[1] + b * v[1]]

    w = max(0.02, working_width or 2.0)
    half = w / 2.0
    l, b, r, t = a0 + half, b0 + half, a1 - half, b1 - half
    if (r - l) < 0.05 or (t - b) < 0.05:
        return []
    # 四角顺时针：[左下, 右下, 右上, 左上]
    corners = [world(l, b), world(r, b), world(r, t), world(l, t)]
    pts = []
    for k in range(4):
        pts.append(corners[(corner + k) % 4])
    pts.append(corners[corner])  # 闭合回到起点
    return [[round(p[0], _COORD_ROUND), round(p[1], _COORD_ROUND)] for p in pts]


def _gen_spiral(polygon: list, variant: int, working_width: float) -> list:
    """根据区域自身坐标系下的包围盒生成矩形螺旋路径点 [[x,y],...]

    8~11  外圈→内圈（起点角 v%4，最外层从该角出发）
    12~15 内圈→外圈（终点角 v%4，最外层结束于该角）
    相邻环间距 = 作业宽度，顺时针绕行。

    环在区域自身坐标系（u 沿区域首边、v 与之正交）下内缩计算，四角再还原世界坐标；
    区域旋转后螺旋边与区域的边保持平行，与真机路径口径一致。
    """
    if not polygon or len(polygon) < 3:
        return []
    a0, a1, b0, b1 = _region_extent(polygon)
    o, u, v = _region_frame(polygon)

    def world(a, b):
        return [o[0] + a * u[0] + b * v[0], o[1] + a * u[1] + b * v[1]]

    w = max(0.02, working_width or 2.0)
    if (a1 - a0) < 0.05 and (b1 - b0) < 0.05:
        return []

    corner = int(variant) % 4  # 0左下 1右下 2右上 3左上
    spiral_in = int(variant) < 12

    span_w = a1 - a0
    span_h = b1 - b0

    # 同心环（局部坐标）：由外向内每圈内缩 w。停止判据看"中心核还剩多大"——
    # 第 k 圈（内缩 k*w）的磨盘只覆盖到 k*w + w/2，中心核尺寸为
    # 边长 - 2*k*w - w；长宽任一方向核 <= 0 即已铺满，再收一圈纯属多余。
    # 最后一圈可能退化成一条线（长条中心线），正好补掉中心核。
    rings: list = []
    k = 0
    while True:
        inset = k * w
        rings.append((a0 + inset, b0 + inset, a1 - inset, b1 - inset))
        if (span_w - 2 * inset - w) <= 0 or (span_h - 2 * inset - w) <= 0:
            break
        k += 1

    def ring_pts(ring):
        """一圈的四角：从 corner 起绕一圈闭合回 corner（退化圈只走中心线/定点）

        ring 为局部坐标 (l, b, r, t)，输出已还原为世界坐标。
        """
        l, b, r, t = ring
        order = [world(l, b), world(r, b), world(r, t), world(l, t)]  # 左下 右下 右上 左上
        seq = [order[(corner + i) % 4] for i in range(4)]
        if (r - l) < 1e-9 and (t - b) < 1e-9:
            return [seq[0]]  # 退化成一个点：中心定点补磨
        if (r - l) < 1e-9 or (t - b) < 1e-9:
            # 退化成一条线：取相对的角点，走中心一条直线
            return [seq[0], seq[2]]
        return seq + [seq[0]]  # 闭合第四边，否则该边永远不被磨到

    pts: list = []
    for ring in (rings if spiral_in else reversed(rings)):
        pts.extend(ring_pts(ring))
    return [[round(p[0], _COORD_ROUND), round(p[1], _COORD_ROUND)] for p in pts]


def _gen_segment_labels(path_pts: list) -> list:
    """把路径点按行切分，生成段标签 [(idx, x, y), ...]（主控 /segment_labels MarkerArray 同构）

    路径点可能含 None 段边界（可行走区裁剪插入）：按 None 把路径拆成若干连续段，
    段内每 2 个点为一条约定的路径线，取行首中点作标签位置。
    """
    if not path_pts:
        return []

    def _labels_of(run: list, start_idx: int) -> list:
        out = []
        for i in range(0, len(run) - 1, 2):
            p0, p1 = run[i], run[i + 1]
            out.append((start_idx + i // 2,
                        round((p0[0] + p1[0]) / 2.0, _COORD_ROUND),
                        round((p0[1] + p1[1]) / 2.0, _COORD_ROUND)))
        return out

    labels = []
    run: list = []
    for p in path_pts:
        if p is None:
            labels.extend(_labels_of(run, len(labels)))
            run = []
        else:
            run.append(p)
    labels.extend(_labels_of(run, len(labels)))
    return labels


def _tick_sim_data():
    """单次模拟数据更新 — 在事件循环线程中调用"""
    try:
        # 模拟模式视为始终已收到 odom（主控 robot_seen 硬门槛）
        robot_state.robot_seen = True
        _tick_ndt()
        _tick_segment_progress()
        _tick_vfd()
        _tick_full_path()
        _tick_daily_stats()
        _tick_sweep_record()
    except Exception as e:
        log("sim_data", "TICK_ERR", str(e))


def _tick_ndt():
    """NDT 置信度：空闲恒定，导航中平滑随机游走"""
    try:
        nav = robot_state.nav_active
        cur = float(robot_state.ndt_confidence_raw or 0.0)
        if not nav:
            # 空闲：固定为 _NDT_IDLE，仅当值不一致时才写入（减少指纹变化）
            if round(cur, 3) != round(_NDT_IDLE, 3):
                robot_state.ndt_confidence_raw = round(_NDT_IDLE, 3)
            return
        # 导航中：平滑随机游走
        if cur <= 0:
            cur = 1.5
        lo, hi = _NDT_NAV_MIN, _NDT_NAV_MAX
        step = random.uniform(-_NDT_STEP, _NDT_STEP)
        nxt = max(lo, min(hi, cur + step))
        # 偶尔一个小的向上/向下脉冲，模拟真实波动
        if random.random() < 0.05:
            nxt = max(lo, min(hi, nxt + random.uniform(-0.2, 0.2)))
        robot_state.ndt_confidence_raw = round(nxt, 3)
    except Exception:
        pass


def _tick_segment_progress():
    """导航中：段进度递增；未导航：保持/清空"""
    try:
        nav = robot_state.nav_active
        if not nav:
            return
        snap = robot_state.get_grinder_snapshot()
        txt = snap.get("segment_progress", "")
        if not txt:
            return
        # 解析 "0/12 已完成 0%" → 递增（与后端另外三处共用同一实现，口径见 grinder_utils）
        seg, total, pct = parse_segment_progress(txt)
        if total <= 0:
            return
        pct += 2
        if pct >= 100:
            pct = 100
            seg = total
        # 每 25% 完成一个段
        if pct > seg * (100.0 / max(1, total)):
            seg = min(total, seg + 1)
        robot_state.segment_progress = segment_progress_text(seg, total, pct)
        if pct >= 100:
            # 作业跑完 → 复位作业状态。否则 nav_active 永久为 True，
            # mapPath 会一直以"作业进行中"为由拒绝切换路径方案。
            robot_state.end_job()
    except Exception:
        pass


def _tick_vfd():
    """VFD 磨片电机运行状态动态波动（仅 fwd 时）"""
    try:
        snap = robot_state.get_vfd_snapshot()
        if snap.get("cmd") != "fwd":
            return
        # 目标转速附近的平滑波动
        target = snap.get("target_speed_rpm", 800.0)
        cur_spd = snap.get("run_speed_rpm", 0.0)
        spd = cur_spd + (target - cur_spd) * 0.1 + random.uniform(-8, 8)
        robot_state.vfd_run_speed = max(0, min(VFD_SPEED_MAX, spd))
        # 电流随转速轻微波动
        cur_i = snap.get("current_a", 5.5)
        base_i = 4.5 + 1.8 * (spd / max(1, target))
        robot_state.vfd_current = round(base_i + random.uniform(-0.3, 0.3), 2)
        # 母线电压轻微波动
        cur_v = snap.get("bus_voltage_v", 380.0)
        robot_state.vfd_bus_voltage = round(cur_v + random.uniform(-1.5, 1.5), 1)
        # ── 研磨电机电气反馈（/grinder/* 新接口模拟值，真实模式由 ROS 话题回写）──
        robot_state.grinder_disc_rpm = max(0, min(VFD_SPEED_MAX, spd))
        robot_state.grinder_left_voltage = round(robot_state.vfd_bus_voltage + random.uniform(-1.0, 1.0), 1)
        robot_state.grinder_right_voltage = round(robot_state.vfd_bus_voltage + random.uniform(-1.0, 1.0), 1)
        robot_state.grinder_left_current = round(robot_state.vfd_current * 0.52 + random.uniform(-0.2, 0.2), 2)
        robot_state.grinder_right_current = round(robot_state.vfd_current * 0.48 + random.uniform(-0.2, 0.2), 2)
        robot_state.grinder_bus_voltage = robot_state.vfd_bus_voltage
        robot_state.grinder_vfd_current = robot_state.vfd_current
        # 状态文本（与主控 /vfd/status String 同构）
        robot_state.vfd_status_str = f"RUN spd={int(spd)}rpm I={robot_state.vfd_current:.1f}A"
    except Exception:
        pass


def _tick_full_path():
    """若框选了区域 → 按当前 variant 生成 full_path + segment_labels（只在变化时更新）

    0~7 弓字 / 8~15 螺旋 / 16~23 错位交错光栅；edge_sweep 开启时末尾追加贴边补扫段。
    """
    try:
        poly = robot_state.region_polygon
        if not poly:
            return
        variant = robot_state.path_variant
        ww = robot_state.working_width or 2.0
        edge_sweep = robot_state.edge_sweep
        # 若已有同 variant + 同 edge_sweep 的路径则跳过（避免每次 tick 重置）
        snap = robot_state.get_grinder_snapshot()
        if (snap.get("full_path_pts") and snap.get("full_path_variant") == variant
                and snap.get("edge_sweep") == edge_sweep):
            return
        _build_and_store_path(poly, variant, ww, edge_sweep)
    except Exception:
        pass


def _default_region_from_map() -> list | None:
    """无框选区域时，用当前地图边界作为兜底默认区域（缩小 5% 避免贴边）

    优先读 robot_state 缓存的地图元数据；未缓存时直接从地图文件（[ _load_walkable_grid ]）
    读取宽×高像素 + 分辨率(米/像素) + 原点(米)，保证无论地图元数据是否已缓存
    都能生成默认区域（避免 set-variant 返回空路径）。
    返回 [[x,y],...]（地图坐标系，单位米），无地图时返回 None。
    """
    try:
        w = robot_state.map_width
        h = robot_state.map_height
        res = robot_state.map_resolution
        ox = robot_state.map_origin_x
        oy = robot_state.map_origin_y
        if not (w and h and res > 0):
            # robot_state 元数据未缓存：从地图文件读取（可行走栅格缓存含完整元数据）
            grid = _load_walkable_grid()
            if not grid:
                return None
            w, h = grid["w"], grid["h"]
            res, ox, oy = grid["res"], grid["ox"], grid["oy"]
            if not (w and h and res > 0):
                return None
        # 物理尺寸（米）
        pw = w * res
        ph = h * res
        # 缩小到 95%，以地图中心为锚，仅留少量余量避障
        cx = ox + pw / 2.0
        cy = oy + ph / 2.0
        hw = pw * 0.475
        hh = ph * 0.475
        return [[cx - hw, cy - hh], [cx + hw, cy - hh],
                [cx + hw, cy + hh], [cx - hw, cy + hh]]
    except Exception:
        return None


# ─────────────────────────── 可行走区约束 ───────────────────────────
# 路径规划必须只在可行走区内进行：生成的弓字/螺旋路径若穿越障碍物（墙、柱子等），
# 会把线段按栅格采样逐点检查，被障碍阻断的区段直接断开，让路径绕开不可行走区域。
_walkable_cache = None          # dict | None: {occ, w, h, res, ox, oy}
_walkable_cache_map = ""        # 缓存对应的地图名（切图时失效）


def _load_walkable_grid() -> dict | None:
    """加载当前选中地图的可行走栅格（occ: 0=free，100=障碍，255=未知）

    按地图名缓存，切图后自动失效；未选中地图时自动取最近保存的地图，
    仅当磁盘上没有任何地图或加载失败时返回 None。
    """
    global _walkable_cache, _walkable_cache_map
    try:
        import base64 as _b64
        from sbkit.ros import MAP_SAVE_DIR, load_map_from_file, parse_pgm, pgm_to_occupancy
        name = robot_state.selected_map
        if _walkable_cache is not None and _walkable_cache_map == name:
            return _walkable_cache
        # selected_map 为空时传 None：load_map_from_file 自动取最近保存的地图，
        # 保证无框选区域时兜底默认区域也能生成（避免 set-variant 返回空路径）
        result = load_map_from_file(name or None, MAP_SAVE_DIR)
        info = result.get("data") or result.get("result") or {}
        pgm_b64 = info.get("pgm_base64", "")
        if not pgm_b64:
            return None
        pgm_bytes = _b64.b64decode(pgm_b64)
        w, h, pixels = parse_pgm(pgm_bytes)
        meta = info.get("meta", {})
        occ = pgm_to_occupancy(pixels, w, h, meta)
        origin = meta.get("origin") or [0.0, 0.0, 0.0]
        _walkable_cache = {
            "occ": occ, "w": w, "h": h,
            "res": float(meta.get("resolution", 0.05)),
            "ox": float(origin[0]),
            "oy": float(origin[1]),
        }
        _walkable_cache_map = name or info.get("name") or ""
        return _walkable_cache
    except Exception as e:
        log("sim_data", "WALKABLE_LOAD_ERR", f"{e}")
        return None


def _clip_path_to_walkable(pts: list, grid: dict | None, robot_width: float) -> list:
    """把路径点序列裁剪到可行走区：被障碍物阻断的行绕行连接，保证整条路径连续

    对每条路径线段按栅格分辨率采样，逐个采样点做带安全边距的可行走检查；
    连续可行走的采样区段合并为子段，**只保留子段端点**。
    被障碍截断的行（sub_segs 多段）在段之间插入绕行连接：沿障碍物边缘走，
    使整条弓字形路径保持连续，前端绘制为单一折线。
    行间转弯（starts_clean/ends_clean）仍保持连续，不插哨兵。
    """
    if not grid or not pts or len(pts) < 2:
        return pts
    occ, w, h = grid["occ"], grid["w"], grid["h"]
    res, ox, oy = grid["res"], grid["ox"], grid["oy"]
    margin = max(1, int(math.ceil((robot_width or 2.5) / 2.0 / res)))
    if w <= 2 * margin or h <= 2 * margin:
        return pts

    def _cell(x: float, y: float) -> tuple:
        return int(round((x - ox) / res)), int(round(h - 1 - (y - oy) / res))

    def _free(px: int, py: int) -> bool:
        if px < margin or px >= w - margin or py < margin or py >= h - margin:
            return False
        for dy in range(-margin, margin + 1):
            for dx in range(-margin, margin + 1):
                idx = (py + dy) * w + (px + dx)
                if idx >= len(occ) or occ[idx] != 0:
                    return False
        return True

    def _rnd(sx: float, sy: float) -> list:
        return [round(sx, _COORD_ROUND), round(sy, _COORD_ROUND)]

    def _segment_free(x0: float, y0: float, x1: float, y1: float) -> bool:
        """检查直线段是否全部可行走"""
        d = math.hypot(x1 - x0, y1 - y0)
        steps = max(1, int(d / res))
        for s in range(steps + 1):
            t = s / steps
            cx, cy = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
            if not _free(*_cell(cx, cy)):
                return False
        return True

    def _find_detour(x0: float, y0: float, x1: float, y1: float) -> list | None:
        """在截断的两段之间用 BFS 搜索最短绕行路径（在占据栅格上搜索）

        策略：
        1. 直接直线连接优先（已可行走则无需绕行）
        2. 起点 A、终点 B 转像素坐标后，在 bounding box + padding 范围内做 BFS
        3. 找到最短路径后转回世界坐标，并做共线点合并
        4. 找不到可行走路径返回 None（回退为哨兵断开）
        """
        if _segment_free(x0, y0, x1, y1):
            return [_rnd(x1, y1)]
        # 转像素坐标
        acx, acy = _cell(x0, y0)
        bcx, bcy = _cell(x1, y1)
        if not _free(acx, acy) or not _free(bcx, bcy):
            return None
        # 搜索 bounding box：A/B 周围 padding 格
        pad = max(margin * 4, 8)
        min_x = max(margin, min(acx, bcx) - pad)
        max_x = min(w - margin - 1, max(acx, bcx) + pad)
        min_y = max(margin, min(acy, bcy) - pad)
        max_y = min(h - margin - 1, max(acy, bcy) + pad)
        if min_x > max_x or min_y > max_y:
            return None
        # BFS
        visited = {}  # (cx,cy) -> (prev_cx, prev_cy)
        queue = collections.deque()
        queue.append((acx, acy))
        visited[(acx, acy)] = None
        found = False
        while queue:
            cx, cy = queue.popleft()
            if cx == bcx and cy == bcy:
                found = True
                break
            for dxn, dyn in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
                nx, ny = cx + dxn, cy + dyn
                if nx < min_x or nx > max_x or ny < min_y or ny > max_y:
                    continue
                if (nx, ny) in visited:
                    continue
                if not _free(nx, ny):
                    continue
                visited[(nx, ny)] = (cx, cy)
                queue.append((nx, ny))
        if not found:
            return None
        # 回溯路径
        path_cells = []
        cur = (bcx, bcy)
        while cur is not None:
            path_cells.append(cur)
            cur = visited[cur]
        path_cells.reverse()
        # 像素 → 世界坐标
        world_pts = []
        for cx, cy in path_cells:
            wx = ox + cx * res
            wy = oy + (h - 1 - cy) * res
            world_pts.append(_rnd(wx, wy))
        # 共线点合并：删除中间点（三点共线时删中间）
        if len(world_pts) >= 3:
            merged = [world_pts[0]]
            for i in range(1, len(world_pts) - 1):
                px, py = merged[-1]
                cx2, cy2 = world_pts[i]
                nx2, ny2 = world_pts[i + 1]
                # 判断 (px,py) → (cx2,cy2) → (nx2,ny2) 是否共线（叉积接近 0）
                v1x, v1y = cx2 - px, cy2 - py
                v2x, v2y = nx2 - cx2, ny2 - cy2
                cross = v1x * v2y - v1y * v2x
                if abs(cross) > res * 0.01:
                    merged.append(world_pts[i])
            merged.append(world_pts[-1])
            world_pts = merged
        # BFS 路径本身包含起点，只需从第二个点开始（第一个点是已有段的末端）
        return world_pts[1:] if len(world_pts) > 1 else None

    out: list = []
    prev_ended_clean = False
    for i in range(len(pts) - 1):
        x0, y0 = pts[i][0], pts[i][1]
        x1, y1 = pts[i + 1][0], pts[i + 1][1]
        dx, dy = x1 - x0, y1 - y0
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            continue
        steps = max(1, int(dist / res))
        sub_segs: list = []
        cur_start = cur_end = None
        for s in range(steps + 1):
            t = s / steps
            sx, sy = x0 + dx * t, y0 + dy * t
            if _free(*_cell(sx, sy)):
                if cur_start is None:
                    cur_start = _rnd(sx, sy)
                cur_end = _rnd(sx, sy)
            else:
                if cur_start is not None:
                    sub_segs.append([cur_start, cur_end])
                    cur_start = cur_end = None
        if cur_start is not None:
            sub_segs.append([cur_start, cur_end])
        if not sub_segs:
            prev_ended_clean = False
            continue
        starts_clean = sub_segs[0][0] == _rnd(x0, y0)
        ends_clean = sub_segs[-1][1] == _rnd(x1, y1)

        # 弓字形行间转弯：直接相连保持连续
        if out and prev_ended_clean and starts_clean:
            # 行间转弯：先输出第一个子段，剩余子段之间尝试绕行连接
            out.extend(sub_segs[0])
            for k in range(1, len(sub_segs)):
                prev_end = sub_segs[k - 1][1]
                cur_start_pt = sub_segs[k][0]
                detour = _find_detour(prev_end[0], prev_end[1], cur_start_pt[0], cur_start_pt[1])
                if detour:
                    out.extend(detour)
                out.extend(sub_segs[k])
        else:
            # 行内第一段或断头：段与段之间用绕行连接
            for k, ss in enumerate(sub_segs):
                if k == 0:
                    if out:
                        prev_end = out[-1]
                        cur_start_pt = ss[0]
                        if prev_end != cur_start_pt:
                            detour = _find_detour(prev_end[0], prev_end[1], cur_start_pt[0], cur_start_pt[1])
                            if detour:
                                out.extend(detour)
                            else:
                                out.append(None)
                else:
                    prev_end = sub_segs[k - 1][1]
                    cur_start_pt = ss[0]
                    detour = _find_detour(prev_end[0], prev_end[1], cur_start_pt[0], cur_start_pt[1])
                    if detour:
                        out.extend(detour)
                    else:
                        out.append(None)
                out.extend(ss)
        prev_ended_clean = ends_clean
    return out


def _build_and_store_path(poly: list, variant: int, ww: float, edge_sweep: bool) -> list:
    """根据 polygon + variant 生成路径点并写入 robot_state；返回生成的点列表

    0~7 弓字 / 8~15 螺旋 / 16~23 错位交错光栅；edge_sweep 开启时末尾追加贴边补扫段。
    生成后按当前地图可行走区裁剪，保证路径不穿越障碍物。
    """
    vv = int(variant) % 24
    if vv >= 16:
        # 错位交错光栅：归一化到 0~7 复用弓字方向/角落逻辑，行距减半
        pts = _gen_boustrophedon(poly, vv % 8, ww, stagger=True)
    elif vv >= 8:
        pts = _gen_spiral(poly, vv, ww)
    else:
        pts = _gen_boustrophedon(poly, vv, ww)
    if pts and edge_sweep:
        pts = pts + _gen_edge_sweep(poly, ww, corner=vv % 4)
    # 可行走区约束：地图存在时把穿越障碍的区段断开（仅模拟模式路径预览生效，
    # 真实模式路径由主控 star_nav 在可行走区网格上规划，不经过这里）。
    # 裁剪可能把路径裁空（区域全部落在障碍上），此时路径为空也是合理结果。
    if pts:
        grid = _load_walkable_grid()
        if grid:
            robot_w = robot_state.robot_width or 2.5
            clipped = _clip_path_to_walkable(pts, grid, robot_w)
            if clipped != pts:
                log("sim_data", "WALKABLE_CLIP",
                    f"{len(pts)} → {len(clipped)} 点（可行走区约束）")
            pts = clipped
    labels = _gen_segment_labels(pts)
    robot_state.set_full_path(pts)
    robot_state.set_segment_labels(labels)
    robot_state.full_path_variant = variant
    if pts:
        log("sim_data", "FULL_PATH",
            f"variant={variant} edge_sweep={edge_sweep} {len(pts)} 点 {len(labels)} 段标签")
    return pts


def mapPath(force: bool = False) -> list | None:
    """根据当前 robot_state 重新生成完整路径点并写入；返回点列表

    - 优先用 robot_state.region_polygon（用户框选区域）
    - 未框选时用当前地图边界作为兜底默认区域（缩小 80% 避免贴边）
    - force=False 时若已存在同 variant + edge_sweep 的路径则跳过（避免重复生成）
    - force=True 时强制重新生成（用于 set-variant 接口主动触发）

    供 mapPath.set_path_variant 调用，使前端选完方案能立即收到路径点推送。
    """
    try:
        poly = robot_state.region_polygon or _default_region_from_map()
        if not poly:
            log("sim_data", "FULL_PATH_SKIP", "无框选区域且无地图元数据，跳过路径生成")
            return None
        variant = robot_state.path_variant
        ww = robot_state.working_width or 2.0
        edge_sweep = robot_state.edge_sweep
        if not force:
            snap = robot_state.get_grinder_snapshot()
            if (snap.get("full_path_pts") and snap.get("full_path_variant") == variant
                    and snap.get("edge_sweep") == edge_sweep):
                return snap.get("full_path_pts") or []
        return _build_and_store_path(poly, variant, ww, edge_sweep)
    except Exception as e:
        log("sim_data", "FULL_PATH_ERR", f"regenerate_full_path 异常: {e}")
        return None


def _tick_daily_stats():
    """看板统计持久化：每秒累计开机时长 + 作业时长 + 作业面积（写入 daily_stats 表）

    模拟"持续作业"：开机每秒 +1s；作业每秒 +1s 且面积按净工效递增。
    作业面积增量 = 净工效(㎡/h) × 作业占比 / 3600（与 statistics 接口净工效计算自洽）。
    """
    try:
        from app.services import daily_stats as _ds
        _ds.add_boot_seconds(1.0)
        area_step = _ds.NET_EFFICIENCY * _ds.WORK_FACTOR / 3600.0
        _ds.add_work(work_seconds=1.0, area_m2=area_step)
    except Exception:
        pass


def _tick_sweep_record():
    """清扫作业记录：VFD 启停状态机（stop→fwd 开始 / fwd→stop 结束）+ 进行中每秒累加

    磨盘启动（VFD fwd）即视为一次清扫开始，磨盘停止即结束；
    与 daily_stats 共用净工效面积增量，保证每日统计与单次记录自洽。
    """
    try:
        from app.services import sweep_record as _sr
        _sr.on_vfd_cmd(robot_state.vfd_cmd)
        _sr.tick()
    except Exception:
        pass


# ─────────────────────────── 对外接口 ───────────────────────────

async def sim_data_loop():
    """模拟数据主循环（仅 SIMULATION_MODE 时由 lifespan 启动）"""
    log("sim_data", "START", "模拟数据生成器已启动")
    while True:
        await asyncio.sleep(_TICK_SEC)
        try:
            await asyncio.to_thread(_tick_sim_data)
        except Exception:
            pass

