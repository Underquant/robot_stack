"""通用作业工具函数：NDT 置信度、路径规划、分段统计

与真实 PyQt5 主控 `master_panel.py` 完全对齐：
  - NDT 置信度：分段线性映射（0~1 / 1~1.8 / 1.8~2.5 / 2.5~3.5 / 3.5+）
  - 开始导航门槛：confidence >= 80%（主控 UI）
  - path_variant 编码：0~23
    0~7   弓字形（起角落 %4，扫描方向 <4 横向 / ≥4 纵向，与真实主控 master_panel.py 一致）
    8~11  螺旋·外圈→内圈（起角落 %4：8左下 9右下 10右上 11左上）
    12~15 螺旋·内圈→外圈（终点角 %4：12左下 13右下 14右上 15左上）
    16~19 错位交错光栅·横向（起角落 %4，行间偏移半磨盘宽）
    20~23 错位交错光栅·纵向（起角落 %4）
  - 起角落顺序：0=左下, 1=右下, 2=右上, 3=左上

注意（本模块位于本包内，会被 Cython 编译为 .so）：
  - 函数签名一律**不写类型注解** —— Cython 会把 `x: float` 强类型化为 C double，
    实参传 None / 字符串时直接 TypeError；而调用方（robot_state 快照缺字段、
    MQTT 上报的字符串数值）确实会传这类值（同 utils/map_converter.py 的
    downsample_occupancy 注释所述）。
  - PathVariantInfo 用 collections.namedtuple 而非 typing.NamedTuple。
"""

import logging
import math
import re
from collections import namedtuple

_logger = logging.getLogger(__name__)


# ── Lightning NDT 置信度转换（原始分 0~5 → 百分比） ──
#
# 与真实主控 master_panel.py 的 _conf_cb 完全一致：
#   raw ≤ 1.0   → 0~30%    (30·raw)
#   raw 1.0~1.8 → 30~70%   (30 + (raw-1.0)/0.8 × 40)
#   raw 1.8~2.5 → 70~95%   (70 + (raw-1.8)/0.7 × 25)
#   raw 2.5~3.5 → 95~100%  (95 + (raw-2.5)/1.0 × 5)
#   raw > 3.5   → 100%
#
# 主控 UI 门槛：confidence >= 80% 才能按 "开始导航"
#   （反解 80% 对应的 raw ≈ 2.0）
# 注释参考：min_init_confidence=1.8、update_lidar_loc_score=2.5
#
# 2026-09-22: 门槛百分比改为**可配置** —— 取参数页「导航参数 / 建图和定位设置」的
#   ndt_confidence_threshold（grinder_1_4_3），由上层工程启动时经 robot_state 注入。
#   每次判定现读（provider 侧 load_params 有缓存，开销可忽略）⟹ 改完立即生效、不必
#   重启后端，也不必重启任何 ROS 节点。80 只是"未配置/读取失败"时的回落值，
#   与历史行为一致。

_DEFAULT_START_NAV_THRESHOLD_PERCENT = 80

# 对外暴露的阈值常量
MIN_INIT_CONFIDENCE = 1.8                                       # 主控注释给出的初始化最低分
UPDATE_LIDAR_LOC_SCORE = 2.5                                    # 主控注释给出的更新雷达定位最低分


def start_nav_threshold_percent():
    """开始导航 / 自动作业所需的 NDT 置信度门槛（百分比）

    来源：参数页「导航参数 / 建图和定位设置 → NDT置信度阈值」（grinder_1_4_3）。
    未注册 provider（如独立脚本调用）、读取失败或值非法 → 回落 80%。

    注意：这里必须 catch 住所有异常并**打日志** —— 静默回落会让"参数改了不生效"
    这种问题完全无声（2026-09-22 踩过：误把 state.robot_state 当模块用，
    每次调用都 AttributeError，但因为默认值恰好是 80% 而毫无迹象）。
    """
    fallback = _DEFAULT_START_NAV_THRESHOLD_PERCENT
    try:
        from ..state import robot_state
        pct = float(robot_state.get_param_group('grinder_1_4_3').get('ndt_confidence_threshold'))
    except Exception:
        _logger.warning("读取 NDT 置信度门槛失败, 回落 %d%%", fallback, exc_info=True)
        return fallback
    if not (0 < pct <= 100):
        _logger.warning("NDT 置信度门槛取值非法(%s), 回落 %d%%", pct, fallback)
        return fallback
    return pct


def ndt_score_to_percent(raw):
    """Lightning NDT 原始分 → 百分比置信度 (0~100)

    分段线性，与 master_panel._conf_cb 逐行一致。
    """
    if raw is None:
        return 0
    try:
        v = float(raw)
    except (TypeError, ValueError):
        return 0
    if v <= 0:
        return 0
    if v <= 1.0:
        pct = int(v * 30)
    elif v <= 1.8:
        pct = int(30 + (v - 1.0) / 0.8 * 40)
    elif v <= 2.5:
        pct = int(70 + (v - 1.8) / 0.7 * 25)
    elif v <= 3.5:
        pct = int(95 + (v - 2.5) / 1.0 * 5)
    else:
        pct = 100
    return max(0, min(100, pct))


def can_start_navigation(raw):
    """判断当前 NDT 置信度是否允许开始导航 / 自动作业

    门槛由参数页「NDT置信度阈值」决定（默认 80%），见 start_nav_threshold_percent。
    """
    return ndt_score_to_percent(raw) >= start_nav_threshold_percent()


# ── 段进度文本（/segment_progress："N/M 已完成 P%"）—— 解析 + 生成 ──
#
# 唯一实现：解析侧被后端作业记录（段数）、云端协议 21 上报与模拟数据模块调用；
# 生成侧被上层工程的区域路由（选新区域）、云端作业模块（MQTT 框选）、断点查询与
# 模拟数据模块调用。两边都只此一份，避免正则/格式各写一遍、口径各理解一遍。
#
# 格式必须与车机 segment_planner._publish_progress 逐字一致（斜杠两侧无空格、"%"
# 紧跟数字）—— 后端 3 处解析靠它取值，措辞一改就全解析不到。
#
# 口径务必分清（2026-09-22 修作业开始/完成对话框时踩过 off-by-one）：
#   文本里的 M 是**末段号**（车机 segment_planner 用 len(segments) - 1 当分母），
#   而"段数" = M + 1。协议 21 的 grinder.segment_total 用的正是 M，别当成段数；
#   要段数请用下面的 segment_count()。

def parse_segment_progress(raw):
    """段进度文本 → (当前段号, 末段号, 百分比)

    兼容 "20/47 已完成 42%"、"47/47 已完成 100%" 与单纯的 "47/47"（车机收尾补发时
    可能不带百分比，按当前/末段号折算）。解析不到返回 (0, 0, 0) —— 调用方据此判断
    "车机还没报"，不要冒充成 "0/1"。
    """
    text = str(raw or "")
    try:
        m = re.match(r"\s*(\d+)\s*/\s*(\d+)", text)
        cur = int(m.group(1)) if m else 0
        total = int(m.group(2)) if m else 0
        mp = re.search(r"(\d+)\s*%", text)
        if mp:
            pct = int(mp.group(1))
        else:
            pct = int(cur * 100 / total) if total > 0 else 0
        return cur, total, max(0, min(100, pct))
    except Exception:
        return 0, 0, 0


def segment_progress_text(cur, total, pct):
    """段进度三元组 → 协议文本 "N/M 已完成 P%"（parse_segment_progress 的反函数）

    total 是**末段号**，不是段数（口径见上）。传 0 是合法的：单段选区末段号就是 0，
    对应文本 "0/0 已完成 0%"，parse_segment_progress 能原样解回 (0, 0, 0)。

    **不判空**：四个调用方"什么时候不该写进度文本"的判据各不相同（区域/作业看
    段数 > 0、断点查询看 poses 条数 > 0、模拟数据已提前 return），放进这里必然要为
    某一家改变行为，故判空留在调用方。
    """
    return f"{cur}/{total} 已完成 {pct}%"


def segment_count(last_index):
    """末段号 → 总段数（= 末段号 + 1）；末段号 <= 0（解析不到）返回 0

    见上方口径说明：只有"段数"要 +1，协议 21 的 grinder.segment_total 不加。
    """
    try:
        idx = int(last_index)
    except (TypeError, ValueError):
        return 0
    return idx + 1 if idx > 0 else 0


# ── 作业参数校验（通用） ──

def validate_working_param(name, value, lo, hi):
    """校验数值型作业参数是否在 [lo, hi] 范围内。

    返回 None 表示合法；否则返回错误消息字符串。
    """
    if value is None:
        return f"{name} 不能为空"
    try:
        v = float(value)
    except (TypeError, ValueError):
        return f"{name} 必须是数字"
    if not (lo <= v <= hi):
        return f"{name} 范围 {lo}~{hi}，当前 {v}"
    return None


# ── 路径方案：variant 0~23 解码 ──
#
# 真实主控（弓字 0~7）：
#   start_idx = v % 4           — 起角落编号
#   names = ["左下", "右下", "右上", "左上"]
#   scan_dir = "横向" if v < 4 else "纵向"
#
# 扩展螺旋（8~15）：
#   v=8~11  外圈→内圈螺旋（起点角 v%4）
#   v=12~15 内圈→外圈螺旋（终点角 v%4）
#
# 扩展错位交错光栅（16~23，行间偏移半磨盘宽、50% 重叠）：
#   v=16~19 横向错位（起点角 v%4）
#   v=20~23 纵向错位（起点角 v%4）
#
# 含义：
#   v=0  →  左下 + 横  |  v=4  →  左下 + 竖
#   v=1  →  右下 + 横  |  v=5  →  右下 + 竖
#   v=2  →  右上 + 横  |  v=6  →  右上 + 竖
#   v=3  →  左上 + 横  |  v=7  →  左上 + 竖
#   v=8  →  左下 外圈→内圈 | v=12 → 左下 内圈→外圈
#   v=9  →  右下 外圈→内圈 | v=13 → 右下 内圈→外圈
#   v=10 →  右上 外圈→内圈 | v=14 → 右上 内圈→外圈
#   v=11 →  左上 外圈→内圈 | v=15 → 左上 内圈→外圈
#   v=16 →  左下 错位横  | v=20 → 左下 错位纵
#   v=17 →  右下 错位横  | v=21 → 右下 错位纵
#   v=18 →  右上 错位横  | v=22 → 右上 错位纵
#   v=19 →  左上 错位横  | v=23 → 左上 错位纵

_CORNER_NAMES = {0: "左下角起点", 1: "右下角起点", 2: "右上角起点", 3: "左上角起点"}
_CORNER_SHORT = {0: "左下", 1: "右下", 2: "右上", 3: "左上"}
_SCAN_DIR_NAMES = {0: "水平往返", 1: "垂直往返"}
# 覆盖类型：0 弓字 / 1 螺旋外圈→内圈 / 2 螺旋内圈→外圈 / 3 错位交错光栅
_COVERAGE_NAMES = {0: "弓字形", 1: "外圈→内圈", 2: "内圈→外圈", 3: "错位交错光栅"}

# 字段与顺序与迁移前 typing.NamedTuple 版本一致（仅属性访问，无位置解包依赖）
PathVariantInfo = namedtuple("PathVariantInfo", [
    "variant", "corner", "corner_name", "scan_dir", "scan_dir_name",
    "scan_horizontal", "coverage", "coverage_name", "description",
])


def _variant_decoded(v):
    """返回 (corner_idx, scan_dir, coverage)；
    scan_dir=0 横 / 1 竖（弓字、错位），coverage=0 弓字 / 1 外圈内 / 2 内圈外 / 3 错位交错光栅"""
    try:
        vv = int(v) % 24
    except (TypeError, ValueError):
        vv = 0
    corner = vv % 4
    if vv < 4:
        return corner, 0, 0          # 弓字横向
    if vv < 8:
        return corner, 1, 0          # 弓字纵向
    if vv < 12:
        return corner, 0, 1          # 螺旋外圈→内圈
    if vv < 16:
        return corner, 0, 2          # 螺旋内圈→外圈
    if vv < 20:
        return corner, 0, 3          # 错位交错光栅·横向
    return corner, 1, 3              # 错位交错光栅·纵向


def decode_path_variant(v):
    """variant 0~23 → 结构化描述。任何非法值会映射到 0。"""
    try:
        vv = int(v) % 24
    except (TypeError, ValueError):
        vv = 0
    corner, scan_dir, coverage = _variant_decoded(vv)
    horiz = scan_dir == 0
    corner_name = _CORNER_NAMES.get(corner, "起点未定义")
    scan_name = _SCAN_DIR_NAMES.get(scan_dir, "未定义方向")
    coverage_name = _COVERAGE_NAMES.get(coverage, "未定义模式")
    if coverage == 0:
        description = f"方案{vv}：{_CORNER_SHORT.get(corner, '未知')}起点 · {'横向' if horiz else '纵向'}"
    elif coverage == 1:
        description = f"方案{vv}：{_CORNER_SHORT.get(corner, '未知')}起点 · 外圈→内圈"
    elif coverage == 2:
        description = f"方案{vv}：{_CORNER_SHORT.get(corner, '未知')}终点 · 内圈→外圈"
    else:
        description = f"方案{vv}：{_CORNER_SHORT.get(corner, '未知')}起点 · 错位光栅{'横向' if horiz else '纵向'}"
    return PathVariantInfo(
        variant=vv, corner=corner, corner_name=corner_name,
        scan_dir=scan_dir, scan_dir_name=scan_name,
        scan_horizontal=horiz, coverage=coverage, coverage_name=coverage_name,
        description=description,
    )


def next_path_variant(current):
    """切换下一个方案。0→1→…→23→0"""
    try:
        vv = int(current) % 24
    except (TypeError, ValueError):
        vv = 0
    return (vv + 1) % 24


# ── 区域选择：生成路径段统计 ──
#
# 输入：polygon (list of [x,y])、路径方案 variant、作业宽度 ww、机器人宽度 rw
# 输出：segment_count、total_segments、estimated_area、estimated_duration_min

# 24 种方案显示名称（0~7 弓字与主控 master_panel label 对应；8~15 螺旋扩展；16~23 错位交错扩展）
_VARIANT_NAMES = {
    0: "左下起点·横向扫描",
    1: "右下起点·横向扫描",
    2: "右上起点·横向扫描",
    3: "左上起点·横向扫描",
    4: "左下起点·纵向扫描",
    5: "右下起点·纵向扫描",
    6: "右上起点·纵向扫描",
    7: "左上起点·纵向扫描",
    8: "左下起点·外圈→内圈",
    9: "右下起点·外圈→内圈",
    10: "右上起点·外圈→内圈",
    11: "左上起点·外圈→内圈",
    12: "左下终点·内圈→外圈",
    13: "右下终点·内圈→外圈",
    14: "右上终点·内圈→外圈",
    15: "左上终点·内圈→外圈",
    16: "左下起点·错位光栅横向",
    17: "右下起点·错位光栅横向",
    18: "右上起点·错位光栅横向",
    19: "左上起点·错位光栅横向",
    20: "左下起点·错位光栅纵向",
    21: "右下起点·错位光栅纵向",
    22: "右上起点·错位光栅纵向",
    23: "左上起点·错位光栅纵向",
}

# 作业速度兜底值 (m/s)。**真实速度必须由调用方传 robot_state.work_speed**：
# 它由 App 作业页速度滑杆经 0x1507 下发（滑杆默认 30 mm/s = 0.03 m/s），
# 与 path_follower 的参数默认 vx=0.05 也不相等。这里只作兜底，取值对齐
# path_follower / robot_state 的参数默认（0.05），不再用早期的 0.25 —— 那个值
# 比现场实际快 8 倍，会让 estimated_duration_min 严重偏乐观（该字段经
# status.data.region_stats 对外，MQTT 平台直接消费）。
_DEFAULT_SPEED_MPS = 0.05


def list_variants():
    """返回 0~23 所有路径方案元数据（用于下拉框）"""
    recommended = {0, 2, 8, 16}  # 弓字左下横、弓字右上横 + 螺旋外圈内左下 + 错位光栅左下横（横向优先）
    return [
        {"id": k, "name": v, "recommended": k in recommended}
        for k, v in _VARIANT_NAMES.items()
    ]


def _polygon_area(poly):
    """Shoelace 公式，二维多边形面积 m²"""
    if not poly or len(poly) < 3:
        return 0.0
    s = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i][0], poly[i][1]
        x2, y2 = poly[(i + 1) % n][0], poly[(i + 1) % n][1]
        s += (x1 * y2) - (x2 * y1)
    return abs(s) * 0.5


def estimate_region_stats(
    polygon,
    variant=1,
    working_width=2.0,
    robot_width=None,
    speed_mps=None,
):
    """估算区域作业统计

    speed_mps: 作业巡航速度 m/s。**调用方应传 robot_state.work_speed**；传 None/非正值
    时退回 _DEFAULT_SPEED_MPS。它只影响 estimated_duration_min —— 段数/面积与速度无关。

    返回: { segment_count, total_segments, total_area_m2, estimated_duration_min }
    """
    rw = robot_width if robot_width and robot_width > 0 else working_width
    ww = working_width if working_width and working_width > 0 else 2.0
    spd = float(speed_mps) if speed_mps and speed_mps > 0 else _DEFAULT_SPEED_MPS
    area = _polygon_area(polygon)
    if ww <= 0 or rw <= 0 or area <= 0:
        return {
            "segment_count": 0,
            "total_segments": 0,
            "total_area_m2": round(area, 3),
            "estimated_duration_min": 0.0,
            "overlap_ratio": 0.0,
        }

    # 简化估算：段数 = 区域总宽度 / 作业宽度 的近似
    # 取 sqrt(area) 作为特征尺度
    side = math.sqrt(area)
    segments = max(1, int(round(side / ww)))
    _, _, cov = _variant_decoded(variant)
    # 螺旋类（8~15）连续绕行，转弯段更少，段数约少 15%
    if cov in (1, 2):
        segments = max(1, int(segments * 0.85))
    # 错位交错（16~23）行间 50% 重叠，行数翻倍
    elif cov == 3:
        segments = max(1, segments * 2)

    overlap = max(0.0, min(0.5, (rw - ww) / max(0.001, rw)))
    effective_ww = ww * (1.0 - overlap * 0.5)
    if cov == 3:
        effective_ww *= 0.5  # 错位交错实际有效扫幅减半（相邻行 50% 重叠）
    if effective_ww <= 0:
        effective_ww = ww

    # 作业总里程 ≈ area / effective_ww
    travel_m = area / effective_ww if effective_ww > 0 else 0.0
    dur = travel_m / spd / 60.0  # 分钟

    return {
        "segment_count": segments,
        "total_segments": segments,
        "total_area_m2": round(area, 3),
        "estimated_duration_min": round(dur, 1),
        "overlap_ratio": round(overlap, 3),
        "effective_width_m": round(effective_ww, 3),
    }
