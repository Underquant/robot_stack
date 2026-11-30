#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright 2025 <Ming2zun:https://github.com/Ming2zun/Pure-tracking-slam-automatic-navigation-system>
#                <喵了个水蓝蓝:https://www.bilibili.com/video/BV1kzEwzuEFw?spm_id_from=333.788.videopod.sections&vd_source=134c12873ff478ea447a06d652426f8f>
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# 移植自车机 hl_ws/src/boustrophedon_navigation/boustrophedon_navigation/path_planner.py
# (2026-09-06, 与 robot_actions.segment_planner 配套使用; 纯几何牛耕, 无避障)
#
# 本文件由 path_planner.py 拆出（2026-09-13）：增量绕障 trimmer 与自由路径规划。
import heapq
import math
import time

from .plan_grid import (_astar_expand_budget, _cell_blocked, _collapse_collinear, _free_component_labels, _grid_detour, _padded_blocked, _SearchScratch)
from .plan_geometry import (px_center_world, world_to_px)


_DETOUR_DEEP_EXPAND = 600_000

_DETOUR_WEIGHT = 2.0

# 斜移/直角绕行的最大横移量(米)。横移超过这个距离已经不像"绕开" —— A* 贴边折线
# 虽然形状不规整, 但至少不会让车横着跑出去几米, 所以超限就交回 A*。
# 必须明显大于规划掩码的膨胀半径(map_store.plan_mask: 2.0m @ 2.5m 工作宽), 否则
# 骑在行线上的障碍永远凑不出通道, 只能退 A* 的一串 12°~18° 微折点 —— 现场表现就是
# 一个绕障炸出十几个段编号。3.0m 可覆盖膨胀半径 + 约 1m 的障碍, 更大的障碍仍交 A*。
_RECT_MAX_SHIFT_M = 3.0

# 绕行碎段合并(2026-10-17): 逐边贪心绕行在窄通道/凹角附近会留下成串几厘米的折点,
# 每个折点都会被 _build_segments 拆成独立段 —— App 上一坨段号, 执行端一顿"到点→
# 原地转→再走"。定稿前多留几个点做前瞻(见 _flush), 把"偏离原折线不超过 tol、且走
# 直线不穿障"的中间点删掉。
#   * 只删**浅折角/微台阶**, 90° 绕行拐角保留 —— 那种直线过去会被 _line_is_clear
#     拦住(掩码已含车宽/工作宽安全半径), 想删也删不掉;
#   * 容差 0.10m ≈ 2 格: 远小于磨盘半径, 覆盖无损失;
#   * 0 = 关闭, 退回只折叠严格共线的旧行为(现场可 ros2 param set 调)。
_MERGE_TOL_M = 0.10
# 定稿前保留的待定点数: 删一个点需要它的左右邻点, 所以必须比折叠流的 1 个点看得更远。
# 3 已经能覆盖"微台阶 3 点一串"和"0.5m 间隔的小折点", 再大只会增加下发的滞后。
_MERGE_LOOKAHEAD = 3


def _raster(a, b, step, origin, res, height):
    """世界线段 a→b 按 step 密化, yield 沿途像素格 (col, row)"""
    n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
    for i in range(n + 1):
        t = i / n
        yield world_to_px(a[0] + (b[0] - a[0]) * t,
                          a[1] + (b[1] - a[1]) * t, origin, res, height)


def _seg_crosses(a, b, c, d, eps=1e-9):
    """线段 ab 与 cd 是否"真交叉"(交点在两段内部)。

    端点相接、共线重叠都不算 —— 绕行从 tip 出发、斜移绕行从 P'(落在上一段上)出发,
    都是与已有线"接上"而不是"穿过", 不能混为一谈。
    """
    d1 = (d[0] - c[0]) * (a[1] - c[1]) - (d[1] - c[1]) * (a[0] - c[0])
    d2 = (d[0] - c[0]) * (b[1] - c[1]) - (d[1] - c[1]) * (b[0] - c[0])
    d3 = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d4 = (b[0] - a[0]) * (d[1] - a[1]) - (b[1] - a[1]) * (d[0] - a[0])
    return ((d1 > eps and d2 < -eps) or (d1 < -eps and d2 > eps)) and \
           ((d3 > eps and d4 < -eps) or (d3 < -eps and d4 > eps))


def path_crossing_pairs(path_world):
    """返回路径中所有不相邻线段的真实交叉点对 (i, j)。

    先按包围盒做扫描线预筛, 再对可能相交的线段做精确判定。弓字形路径的行
    沿扫描方向互不重叠, 数千段的检查可从两两比较降到近似线性; 密集交叉的
    退化输入仍只多一次包围盒检查, 不会改变返回结果或顺序。
    """
    pts = path_world
    n_segments = len(pts) - 1
    if n_segments < 64:
        return [(i, j)
                for i in range(n_segments)
                for j in range(i + 2, n_segments)
                if _seg_crosses(pts[i], pts[i + 1], pts[j], pts[j + 1])]

    # (min_x, max_x, min_y, max_y)。包围盒相交是精确相交的必要条件。
    boxes = [(min(a[0], b[0]), max(a[0], b[0]),
              min(a[1], b[1]), max(a[1], b[1]))
             for a, b in zip(pts, pts[1:])]

    def overlap_work(axis):
        """估计沿某轴扫描时需要检查的包围盒对数。"""
        lo_idx = axis * 2
        hi_idx = lo_idx + 1
        active_hi = []
        work = 0
        for lo, segment_idx in sorted((boxes[i][lo_idx], i)
                                      for i in range(n_segments)):
            while active_hi and active_hi[0] < lo:
                heapq.heappop(active_hi)
            work += len(active_hi)
            heapq.heappush(active_hi, boxes[segment_idx][hi_idx])
        return work

    # 弓字形通常一个轴的潜在重叠远少于另一个轴; 选择代价较小者。
    axis = 1 if overlap_work(1) < overlap_work(0) else 0
    lo_idx = axis * 2
    hi_idx = lo_idx + 1
    events = sorted((boxes[i][lo_idx], boxes[i][hi_idx], i)
                    for i in range(n_segments))
    active = []
    pairs = []
    for lo, _, i in events:
        active = [j for j in active if boxes[j][hi_idx] >= lo]
        a, b = pts[i], pts[i + 1]
        for j in active:
            if abs(i - j) > 1 and _seg_crosses(
                    a, b, pts[j], pts[j + 1]):
                pairs.append((min(i, j), max(i, j)))
        active.append(i)
    pairs.sort()
    return pairs


def repair_self_crossings(path_world, obstacle_mask, origin, resolution,
                          max_rounds=200, search_span=8,
                          crossing_penalty_m=20.0,
                          axis_tol_m=None, axis_min_len_m=3.0):
    """用 2-opt 调整覆盖段顺序，消除路径自交叉。

    只反转路径中的连续子序列，不删除覆盖点；因此柱子两侧、行首行尾的作业段
    不会丢。新形成的两段连接线必须通过膨胀障碍掩码检查。无法在限制内清零时
    原样返回，由调用方拒绝下发。
    """
    path = [[float(p[0]), float(p[1])] for p in path_world]
    if len(path) < 4 or obstacle_mask is None:
        return path

    def _length(points):
        return sum(math.hypot(points[i + 1][0] - points[i][0],
                              points[i + 1][1] - points[i][1])
                   for i in range(len(points) - 1))

    axis = None
    if axis_tol_m is not None:
        a, b = max(zip(path, path[1:]),
                   key=lambda s: math.hypot(s[1][0] - s[0][0],
                                            s[1][1] - s[0][1]))
        alen = math.hypot(b[0] - a[0], b[1] - a[1])
        if alen > 1e-9:
            axis = ((b[0] - a[0]) / alen, (b[1] - a[1]) / alen)

    for _ in range(max_rounds):
        crossings = path_crossing_pairs(path)
        if not crossings:
            break
        i, j = crossings[0]
        best = None
        best_score = _length(path) + crossing_penalty_m * len(crossings)
        lo = max(0, i - search_span)
        hi = min(len(path) - 2, j + search_span)
        for a in range(lo, hi + 1):
            for b in range(a + 2, min(len(path), hi + 2)):
                cand = path[:a + 1] + list(reversed(path[a + 1:b + 1])) + path[b + 1:]
                # 反转后只新增/改变两条边界连接线，内部覆盖段原样保留。
                if not _line_is_clear(
                        cand[a], cand[a + 1], obstacle_mask, origin, resolution):
                    continue
                if b + 1 < len(cand) and not _line_is_clear(
                        cand[b], cand[b + 1], obstacle_mask, origin, resolution):
                    continue
                n_cross = len(path_crossing_pairs(cand))
                score = _length(cand) + crossing_penalty_m * n_cross
                if score < best_score - 1e-9:
                    best_score = score
                    best = cand
        if best is None:
            break
        path = best

    # 删除很小的局部闭环：进入点和退出点几乎重合、绕行不超过约 3 m。
    # 这些通常是 A* 为避开自身路径形成的多余回折，不是覆盖行。
    for _ in range(max(1, len(path))):
        best = None
        for i in range(len(path) - 2):
            for j in range(i + 2, min(len(path), i + 10)):
                gap = math.hypot(path[i][0] - path[j][0],
                                 path[i][1] - path[j][1])
                if gap > 0.5:
                    continue
                loop_len = _length(path[i:j + 1])
                if not (0.8 <= loop_len <= 3.2):
                    continue
                if not _line_is_clear(path[i], path[j], obstacle_mask,
                                      origin, resolution):
                    continue
                cand = path[:i + 1] + path[j:]
                if path_crossing_pairs(cand):
                    continue
                gain = loop_len - gap
                if best is None or gain > best[0]:
                    best = (gain, cand)
        if best is None:
            break
        path = best[1]

    # 长连接必须沿行/列方向。对 2-opt 产生的轻微斜连，在端点旁插入一个
    # L 形拐点；只有两条新边均无障且不新增交叉时才接受。
    if axis is not None:
        for _ in range(max(1, len(path))):
            changed = False
            for i, (a, b) in enumerate(zip(path, path[1:])):
                dx, dy = b[0] - a[0], b[1] - a[1]
                if math.hypot(dx, dy) < float(axis_min_len_m):
                    continue
                along = dx * axis[0] + dy * axis[1]
                across = dx * -axis[1] + dy * axis[0]
                if min(abs(along), abs(across)) <= float(axis_tol_m):
                    continue
                corners = (
                    [a[0] + axis[0] * along, a[1] + axis[1] * along],
                    [a[0] - axis[1] * across, a[1] + axis[0] * across],
                )
                choices = []
                for corner in corners:
                    if math.hypot(corner[0] - a[0], corner[1] - a[1]) < 0.01:
                        continue
                    if not _line_is_clear(a, corner, obstacle_mask, origin, resolution):
                        continue
                    if not _line_is_clear(corner, b, obstacle_mask, origin, resolution):
                        continue
                    cand = path[:i + 1] + [corner] + path[i + 1:]
                    if path_crossing_pairs(cand):
                        continue
                    extra = (math.hypot(corner[0] - a[0], corner[1] - a[1])
                             + math.hypot(b[0] - corner[0], b[1] - corner[1]))
                    choices.append((extra, cand))
                if choices:
                    _, path = min(choices, key=lambda q: q[0])
                    changed = True
                    break
            if not changed:
                break
    return path


def _hits_own(a, b, own_segs):
    """线段 a→b 是否真穿过已下发折线里的某一段"""
    if not own_segs:
        return False
    for (c, d) in own_segs:
        if _seg_crosses(a, b, c, d):
            return True
    return False


def _seg_in_box(a, b, box):
    """线段 ab 的包围盒是否与 box(lo_x, hi_x, lo_y, hi_y) 相交"""
    lo_x, hi_x, lo_y, hi_y = box
    return not (max(a[0], b[0]) < lo_x or min(a[0], b[0]) > hi_x
                or max(a[1], b[1]) < lo_y or min(a[1], b[1]) > hi_y)


class DetourTrimmer:
    """可增量推进的避障裁剪器 —— 覆盖路径绕障的流式内核。

    为什么要有它: 整条覆盖路径的绕行一次算完, 全图模式下要二十几秒, 这段时间机器人
    只能干等 —— 但绕行对每一段是**局部**的(段与段之间没有依赖, 连通分量标记也只在
    构造时算一次), 没理由算完整条才动。调用方可以只把 advance() 推到"够机器人走
    一阵"就下发第一条段, 剩下的在机器人行进期间继续补齐。

    advance(deadline) 一次只吃一小段时间片, 让后台线程不会长时间占着 GIL 把 ROS
    回调饿死。finalized_from() 给出的点是**单调增长**的: 碎段合并要看后面几个点才能
    判定(见 _flush), 所以只有末尾 _MERGE_LOOKAHEAD 个点是暂定的, 已定稿的点不会再被
    删掉 —— 调用方据此增量拆段是安全的, 已下发的段索引不会在机器人走到一半时被追溯改写。

    语义(整程一次算完时 advance_all + result):
    连通优先、同分量内不论绕多远都接上、真不可达的孤岛段丢弃、地图外视为障碍、
    绝不放出穿障原路径。

    增量发布方的推荐用法:
        t = DetourTrimmer(geom, mask, origin, res, min_run_m=...)
        t.advance(time.monotonic() + 3.0)              # 首个窗口(同步)
        publish(t.finalized_from(0))                   # 够机器人起步就下发
        taken = t.finalized_count()
        while not t.advance(time.monotonic() + 0.2):   # 后台继续
            publish(t.finalized_from(taken)); taken = t.finalized_count()
        publish(t.finalized_from(taken) + t.final_tail())
        if t.dropped_everything(): fail()
    """

    def __init__(self, path_world, obstacle_mask, origin, resolution,
                 sample_step=None, min_run_m=0.0, connect_mask=None,
                 merge_tol_m=_MERGE_TOL_M, chord_mask=None):
        self.path_world = path_world
        self.origin = origin
        self.res = float(resolution)
        self.sample_step = (max(self.res * 0.5, 0.01) if sample_step is None
                            else float(sample_step))
        # 绕行碎段合并容差(米), 见 _flush / _merge_one。0 = 关闭(退回只折叠严格共线)
        self.merge_tol_m = max(0.0, float(merge_tol_m))
        # 浅折点合并专用的掩码(默认与障碍掩码同一份)。调用方可以传一份
        # "障碍未按安全半径膨胀、但选区边界仍严格"的版本: 合并允许弦线压进膨胀带
        # merge_tol_m, 磨盘/车体离真障碍仍有余量(见 segment_planner._region_chord_mask)。
        self._chord_mask = obstacle_mask if chord_mask is None else chord_mask
        # 自由段两端向内缩的留边(米), 见 _shrink_run: 区域边界是按"格中心落在多边形
        # 内"光栅化的, 段端点最多能探出真实边界约 0.7 格, 缩掉 1.5 格才能保证
        # 相邻两行行末的连线全程落在区域内(否则只能退回 A* 阶梯)。
        self._run_margin = 1.5 * self.res
        self.min_run_m = float(min_run_m)
        self._obstacle_mask = obstacle_mask
        # 跨段连接判据专用的掩码(默认为空 = 与 _obstacle_mask 同一份)。框选区域时,
        # 多边形按"格中心在内"光栅化, 边界处有 1 格量化误差: 相邻两行行末的连线常只
        # 擦过一个"区域外"格 → 被判穿障 → 退回最小(1 格 = 5cm)直角绕行, 而绕行的
        # 平行段恰好横跨下一整行 → 路径自相交(2026-09-13 112 现场两块选区各 1 处)。
        # 调用方可以传一份"选区外最外一圈算可通行"的软掩码, 只放宽连接判据:
        # 自由段切分(_sample_edge)与连通分量(_labels)、A* 回退(_grid_detour)仍用硬掩码。
        self._conn_mask = obstacle_mask if connect_mask is None else connect_mask
        self._height = 0 if obstacle_mask is None else int(obstacle_mask.shape[0])
        # 已定稿路径的"禁行副本"(见 _paint_own): 惰性建, 无障碍或全程直连时一次都不建
        self._own_conn = None    # _conn_mask 的可写副本, 额外含已定稿路径格
        self._own_tbl = None     # _blocked_tbl 的可写副本, 额外含已定稿路径格
        self._paint_upto = 0     # _acc 中已画进上面两份副本的段数
        self._tail_painted = None  # 尾段(_acc 末点→tip)已画到的 tip 位置
        self._edge_runs_cache = {}  # 原边 → 实际会下发的段(见 _edge_runs), 判定绕行交叉用

        # 统计口径与旧实现一致(report 字段名是跨模块契约)
        self.blocked_samples = 0     # 落在障碍格(含地图外)上的采样点数
        self.detours_ok = 0          # 跨障碍连接成功次数(A* 绕行或直线直连)
        self.detours_slant = 0       # 其中走斜移(梯形)绕行的次数: 斜移/平行/斜移
        self.detours_rect = 0        # 其中走直角(矩形)绕行的次数: 横移/平行/横移
        self.detours_deep = 0        # 其中靠深度重试(常规预算超限)才成功的次数
        self.dropped_runs = 0        # 真不可达(孤岛)被丢弃的自由段数
        self.dropped_points = 0      # 被丢弃段的点数(粗估作业损失)
        self.skipped_short = 0       # 因短于 min_run_m 被跳过的碎片段数
        self.crossed_own = 0         # 避让自身路径会堵死通道、只能允许交叉的绕行次数

        # 无障碍 / 路径过短: 原样返回, 不必进入流式流程
        self._passthrough = (obstacle_mask is None or not obstacle_mask.any()
                             or len(path_world) < 2)
        if self._passthrough:
            self._labels = None
            self._blocked_tbl = None
            self._stride = 0
            self._scratch = None
        else:
            self._labels = _free_component_labels(obstacle_mask)  # None = 无 cv2
            # 扁平障碍查表(带外框)整图只建一次, 上千次绕行共用 —— 单次重建要拷 2.5MB
            self._blocked_tbl, self._stride = _padded_blocked(obstacle_mask)
            # A* 的搜索暂存区(g/前驱/代次戳, 见 plan_grid._SearchScratch)同样整图只建
            # 一次共用: 每次搜索都重建字典的话, 哈希查找占了 _grid_detour 自身耗时的
            # 近一半(见该类说明里的画像数据)
            self._scratch = _SearchScratch(len(self._blocked_tbl))

        self._out = []            # 绕行/直线产生的原始输出(未折叠)
        self._acc = []            # 已定稿的折叠结果(单调增长, 见类说明)
        self._pending = []        # 待定点: 末点始终留着(可被 _rewind_tip 改), 其余够数就定稿
        self.merged_points = 0    # 被"碎段合并"删掉的折点数(统计口径, 见 report)
        self._tip = None          # 已输出末尾点 [x, y]
        self._edges = [] if self._passthrough else list(zip(path_world, path_world[1:]))
        self._edge_i = 0
        self._sub_runs = None     # 当前原边切出的自由段(可跨 advance() 续算)
        self._run_j = 0
        self._cur_run = None      # 正在处理的自由段采样点(斜移绕行要拿它的方向定 Q')
        self._done = bool(self._passthrough)
        self._finalized = False
        self._acc_at_finish = 0
        if self._passthrough:
            # 无障碍时结果就是输入几何本身; 仍要把它作为"已定稿点"流出去, 否则增量
            # 发布方(segment_planner)会拿到空路径, 框选一块没有障碍的区域直接判失败
            self._acc = [[float(p[0]), float(p[1])] for p in path_world]
            self._out = list(self._acc)
            self._finalized = True
            self._acc_at_finish = len(self._acc)

    # ---- 折叠流: 等价 _collapse_collinear, 但只对"已能判定"的点定稿 ----
    def _push_raw(self, p):
        self._out.append(p)
        self._pending.append(p)
        self._flush()

    def _flush(self, final=False):
        """把待定点合并/定稿: 先试删浅折点, 删不动就把最老的点交给 _acc。

        与旧实现的差别只在"看多远": 旧实现只压**严格共线**的点, 而且只多看一个点;
        绕行的微台阶(tip/target 是精确几何点, A* 折点是格心, 彼此差半格~2 格)并不
        共线, 于是一个凹角就能留下 5~6 个独立段。这里留 _MERGE_LOOKAHEAD 个点做前瞻,
        按"偏离原折线 ≤ merge_tol_m + 直线不穿障"来删(见 _merge_one)。

        final=False 时最后一个待定点永远不定稿: _rewind_tip 需要能改它。
        """
        keep = 0 if final else _MERGE_LOOKAHEAD
        while len(self._pending) > keep:
            if self._merge_one():
                continue
            self._acc.append(self._pending.pop(0))

    def _merge_one(self):
        """删掉待定窗口里一个可合并的浅折点, 删成功返回 True。

        候选 = 待定点里除末点外的所有点(末点还要留给 _rewind_tip)。
        判据三条, 缺一不可:
          1. 该点到"跳过它后的直线"的垂直距离 ≤ merge_tol_m(浅折角/微台阶);
          2. 这条直线全程不穿硬掩码(障碍 + 区域外 + 选区内缩带), 与直线直连同口径;
          3. 不会在别处新造一个 >150° 的掉头(见 _merge_sharpens)。
        """
        if self.merge_tol_m <= 0.0 or not self._pending:
            return False
        ctx = self._acc[-2:] + self._pending    # 上下文: 已定稿末两点 + 待定点
        lo = len(ctx) - len(self._pending)      # 待定点在 ctx 里的起点
        for i in range(len(self._pending) - 1):
            k = lo + i
            if k < 1:
                continue                        # 没有左邻点(路径首点) → 不能删
            prev = ctx[k - 1]
            p = ctx[k]
            nxt = ctx[k + 1]
            if _point_seg_dist(p, prev, nxt) > self.merge_tol_m:
                continue
            if _merge_sharpens(ctx, k):
                continue
            # 用 _chord_mask(默认=硬掩码)而不是 _obstacle_mask: 调用方给的软掩码只
            # 去掉障碍的安全半径、仍保留选区边界。斜移/梯形绕行的微折点常贴着膨胀带,
            # 用硬掩码校验弦线会把浅折点全留下(App 上一个绕行被拆成十几段, 段号 25~36)。
            if not _line_is_clear((prev[0], prev[1]), (nxt[0], nxt[1]),
                                  self._chord_mask, self.origin, self.res):
                continue
            del self._pending[i]
            self.merged_points += 1
            return True
        return False

    def _finish_collapse(self):
        """把待定窗口里的点全部合并/定稿(可重复调用)"""
        if self._finalized:
            return
        self._acc_at_finish = len(self._acc)
        self._flush(final=True)           # 合并完还没删掉的, 全部定稿
        self._finalized = True

    # ---- 增量状态读取 ----
    def finalized_count(self):
        """已定稿(不会再变)的点数, 与 finalized_from() 配对使用"""
        return len(self._acc)

    def finalized_from(self, since):
        """取 [since, finalized_count()) 的新点。返回的列表只读, 不要改动里面的点"""
        return list(self._acc[since:])

    @property
    def done(self):
        """是否已全部算完(此时才可调 final_tail / dropped_everything)"""
        return self._done

    def final_tail(self):
        """算完后仍未交付的收尾点(0~_MERGE_LOOKAHEAD 个), 供增量发布方补最后一段。

        折叠/合并要等后面的点才能判定, 所以末尾 _MERGE_LOOKAHEAD 个点始终处于"暂定";
        算完后它们也都定稿了, 由这里交付 —— 少了它们, 全共线的路径(单行区域/狭长分区)
        在增量侧只会拿到开头的点而被误判为"路径为空"。交付后本方法再调返回空(收尾点
        只发一次)。
        """
        if not self._done:
            return []
        self._finish_collapse()
        if self._passthrough or len(self._out) < 2:
            return []
        tail = [[float(p[0]), float(p[1])] for p in self._acc[self._acc_at_finish:]]
        self._acc_at_finish = len(self._acc)     # 已交付 → 再调返回空
        return tail

    def dropped_everything(self):
        """整条路径都判不可达(结果为空) → 调用方必须拒绝下发"""
        if not self._done:
            return False
        return (not self._passthrough and self.blocked_samples > 0
                and len(self._out) < 2)

    def report(self):
        """裁剪统计(字段名与旧实现一致)"""
        if self._passthrough:
            return {}
        self._finish_collapse()
        d = dict(blocked_samples=self.blocked_samples,
                 detours_ok=self.detours_ok,
                 detours_slant=self.detours_slant,
                 detours_rect=self.detours_rect,
                 detours_deep=self.detours_deep,
                 dropped_runs=self.dropped_runs,
                 dropped_points=self.dropped_points,
                 skipped_short=self.skipped_short,
                 crossed_own=self.crossed_own,
                 points_raw=len(self._out),
                 points_merged=self.merged_points)
        if self.blocked_samples > 0:
            d["points_after_collapse"] = len(self._acc)
        return d

    # ---- 一次性调用方用的入口 ----
    def advance_all(self):
        """不限时间算完全程"""
        self.advance(float('inf'))
        return self._done

    def result(self):
        """最终路径; 与旧的整程一次性算完口径逐位一致"""
        self.advance_all()
        self._finish_collapse()
        if self._passthrough or self.blocked_samples == 0:
            return self.path_world            # 全程无障碍 → 与原版逐位一致
        if len(self._out) < 2:
            return []                         # 几乎全被覆盖, 无法生成 → 交调用方报错
        return [[float(p[0]), float(p[1])] for p in self._acc]

    # ---- 逐条原边推进 ----
    def advance(self, deadline):
        """推进到 deadline(time.monotonic() 秒)或算完为止; 返回是否已算完

        时间片只切在"自由段"之间: 一个自由段最多含一次 A* 绕行(最坏几百毫秒), 所以
        单次 advance 的超时不会超过"一条原边的采样 + 一次绕行"。
        """
        if self._done:
            return True
        while self._edge_i < len(self._edges):
            if self._sub_runs is None:
                self._sub_runs = self._sample_edge(self._edges[self._edge_i])
                self._run_j = 0
            runs = self._sub_runs
            while self._run_j < len(runs):
                if time.monotonic() >= deadline:
                    return False
                self._consume_run(runs[self._run_j])
                self._run_j += 1
            self._sub_runs = None
            self._edge_i += 1
            if time.monotonic() >= deadline:
                return False
        self._done = True
        return True

    def _sample_edge(self, edge):
        """一条原边按 sample_step 密化, 并切成"自由段"(落在障碍格上的采样点断开)"""
        (ax, ay), (bx, by) = edge
        x0, y0 = float(ax), float(ay)
        x1, y1 = float(bx), float(by)
        d = math.hypot(x1 - x0, y1 - y0)
        if d < 1e-6:
            return []
        n = max(1, int(math.ceil(d / self.sample_step)))
        # 边内分类采样(含两端点; 每段独立 → 顶点天然成为断点, 不跨边切角)
        runs = []
        cur = []
        for j in range(n + 1):
            t = j / n
            sx = x0 + (x1 - x0) * t
            sy = y0 + (y1 - y0) * t
            col, row = world_to_px(sx, sy, self.origin, self.res, self._height)
            if _cell_blocked(col, row, self._obstacle_mask):
                self.blocked_samples += 1
                if len(cur) >= 2:
                    runs.append(cur)
                cur = []
            else:
                cur.append((sx, sy))
        if len(cur) >= 2:
            runs.append(cur)
        return runs

    def _shrink_run(self, run):
        """自由段两端各向内缩 self._run_margin, 返回缩后的段。

        为什么要缩: 区域边界是"格中心落在多边形内"的光栅化结果(见
        segment_planner._polygon_mask), 斜边界的相邻两行行末各自向外多出不到一格,
        两行末点之间的连线就落在量化区域之外(距真实边界只有一两厘米) —— 严格的
        直线判据把它当穿障, 于是只能退回网格 A* 绕行, 行末凭空长出一串
        5cm 直角台阶(执行端又把它拆成好几段"到点→原地转 90°")。
        从两端各缩 1.5 格(5cm 图上 ≈7.5cm, 远小于磨盘 0.77m, 作业覆盖无损失)后,
        行末连线全程落在区域内, 直接走直线, 台阶消失。

        缩不动(段太短)就原样返回 —— 宁可不缩也不能把段丢掉。
        """
        m = self._run_margin
        k = int(round(m / self.sample_step)) if self.sample_step > 0 else 0
        if k <= 0 or len(run) < 2 * k + 2:
            return run
        return run[k:len(run) - k]

    def _consume_run(self, run):
        """一个自由段: 与已输出末尾断开就绕行接上, 真不可达则丢弃本段"""
        # 碎片段(短于 min_run_m)直接跳过: 见 DetourTrimmer 的 min_run_m 说明
        # —— 这类 1~2 格宽的边界碎片多是封闭小岛, 纳入路径会把 tip 困住, 连累其后
        #    整片区域被判不可达
        if self.min_run_m > 0.0 and (len(run) - 1) * self.sample_step < self.min_run_m:
            self.skipped_short += 1
            return
        run = self._shrink_run(run)
        self._cur_run = run
        if self._tip is None:
            self._tip = [run[0][0], run[0][1]]
            self._push_raw(list(self._tip))
        elif not (abs(self._tip[0] - run[0][0]) < 1e-9
                  and abs(self._tip[1] - run[0][1]) < 1e-9):
            # 与当前末尾点断开(跨了障碍) → 贴边 A* 绕行接上; 不可达(孤岛)则丢弃本段,
            # tip 保持不动继续尝试后面的段 —— 后面与 tip 同分量的段仍会被接回来
            if not self._detour_to(run[0][0], run[0][1]):
                self.dropped_runs += 1
                self.dropped_points += len(run)
                return
        # 自由段内无障碍, 直线行驶到段尾
        lx, ly = float(run[-1][0]), float(run[-1][1])
        if not (abs(self._tip[0] - lx) < 1e-9 and abs(self._tip[1] - ly) < 1e-9):
            self._tip = [lx, ly]
            self._push_raw([lx, ly])

    def _same_component(self, ax, ay, bx, by):
        """两点是否在同一空闲连通分量 (拿不到分量标记时一律返回 True)"""
        if self._labels is None:
            return True
        h, w = self._labels.shape
        ac, ar = world_to_px(ax, ay, self.origin, self.res, self._height)
        bc, br = world_to_px(bx, by, self.origin, self.res, self._height)
        if not (0 <= ac < w and 0 <= ar < h and 0 <= bc < w and 0 <= br < h):
            return False
        la = int(self._labels[ar, ac])
        return la != 0 and la == int(self._labels[br, bc])

    def _rewind_tip(self, x, y):
        """把"已输出末尾点"改写成 (x, y) —— 斜移绕行要把起点从 tip 前移出去。

        安全性: 折叠流里最后推入的点永远留在待定窗口里(见 _flush: final=False 时至少
        留 _MERGE_LOOKAHEAD 个点), 要等到后面的点进来才会被合并/定稿进 _acc; 而只有
        _acc 会被 segment_planner 增量取走(finalized_from)。所以此刻改末尾待定点动不到
        任何已经发出去的点, 也不会改变 finalized_count()。末尾待定点与 _out[-1] 是同一个
        list 对象(改值即同步), _tip 是另建的 list, 单独更新。
        """
        if not self._pending or self._tip is None:
            return False
        last = self._pending[-1]
        if (abs(last[0] - self._tip[0]) > 1e-9
                or abs(last[1] - self._tip[1]) > 1e-9):
            return False      # 末尾点已不在待定窗口里(理论上不该发生) → 交调用方退化
        last[0] = float(x)
        last[1] = float(y)
        self._tip = [float(x), float(y)]
        return True

    def _tail_chain(self):
        """尚未定稿的尾链: 已定稿末点 + 待定点(末点就是 tip)。

        碎段合并后 _acc 不再紧跟 tip, "已定稿末点 → tip"这一条直线也不再等于真实尾段;
        自身禁行(_paint_own)与交叉判据(_own_segs)都要按这条折线看。
        """
        if self._acc:
            return [self._acc[-1]] + self._pending
        return list(self._pending)

    def _prev_point(self):
        """tip 之前那个已经推入的点(来向)。

        不能用 _acc[-1]: 碎段合并留了几个点待定, _acc 可能比真实来向落后好几步,
        斜移/直角绕行的"来向"判据(见 _try_slant_to / _rect_detour 的 prev)会因此判错。
        """
        return self._out[-2] if len(self._out) >= 2 else None

    def _paint_own(self):
        """把已定稿路径画进"障碍 ∪ 自身"副本, 返回连接判据用的掩码(_own_conn)。

        为什么需要: trimmer 是逐边贪心, 决定怎么绕时只看得到 tip 附近, 完全不知道
        自己已经走过的线在哪。相邻两行被同一个障碍切开时, 两条绕行线都会"贴着障碍
        边缘"过 —— 选中的是同一条走廊, 于是先走的那条(比如上一行往障碍下方兜一圈)
        会被后走的那条(下一行的绕行)从中穿过, 现场就是行末的 X 形交叉
        (2026-09-19 90 车机, 复现: _archive/_site_diag/_repro_cross.py,
         典型几何 = 障碍竖带 x[6,7] y[13.0,17.7] 连续切开 3 行)。

        把已经定稿的那部分路径也算成不可通行, 后来的绕行就只能往外侧让, 天然不会
        穿过已走过的线 —— 走廊一层层往外排, 形状是嵌套的而不是交叉的。

        两份副本的差别只在"尾段"(_acc 末点 → 当前 tip, 还没定稿的那一段):
          * _own_tbl(给 A* 用) 连尾段一起画 —— A* 从 tip 起步后不许再沿刚走过的那行
            往回走, 否则绕行会斜着从那一行上穿过去(实测 trial90 那种"斜向过渡"的
            直角绕行就是这样穿的)。tip 自己那一格由调用方在搜索前开一个口子。
          * _own_conn(给斜移/直角候选用) 不画尾段 —— 斜移绕行的 P' 回退就落在这段
            上(见 _rewind_tip), 画上它所有斜移候选都会被否掉。尾段对候选的约束改由
            几何判据负责(_own_segs + _seg_crosses), 精度更高。

        增量画: 两处都各自记住画到哪, 重复调用不会重复画。

        这里**不画**"还没走到的那些行": 那些行由 _own_segs 的几何判据约束, 以及 A*
        返工时的按需精确画法(见 _astar_clear)负责 —— 一次把它们整片画上会把自由
        空间切断(框选区域本来就有边界, 三行被同一条竖障碍切开时, 绕行无论走哪个
        方向都要"从某一行上过去", 全画上就只剩退路 A*, 实测随机用例 3/400 → 13/400)。
        """
        if self._own_conn is None:
            self._own_conn = self._conn_mask.copy()
            self._own_tbl = bytearray(self._blocked_tbl)
        acc = self._acc
        res = self.res
        h = self._height
        w = self._stride - 2
        stride = self._stride
        step = max(res * 0.5, 0.01)
        while self._paint_upto < len(acc) - 1:
            p = acc[self._paint_upto]
            q = acc[self._paint_upto + 1]
            self._paint_upto += 1
            for col, row in _raster(p, q, step, self.origin, res, h):
                if 0 <= col < w:
                    self._own_conn[row, col] = True
                    self._own_tbl[(row + 1) * stride + col + 1] = 1
        # 尾段: 只进 A* 那份。待定窗口里的点虽然还没定稿, 但它们马上就会被走, A* 同样
        # 不许从上面穿过去 —— 所以按整条尾链画, 而不是 _acc 末点到 tip 的一条直线。
        tip = self._tip
        chain = self._tail_chain()
        if tip is not None and len(chain) >= 2:
            done = self._tail_painted
            if done is None or done[0] != tip[0] or done[1] != tip[1]:
                self._tail_painted = [tip[0], tip[1]]
                for i in range(len(chain) - 1):
                    for col, row in _raster(chain[i], chain[i + 1], step,
                                            self.origin, res, h):
                        if 0 <= col < w:
                            self._own_tbl[(row + 1) * stride + col + 1] = 1
        return self._own_conn

    def _near_box(self, tx, ty):
        """[tip, target] 外扩一个"绕行位移上限"的邻域框 —— 候选与未来行筛选共用"""
        reach = _RECT_MAX_SHIFT_M + self.res
        return (min(self._tip[0], tx) - reach, max(self._tip[0], tx) + reach,
                min(self._tip[1], ty) - reach, max(self._tip[1], ty) + reach)

    def _pending_segs(self, tx, ty, box=None):
        """"还没走过"的原边对应的、**实际会下发的那种段**(自由段按 _shrink_run 缩过端点)。

        这些线迟早会出现在输出里, 绕行穿过它们就是路径自相交, 所以它们要参与判据
        (见 _own_segs / _own_segs_near)。

        为什么不能用原边本身: 原边不等于下发的段。每条原边先被障碍切成若干自由段, 每段
        两端再各缩 _run_margin(见 _shrink_run), 所以下发段的端点**不在**原边上 —— 沿障碍
        边缘擦过去的一段, 可能正好落在"原边减去下发段"的那 1.5 格缝里。按原边判就把这种
        擦肩判成真交叉, 逼着绕行改走另一条更差的路(甚至绕出真交叉); 现场表现的"行末 X"
        与 复现: _repro_cross.py trial82 —— 绕行从障碍右侧下来, 恰好在下一行下发段起点
        左边 1 格, 却被当成穿了那一行, 于是改走北侧、真的与上一次绕行交叉。

        box 非空时先按原边包围盒粗筛(自由段必落在原边包围盒内), 只对附近那几条边做切分
        与缩边, 远处边不付这份开销。切分结果逐边缓存(_edge_runs_cache)。
        """
        edges = self._edges
        i0 = self._edge_i
        segs = []
        if 0 <= i0 < len(edges):
            cur = self._cur_run
            if cur is not None and len(cur) >= 2:
                segs.append((tuple(cur[0]), tuple(cur[-1])))
            if self._sub_runs is not None:
                for r in self._sub_runs[self._run_j + 1:]:
                    r = self._shrink_run(r)
                    if len(r) >= 2:
                        segs.append((tuple(r[0]), tuple(r[-1])))
            if not segs:
                # 兜底(_sub_runs 未就绪时): 用原边近似, 与旧实现一致
                a, b = edges[i0]
                ax, ay = float(a[0]), float(a[1])
                bx, by = float(b[0]), float(b[1])
                if (bx - ax) * (float(tx) - ax) + (by - ay) * (float(ty) - ay) >= 0:
                    segs.append(((float(tx), float(ty)), b))
                else:
                    segs.append(((float(tx), float(ty)), a))
        for i in range(i0 + 1, len(edges)):
            if box is not None and not _seg_in_box(edges[i][0], edges[i][1], box):
                continue
            segs.extend(self._edge_runs(i))
        return segs

    def _edge_runs(self, i):
        """第 i 条原边"实际会下发的段"列表, 逐边缓存。

        切分用 _sample_edge, 但**不**累加 blocked_samples —— 那是 advance 推进时的统计,
        边被切几次都只该算一次; 这里只是"预演"它将来会怎么切。
        """
        c = self._edge_runs_cache.get(i)
        if c is None:
            c = []
            keep = self.blocked_samples
            for r in self._sample_edge(self._edges[i]):
                r = self._shrink_run(r)
                if len(r) >= 2:
                    c.append((tuple(r[0]), tuple(r[-1])))
            self.blocked_samples = keep
            self._edge_runs_cache[i] = c
        return c


    def _own_segs(self, tx, ty, box):
        """已下发折线里"离本次绕行够近"的那些段 —— 供候选做几何交叉判据。

        为什么不整条都比: 每个绕行有上百个候选, 每个候选 3 条腿, 跟几千段做叉积
        就是几十万次 —— 而绕行的位移上限是 _RECT_MAX_SHIFT_M, 只可能撞上附近那几段。
        框按 [tip, target] 外扩这个上限取, 覆盖全部候选。

        段集 = 已定稿段 + 尾段(_acc 末点 → tip: 它就是"车刚走过的那一行", 斜向过渡的
        直角绕行正是从它上面穿过去的, 而它不在 _own_conn 里) + _pending_segs。
        """
        if not self._acc or self._tip is None:
            return []
        segs = []
        for (a, b) in zip(self._acc, self._acc[1:]):
            if _seg_in_box(a, b, box):
                segs.append((a, b))
        segs.extend(s for s in zip(self._tail_chain(), self._tail_chain()[1:])
                    if _seg_in_box(*s, box))
        segs.extend(s for s in self._pending_segs(tx, ty, box) if _seg_in_box(*s, box))
        return segs

    def _own_segs_near(self, pts, tx, ty):
        """与候选折线 pts 的包围盒相交的自身段 —— A* 结果的精确复检用。

        与 _own_segs 的差别: 那里按 [tip, target] 外扩的邻域框筛, 是给"位移有上限"的
        斜移/直角候选用的; A* 的贴边折线可能绕得比 tip→target 远得多, 必须按**候选
        自己的包围盒**筛, 否则远处的交点会漏掉。

        A* 的掩码(_own_tbl)里已经画了"已定稿 + 尾段", 复检只是补它的近似误差: 掩码按
        格心判通行(5cm 格), 斜着擦过端点几厘米的交叉会被漏判, 而现场那个 X 正是这么
        漏出来的。
        """
        box = (min(p[0] for p in pts) - self.res, max(p[0] for p in pts) + self.res,
               min(p[1] for p in pts) - self.res, max(p[1] for p in pts) + self.res)
        segs = []
        for (a, b) in zip(self._acc, self._acc[1:]):
            if _seg_in_box(a, b, box):
                segs.append((a, b))
        chain = self._tail_chain()
        segs.extend(s for s in zip(chain, chain[1:]) if _seg_in_box(*s, box))
        segs.extend(s for s in self._pending_segs(tx, ty, box) if _seg_in_box(*s, box))
        return segs

    def _cross_hits(self, pts, segs):
        """候选折线 pts 里与 segs 真交叉的那些段(原样返回 segs 里的元素)"""
        hits = []
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            for seg in segs:
                if _seg_crosses(a, b, seg[0], seg[1]):
                    hits.append(seg)
        return hits

    def _paint_line(self, a, b, tbl=None):
        """把**整条**线段 a→b 画进禁行表, 返回改动的格子索引(供还原)。

        不做包围盒裁剪。用在哪: "本次要接的那条自由段"
        (目标行)整条都不能穿 —— 只画候选包围盒里那一小截, 剩下的部分照样敞开着,
        A* 换个 x 又能扎下来(实测 C 段首例: 返工 4 轮, 交叉点从 x=10.2 一路被赶到
        x=9.18, 每一轮都还是同一条行线被穿)。

        tbl 为 None 时画进 self._own_tbl(严格口径, 调用方负责 _unpaint 还原);
        传入别的表(软口径的一次性副本)就直接画在那上面, 由调用方整份丢弃。
        """
        if tbl is None:
            tbl = self._own_tbl
        step = max(self.res * 0.5, 0.01)
        n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
        painted = []
        h = self._height
        w = self._stride - 2
        stride = self._stride
        for i in range(n + 1):
            t = i / n
            col, row = world_to_px(a[0] + (b[0] - a[0]) * t,
                                   a[1] + (b[1] - a[1]) * t,
                                   self.origin, self.res, h)
            if not (0 <= col < w and 0 <= row < h):
                continue
            idx = (row + 1) * stride + col + 1
            if tbl[idx] == 0:
                tbl[idx] = 1
                painted.append(idx)
        return painted

    def _unpaint(self, painted):
        tbl = self._own_tbl
        for idx in painted:
            tbl[idx] = 0

    def _axis_snap(self, p, ref, axis=None, other=None):
        """把 p 挪到与 ref "横平竖直"的位置, 挪完两段都不穿障才采用。

        为什么: A* 输出的是格心(半格偏移), 而 tip/target 是精确的几何点(行末/段端),
        两者差半格 → 绕行的出入线斜了 2.5cm。这 2.5cm 的斜度恰好从"上一行段端"旁边
        擦过去, 几何判据(_seg_crosses: 交点严格在两段内部)判它是真交叉, 于是逼绕行
        改道 —— 可 5cm 宽的走廊里改到哪都还是擦, 最后只能接受交叉(实测 _repro_cross.py
        Case A 的 1.4° 近平行回穿、trial82 那条长竖线)。对齐之后该交点正好落在段端点
        上(端点相接不算交叉), 或者与该段共线(同一条通道反向再走一遍, 允许) —— 交叉消失。

        对齐方向: 优先用 A* 格序列首/末段的方向(axis) —— 4 邻域 A* 的出入线本来就
        该沿那一步走。旧实现只按 "哪个偏移大" 猜(3:1), 遇到 target 落在格子偏上、
        最后一步又是竖走的 U 形绕行时会判成"近 45° 斜线"而放弃对齐, 留下 3~4cm 的
        斜接头: 本来该是 90°+90° 的两个拐角变成 120.8°+59.2°, 执行端难跟, 路径里也
        多一个亚格段。轴未知(拉直后的 8 邻域斜段)时才退回 3:1 的旧判据。

        横移量限制在 1 格以内: 只治"格心 vs 几何点"的半格病。A* 特意挑的贴边车道
        (比如贴着障碍那一列)离 tip 可能有一格半, 把它拽回来反而等于把车道挪进障碍
        边缘的缝里(实测 trial22: 8.825 → 8.75 就多出一处 90° 交叉)。

        other: p 另一侧的邻点。挪 p 会同时改两段, 只校验短段会漏掉长段擦障。
        """
        dx = p[0] - ref[0]
        dy = p[1] - ref[1]
        cand = None
        if axis == 'v':
            cand = [ref[0], p[1]]      # 竖着走 → 与端点同 x
        elif axis == 'h':
            cand = [p[0], ref[1]]      # 横着走 → 与端点同 y
        elif abs(dy) >= 3.0 * abs(dx) and abs(dx) <= self.res:
            cand = [ref[0], p[1]]
        elif abs(dx) >= 3.0 * abs(dy) and abs(dy) <= self.res:
            cand = [p[0], ref[1]]
        if cand is None:
            return p                   # 斜线(近 45°)或横移过大 → 不动
        if not _line_is_clear((ref[0], ref[1]), (cand[0], cand[1]),
                              self._conn_mask, self.origin, self.res):
            return p
        if other is not None and not _line_is_clear(
                (other[0], other[1]), (cand[0], cand[1]),
                self._conn_mask, self.origin, self.res):
            return p
        return cand

    def _astar_world(self, cells, tx, ty):
        """A* 格序列 → 实际会下发的世界坐标折点(首末用精确的 tip/target 替换格心)

        紧挨 tip/target 的那两个格心再各做一次"横平竖直"对齐(见 _axis_snap): 出入线是
        绕行与覆盖行/连接段接触的地方, 只差半格时最容易擦出假交叉; 对齐方向直接取
        A* 首/末段的方向, 不再按偏移大小猜 —— U 形绕行的收尾段常是 3~4cm 的斜接头。

        最后把短于 1 格的"格心贴边段"吸掉(见 _merge_short_legs): tip/target 是精确
        几何点, 与紧邻的格心只差两三厘米是常态, 下发后那 2~3cm 会变成一个独立段
        编号 + 一次原地转向。吸并要看去/来向, 所以把折线两端之外的邻点一并传进去
        (来向的已定稿点、下一自由段的首点): 少了它们, 首末段是不是回头路的接头
        就判不出来。
        """
        pts = [list(self._tip)]
        pts += [px_center_world(c, r, self.origin, self.res, self._height)
                for (c, r) in cells[1:-1]]
        pts.append([float(tx), float(ty)])
        if len(pts) >= 3:
            # 只剩一个中间点时它同时是 pts[1] 与 pts[-2]: 只按目标端对齐, 另一侧
            # 由 other 校验。目标端的朝向更关键(下一段紧接着从这里出发)。
            if len(pts) > 3:
                pts[1] = self._axis_snap(
                    pts[1], pts[0], _step_axis(cells[0], cells[1]), pts[2])
            pts[-2] = self._axis_snap(
                pts[-2], pts[-1], _step_axis(cells[-2], cells[-1]),
                pts[-3] if len(pts) > 3 else pts[0])
        run = self._cur_run
        return _merge_short_legs(
            pts, self.res, self._conn_mask, self.origin, self.res,
            prev_pt=self._prev_point(),
            next_pt=run[1] if run is not None and len(run) >= 2 else None)

    def _open_ends(self, tbl, s_cr, g_cr):
        """A* 起点/终点那两格必须可站: 尾段/自身段可能正好画到它们上面(比如 target
        就在本行上) → 临时开一个口子, 搜完由 _close_ends 还原。只放行这两格, 沿刚走
        过的行往回走/沿目标行横着穿进 target 仍然被禁。"""
        opened = []
        if tbl is None:
            return opened
        for (c0, r0) in (s_cr, g_cr):
            if 0 <= r0 < self._height and 0 <= c0 < self._stride - 2:
                idx = (r0 + 1) * self._stride + c0 + 1
                if tbl[idx]:
                    tbl[idx] = 0
                    opened.append(idx)
        return opened

    def _close_ends(self, tbl, opened):
        for idx in opened:
            tbl[idx] = 1

    def _astar_to(self, s_cr, g_cr, d_cells, tbl):
        """常规预算 A*, 失败再深度重试一次; 找不到返回 None(调用方决定怎么降级)"""
        cells = _grid_detour(s_cr, g_cr, self._obstacle_mask,
                             max_expand=_astar_expand_budget(d_cells),
                             weight=_DETOUR_WEIGHT,
                             blocked=tbl, stride=self._stride,
                             scratch=self._scratch)
        if cells is not None:
            return cells
        cells = _grid_detour(s_cr, g_cr, self._obstacle_mask,
                             max_expand=_DETOUR_DEEP_EXPAND,
                             weight=_DETOUR_WEIGHT,
                             blocked=tbl, stride=self._stride,
                             scratch=self._scratch)
        if cells is not None:
            self.detours_deep += 1
        return cells

    def _astar_clear(self, s_cr, g_cr, d_cells, tx, ty, tbl=None):
        """在"已走过的路径不许再穿"的约束下搜绕行, 并用精确几何复检返工到不交叉。

        约束有两层:
          * 已走过的线(_paint_own 画的 _own_tbl): 绕行不许从上面穿过去;
          * **本次要接的那条自由段**(目标行, 见下面 _paint_line): 它马上就会被走,
            绕行从它上面穿过去同样是自相交。斜移/直角候选本来就有几何判据
            (_own_segs 含 _pending_segs), A* 只有掩码, 所以这里补上 —— 缺了它,
            tip 在目标行另一侧时 A* 必然"扎下来一格越过行线再横着到 target",
            目标行一走就是 X(复现见 _archive/_site_diag/_repro_cross.py C 段首例)。

        为什么还要"搜完再复检": 掩码只能按格心判通行(5cm 格), 斜着擦过几厘米的交叉
        会被漏判 —— 现场行末那个 X 就是这么漏出来的(2026-09-19 90 车机)。
        反过来也不能只靠几何判据: 否决掉一个候选之后没有替代品, 只能整段判不可达丢
        覆盖。两者结合: 搜 → 拿真实折点做叉积复检 → 把交叉段整条画进禁行再搜一次,
        最多返工 3 轮。

        tbl 为 None = 严格口径: 在 self._own_tbl(障碍 ∪ 已定稿 ∪ 尾段) 上搜, 画的格
        由 _unpaint 还原; 调用方也可以在上一级无解时传一份"只含障碍"的一次性副本,
        得到允许与已有线**重叠**(反向共线走同一条通道)但同样不许真交叉的软口径 ——
        见 _detour_to 的两级降级。

        Returns:
            (cells, crossed): crossed=True 表示返工到头仍然交叉, 只能接受(调用方记
            crossed_own); 此时返回的是这几轮里**交叉最少**的那一版(不是最后一版 ——
            最后一版可能被返工画死成 None)。cells 为 None 表示自身约束把通道堵死了,
            交调用方降级。
        """
        strict = tbl is None
        if strict and self._own_tbl is None:
            return self._astar_to(s_cr, g_cr, d_cells, self._blocked_tbl), False
        if strict:
            tbl = self._own_tbl
        extra = []
        run = self._cur_run
        # 目标行(本次要接的自由段)整条画进禁行 —— 它马上就会被走, 绕行从上面穿过去
        # 同样是自相交。软口径允许与已有线**重叠**, 但真交叉仍由循环里的 _cross_hits
        # 几何复检拦住, 所以这层预堵在两种口径下都保留。
        if run is not None and len(run) >= 2:
            for i in range(len(run) - 1):
                extra.extend(self._paint_line(run[i], run[i + 1], tbl))
        cells = None
        crossed = False
        best = None            # 返工到头仍交叉时, 交叉最少的那一版(不是最后一版)
        best_hits = None
        for _ in range(4):
            opened = self._open_ends(tbl, s_cr, g_cr)
            cells = self._astar_to(s_cr, g_cr, d_cells, tbl)
            self._close_ends(tbl, opened)
            if cells is None:
                break
            pts = self._astar_world(cells, tx, ty)
            hits = self._cross_hits(pts, self._own_segs_near(pts, tx, ty))
            if not hits:
                if strict:
                    self._unpaint(extra)
                return cells, False
            if best_hits is None or len(hits) < best_hits:
                best_hits, best = len(hits), cells
            crossed = True
            before = len(extra)
            for (c, d) in hits:
                extra.extend(self._paint_line(c, d, tbl))
            if len(extra) == before:
                break          # 一格都没画上(段本来就在禁行里) → 再搜也是一样的结果
        if strict:
            self._unpaint(extra)
        return (best if best is not None else cells), crossed

    def _best_detour(self, cands, tx, ty):
        """在几级降级给出的候选里挑"自交最少"的一条(0 处交叉的优先)。

        为什么不能盲取某一级的输出: 各级只是**约束不同**的搜索, 不是"越好越靠后"。
        严格口径可能被自己堵成 None; 软口径可能绕出一条还交叉 1 处的路; 只认障碍的
        旧口径反而可能因为走的通道完全不同而一处都不交叉(实测 _repro_cross.py
        trial82: 软口径那版在 5cm 边界通道里怎么绕都横穿, 旧口径那版却是擦着走)。
        取交叉最少的, 至少不会比原来的"轮到谁算谁"更差。

        Returns:
            (cells, crossed); cells 为 None 表示所有候选都无解(调用方判不可达)。
        """
        best, best_hits = None, None
        for cells, _ in cands:
            if cells is None:
                continue
            pts = self._astar_world(cells, tx, ty)
            n = len(self._cross_hits(pts, self._own_segs_near(pts, tx, ty)))
            if n == 0:
                return cells, False
            if best_hits is None or n < best_hits:
                best, best_hits = cells, n
        if best is None:
            return None, False
        return best, True

    def _try_slant_to(self, tx, ty, mask=None, own_segs=None):
        """斜移(梯形)绕行: P' -斜移-> A -平行-> B -斜移-> Q', 成功返回 True。

        与 _rect_detour 的差别只在两条"出入线": 直角绕行是贴着障碍才横向挪(两段与
        行进方向垂直), 车到障碍跟前才转弯, 执行端要原地转 90°; 斜移绕行把起点提前
        到障碍前方 d 处, 车像变道一样斜着切出去、平行通过、再斜着切回来, 两段斜线
        与行进方向成 45°(水平位移 = 横移量 = d), 转向平缓。
        前后段空间不够时斜线会变陡(见下面 db/df), 仍不会掉头。
        代价是斜移段旁会留下一小块三角形漏磨区。

        横移量与直角同口径: 从一格起逐格向外试, 第一个三段全程不穿障的即采用
        (掩码已含车宽/工作宽安全半径, "不穿障"即"留足安全距离")。P' / Q' 必须落在
        前后两段自由段之内, 但**只约束纵向进退量, 不约束横移量**: 前后段很短时
        斜线会变陡, 而不是整套退回直角绕行(它不需要回退, 约束更松)。

        需要把 tip 前移, 见 _rewind_tip 的安全性说明。
        """
        run = self._cur_run
        if run is None or len(run) < 2 or self._prev_point() is None:
            return False
        cm = self._conn_mask if mask is None else mask
        dx = float(tx) - self._tip[0]
        dy = float(ty) - self._tip[1]
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            return False
        ux, uy = dx / dist, dy / dist
        nx, ny = -uy, ux
        res = float(self.res)
        # P' 沿"上一个拐点 → tip"这段自由段回退; Q' 沿"本段自由段"前进
        prev = self._prev_point()
        if prev is None:
            return False
        wx, wy = self._tip[0] - prev[0], self._tip[1] - prev[1]
        back = math.hypot(wx, wy)
        if back < 1e-9:
            return False
        wx, wy = wx / back, wy / back
        vx, vy = run[-1][0] - run[0][0], run[-1][1] - run[0][1]
        fwd = math.hypot(vx, vy)
        if fwd < 1e-9:
            return False
        vx, vy = vx / fwd, vy / fwd
        # 回退/前进方向必须与绕行方向共线, 否则这三段不是同一个"直来直去"的形状
        if abs(wx * uy - wy * ux) > 1e-6 or abs(vx * uy - vy * ux) > 1e-6:
            return False
        # 横移量 d(斜出去多远)与前后两段能腾出的纵向距离分开算。旧实现要求
        # back、fwd 都不小于 d, 行首/行末的自由段短一截整套斜移就作废, 退回直角
        # 甚至 A*(现场行首障碍就是 172° 回头 + 一串小折点)。纵向不够时把 P'/Q'
        # 的进退量取到段内上限: 两段斜线变陡, 但仍是"出去 - 平行 - 回来"。
        limit = int(_RECT_MAX_SHIFT_M / res)
        for k in range(1, limit + 1):
            d = k * res
            # 入口必须留半格: _own_conn 把已定稿路径整段画成禁行(含末点所在格),
            # P' 贴到 acc[-1] 上就会落进被画过的格子, 三条腿全被判穿障
            # (T3 行首障碍: back=0.975, P'=acc[-1] 时斜移整体失效, 退回直角)。
            # back 不足半格就取 0(P'=tip, 斜线更陡但仍不会掉头), 而不是放弃斜移。
            db = min(d, max(0.0, back - 0.5 * res))
            # 出口取满: 未来段不画进 _own_conn, Q' 落在自由段末点不会被判穿障;
            # 留半格反而稳定产出一个 2.5cm 的亚格短段(随机用例 411 次斜移里 53 次)。
            df = min(d, fwd)
            if df <= 0.0:
                continue
            for s in (1.0, -1.0):
                ax = self._tip[0] + s * d * nx
                ay = self._tip[1] + s * d * ny
                bx = float(tx) + s * d * nx
                by = float(ty) + s * d * ny
                px = self._tip[0] - db * wx
                py = self._tip[1] - db * wy
                qx = float(tx) + df * vx
                qy = float(ty) + df * vy
                if not _line_is_clear((px, py), (ax, ay), cm,
                                      self.origin, res):
                    continue
                if not _line_is_clear((ax, ay), (bx, by), cm,
                                      self.origin, res):
                    continue
                if not _line_is_clear((bx, by), (qx, qy), cm,
                                      self.origin, res):
                    continue
                # 几何判据: 三条腿都不许真穿过已下发的折线。掩码判据(_own_conn)是
                # 按格近似的, 且不含"尾段"; 这里用叉积补上, 见 _seg_crosses。
                if (_hits_own((px, py), (ax, ay), own_segs)
                        or _hits_own((ax, ay), (bx, by), own_segs)
                        or _hits_own((bx, by), (qx, qy), own_segs)):
                    continue
                if not self._rewind_tip(px, py):
                    return False
                for cx, cy in ((ax, ay), (bx, by), (qx, qy)):
                    self._tip = [cx, cy]
                    self._push_raw([cx, cy])
                return True
        return False

    def _detour_to(self, tx, ty):
        """跨障碍区段: 从 tip 绕行到 (tx,ty), 成功返回 True。

        连通优先: 同一空闲连通分量内不论绕多远都接上(哪怕绕到几十米外的门口);
        不同分量(封闭房间/区域外/障碍圈隔开)才是真不可达 → 直接判孤岛, 不做搜索。

        直线可直连时不做网格化 —— 网格 A* 输出的虽然是拉直后的折线, 但两端
        只差不到一格时仍会被拆成"横-竖"两段: 区域边界按格中心光栅化, 斜边界的
        相邻两行行末天然相差约一格(0.05m), 于是每次跨行连接都长出一个"小台阶"。
        而 segment_planner._build_segments 把相邻拐点全部拆成独立段, 台阶会让执行端
        多出好几段"走到点→原地转 90°", 实走轨迹也被前瞻圆滑成一个大弧。
        半格采样的直线判据与 A* 同口径(含两端点, 区域外与车宽/工作宽安全半径都已
        并入 obstacle_mask), 直连不穿障即安全。

        直连不通时优先斜移(梯形)绕行 —— 见 _try_slant_to: 起点提前到障碍前方 d 处,
        车像变道一样"斜移 → 平行 → 斜移", 两段斜线与行进方向成 45°, 转向平缓。
        需要回退起点(见 _rewind_tip)或 P'/Q' 越界时, 退一步用直角(矩形)绕行
        (见 _rect_detour): 横移/平行/横移三段两两垂直, 横平竖直、覆盖整齐, 执行端
        只转两次 90°。两者都凑不出通道(障碍太宽/形状复杂)才退回 A* 贴边折线。
        """
        if not self._same_component(self._tip[0], self._tip[1], tx, ty):
            return False
        if _line_is_clear((self._tip[0], self._tip[1]), (tx, ty),
                          self._conn_mask, self.origin, self.res):
            self.detours_ok += 1
            self._tip = [float(tx), float(ty)]
            self._push_raw(list(self._tip))
            return True
        # 从这里往下都是"真要绕"的分支: 先把已定稿路径画成禁行, 绕行候选(斜移/直角)
        # 与 A* 都从它上面让开, 免得与已经走过的线交叉(见 _paint_own)。
        # 直连分支不画: 它按定义不穿障, 也不该因为"贴着刚走过的那行"而被否掉。
        cm = self._paint_own()
        box = self._near_box(tx, ty)
        own_segs = self._own_segs(tx, ty, box)
        if self._try_slant_to(tx, ty, cm, own_segs):
            self.detours_ok += 1
            self.detours_slant += 1
            return True
        rect = _rect_detour((self._tip[0], self._tip[1]), (tx, ty),
                            cm, self.origin, self.res, own_segs=own_segs,
                            prev=self._prev_point())
        if rect is not None:
            self.detours_ok += 1
            self.detours_rect += 1
            for (rx, ry) in rect:
                self._push_raw([rx, ry])
            self._tip = [float(tx), float(ty)]
            self._push_raw(list(self._tip))
            return True
        s_cr = world_to_px(self._tip[0], self._tip[1], self.origin, self.res, self._height)
        g_cr = world_to_px(tx, ty, self.origin, self.res, self._height)
        d_cells = abs(s_cr[0] - g_cr[0]) + abs(s_cr[1] - g_cr[1])
        cells, crossed = self._astar_clear(s_cr, g_cr, d_cells, tx, ty)
        if cells is None or crossed:
            # 严格口径失败(自身禁行把通道堵死, 或返工到头仍交叉) → 退一级软口径:
            # 只把障碍与"本次要接的目标行"当禁行, 允许与已生成的线**重叠**(反向共线
            # 再走一遍), 真交叉仍由 _astar_clear 的几何复检拦住。
            #
            # 为什么必须留这一级: 一条竖障碍把相邻几行一起切开时, 各行的绕行**天然**
            # 只有同一条通道可走(障碍两侧又没有别的出口), 严格口径下第二次绕行必然
            # 判"不可达" —— 旧实现于是回退到只认障碍的旧口径, 输出一条横穿上次绕行
            # 的折线, 现场就是行末的 X(2026-09-19 90 车机; 复现: _repro_cross.py
            # trial69 —— 已定稿路径把竖带顶上那唯一一行封死, A* 两次都返回 None)。
            # 重叠只是"同一段路走两遍", 覆盖与安全都不受影响; 交叉才是错的。
            cands = [(cells, crossed)]
            soft = bytearray(self._blocked_tbl)
            cands.append(self._astar_clear(s_cr, g_cr, d_cells, tx, ty, tbl=soft))
            if all(c is None or cr for (c, cr) in cands):
                # 前两级都没给出"不交叉"的候选 → 退回只认障碍的旧口径。取舍明确: 宁可
                # 路径与自己交叉, 也不能把这一段判成不可达丢掉覆盖。它虽然约束最松,
                # 但走的路不同, 交叉数未必更多 —— 所以只当候选之一, 由下面挑最少的。
                cands.append((self._astar_to(s_cr, g_cr, d_cells,
                                             self._blocked_tbl), True))
            cells, crossed = self._best_detour(cands, tx, ty)
            if cells is None:
                return False
        if crossed:
            self.crossed_own += 1
        self.detours_ok += 1
        # 下发与判据必须用同一份点(_astar_world): 否则"判过不交叉的"和"真下发的"
        # 差半格, 现场的 X 就是这么漏出来的(见 _axis_snap)。
        for p in self._astar_world(cells, tx, ty)[1:-1]:
            self._push_raw(list(p))
        self._tip = [float(tx), float(ty)]
        self._push_raw(list(self._tip))
        return True

def _nearest_free_cell(col, row, obstacle_mask, max_rings=10):
    """从 (col, row) 向外逐环找最近的非障碍格, 返回 (col, row) 或 None。

    机器人当前位姿可能落在障碍格里: 贴墙停放时的栅格归属误差, 或用户用 /map/erase
    直接在机器人身上画了障碍。此时不能直接放弃规划, 在 max_rings 格(默认 10 格,
    5cm 分辨率下约 0.5m)内找一个可站立的格子当路线起点; 再远就说明真的被困住了。
    """
    if not _cell_blocked(col, row, obstacle_mask):
        return col, row
    for ring in range(1, int(max_rings) + 1):
        for dc in range(-ring, ring + 1):
            for dr in (-ring, ring):
                if not _cell_blocked(col + dc, row + dr, obstacle_mask):
                    return col + dc, row + dr
        for dr in range(-ring + 1, ring):
            for dc in (-ring, ring):
                if not _cell_blocked(col + dc, row + dr, obstacle_mask):
                    return col + dc, row + dr
    return None

def _line_is_clear(a, b, obstacle_mask, origin, resolution):
    """直线 a→b 是否全程不穿障碍格 (按半格采样, 含两端点)"""
    height = obstacle_mask.shape[0]
    res = float(resolution)
    step = max(res * 0.5, 0.01)
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(math.ceil(d / step)))
    for i in range(n + 1):
        t = i / n
        col, row = world_to_px(a[0] + (b[0] - a[0]) * t,
                               a[1] + (b[1] - a[1]) * t, origin, res, height)
        if _cell_blocked(col, row, obstacle_mask):
            return False
    return True

def _merge_short_legs(pts, min_leg, obstacle_mask, origin, resolution,
                      prev_pt=None, next_pt=None):
    """吸并短于 min_leg 的"格心贴边段" —— A* 折点的首末段常常只有两三厘米。

    为什么会有这种段: A* 的中间点都是格心, 而首末点用精确的 tip/target 替换格心
    (见 DetourTrimmer._astar_world)。tip 恰好贴着第一格里时, 首段只剩半格甚至
    0.7 格; 下发后执行端要为这 2~3cm 单独走一段、原地转一次向, App 侧还多一个段
    编号。删掉这个点后直线只偏移不到一格, 但必须先确认吸并后的线段不穿障
    (_line_is_clear, 与直线直连同口径); 擦到障碍就保留原点 —— 宁可留一个短段,
    也不为了少一个点改道。

    prev_pt / next_pt 是折线两端之外的邻点(来向的已定稿点、下一自由段的首点),
    只参与转角判定, 不会被删。没有它们时, 首末点的"去/来向"是未知的, 删掉短段
    可能把软口径下"出去几米再原路回来"的重复走法合成一个 179° 的原地掉头
    (实测: 原本 120.8° + 59.2° 两个钝角, 吸并后变成 179.5°) —— 这类必须由
    _merge_sharpens 拦住, 所以调用方应尽量把两侧邻点传进来。

    首末点是精确的 tip/target, 永远不删; 每次只吸一个点, 吸完从头再找(删掉一个点
    后相邻两段会拼成新段, 可能同样过短)。只有"短于 min_leg"的段才会进 _line_is_clear,
    所以常规路径这里只有 O(点数) 次距离计算。
    """
    out = [[float(p[0]), float(p[1])] for p in pts]
    if min_leg <= 0.0 or len(out) < 3:
        return out
    if prev_pt is not None:
        out.insert(0, [float(prev_pt[0]), float(prev_pt[1])])
    if next_pt is not None:
        out.append([float(next_pt[0]), float(next_pt[1])])
    # 可删区间: 首末的 tip/target 与两端借来的邻点都要保住
    lo = 2 if prev_pt is not None else 1
    for _ in range(len(out)):
        # hi 每次重算: 删掉一个点后 len(out) 会变
        hi = len(out) - 1 - (1 if next_pt is not None else 0)
        merged = False
        for i in range(len(out) - 1):
            if math.hypot(out[i + 1][0] - out[i][0],
                          out[i + 1][1] - out[i][1]) >= min_leg:
                continue
            # 短段两端最多删一个: 先试删后一个, 不行再试删前一个
            for k in (i + 1, i):
                if not (lo <= k < hi):
                    continue
                if _merge_sharpens(out, k):
                    continue          # 合回去就是个 >150° 的折角 → 保留短段
                if _line_is_clear(out[k - 1], out[k + 1],
                                  obstacle_mask, origin, resolution):
                    del out[k]
                    merged = True
                    break
            if merged:
                break
        if not merged:
            break
    if next_pt is not None:
        out.pop()
    if prev_pt is not None:
        out.pop(0)
    return out


def _step_axis(p0, p1):
    """A* 格序列里一段的方向: 'h' 横 / 'v' 竖; 拉直后的 8 邻域斜段返回 None

    4 邻域 A* 的**原始**步进只有横竖两种, 但 _straighten_cells 会把阶梯拉成 8 邻域
    斜线。所以只看格坐标差: 同行/同列才给方向, 斜段交给 _axis_snap 的旧判据。
    """
    c0, r0 = p0
    c1, r1 = p1
    if r0 == r1 and c0 != c1:
        return 'h'
    if c0 == c1 and r0 != r1:
        return 'v'
    return None


def _vec_turn(u, v):
    """两个方向向量的夹角(度); 任一为零向量时返回 0"""
    un = math.hypot(u[0], u[1])
    vn = math.hypot(v[0], v[1])
    if un < 1e-9 or vn < 1e-9:
        return 0.0
    cos = (u[0] * v[0] + u[1] * v[1]) / (un * vn)
    return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


def _turn_deg(a, b, c):
    """折线 a→b→c 在 b 点的转角(0° = 直行, 180° = 原地掉头); 退化段返回 0"""
    return _vec_turn((b[0] - a[0], b[1] - a[1]),
                     (c[0] - b[0], c[1] - b[1]))


def _point_seg_dist(p, a, b):
    """点 p 到线段 ab 的距离(米) —— 碎段合并的"偏离多少"判据"""
    ax, ay = float(a[0]), float(a[1])
    dx = float(b[0]) - ax
    dy = float(b[1]) - ay
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(float(p[0]) - ax, float(p[1]) - ay)
    t = ((float(p[0]) - ax) * dx + (float(p[1]) - ay) * dy) / l2
    t = max(0.0, min(1.0, t))
    return math.hypot(float(p[0]) - (ax + t * dx), float(p[1]) - (ay + t * dy))


def _merge_sharpens(pts, k, limit=150.0):
    """删掉 pts[k] 是否会在相邻点**新造**一个 >limit 的折角(原本没有)。

    只否决"变坏"的情况: 原本就 >limit 的折角(软口径重复走法)不受影响, 免得把
    一条本来就折的路径判成不可吸并。
    """
    if k - 2 >= 0:
        before = _turn_deg(pts[k - 2], pts[k - 1], pts[k])
        after = _turn_deg(pts[k - 2], pts[k - 1], pts[k + 1])
        if after > limit and after > before + 1e-6:
            return True
    if k + 2 < len(pts):
        before = _turn_deg(pts[k], pts[k + 1], pts[k + 2])
        after = _turn_deg(pts[k - 1], pts[k + 1], pts[k + 2])
        if after > limit and after > before + 1e-6:
            return True
    return False


def _rect_detour(tip, target, obstacle_mask, origin, resolution,
                 max_shift_m=_RECT_MAX_SHIFT_M, own_segs=None, prev=None):
    """从 tip 到 target 的直角(矩形)绕行 —— 横移 → 平行通过 → 横移回原线。

    为什么不用 A* 的结果: A* 给的是贴障碍边缘的折线, 斜向绕行时会输出一串拐点
    (拉直后仍可能带斜线段), 执行端要"走走停停 + 原地转"跟着折; 而磨盘车走斜线会在
    障碍旁留下一块三角形的漏磨区。矩形绕行横平竖直: 三段两两垂直的直线, 覆盖整齐,
    执行端只需转两次 90°。

    横移量取"能凑出通道的最小值"(贴边): 从一格起逐格往外试, 同一距离上两个方向都试
    (来向明确时只试朝前的一侧, 见下), 第一个"三段全程不穿障"的即采用。掩码已按车宽/
    工作宽安全半径膨胀(见 map_store.plan_mask), 所以"不穿障"本身就已经留足安全距离。

    来向约束(prev): 第一条腿 tip→A 垂直于 tip→target。当 tip→target 与来向不平行时
    (行末跨行转场 + 行首有障碍), 两条垂直侧里必有一条与来向夹角超过 90° —— 那就是
    "掉头往回走", 现场表现为一个 172° 的折角(2026-10 现场 59~61)。给出 prev(上一个
    已定稿点)时按"第一条腿更朝前"排序, 朝后的一侧直接剔除; 两条都是直角(垂直侧)时
    两侧都保留, 与旧行为一致。

    Args:
        tip/target: 世界坐标端点 (x, y)
        max_shift_m: 横移量上限, 超过即放弃(交回 A* 贴边折线)
        prev: 来向上一点; None 表示不看来向(旧行为)

    Returns:
        (A, B) 两个拐点 —— tip→A→B→target 即绕行三段; 凑不出通道返回 None
    """
    dx = float(target[0]) - float(tip[0])
    dy = float(target[1]) - float(tip[1])
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return None
    # 原方向 u, 以及绕行的横移方向 n(与 u 垂直)
    nx, ny = -dy / dist, dx / dist
    # 两条垂直侧 s=±1; 有来向时把"朝前"的一侧排在前面, 明确朝后的一侧剔除。
    sides = [1.0, -1.0]
    if prev is not None:
        fx = float(tip[0]) - float(prev[0])
        fy = float(tip[1]) - float(prev[1])
        fl = math.hypot(fx, fy)
        if fl > 1e-9:
            fx, fy = fx / fl, fy / fl
            sides.sort(key=lambda s: -(s * (nx * fx + ny * fy)))
            sides = [s for s in sides
                     if s * (nx * fx + ny * fy) >= -1e-9]
    res = float(resolution)
    height = obstacle_mask.shape[0]
    n_steps = int(float(max_shift_m) / res)
    for k in range(1, n_steps + 1):
        d = k * res
        for s in sides:
            ax = float(tip[0]) + s * d * nx
            ay = float(tip[1]) + s * d * ny
            bx = float(target[0]) + s * d * nx
            by = float(target[1]) + s * d * ny
            # 先看两个拐点是不是本身就落在障碍里(便宜的预筛): 在障碍里时三段
            # 里必有一段穿障, 省掉三次 _line_is_clear 的逐格采样
            col, row = world_to_px(ax, ay, origin, res, height)
            if _cell_blocked(col, row, obstacle_mask):
                continue
            col, row = world_to_px(bx, by, origin, res, height)
            if _cell_blocked(col, row, obstacle_mask):
                continue
            if not _line_is_clear(tip, (ax, ay), obstacle_mask, origin, res):
                continue
            if not _line_is_clear((ax, ay), (bx, by), obstacle_mask, origin, res):
                continue
            if not _line_is_clear((bx, by), target, obstacle_mask, origin, res):
                continue
            # 几何判据: 平行段(A→B)与两条横移段都不许真穿过已下发的折线。
            # tip→A 与尾段共 tip, 端点相接不算交叉; A→B 才是真的会穿 —— 当 u 是
            # "行→行斜向过渡"时, 位移后的 A→B 会斜着从刚走过的那一行上穿过去。
            if (_hits_own(tip, (ax, ay), own_segs)
                    or _hits_own((ax, ay), (bx, by), own_segs)
                    or _hits_own((bx, by), target, own_segs)):
                continue
            return (ax, ay), (bx, by)
    return None


def _path_length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1])
               for a, b in zip(points, points[1:]))


def _blocked_run_bounds(a, b, obstacle_mask, origin, resolution):
    """返回直线穿过的每个连续障碍片段的进入/退出世界坐标。

    用于把"一个柱子的绕行"与"跨过多个柱子的长转场"区分开。后者不能用
    一个矩形直接吃掉中间的可作业空隙。
    """
    if _cell_blocked(*world_to_px(a[0], a[1], origin, resolution,
                                  obstacle_mask.shape[0]),
                     obstacle_mask):
        return []
    if _cell_blocked(*world_to_px(b[0], b[1], origin, resolution,
                                  obstacle_mask.shape[0]),
                     obstacle_mask):
        return []
    dist = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(math.ceil(dist / max(resolution * 0.5, 0.01))))
    runs = []
    blocked = False
    run_start = None
    prev = None
    for k in range(n + 1):
        t = k / n
        point = (a[0] + (b[0] - a[0]) * t,
                 a[1] + (b[1] - a[1]) * t)
        col, row = world_to_px(point[0], point[1],
                               origin, resolution, obstacle_mask.shape[0])
        now = _cell_blocked(col, row, obstacle_mask)
        if now and not blocked:
            run_start = point
        elif not now and blocked and run_start is not None:
            runs.append((run_start, prev))
            run_start = None
        blocked = now
        prev = point
    if blocked and run_start is not None:
        runs.append((run_start, prev))
    return runs


def _blocked_runs_on_segment(a, b, obstacle_mask, origin, resolution):
    return len(_blocked_run_bounds(
        a, b, obstacle_mask, origin, resolution))


def _short_rect_options(start, end, obstacle_mask, origin, resolution,
                        max_shift_m):
    """返回 start→end 两侧各一条最贴边的矩形绕行候选。

    与既有路径的交叉由调用方用候选替换后的整条路径统一复检。不能在这里用
    ``_hits_own`` 做预筛：候选端点与范围边界线段共享端点时，该粗筛会把安全
    候选误判为交叉，实测导致第一根柱子的两侧四点方案全部被丢弃。
    """
    dx = float(end[0]) - float(start[0])
    dy = float(end[1]) - float(start[1])
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return []
    nx, ny = -dy / dist, dx / dist
    options = []
    for side in (-1.0, 1.0):
        for k in range(1, max(1, int(float(max_shift_m) / resolution)) + 1):
            d = k * float(resolution)
            a = (float(start[0]) + side * d * nx,
                 float(start[1]) + side * d * ny)
            b = (float(end[0]) + side * d * nx,
                 float(end[1]) + side * d * ny)
            legs = ((start, a), (a, b), (b, end))
            if not all(_line_is_clear(p, q, obstacle_mask, origin, resolution)
                       for p, q in legs):
                continue
            options.append({
                "replacement": [[float(start[0]), float(start[1])],
                                [a[0], a[1]], [b[0], b[1]],
                                [float(end[0]), float(end[1])]],
                "side": side,
                "shift_m": d,
            })
            break
    options.sort(key=lambda opt: (_path_length(opt["replacement"]),
                                  opt["shift_m"]))
    return options


def _new_legs_cross_path(legs, path, start_i, end_i):
    """候选三条新边是否穿过候选范围以外的已有路径。"""
    for li, (a, b) in enumerate(legs):
        for k, (c, d) in enumerate(zip(path, path[1:])):
            if start_i - 1 <= k <= end_i:
                continue
            # 与候选端点的相接边共享端点，不算交叉。
            if (li == 0 and k == start_i - 1) or \
                    (li == len(legs) - 1 and k == end_i):
                continue
            if _seg_crosses(a, b, c, d):
                return True
    return False


def _find_obstacle_compaction(path, obstacle_mask, origin, resolution,
                              row_tol_m, max_shift_m, max_window_points,
                              max_window_span_m, max_extra_m, endpoint_tol_m):
    """按路径顺序找下一处可安全替换的柱区子链。"""
    n = len(path)
    for i in range(n - 4):
        best = None
        for j in range(i + 4, min(n, i + int(max_window_points) + 1)):
                if abs(path[i][1] - path[j][1]) > float(row_tol_m):
                    continue
                direct_len = math.hypot(path[j][0] - path[i][0],
                                        path[j][1] - path[i][1])
                if direct_len < 1.0 or direct_len > float(max_window_span_m):
                    continue
                if _line_is_clear(path[i], path[j], obstacle_mask,
                                  origin, resolution):
                    continue
                blocked_runs = _blocked_run_bounds(
                    path[i], path[j], obstacle_mask, origin, resolution)
                if len(blocked_runs) != 1:
                    continue
                enter, exit_ = blocked_runs[0]
                if (math.hypot(path[i][0] - enter[0],
                               path[i][1] - enter[1]) > float(endpoint_tol_m)
                        or math.hypot(path[j][0] - exit_[0],
                                      path[j][1] - exit_[1])
                        > float(endpoint_tol_m)):
                    continue
                window = path[i:j + 1]
                if (max(p[0] for p in window)
                        - min(p[0] for p in window) > float(max_window_span_m)):
                    continue
                old_len = _path_length(window)
                for option in _short_rect_options(
                        path[i], path[j], obstacle_mask, origin, resolution,
                        max_shift_m):
                    replacement = option["replacement"]
                    removed = (j - i + 1) - len(replacement)
                    if removed <= 0:
                        continue
                    extra = _path_length(replacement) - old_len
                    if extra > float(max_extra_m) + 1e-9:
                        continue
                    legs = list(zip(replacement, replacement[1:]))
                    if _new_legs_cross_path(legs, path, i, j):
                        continue
                    cand = path[:i] + replacement + path[j + 1:]
                    # 替换可能让原先不相邻的边在端点附近产生接触，统一复检。
                    if path_crossing_pairs(cand):
                        continue
                    score = (removed, -abs(extra), -option["shift_m"], i, j)
                    if best is None or score > best[0]:
                        best = (score, i, j, replacement, extra,
                                option["side"], option["shift_m"], cand, old_len)
        if best is not None:
            return best
    return None


def compact_obstacle_detours(path_world, obstacle_mask, origin, resolution,
                             row_tol_m=0.60, max_shift_m=5.0,
                             max_window_points=18, max_window_span_m=12.0,
                             max_extra_m=2.0, endpoint_tol_m=0.80,
                             max_replacements=64):
    """把单个障碍周围的多级栅格台阶压缩成四点矩形绕行。

    每个单柱绕行形态固定为「原进入点 → 两个矩形拐点 → 原退出点」。只有
    单障碍、全边安全、无新交叉、里程增加不超限时才替换。每次替换后从路径
    开头重新扫描，因为删掉一段多余连线可能让先前被交叉校验挡住的柱子重新
    获得安全的另一侧矩形通道。

    替换保留原进入点和退出点，因此正常作业行的起止位置不变；这不是全局
    shortcut，不会跨多个柱子吞掉中间可作业的空隙。任一步失败就保留原路径。

    Returns:
        (new_path, stats)，stats 中 detours 是每次替换的起点/终点及伸出方向。
    """
    path = [[float(p[0]), float(p[1])] for p in path_world]
    stats = {"detours": [], "removed_points": 0, "added_length_m": 0.0}
    if (obstacle_mask is None or len(path) < 5
            or not obstacle_mask.any()):
        return path, stats

    for _ in range(max(1, int(max_replacements))):
        best = _find_obstacle_compaction(
            path, obstacle_mask, origin, resolution,
            row_tol_m, max_shift_m, max_window_points,
            max_window_span_m, max_extra_m, endpoint_tol_m)
        if best is None:
            break
        _, i, j, replacement, extra, side, shift, path, old_len = best
        stats["detours"].append({
            "start": list(replacement[0]),
            "end": list(replacement[-1]),
            "side": "left" if side < 0 else "right",
            "shift_m": round(shift, 3),
            "old_length_m": round(old_len, 3),
            "new_length_m": round(_path_length(replacement), 3),
        })
        stats["removed_points"] += max(0, (j - i + 1) - len(replacement))
        stats["added_length_m"] += extra
    return path, stats


def plan_free_route(src, dst, obstacle_mask, origin, resolution,
                    snap_rings=10, snap_dst=False):
    """两点之间的避障路线 (4 邻域 A*, 贴掩码障碍走、不斜切障碍角, 输出已拉直无台阶)。

    掩码由调用方按车宽/工作宽膨胀后传入, 故路线离真实障碍面留出安全半径; 比本机
    宽度还窄的缝隙已被膨胀封死, 只会给"真过得去"的绕行线。

    与 DetourTrimmer 的分工: 那个是"在既有多段路径上叠加避障",
    允许返回断开的折线(真不可达的孤岛段丢弃), 适合覆盖路径(丢一块仍能作业); 两者
    的 A* 与扩展预算同口径(_astar_expand_budget), 语义一致 —— 只是本函数是"两点之间
    找一条完整连通路线", 找不到返回 None 交由调用方拒绝下发 —— 原先这段由执行端用
    两点连直线生成, 会直接横穿障碍, 只能靠停障兜底在障碍前干等。

    两个调用方:
      * segment_planner 进段(机器人当前位置 → 作业起点): 起点是算出来的, 落在障碍上
        说明区域选错, 用 snap_dst=False 直接拒绝下发, 让用户改选区;
      * nav_server 点选导航: 终点来自 App 上手指点的坐标, 只有栅格精度(5cm), 点在
        墙边/贴墙家具上属正常操作, 用 snap_dst=True 就近吸附(吸附点即实际终点)。

    直线可走时直接返回该直线(2 点), 不做网格化 —— 否则开阔区会退化成阶梯折线。

    Returns:
        (points, reason): points = [(x, y), ...] 世界坐标折线(首点=src, 末点=dst 或
        吸附后的终点); 不可达时 points 为 None。reason ∈
          'ok'          直线可走或 A* 成功
          'snapped'     起点(以及 snap_dst=True 时的终点)落在障碍格里, 已就近吸附
          'dst_snapped' 仅终点被吸附
          'dst_blocked' 终点在障碍格内且(未开吸附/附近无可站立格), 无解
          'src_blocked' 起点被障碍埋住且附近无可站立格
          'unreachable' A* 在预算内找不到通路(被墙/障碍圈隔开)
    """
    straight = [[float(src[0]), float(src[1])], [float(dst[0]), float(dst[1])]]
    if obstacle_mask is None or not obstacle_mask.any():
        return straight, 'ok'

    height = obstacle_mask.shape[0]
    res = float(resolution)
    s = world_to_px(src[0], src[1], origin, res, height)
    g = world_to_px(dst[0], dst[1], origin, res, height)

    reason = 'ok'
    if _cell_blocked(g[0], g[1], obstacle_mask):
        if not snap_dst:
            return None, 'dst_blocked'
        snap_g = _nearest_free_cell(g[0], g[1], obstacle_mask, snap_rings)
        if snap_g is None:
            return None, 'dst_blocked'
        g = snap_g
        # 终点吸附后必须同步 straight/dst: 后面按"原终点"算直线可走性与折线末点
        straight[1] = list(px_center_world(g[0], g[1], origin, res, height))
        dst = (straight[1][0], straight[1][1])
        reason = 'dst_snapped'

    if _cell_blocked(s[0], s[1], obstacle_mask):
        snap = _nearest_free_cell(s[0], s[1], obstacle_mask, snap_rings)
        if snap is None:
            return None, 'src_blocked'
        s = snap
        reason = 'snapped'

    if _line_is_clear(src, dst, obstacle_mask, origin, res):
        return straight, reason

    # A* 扩展预算按直航格数折算(与覆盖段绕行同一口径)
    d_cells = abs(s[0] - g[0]) + abs(s[1] - g[1])
    cells = _grid_detour(s, g, obstacle_mask,
                         max_expand=_astar_expand_budget(d_cells),
                         weight=_DETOUR_WEIGHT)
    if cells is None:
        return None, 'unreachable'

    # A* 按格输出, 端点用精确世界坐标替换首末格中心(其余走格心)
    pts = [list(straight[0])]
    pts += [list(px_center_world(c, r, origin, res, height)) for (c, r) in cells[1:-1]]
    pts.append(list(straight[1]))
    return _collapse_collinear(pts), reason

def plan_axial_route(src, dst, obstacle_mask, origin, resolution, along_axis='x'):
    """两点之间的进段(机器人当前位置 → 作业起点)路线: **直线优先, 有遮挡才绕**。

    优先级:
      1. 直线可走(全程不穿障碍格) → 直接返回直线 src→dst(2 点)。开阔区里直线最短,
         执行端只需对准一次直行 —— 即"作业开始去作业起点走直线"(2026-10-13 用户要求)。
      2. 直线被挡 → 退"轴向台阶": 先沿行方向走到终点的轴位, 再垂直跨行到终点。
         弓字形作业线本身是横平竖直的, 让绕行也横平竖直, 就能把"跨行"那一段压到终点端
         所在的列/行上(那里本来就有行末连接线经过, 不与已规划痕迹冲突); 纯斜线则会在
         未磨带留下斜痕(磨盘在受理开始作业那一拍就转着, 见 region_server._set_vfd)。
      3. 轴向台阶也走不通 → 返回 None, 由调用方回退 plan_free_route 的 A* 绕行。

    along_axis 是行方向(作业线走向): 'x' = 横向弓字(行沿 x) / 'y' = 纵向弓字。
    轴向台阶两个候选:
        'x': src →(沿 x)→ (dst.x, src.y) →(沿 y)→ dst
        'y': src →(沿 y)→ (src.x, dst.y) →(沿 x)→ dst

    Returns:
        (points, reason): points = 世界坐标折线(2~3 点, 首点=src、末点=dst);
        直线与两个轴向候选都不可走时为 None, 由调用方回退 plan_free_route 的 A* 绕行。
        reason ∈ 'straight'(直线可走) / 'axial'(轴向台阶可走)
               / 'axial_blocked'(都不可走) / 'no_mask'
    """
    if obstacle_mask is None or origin is None:
        return None, 'no_mask'
    res = float(resolution)
    sx, sy = float(src[0]), float(src[1])
    dx, dy = float(dst[0]), float(dst[1])
    # 1) 直线优先: 全程无遮挡就直接一条直线过去(不再一律拆横平竖直台阶)
    if _line_is_clear((sx, sy), (dx, dy), obstacle_mask, origin, res):
        return [[sx, sy], [dx, dy]], 'straight'
    # 2) 直线被挡 → 轴向台阶; 3) 都不可走 → 调用方回退 A*
    if along_axis == 'y':
        cands = [[(sx, sy), (sx, dy), (dx, dy)],
                 [(sx, sy), (dx, sy), (dx, dy)]]
    else:
        cands = [[(sx, sy), (dx, sy), (dx, dy)],
                 [(sx, sy), (sx, dy), (dx, dy)]]
    for pts in cands:
        # 零长度段(起点已与拐点重合)恒可走, _line_is_clear 自带采样兜底
        if all(_line_is_clear(a, b, obstacle_mask, origin, res)
               for a, b in zip(pts, pts[1:])):
            return _collapse_collinear([list(p) for p in pts]), 'axial'
    return None, 'axial_blocked'

