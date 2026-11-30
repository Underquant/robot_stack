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
# 本文件由 path_planner.py 拆出（2026-09-13）：栅格障碍判定 + A* 绕障 / 直线化。
import heapq
import math
from array import array

import numpy as np


def inflate_mask(obstacle_mask, radius_m, resolution):
    """障碍掩码按圆结构元膨胀 radius_m, 返回新的 bool 掩码(原掩码不动)。

    为什么规划掩码要膨胀: A* 是"贴障碍走"的 0 余量搜索, 直接拿原始障碍格搜出来的
    绕行线会紧贴障碍面 —— 车宽的一半在障碍里, 实际开过去就是撞。膨胀出"安全半径"
    后的自由空间等价于构型空间, 后续所有裁剪/A* 都在这上面做, 绕行线天然留够宽度。
    半径取多少由调用方定(见 map_store.plan_mask: max(车宽, 工作宽) * 0.8)。

    用圆结构元而不是方形: 方形结构元在 45° 斜向上比圆多胀出 √2−1 ≈ 41%
    (r=0.385m 时多 0.16m), 会把本来过得去的门口/缝隙堵死。

    无 cv2 时退化为逐偏移 OR 的 numpy 兜底(慢一个量级, 只在缺库的机器上用到)。
    """
    if obstacle_mask is None or radius_m <= 0 or not obstacle_mask.any():
        return obstacle_mask
    r = int(math.ceil(float(radius_m) / float(resolution)))
    if r <= 0:
        return obstacle_mask
    try:
        import cv2
    except ImportError:
        cv2 = None
    if cv2 is not None:
        yy, xx = np.ogrid[-r:r + 1, -r:r + 1]
        kernel = ((xx * xx + yy * yy) <= r * r).astype(np.uint8)
        return cv2.dilate(obstacle_mask.astype(np.uint8), kernel).astype(bool)
    return _inflate_numpy(obstacle_mask, r)


def _inflate_numpy(mask, r):
    """纯 numpy 的圆结构元膨胀: 对圆内每个偏移把掩码整体位移后 OR 起来

    复杂度 O(πr² · h · w) —— r 只由安全半径与分辨率决定(max(车宽,工作宽)*0.8 / 5cm
    ≈ 40), 且只在**没有 cv2** 的机器上才走这里, 调用点是载图与车宽/工作宽变更
    (见 map_store.plan_mask), 不是每帧规划, 故不做更复杂的距离变换实现。

    曾经的越界崩溃: |dr| ≥ h 或 |dc| ≥ w(图比膨胀半径还小, 如 1.5m 见方的地图配
    r=40)时, 目标切片为空而源切片不为空(numpy 的负下标会切片而非取空) → 广播失败
    ValueError, 整张地图加载失败。故先判交集是否为空。
    """
    h, w = mask.shape
    out = np.zeros_like(mask)
    for dr in range(-r, r + 1):
        r0, r1 = max(0, dr), min(h, h + dr)
        if r0 >= r1:
            continue
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r:
                continue
            c0, c1 = max(0, dc), min(w, w + dc)
            if c0 >= c1:
                continue
            out[r0:r1, c0:c1] |= mask[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
    return out


def _cell_blocked(col, row, obstacle_mask):
    h, w = obstacle_mask.shape
    if col < 0 or col >= w or row < 0 or row >= h:
        # 地图外视为障碍: 框选区域超出地图时, 禁止路径点/BFS 绕行跑到地图外
        # (旧实现视为自由, 绕行会沿地图外虚拟空格子走, 机器人直接冲出地图)
        return True
    return bool(obstacle_mask[row, col])

def _padded_blocked(obstacle_mask):
    """障碍掩码 → 带 1 格"障碍外框"的扁平字节串 + stride (供 _grid_detour 快速查表)。

    外框一次把两件事消掉: "地图外视为障碍"与边界判断。搜索内部用 (c+1, r+1) 坐标,
    四个邻居永远落在 [0, (h+2)*(w+2)) 内, 且外框本身是障碍 → 循环里不需要任何
    边界比较, 也不会像负索引那样绕回数组另一头。

    用 bytes 而不是 numpy 数组下标: 实测 _grid_detour 每次扩展 8.6us 里, 4 次
    obstacle_mask[r, c] 的二维 numpy 索引占了大头; bytes 下标取整数快一个量级。
    整图(2.5M 格)建一次约几毫秒, 由调用方建好复用(trim 里上千次绕行共用一份)。
    """
    h, w = obstacle_mask.shape
    padded = np.ones((h + 2, w + 2), dtype=np.uint8)
    padded[1:-1, 1:-1] = obstacle_mask.astype(np.uint8, copy=False)
    return padded.tobytes(), w + 2


class _SearchScratch:
    """A* 复用的暂存区: g 值 / 前驱 / 代次戳(各一份与禁行表等长的 int32 数组)。

    为什么不用 dict: 2026-09-19 本地画像(600x480 图 261 次搜索 700 万次扩展, cProfile)
    显示 _grid_detour 占规划总耗时的 95%, 其中光 dict.get 一项就有 18%(3400 万次调用
    = 27s 总时间里的 5s), 加上 g_score/prev 的两次赋值, 哈希查找约占四分之一。
    换成"索引即数组"后, "这一格本次搜索碰过吗"从两次哈希变成一次数组下标。

    为什么是 array('i') 而不是 list: list 存整数要额外产生几百万个临时 int 对象
    (每个 28B)且整表 3x20MB; array 是紧凑 int32, 整表 3x10MB, 分配实测 5ms。

    代次戳的用法: 每次搜索先 self.next_gen(), 访问某格时先比 stamp[key] 是否等于本次
    的 gen —— 不等就当"没见过"。于是**每次搜索都不必清零整表**; 上一次搜索留下的
    g/prev 不会被误用。gen 涨到 int32 上限附近时把戳表清零并回卷一次。
    """
    __slots__ = ("n", "g", "prev", "stamp", "gen")

    def __init__(self, n):
        self.n = n
        self.g = array("i", [0]) * n
        self.prev = array("i", [0]) * n
        self.stamp = array("i", [0]) * n
        self.gen = 0

    def next_gen(self):
        if self.gen >= 0x7FFFFFF0:
            self.stamp = array("i", [0]) * self.n
            self.gen = 0
        self.gen += 1
        return self.gen


def _grid_detour(start, goal, obstacle_mask, max_expand=None, weight=1.0,
                 blocked=None, stride=None, scratch=None):
    """4 邻域 A*(曼哈顿启发), 只走非障碍格(0 余量 → 贴障碍走), 不斜切障碍角。

    搜索仍用 4 邻域(直角): 大图下 8 邻域在直角环境里启发值离真实代价更远, f ≤ f*
    的搜索面反而更大, 会把可达的目标判成不可达(实测大图长墙绕行超预算)。
    斜向绕行的"台阶"不改搜索, 而是靠返回前 _straighten_cells 把逐格阶梯拉直成
    直线段解决。

    Args:
        start/goal: (col, row) 像素坐标, 必须为非障碍格; 落在障碍格或地图外 → None
        obstacle_mask: 2D bool
        max_expand: 最大扩展格数, 防大图死区全图搜索。
            由调用方按路程折算传入(见 _astar_expand_budget) —— 这是大图下性能的
            关键: 未知区域也被视为可行走, 整图是一个巨大连通域, 无上限的等权 BFS
            会呈圆盘状铺开, 一次失败搜索就扩展到几十万格(纯 Python 约 0.5~1s),
            上千次绕行尝试直接让订阅回调阻塞几分钟。改用 A* 后搜索被启发函数收窄
            成一条走廊, 常见情形(隔一条细障碍)只扩展几十~几百格, 耗时降到毫秒级;
            真不可达的情形由调用方先用连通分量一票否决, 不会走到这里。
        weight: 启发权重 (f = g + weight*h, 1.0 = 标准 A* 保证最短路)。
            实测(2026-09-11, 全图 1769x1400): 一条竖直长墙把同一行切成两段时,
            绕行代价 ≈ 2×到缺口的距离 k, w=1 的 A* 必须把"f ≤ f*"的整片
            菱形区域铺开(开阔区是 O(k²) 格), 单次绕行就吃掉 18 万次扩展/0.28s。
            w>1 让搜索朝目标收窄, 但实测在这张图(开阔 + 长墙)上收敛有限
            (34.0s → 32.0s), 真正的瓶颈是单次扩展成本, 故默认仍取 2.0:
            代价是路径不再最短(≤ weight 倍), 覆盖路径里绕行只是两次扫描之间的
            转场, 可以接受。
        blocked/stride: 可选, 由 _padded_blocked() 预先算好的扁平查表 (多次调用复用,
            省掉每次重建 2.5MB 的整图拷贝)。不传则内部现场构建。
        scratch: 可选, _SearchScratch —— 同一张图上千次绕行共用的搜索暂存区。
            传了就不必每次搜索重建 g/前驱表; 不传(如 plan_free_route 的一次性调用)
            就地建一份, 只多 5ms 分配。
    Returns:
        连通 cell 序列(含 start/goal) 或 None(不可达/超限)
    """
    h, w = obstacle_mask.shape
    sc, sr = int(start[0]), int(start[1])
    gc, gr = int(goal[0]), int(goal[1])
    # 先判"地图外": 外框只覆盖地图内的越界步进, 起点/终点本身在地图外要在这里挡掉
    if not (0 <= sc < w and 0 <= sr < h and 0 <= gc < w and 0 <= gr < h):
        return None
    if blocked is None:
        blocked, stride = _padded_blocked(obstacle_mask)
    W = stride
    sc += 1
    sr += 1
    gc += 1
    gr += 1
    s_key = sr * W + sc
    g_key = gr * W + gc
    if blocked[s_key] or blocked[g_key]:
        return None
    if start == goal:
        return [start]
    if max_expand is None:
        max_expand = 20_000                # 兜底上限

    if scratch is None or scratch.n != len(blocked):
        # 尺寸不符 = 换了地图(热重载)/调用方没给: 就地建一份, 与复用那份同构
        scratch = _SearchScratch(len(blocked))
    gen = scratch.next_gen()
    gs = scratch.g
    pv = scratch.prev
    st = scratch.stamp
    st[s_key] = gen
    gs[s_key] = 0
    # 优先队列键带 "-g": f 相同时优先扩展已经走得远的节点(即先沿当前方向走直),
    # 否则在开阔区域会退化成"阶梯形"折线(每个点都拐一次), 折叠共线点也压不下去,
    # 3.6 万个点/段会把 _build_segments 与 RViz 标签 Marker 撑爆。
    heap = [(weight * (abs(sc - gc) + abs(sr - gr)), 0, 0, sc, sr)]
    expanded = 0
    found = False
    while heap:
        _f, _neg_g, g, c, r = heapq.heappop(heap)
        key = r * W + c
        # 只处理"最新"的那条: 代次不是本次(stamp≠gen)= 本次从没碰过; g 比记录值大 =
        # 已被更优路径结算过的过期条目(省掉 closed 集合与逐邻居的 in 判断)
        if st[key] != gen or gs[key] != g:
            continue
        expanded += 1
        if expanded > max_expand:
            return None
        if key == g_key:
            found = True
            break
        ng = g + 1
        for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nk = key + dc + dr * W
            if blocked[nk]:
                continue
            if st[nk] != gen:
                st[nk] = gen
                gs[nk] = ng
                pv[nk] = key
            elif ng < gs[nk]:
                gs[nk] = ng
                pv[nk] = key
            else:
                continue
            nc = c + dc
            nr = r + dr
            heapq.heappush(heap, (ng + weight * (abs(nc - gc) + abs(nr - gr)),
                                  -ng, ng, nc, nr))

    if not found:
        return None
    path = []
    key = g_key
    while True:
        r = key // W
        path.append((key - r * W - 1, r - 1))    # 还原成去外框的 (col, row)
        if key == s_key:
            break
        key = pv[key]
    path.reverse()
    # 逐格点直接下发会画成台阶线 → 先拉直成最少的直线拐点
    return _straighten_cells(path, blocked, W)

def _cells_visible(c0, r0, c1, r1, blocked, stride):
    """格空间直线可见性: (c0,r0)→(c1,r1) 全程可通行(8 邻域, 不斜切障碍角)。

    blocked 是 _padded_blocked 的扁平表(带 1 格外框), 传入坐标先 +1 再查表。
    判据与 _grid_detour 的通行规则完全同口径 —— "可见"即等价于"这段直线能走",
    所以用它拉直出来的线段既不会穿障, 也不会从两个对角障碍之间挤过去。
    """
    dc = c1 - c0
    dr = r1 - r0
    adc = abs(dc)
    adr = abs(dr)
    if adc == 0 and adr == 0:
        return True
    sc = (dc > 0) - (dc < 0)
    sr = (dr > 0) - (dr < 0)
    c, r = c0, r0
    pc, pr = c0, r0
    err = adc - adr
    while c != c1 or r != r1:
        e2 = 2 * err
        if e2 > -adr:
            err -= adr
            c += sc
        if e2 < adc:
            err += adc
            r += sr
        if blocked[(r + 1) * stride + (c + 1)]:
            return False
        if c != pc and r != pr:
            # 对角步: 两侧正交格也必须可通行
            if blocked[(pr + 1) * stride + (c + 1)] or blocked[(r + 1) * stride + (pc + 1)]:
                return False
        pc, pr = c, r
    return True

def _straighten_cells(cells, blocked, stride, passes=3):
    """把逐格阶梯路径拉直成最少的直线拐点(string pulling)。

    A* 输出的是"走一格一个点": 斜向绕行就是一串 5cm 的小台阶, 而台阶点彼此并不
    共线, 所以 _collapse_collinear 压不下去 —— 下发到 App 就成了台阶线。这里用
    "拉紧"的办法: 从一个锚点尽量连到最远的可见点(直线不穿障, 判据见 _cells_visible),
    中间那些台阶点就整串丢掉了。
    """
    if len(cells) < 3:
        return list(cells)
    # 先折叠共线段: A* 逐格输出, 一段直行就是几百个点, 而可见性检查是按距离线性
    # 扫的, 不先压掉这些点整个拉直会退化成 O(点数²)(实测大图 1450 点的长绕行要
    # 79ms)。折叠只删严格共线的中间点, 几何不变, 也不影响后面的可见性判定。
    out = [cells[0]]
    for i in range(1, len(cells) - 1):
        ax, ay = out[-1]
        bx, by = cells[i]
        cx, cy = cells[i + 1]
        if (bx - ax) * (cy - ay) != (by - ay) * (cx - ax):
            out.append(cells[i])
    out.append(cells[-1])
    cells = out
    if len(cells) < 3:
        return cells
    # 贪心拉直: 每个锚点从最远处往回找第一个可见点。直线情形第一次检查就命中
    # (整体是 O(点数)); 阶梯情形一步跨掉整串台阶。passes 只是安全上限。
    for _ in range(max(1, passes)):
        out = [cells[0]]
        i, n = 0, len(cells)
        while i < n - 1:
            j = n - 1
            while j > i + 1 and not _cells_visible(cells[i][0], cells[i][1],
                                                   cells[j][0], cells[j][1],
                                                   blocked, stride):
                j -= 1
            out.append(cells[j])
            i = j
        if len(out) == len(cells):
            break
        cells = out
    return cells

def _collapse_collinear(points, eps=1e-9):
    """折叠严格共线的中间点, 保留拐点。

    网格绕行是按格输出的: 一段贴墙直行会被拆成几十个 5cm 间距的点, 每个点都会
    变成一个"段"(见 segment_planner._build_segments)并生成一个 RViz 标签 Marker。
    全图模式下数百次绕行累计产生数万个点 → 数万个段/Marker, 消息体量与
    内存都会爆掉。共线点删除后几何完全不变(折线仍在同一组直线上)。
    """
    pts = [p for p in points]
    if len(pts) < 3:
        return pts
    out = [list(pts[0])]
    for i in range(1, len(pts) - 1):
        ax, ay = out[-1]
        bx, by = pts[i]
        cx, cy = pts[i + 1]
        # 与上一个已保留点共线 → 丢弃中间点
        if abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) > eps:
            out.append([float(bx), float(by)])
    out.append([float(pts[-1][0]), float(pts[-1][1])])
    return out

def _astar_expand_budget(d_cells):
    """A* 扩展预算(格) = 直航格数 × 50, 夹在 [2 万, 20 万] 之间。

    plan_free_route(点导航/进段)与覆盖段绕行共用同一口径, 两处语义必须一致:
    无障碍时扩展量随路程近似线性, 有障碍时留出绕行余量, 同时给大图死区一个上限
    —— 一次失败搜索铺开几十万格会阻塞订阅回调几百毫秒以上。
    """
    return min(200_000, max(20_000, 50 * int(d_cells)))

def _free_component_labels(obstacle_mask):
    """空闲格的 4 邻域连通分量标记 (int32 [h, w]; 0 = 障碍格/地图外)。

    一次算完(cv2, 2.5M 格的图约几十毫秒), 之后"两点是否连通"就是 O(1) 查表 ——
    这是覆盖路径敢做"连通优先"的前提: 不预标记的话, 每个真不可达的孤岛段都要
    跑一次全预算 A* 失败搜索(纯 Python 上百毫秒), 全图模式下上千个孤岛段会把
    订阅回调阻塞几分钟。

    拿不到 cv2 时返回 None, 调用方退回"只靠 A* 预算探测可达性"的旧行为。
    """
    try:
        import cv2
    except ImportError:
        return None
    try:
        free = (~obstacle_mask).astype(np.uint8)
        n, labels = cv2.connectedComponents(free, connectivity=4)
    except Exception:
        return None
    return labels if n > 1 else None

