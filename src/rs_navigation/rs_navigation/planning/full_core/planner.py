# -*- coding: utf-8 -*-
"""覆盖路径规划核心 (无 ROS 依赖)

从 robot_actions/segment_planner.py 抽出"框选区域 → 覆盖路径"的全部规划逻辑,
去掉逐段发布 / 进度 / 断点 / 作业状态等执行控制部分, 增量滚动规划改为一次性算完。

对应关系 (原方法 → 本文件):
  region_callback / _regenerate_path      → CoveragePlanner.plan
  _coverage_geometry                      → _coverage_geometry
  _best_phased_s_rote / _score_geom_free_length
  _region_block_mask / connect / chord    → _region_masks
  _start_coverage_plan / _plan_worker     → _trim (一次性 advance_all)
  _finish_crossing_free_plan              → _finish_crossing_free
  _plan_initial_approach / _plan_approach_route / _row_axis_of → _plan_approach
  _compute_whole_map_polygon              → _whole_map_polygon
  _build_segments                         → build_segments
  map_state._update_plan_mask / _reload_map → set_map / _rebuild_masks

用法:
    p = CoveragePlanner(logger=print)
    p.load_map_files("map.pgm", "map.yaml")          # 或 p.set_map(occ, origin, res)
    res = p.plan(PlanRequest(region=[(x,y),...], variant=0, working_width=0.5, robot_width=0.6))
    res.path      # [[x,y],...] 避障后的覆盖路径拐点(世界坐标, 米)
"""
import math
import time
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None

from .path_planner import (Coordinateself, DetourTrimmer, compact_obstacle_detours,
                           densify_segment, inflate_mask, path_crossing_pairs,
                           plan_axial_route, plan_free_route, repair_self_crossings,
                           world_to_px)
from .plan_detour import _line_is_clear
from .coverage_geom import (_gen_edge_sweep, _pad_quad, _polygon_mask, _quad_axes,
                            _quad_for_s_rote, _region_corners, _s_rote_world,
                            collapse_short_connector_chains)
from . import map_io


@dataclass
class PlanRequest:
    region: Sequence[Sequence[float]] = ()   # 多边形顶点 [(x,y),...]; 空 = 全图模式
    variant: int = 0                          # 0~23
    edge_sweep: bool = False
    working_width: float = 2.0                # 作业宽度 = 行距 (m)
    robot_width: float = 2.5                  # 车宽 (m), 与工作宽一起决定避障安全半径
    start_pose: Optional[Tuple[float, float]] = None   # 机器人当前位置, 给出则规划进段
    extra_forbidden: Sequence[Sequence[Sequence[float]]] = ()  # 额外禁区多边形
    # 以下参数 <0 表示用默认值
    region_edge_margin: float = -1.0          # -1 = 半个作业宽
    short_run_ratio: float = 1.0
    detour_merge_tol_m: float = 0.10
    path_point_density: float = 0.1
    approach_min_dist_m: float = 0.30


@dataclass
class PlanResult:
    success: bool = False
    message: str = ""
    path: List[List[float]] = field(default_factory=list)          # 覆盖路径拐点
    approach: List[List[float]] = field(default_factory=list)      # 进段拐点(可能为空)
    region_used: List[List[float]] = field(default_factory=list)   # 实际使用的区域多边形
    whole_map: bool = False
    length_m: float = 0.0
    approach_length_m: float = 0.0
    segment_count: int = 0
    region_area_m2: float = 0.0
    clearance_r: float = 0.0
    elapsed_s: float = 0.0
    trim_report: dict = field(default_factory=dict)


def path_length(pts):
    return sum(math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
               for i in range(1, len(pts)))


def polygon_area(poly):
    if not poly or len(poly) < 3:
        return 0.0
    s = 0.0
    for i in range(len(poly)):
        x1, y1 = poly[i][0], poly[i][1]
        x2, y2 = poly[(i + 1) % len(poly)][0], poly[(i + 1) % len(poly)][1]
        s += x1 * y2 - x2 * y1
    return abs(s) * 0.5


def build_segments(path, density=0.1):
    """覆盖路径 → 段列表: 相邻两拐点为一段, 按 density 米插值 (原 _build_segments)"""
    return [densify_segment(path[i], path[i + 1], density) for i in range(len(path) - 1)]


class PlanError(Exception):
    pass


class CoveragePlanner:
    def __init__(self, logger=None):
        self._log = logger or (lambda *_: None)
        self.occ_map = None
        self.map_origin = None
        self.map_resolution = None
        self.file_obstacle_mask = None   # 地图障碍 ∪ 地图文件自带的禁区
        self.map_key = None              # 地图来源标识(文件路径+mtime), 用于缓存

    # ------------------------------------------------------------ 地图
    def load_map_files(self, pgm_path, yaml_path, use_areas_file=True):
        occ, origin, res = map_io.load_occupancy(pgm_path, yaml_path)
        polys = map_io.forbidden_polygons_from_areas_file(pgm_path) if use_areas_file else []
        self.set_map(occ, origin, res, polys)

    def set_map(self, occ_map, origin, resolution, forbidden_polys=()):
        """occ_map: int8 [h,w], 第 0 行在顶部; 0 空闲 / 100 障碍 / -1 未知"""
        self.occ_map = occ_map
        self.map_origin = [float(origin[0]), float(origin[1])]
        self.map_resolution = float(resolution)
        mask = occ_map == 100
        fm = map_io.forbidden_mask(forbidden_polys, self.map_origin,
                                   self.map_resolution, occ_map.shape)
        if fm is not None:
            mask = mask | fm
        self.file_obstacle_mask = mask
        self._log(f"地图已加载: {occ_map.shape[1]}x{occ_map.shape[0]}, "
                  f"分辨率 {self.map_resolution}, 原点 {self.map_origin}, "
                  f"禁区 {len(forbidden_polys or [])} 个")

    @property
    def map_loaded(self):
        return self.occ_map is not None

    def _whole_map_polygon(self):
        free = self.occ_map == 0
        if not free.any():
            return None
        rows = np.where(free.any(axis=1))[0]
        cols = np.where(free.any(axis=0))[0]
        r_min, r_max, c_min, c_max = int(rows[0]), int(rows[-1]), int(cols[0]), int(cols[-1])
        ox, oy = self.map_origin
        res = self.map_resolution
        h = self.occ_map.shape[0]

        def wxy(c, r):
            return (ox + c * res, oy + (h - 1 - r) * res)
        return [wxy(c_min, r_max), wxy(c_max, r_max), wxy(c_max, r_min), wxy(c_min, r_min)]

    # ------------------------------------------------------------ 入口
    def plan(self, req: PlanRequest) -> PlanResult:
        t0 = time.monotonic()
        out = PlanResult()
        try:
            self._plan(req, out)
            out.success = True
            if not out.message:
                out.message = "规划成功"
        except PlanError as e:
            out.success = False
            out.message = str(e)
            out.path, out.approach = [], []
        out.elapsed_s = round(time.monotonic() - t0, 3)
        return out

    def _plan(self, req, out):
        if not self.map_loaded:
            raise PlanError("地图未加载")
        # 参数
        self.variant = int(req.variant) % 24
        self.edge_sweep = bool(req.edge_sweep)
        self.WORKING_WIDTH = max(0.02, float(req.working_width))
        self.ROBOT_WIDTH = max(0.02, float(req.robot_width))
        self.short_run_ratio = 1.0 if req.short_run_ratio < 0 else float(req.short_run_ratio)
        self.merge_tol = 0.10 if req.detour_merge_tol_m < 0 else float(req.detour_merge_tol_m)
        self.edge_margin_param = float(req.region_edge_margin)
        self.approach_min = (0.30 if req.approach_min_dist_m < 0
                             else float(req.approach_min_dist_m))

        # 障碍掩码 = 地图障碍 ∪ 文件禁区 ∪ 请求附带禁区, 再按安全半径膨胀
        base = self.file_obstacle_mask
        extra = map_io.forbidden_mask(req.extra_forbidden, self.map_origin,
                                      self.map_resolution, self.occ_map.shape)
        if extra is not None:
            base = base | extra
        self.base_obstacle_mask = base
        if getattr(self, 'preinflated_mask', None) is not None:
            # rs_navigation 适配层已按本栈现场口径膨胀好障碍（见 full_coverage.py）。
            # 直接复用，避免二次膨胀把窄通道糊死。默认 None，原行为完全不变。
            self.clearance_r = 0.0
            self.obstacle_mask = np.asarray(self.preinflated_mask, dtype=bool)
        else:
            self.clearance_r, self.obstacle_mask = map_io.plan_mask(
                base, self.ROBOT_WIDTH, self.WORKING_WIDTH, self.map_resolution)
        out.clearance_r = round(self.clearance_r, 3)

        # 区域
        pts = [(float(p[0]), float(p[1])) for p in (req.region or [])]
        if len(pts) == 0:
            whole = self._whole_map_polygon()
            if whole is None:
                raise PlanError("全图模式失败: 地图上没有已探明的空闲区域")
            self.region_is_whole_map = True
            self.region = list(whole)
        elif len(pts) < 3:
            raise PlanError("多边形至少需要 3 个顶点(全图模式请传空多边形)")
        else:
            self.region_is_whole_map = False
            self.region = [(round(x, 2), round(y, 2)) for x, y in pts]
        out.whole_map = self.region_is_whole_map
        out.region_used = [list(p) for p in self.region]
        out.region_area_m2 = round(polygon_area(self.region), 3)

        geom, block_mask, min_run_m = self._coverage_geometry()
        path, report = self._trim(geom, block_mask, min_run_m)
        out.trim_report = report
        out.path = [[float(p[0]), float(p[1])] for p in path]
        out.length_m = round(path_length(out.path), 3)
        out.segment_count = max(0, len(out.path) - 1)

        if req.start_pose is not None:
            route = self._plan_approach((float(req.start_pose[0]), float(req.start_pose[1])),
                                        out.path)
            out.approach = [[float(p[0]), float(p[1])] for p in route]
            out.approach_length_m = round(path_length(out.approach), 3)

    # ------------------------------------------------------------ 几何
    def _region_edge_margin(self):
        m = self.edge_margin_param
        return self.WORKING_WIDTH * 0.5 if m < 0.0 else m

    def _region_masks(self):
        """→ (block, connect, chord); 全图模式返回 (None, None, None)"""
        if self.region_is_whole_map:
            return None, None, None
        poly = self.region
        margin = self._region_edge_margin()
        region = _polygon_mask(poly, self.map_origin, self.map_resolution,
                               self.obstacle_mask.shape)
        if margin > 0.0:
            region = ~inflate_mask(~region, margin, self.map_resolution)
        block = self.obstacle_mask | ~region
        islands, labels, island_cells = None, None, 0
        if cv2 is not None:
            n_labels, labels = cv2.connectedComponents((~block).astype(np.uint8), connectivity=4)
            if n_labels > 2:
                counts = np.bincount(labels.ravel())
                counts[0] = 0
                islands = labels != int(counts.argmax())
                island_cells = int(islands.sum())
                block = block | islands
        else:
            self._log("无 cv2: 跳过孤立碎片过滤与连接软掩码(路径仍不越界/不穿障)")
        chord = self.base_obstacle_mask | ~region
        connect = None
        if cv2 is not None:
            soft_out = cv2.erode((~region).astype(np.uint8),
                                 np.ones((3, 3), np.uint8)).astype(bool)
            connect = self.obstacle_mask | soft_out
            if islands is not None:
                connect = connect | ((labels != 0) & islands)
        self._log(f"区域裁剪掩码: {len(poly)} 顶点, 边界内缩 {margin:.3f}m, "
                  f"孤立碎片 {island_cells} 格")
        return block, connect, chord

    def _score_geom_free_length(self, geom, block_mask, min_run_m, sample_step=0.1):
        if not geom or len(geom) < 2:
            return 0.0
        total = cur = 0.0
        h, w = block_mask.shape
        prev_blocked = True
        for i in range(len(geom) - 1):
            ax, ay = geom[i]
            bx, by = geom[i + 1]
            n = max(2, int(math.hypot(bx - ax, by - ay) / sample_step) + 1)
            for k in range(n):
                t = k / (n - 1)
                col, row = world_to_px(ax + (bx - ax) * t, ay + (by - ay) * t,
                                       self.map_origin, self.map_resolution, h)
                blocked = (col < 0 or col >= w or row < 0 or row >= h
                           or bool(block_mask[row, col]))
                if blocked:
                    if not prev_blocked and cur >= min_run_m:
                        total += cur
                    cur = 0.0
                    prev_blocked = True
                else:
                    cur += sample_step if k > 0 else 0.0
                    prev_blocked = False
        if not prev_blocked and cur >= min_run_m:
            total += cur
        return total

    def _best_phased_s_rote(self, transformer, c4, corner, horizontal,
                            with_co, cover_width, block_mask, min_run_m):
        base_quad = _quad_for_s_rote(c4, corner, horizontal=horizontal)
        if block_mask is None:
            return _s_rote_world(transformer, base_quad, with_co, cover_width), 0.0
        u, v = _quad_axes(c4)
        inward = -1.0 if (corner in (2, 3) if horizontal else corner in (1, 2)) else 1.0
        step = v if horizontal else u
        sx, sy = inward * step[0], inward * step[1]
        best_geom, best_score, best_phi = None, -1.0, 0.0
        for phi in (0.0, with_co * 0.25, with_co * 0.5, with_co * 0.75):
            quad = [(x + sx * phi, y + sy * phi) for x, y in base_quad]
            geom = _s_rote_world(transformer, quad, with_co, cover_width)
            score = self._score_geom_free_length(geom, block_mask, min_run_m)
            if score > best_score + 1e-6:
                best_geom, best_score, best_phi = geom, score, phi
        if best_phi > 1e-9:
            self._log(f"行距相位择优: 平移 {best_phi:.2f}m, 预计区内覆盖 {best_score:.1f}m")
        return best_geom, best_phi

    def _coverage_geometry(self):
        width = self.WORKING_WIDTH
        transformer = Coordinateself()
        c4 = _region_corners(self.region)
        cl, cr, tr, _tl = c4
        if (math.hypot(cr[0] - cl[0], cr[1] - cl[1]) < 0.05
                or math.hypot(tr[0] - cr[0], tr[1] - cr[1]) < 0.05):
            raise PlanError("选中区域过小，无法生成路径")
        v = self.variant
        corner = v % 4
        block_mask, self._connect_mask, self._chord_mask = self._region_masks()
        min_run_m = 0.0
        if block_mask is not None:
            min_run_m = max(0.2, width * max(0.0, self.short_run_ratio))

        if v < 8:
            final_path, _ = self._best_phased_s_rote(
                transformer, c4, corner, horizontal=(v < 4), with_co=width,
                cover_width=None, block_mask=block_mask, min_run_m=min_run_m)
        elif v < 16:
            padded = _pad_quad(c4, width / 2.0)
            quad = [padded[(corner + k) % 4] for k in range(4)]
            final_path = transformer.o_rote(quad, width)
            if v >= 12:
                final_path = list(reversed(final_path))
        else:
            final_path, _ = self._best_phased_s_rote(
                transformer, c4, corner, horizontal=(v < 20), with_co=width * 0.5,
                cover_width=width, block_mask=block_mask, min_run_m=min_run_m)

        if v < 8 or v >= 16:
            final_path = collapse_short_connector_chains(
                final_path or [], long_run_min_m=max(3.0, width * 2.0),
                max_chain_m=max(2.0, width * 2.0))

        if self.edge_sweep and final_path:
            if block_mask is not None and self._region_edge_margin() > 0.0:
                self._log("选区边界已内缩, 贴边补扫圈落在禁行带内, 本次跳过")
            else:
                final_path = list(final_path) + _gen_edge_sweep(self.region, width, corner)

        if final_path:
            dedup = [final_path[0]]
            for p in final_path[1:]:
                if abs(p[0] - dedup[-1][0]) > 1e-9 or abs(p[1] - dedup[-1][1]) > 1e-9:
                    dedup.append(p)
            final_path = dedup
        if not final_path or len(final_path) < 2:
            raise PlanError(f"路径生成失败 (variant={v})")
        if block_mask is None:
            block_mask = self.obstacle_mask
        return [list(p) for p in final_path], block_mask, min_run_m

    # ------------------------------------------------------------ 避障裁剪
    def _trim(self, geom, block_mask, min_run_m):
        trimmer = DetourTrimmer(geom, block_mask, self.map_origin, self.map_resolution,
                                min_run_m=min_run_m, connect_mask=self._connect_mask,
                                merge_tol_m=self.merge_tol, chord_mask=self._chord_mask)
        if self.variant < 8:
            return self._finish_crossing_free(trimmer, block_mask)
        trimmer.advance_all()
        raw = trimmer.result()
        if trimmer.dropped_everything() or len(raw) < 2:
            raise PlanError("避障裁剪后路径为空 (区域全被障碍覆盖?)")
        return raw, trimmer.report()

    def _finish_crossing_free(self, trimmer, block_mask):
        trimmer.advance_all()
        raw = trimmer.result()
        if trimmer.dropped_everything() or len(raw) < 2:
            raise PlanError("弓字完整规划没有可执行覆盖路径")
        repair_mask = self._connect_mask if self._connect_mask is not None else self.obstacle_mask
        repaired = repair_self_crossings(raw, repair_mask, self.map_origin, self.map_resolution,
                                         max_rounds=40, search_span=8,
                                         axis_tol_m=0.12, axis_min_len_m=3.0)
        for _ in range(3):
            candidate, st = compact_obstacle_detours(
                repaired, block_mask, self.map_origin, self.map_resolution,
                row_tol_m=0.60, max_shift_m=5.0, max_window_points=18,
                max_window_span_m=12.0, max_extra_m=2.0)
            if not st["detours"]:
                break
            repaired = candidate
        before = len(repaired)
        collapsed = collapse_short_connector_chains(
            repaired, long_run_min_m=max(3.0, self.WORKING_WIDTH * 2.0),
            max_chain_m=max(2.0, self.WORKING_WIDTH * 2.0))
        clear = all(_line_is_clear(a, b, repair_mask, self.map_origin, self.map_resolution)
                    for a, b in zip(collapsed, collapsed[1:]))
        if len(collapsed) < before and clear:
            repaired = collapsed
        crossings = path_crossing_pairs(repaired)
        if crossings:
            raise PlanError(f"弓字路径仍有 {len(crossings)} 处自交叉，拒绝输出")

        def bad(p):
            return sum(not _line_is_clear(a, b, repair_mask, self.map_origin,
                                          self.map_resolution) for a, b in zip(p, p[1:]))
        if bad(repaired) > bad(raw):
            raise PlanError("弓字自交叉修复引入新障碍连接，拒绝输出")
        return repaired, trimmer.report()

    # ------------------------------------------------------------ 进段
    @staticmethod
    def _row_axis_of(p0, p1):
        return 'y' if abs(p1[1] - p0[1]) > abs(p1[0] - p0[0]) else 'x'

    def _plan_approach(self, src, path):
        """机器人当前位置 → 覆盖起点: 直线优先, 被挡退轴向台阶, 再退 A*"""
        if not path:
            return []
        dst = (path[0][0], path[0][1])
        straight = math.hypot(src[0] - dst[0], src[1] - dst[1])
        if straight <= self.approach_min:
            return []
        axis = self._row_axis_of(path[0], path[1]) if len(path) > 1 else 'x'
        route, reason = plan_axial_route(src, dst, self.obstacle_mask, self.map_origin,
                                         self.map_resolution, along_axis=axis)
        if route is None:
            route, reason = plan_free_route(
                src, dst, self.obstacle_mask, self.map_origin, self.map_resolution,
                snap_rings=map_io.snap_rings(self.clearance_r, self.map_resolution))
        if route is None:
            raise PlanError(f"进段规划失败({reason}): ({src[0]:.2f},{src[1]:.2f}) → 起点 "
                            f"({dst[0]:.2f},{dst[1]:.2f}) 无可行路线")
        self._log(f"进段已规划({reason}): {len(route)} 拐点 {path_length(route):.2f}m")
        return route
