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
# 本文件由 path_planner.py 拆出（2026-09-13）：纯几何/坐标换算，无 ROS 依赖。
# 原 path_planner.py 保留同名转出，外部 import 路径不变。
import math
import numpy as np


class Coordinateself:
    #--------------------------------------------------------------------------
    # 坐标转换函数
    def transform(self, points):
        """
        将给定的4个坐标点进行坐标系转换
        参数:
        points (list): 包含4个坐标点的列表, 例如 [(3,6),(18,5),(19,28),(4,25)]
        返回:
        list: 转换后的4个坐标点, 以及旋转角度
        """
        p0 = np.array(points[0], dtype=float)
        # 平移到 p0 为原点
        b = np.array(points, dtype=float) - p0
        # 计算旋转角度: 让 p0→p1 对齐 +x 轴
        theta = -math.atan2(float(b[1, 1]), float(b[1, 0]))
        # 旋转矩阵 [[cos, -sin], [sin, cos]] 一次应用于全部点
        cos_t, sin_t = math.cos(theta), math.sin(theta)
        c = b @ np.array([[cos_t, sin_t], [-sin_t, cos_t]])
        return [tuple(p) for p in c], theta
    #--------------------------------------------------------------------------
    # 回转函数，再转换回来
    def back_transform(self, points, angle):
        """
        将给定的坐标点列表绕原点旋转一定角度
        """
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        return [(x * cos_a - y * sin_a, x * sin_a + y * cos_a) for x, y in points]
    #--------------------------------------------------------------------------
    # 更具坐标生成直线方程函数
    @staticmethod
    def calculate_slope_intercept(point1, point2):
        """
        根据两点坐标计算直线方程的斜率和截距

        Args:
            point1: 第一个点的坐标 (x1, y1)
            point2: 第二个点的坐标 (x2, y2)

        Returns:
            (slope, intercept): 斜率和截距组成的元组
                                 竖线时斜率为无穷大，截距为 x 坐标均值
        """
        x1, y1 = point1
        x2, y2 = point2
        dx = x2 - x1
        # 浮点容差: 旋转后 x 坐标差可能为 1e-15 而非精确 0
        if abs(dx) < 1e-6:
            slope = float('inf')                         # 竖线 x = const
            intercept = (x1 + x2) / 2.0                  # 取均值，抗浮点抖动
        else:
            slope = (y2 - y1) / dx
            intercept = y1 - slope * x1
        return slope, intercept

    def calculate_line_equations(self, points):
        """
        计算多边形各边的直线方程（斜率-截距形式）

        Args:
            points: 多边形顶点列表，每个元素为 (x, y) 坐标元组

        Returns:
            直线方程列表，每个元素为 (slope, intercept) 元组，
            包含所有相邻顶点间的直线方程以及首尾顶点间的闭合边方程
        """
        line_equations = []
        for i in range(len(points) - 1):
            line_equations.append(self.calculate_slope_intercept(points[i], points[i + 1]))
        line_equations.append(self.calculate_slope_intercept(points[-1], points[0]))
        return line_equations
    #--------------------------------------------------------------------------
    # 选择方程求x点函数
    def calculate_x_coordinate(self, slope, intercept, known_y):
        """
        计算已知y对应的x坐标。
        垂直线 (slope=inf): x 固定为 intercept
        水平线 (slope=0):  返回 None (无唯一x), 调用方需自行处理
        普通线: x = (y - b) / k
        """
        if math.isinf(slope):
            return intercept
        if abs(slope) < 1e-8:
            return None
        return (known_y - intercept) / slope

    def move_horizontally(self, line_equations, with_co, y_plass, limit3, limit4, points=None,
                          cover_width=None):
        """
        水平移动生成路径点。
        points: transform 后的 4 个顶点, 用于 small_quad_xiao 判断内部方向。
        cover_width: 磨盘实际宽度; 默认等于行距 with_co。错位光栅等"行距 ≠ 磨盘宽"
                     的方案必须显式传入, 否则收边余量算错。
        """
        # 偏移 (用重心判断内部方向, 不依赖索引顺序)
        line_equation = self.small_quad_xiao(line_equations, with_co, points=points)
        l2 = line_equation[1]  # 垂直线 x=45.06
        l3 = line_equation[2]  # 水平线 y=30.06
        l4 = line_equation[3]  # 垂直线 x=-0.06
        
        x2_list, x3_list, x4_list = [], [], []

        # 判断 l3 是否水平线 (slope=0) — 水平顶边不能用 calculate_x_coordinate
        l3_horizontal = abs(l3[0]) < 1e-8

        # 行距 with_co 与实际磨盘宽度 cover 可能不同 (错位交错光栅: 行距 = 磨盘宽/2)。
        # 末行收边余量必须按磨盘实际宽度算, 否则远端会留漏磨条带。
        cover = with_co if cover_width is None else cover_width

        if limit3 < limit4:
            while y_plass < limit4:
                x_4 = self.calculate_x_coordinate(l4[0], l4[1], y_plass)

                if y_plass < limit3 and y_plass < limit4:
                    x_2 = self.calculate_x_coordinate(l2[0], l2[1], y_plass)
                    if x_2 is not None:
                        x2_list.append((x_2, y_plass))
                elif l3_horizontal:
                    # 水平顶边: 没有唯一 x, 用左右边闭合后终止
                    x_2 = self.calculate_x_coordinate(l2[0], l2[1], y_plass)
                    if x_2 is not None and x_4 is not None:
                        x3_list.append((x_2, y_plass))
                        x4_list.append((x_4, y_plass))
                    break
                else:
                    x_3 = self.calculate_x_coordinate(l3[0], l3[1], y_plass)
                    if x_3 is not None and x_4 is not None:
                        if x_3 >= x_4:
                            x3_list.append((x_3, y_plass))
                        else:
                            x3_list.append((x_4, y_plass))
                            x4_list.append((x_4, y_plass))
                            break

                if x_4 is not None:
                    x4_list.append((x_4, y_plass))
                # 推进到下一行。末行若够不到远端, 就把末行落在 limit4 - cover/2,
                # 让磨盘右缘恰好贴齐边界, 消除远端漏磨条带 (首行本就是 cover/2 起,
                # 首末对称)。
                # 但收边行与上一行不足半个磨盘宽时不再补: 那一带已被上一行压住一半
                # 以上, 补上去等于同一带磨两遍, App 上还会多出一根几乎重合的线
                # (现场"3 条很近")。此时末行就停在上一行, 远端最多留 < cover/2 的条带。
                nxt = y_plass + with_co
                if nxt >= limit4:
                    tail = limit4 - cover / 2.0
                    if tail - y_plass >= cover / 2.0:
                        nxt = tail
                y_plass = nxt

        else:
            while y_plass < limit3:
                x_2 = self.calculate_x_coordinate(l2[0], l2[1], y_plass)

                if y_plass < limit4 and y_plass < limit3:
                    x_4 = self.calculate_x_coordinate(l4[0], l4[1], y_plass)
                    if x_4 is not None:
                        x4_list.append((x_4, y_plass))
                elif l3_horizontal:
                    # 水平顶边: 没有唯一 x, 用左右边闭合后终止
                    x_4 = self.calculate_x_coordinate(l4[0], l4[1], y_plass)
                    if x_2 is not None and x_4 is not None:
                        x3_list.append((x_2, y_plass))
                        x2_list.append((x_2, y_plass))
                    break
                else:
                    x_3 = self.calculate_x_coordinate(l3[0], l3[1], y_plass)
                    if x_3 is not None and x_2 is not None:
                        if x_3 <= x_2:
                            x3_list.append((x_3, y_plass))
                        else:
                            x3_list.append((x_2, y_plass))
                            x2_list.append((x_2, y_plass))
                            break

                if x_2 is not None:
                    x2_list.append((x_2, y_plass))
                # 推进到下一行 (与上面 limit4 分支同策略: 收边行与上一行不足
                # 半个磨盘宽时不补, 避免同带磨两遍 / 多出一根几乎重合的线)
                nxt = y_plass + with_co
                if nxt >= limit3:
                    tail = limit3 - cover / 2.0
                    if tail - y_plass >= cover / 2.0:
                        nxt = tail
                y_plass = nxt
        
        # 修复返回值：返回完整的三个列表
        return x2_list, x3_list, x4_list
    #--------------------------------------------------------------------------
    def small_quad(self, line_equations, with_co, points=None):
        """O 型路径用 — 向内偏移, 重心判方向。
        等价于 small_quad_xiao(width=with_co*2)，偏移量 = with_co。"""
        return self.small_quad_xiao(line_equations, with_co * 2, points=points)

    def small_quad_xiao(self, line_equations, with_c, points=None):
        """
        将四边形 4 条边向内偏移 with_c/2。
        用重心判断"内部"方向 — 不依赖索引顺序, 任意多边形朝向都正确。
        """
        if not line_equations or len(line_equations) != 4:
            return []

        half = with_c / 2.0
        offsets = []

        # 重心 → 每条边的内部方向参照点
        if points is not None and len(points) == 4:
            cx = sum(p[0] for p in points) / 4.0
            cy = sum(p[1] for p in points) / 4.0
        else:
            # 无 points 时回退: 用 p2+p3 的中点 (一般的凸四边形都适用)
            # 但这不可靠, 尽量传 points
            cx, cy = None, None

        for i, (slope, intercept) in enumerate(line_equations):
            try:
                # ---- 垂直线 (x = const) ----
                if math.isinf(slope):
                    if cx is not None:
                        sign = 1.0 if cx > intercept else -1.0
                    else:
                        # 回退: 边 1 假设内部在左, 边 3 假设内部在右
                        sign = -1.0 if i == 1 else 1.0
                    off = sign * half
                    offsets.append(off)
                    continue

                # ---- 水平线 (y = const) ----
                if abs(slope) < 1e-8:
                    if cy is not None:
                        sign = 1.0 if cy > intercept else -1.0
                    else:
                        sign = 1.0 if i == 0 else -1.0
                    off = sign * half
                    offsets.append(off)
                    continue

                # ---- 斜线: y = kx + b  ⇔  kx - y + b = 0 ----
                angle = math.atan(slope)
                cos_a = math.cos(angle)
                if abs(cos_a) < 1e-8:
                    cos_a = 1e-8 if cos_a > 0 else -1e-8

                if cx is not None and cy is not None:
                    # 重心代入 kx - y + b → >0 在一侧, <0 在另一侧
                    v_cent = slope * cx - cy + intercept
                    sign = -1.0 if v_cent > 0 else 1.0
                else:
                    sign = 1.0 if i <= 1 else -1.0

                off = sign * abs(half / cos_a)
                offsets.append(off)
            except Exception:
                offsets.append(0.0)

        out = []
        for i, (slope, intercept) in enumerate(line_equations):
            new_b = intercept + offsets[i]
            out.append((slope, new_b))
        return out
    #--------------------------------------------------------------------------


    # 计算了两条直线的交点 (支持垂直/水平/平行)
    def find_Xpoint(self, line1, line2):
        m1, b1 = line1
        m2, b2 = line2

        # 两条都是垂直线 → 平行，无交点
        if math.isinf(m1) and math.isinf(m2):
            return None

        # 线1 垂直: x = b1
        if math.isinf(m1):
            x = b1
            y = m2 * x + b2
            return (x, y)

        # 线2 垂直: x = b2
        if math.isinf(m2):
            x = b2
            y = m1 * x + b1
            return (x, y)

        # 平行 (包括两条水平线 m1=m2=0)
        if abs(m1 - m2) < 1e-10:
            return None

        # 普通情况
        x = (b2 - b1) / (m1 - m2)
        y = m1 * x + b1
        return (x, y)


    def intersection_points(self, line_equations, with_co):
        """计算4条线的交点 (支持垂直/水平线)"""
        b = []
        for i in range(len(line_equations) - 1):
            pt = self.find_Xpoint(line_equations[i], line_equations[i + 1])
            if pt is None:
                pt = (0.0, 0.0)  # 兜底 (平行边不应出现在合法四边形中)
            b.append(pt)

        # 最后一条线与第一条线的交点
        pt = self.find_Xpoint(line_equations[-1], line_equations[0])
        if pt is None:
            pt = (0.0, 0.0)
        b.append(pt)

        # 第四个角点的偏移补偿 (垂直边 sin(atan(inf)) = 1, 水平边 = 0)
        m3 = line_equations[3][0]
        if math.isinf(m3):
            sin_val = 1.0
        elif abs(m3) < 1e-8:
            sin_val = 0.0
        else:
            sin_val = abs(math.sin(math.atan(m3)))
        if sin_val < 1e-8:
            offset = 0.0
        else:
            offset = abs(with_co / sin_val)
        c = (b[3][0] + offset, b[3][1])
        b.reverse()
        b.append(c)
        return b
    
    def loop (self,line_equations,with_co):
        # 遍历回环收割路径，由外向内逐圈内缩，直到作业宽度铺满
        #
        # intersection_points 每圈返回 5 点: [p3,p2,p1,p0, 跨到内圈的入点]。
        # 必须整组保留 —— 只取其中 2 点会丢掉本圈的收边, 内圈尺寸恰为作业宽度
        # 时路径会退化成一条直线。
        c=[]
        equ = line_equations
        w_prev = h_prev = float('inf')
        for _ in range(1000):
            equ_i = self.small_quad(equ, with_co)
            b = self.intersection_points(equ_i, with_co)
            quad = b[:4]
            w = max(p[0] for p in quad) - min(p[0] for p in quad)
            h = max(p[1] for p in quad) - min(p[1] for p in quad)
            # 内圈某边收缩到 0, 或尺寸不再变小(已越过中心开始翻转) → 结束
            if w <= 0 or h <= 0 or w >= w_prev or h >= h_prev:
                break
            c.extend(b)
            w_prev, h_prev = w, h
            equ = equ_i
        return c
    
    def complete_path(self,list_a, list_b):
        # 传入2个列表生成一个s 型路径
        new_list = []
        new_list.append(list_a[0])
        for i in range(1, len(list_a), 2):
            new_list.extend(list_b[i-1:i+1])
            new_list.extend(list_a[i:i+2])
        if len(list_a) % 2 == 1:
            new_list.append(list_b[-1])
        return new_list


    # 直接生成s型路径--------------------------------------------------------------------------------------
    def s_rote(self, or_points, working_wide, cover_width=None):
        """
        生成 S 型 (牛耕) 覆盖路径。

        参数:
            or_points:  4个角点 [(x1,y1), (x2,y2), (x3,y3), (x4,y4)], 顺时针或逆时针
            working_wide: 行距 (米/像素, 取决于输入坐标系)
            cover_width: 磨盘实际宽度, 默认 = working_wide (行距); 收边行余量用它计算
        返回:
            (path_points, angle_for_back): 路径拐点列表 和 回转角度
        """
        with_co = working_wide
        y_plass = working_wide / 2
        points, angel_for_back = self.transform(or_points)

        # ---- 处理多边形在基线下方的情况 ----
        # transform 把 p0→p1 放在 +x 轴, 但 p2/p3 可能在 x 轴下方 (y<0)
        # move_horizontally 只能向 +y 扫描, 所以需要上下翻转
        flipped = False
        if points[2][1] < 0 and points[3][1] < 0:
            points = [(x, -y) for x, y in points]
            flipped = True
        # --------------------------------------------------------

        line_equations = self.calculate_line_equations(points)
        limit3y = points[2][1]
        limit4y = points[3][1]
        x2_list, x3_list, x4_list = self.move_horizontally(line_equations, with_co, y_plass, limit3y, limit4y, points=points, cover_width=cover_width)

        # 获取每个列表的长度
        len_list2 = len(x2_list)
        len_list4 = len(x4_list)

        # 兜底: 空结果不崩溃
        if len_list2 == 0 and len_list4 == 0:
            return [], angel_for_back

        if len_list4 > len_list2:
            list_he = x2_list + x3_list
            list_max = x4_list
        else:
            list_he = x4_list + x3_list
            list_max = x2_list

        if len(list_max) == 0:
            return [], angel_for_back

        list5 = self.complete_path(list_max, list_he)

        # 翻转回原坐标系
        if flipped:
            list5 = [(x, -y) for x, y in list5]

        return list5, angel_for_back
    # 直接生成s型路径--------------------------------------------------------------------------------------


    # 直接生成o型路径------------------------------------------------------------------------------------
    def o_rote(self,or_points,with_co):
        points,angel_for_back = self.transform(or_points)

        line_equations = self.calculate_line_equations(points)

        p =self.loop (line_equations,with_co)
        dx = float(or_points[0][0] )
        dy = float(or_points[0][1] ) 
        # 旋转，平移
        po = self.back_transform(p, -angel_for_back)
        path_list  = [(ax + dx, ay + dy) for ax, ay in po ]

        return path_list 

def world_to_px(wx, wy, origin, resolution, height):
    """世界坐标 → 像素 (col, row), floor 物理归属语义"""
    ox, oy = origin
    col = int(math.floor((wx - ox) / resolution + 1e-9))
    row = int(math.floor(height - 1 - (wy - oy) / resolution + 1e-9))
    return col, row

def px_center_world(col, row, origin, resolution, height):
    """像素格中心 → 世界坐标 (与 floor 归属语义配套)"""
    ox, oy = origin
    return (ox + (col + 0.5) * resolution,
            oy + (height - 1 - row - 0.5) * resolution)


def densify_segment(p0, p1, density):
    """相邻两点 → 段内密化点列 (含首末, 至少 2 点), 步长约 density 米

    步长由调用方给, 不能写死: 覆盖路径分段用可配的 path_point_density, 下发
    /global_path 用固定 0.05 (对齐执行端 _start_go_to) —— 两处口径不同, 共用的是
    "怎么插"而不是"插多密"。原先这段在 segment_planner._build_segments /
    _append_segment / nav_server._publish_segment 各写一遍(前两处逐字相同),
    改一处就会让同一段在不同入口下密度不一致。
    """
    p0 = np.array(p0, dtype=float)
    p1 = np.array(p1, dtype=float)
    dist = float(np.linalg.norm(p1 - p0))
    n_pts = max(2, int(dist / density) + 1)
    t = np.linspace(0, 1, n_pts)[:, np.newaxis]
    seg = p0 + (p1 - p0) * t
    return [(float(x), float(y)) for x, y in seg]


def compact_collinear_points(points, tol_m=1e-6):
    """Remove interior points that add no shape to a straight path leg.

    Coverage legs are densified for historical consumers, while the path
    follower only consumes the first and last pose of each published leg.
    Keep the original list whenever an interior point bends the leg.
    """
    pts = [(float(p[0]), float(p[1])) for p in points]
    if len(pts) <= 2:
        return pts
    x0, y0 = pts[0]
    x1, y1 = pts[-1]
    dx, dy = x1 - x0, y1 - y0
    length = math.hypot(dx, dy)
    if length <= tol_m:
        return pts
    ux, uy = dx / length, dy / length
    for x, y in pts[1:-1]:
        rx, ry = x - x0, y - y0
        cross = abs(-rx * uy + ry * ux)
        along = rx * ux + ry * uy
        if cross > tol_m or along < -tol_m or along > length + tol_m:
            return pts
    return [pts[0], pts[-1]]

