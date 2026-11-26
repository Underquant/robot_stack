"""RViz 可视化（MarkerArray / Path 构造），只负责画，不含任何逻辑。"""
import math

import numpy as np
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

COLORS = {
    'sweep': (0.12, 0.47, 0.96, 0.9), 'lateral': (0.90, 0.20, 0.20, 0.95), 'transit': (1.0, 0.55, 0.0, 0.9),
    'done': (0.15, 0.80, 0.30, 0.9), 'turn': (1.0, 0.85, 0.0, 0.9), 'active': (1.0, 0.0, 1.0, 1.0),
    'start': (0.1, 0.9, 0.2, 1.0), 'end': (0.95, 0.1, 0.1, 1.0), 'box': (1.0, 1.0, 1.0, 0.8),
    'box_ok': (0.0, 0.9, 1.0, 1.0),
}


def rgba(c):
    return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(c[3]))


def _marker(header, ns, mid, mtype, color, scale):
    m = Marker(header=header, ns=ns, id=mid, type=mtype, action=Marker.ADD)
    m.pose.orientation.w = 1.0
    m.color = rgba(color)
    m.scale.x = m.scale.y = m.scale.z = float(scale)
    return m


def lines(header, ns, mid, segments, color, width, z=0.02, dashed=False, dash=0.1):
    m = _marker(header, ns, mid, Marker.LINE_LIST, color, width)
    for seg in segments:
        seg = np.asarray(seg, float)
        for a, b in zip(seg[:-1], seg[1:]):
            if dashed:
                L = float(np.linalg.norm(b - a))
                n = max(1, int(L / dash))
                for k in range(0, n, 2):
                    p, q = a + (b - a) * k / n, a + (b - a) * min(k + 1, n) / n
                    m.points += [Point(x=float(p[0]), y=float(p[1]), z=z), Point(x=float(q[0]), y=float(q[1]), z=z)]
            else:
                m.points += [Point(x=float(a[0]), y=float(a[1]), z=z), Point(x=float(b[0]), y=float(b[1]), z=z)]
    return m


def text(header, ns, mid, xy, s, color=(1, 1, 1, 1), size=0.3, z=0.5):
    m = _marker(header, ns, mid, Marker.TEXT_VIEW_FACING, color, size)
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(xy[0]), float(xy[1]), z
    m.text = s
    return m


def plan_markers(header, plan, done_idx, box, confirmed, status_text, active_segment=None):
    """plan: boustrophedon.Plan 或 None；done_idx: 已完成的 step 数；box: [x0,y0,x1,y1] 或 None。"""
    ma = MarkerArray()
    ma.markers.append(Marker(header=header, action=Marker.DELETEALL))
    if box is not None:
        x0, y0, x1, y1 = box
        m = _marker(header, 'region', 40, Marker.LINE_STRIP, COLORS['box_ok' if confirmed else 'box'], 0.06)
        m.points = [Point(x=float(x), y=float(y), z=0.04) for x, y in
                    ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))]
        ma.markers.append(m)
        hint = '已规划' if confirmed else '拖动角点/中心调整  →  cov plan'
        ma.markers.append(text(header, 'region', 41, (x0, y1 + 0.35), f'{x1 - x0:.1f} x {y1 - y0:.1f} m  {hint}',
                               size=0.28, z=0.3))
    if plan is not None:
        by = {'sweep': [], 'lateral': [], 'transit': [], 'done': []}
        turns = []
        for k, s in enumerate(plan.steps):
            if s.kind == 'turn':
                if k >= done_idx:
                    turns.append(s.points[0])
                continue
            by['done' if k < done_idx else s.kind].append(s.points)
        ma.markers.append(lines(header, 'sweep', 1, by['sweep'], COLORS['sweep'], 0.04))
        ma.markers.append(lines(header, 'lateral', 2, by['lateral'], COLORS['lateral'], 0.05))
        ma.markers.append(lines(header, 'transit', 3, by['transit'], COLORS['transit'], 0.03, dashed=True))
        ma.markers.append(lines(header, 'done', 4, by['done'], COLORS['done'], 0.06))
        tp = _marker(header, 'turns', 5, Marker.SPHERE_LIST, COLORS['turn'], 0.09)
        tp.points = [Point(x=float(p[0]), y=float(p[1]), z=0.03) for p in turns]
        ma.markers.append(tp)
        for mid, (xy, key, shape, label) in enumerate([(plan.start_corner, 'start', Marker.SPHERE, 'START'),
                                                       (plan.end_corner, 'end', Marker.CUBE, 'END')], start=10):
            m = _marker(header, 'endpoints', mid, shape, COLORS[key], 0.3)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(xy[0]), float(xy[1]), 0.15
            ma.markers.append(m)
            ma.markers.append(text(header, 'endpoints', mid + 10, xy, label, COLORS[key], 0.35, 0.6))
    if active_segment is not None:
        ma.markers.append(lines(header, 'active', 6, [active_segment], COLORS['active'], 0.07, z=0.05))
    if status_text and box is not None:
        ma.markers.append(text(header, 'info', 30, (box[0], box[1] - 0.5), status_text, size=0.25, z=0.3))
    return ma


def path_msg(header, points, fixed_heading=None):
    pts = np.asarray(points, float)
    path = Path(header=header)
    for k, p in enumerate(pts):
        if fixed_heading is not None:
            h = fixed_heading
        else:
            q = pts[min(k + 1, len(pts) - 1)] - pts[max(k - 1, 0)]
            h = math.atan2(q[1], q[0])
        ps = PoseStamped(header=header)
        ps.pose.position.x, ps.pose.position.y = float(p[0]), float(p[1])
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
        path.poses.append(ps)
    return path
