"""RViz 可拖拽矩形框（InteractiveMarker）：4 个角点调整大小、中心点平移。只维护框，不做规划。"""
import math

from interactive_markers import InteractiveMarkerServer
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker

from .viz import rgba

CORNER = (0.0, 0.9, 1.0, 1.0)
START = (0.1, 1.0, 0.2, 1.0)


class RegionBox:
    def __init__(self, node, header_fn, on_change, namespace='coverage_ui'):
        self.node, self.header_fn, self.on_change = node, header_fn, on_change
        self.server = InteractiveMarkerServer(node, namespace)
        self.box = None             # [x0, y0, x1, y1]
        self.start_corner = None    # 0..3；None = 离 ref 最近
        self.locked = False

    @staticmethod
    def corners(box):
        x0, y0, x1, y1 = box
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    def ensure(self, center, size, bounds=None):
        if self.box is not None:
            return
        h = size / 2.0
        cx, cy = center
        box = [cx - h, cy - h, cx + h, cy + h]
        if bounds is not None:
            bx0, by0, bx1, by1 = bounds
            box = [max(bx0, box[0]), max(by0, box[1]), min(bx1, box[2]), min(by1, box[3])]
        self.box = box
        self.draw()

    def start_index(self, ref_xy):
        if self.start_corner is not None:
            return self.start_corner
        cs = self.corners(self.box)
        return min(range(4), key=lambda k: math.hypot(cs[k][0] - ref_xy[0], cs[k][1] - ref_xy[1]))

    def cycle_start(self, ref_xy):
        self.start_corner = (self.start_index(ref_xy) + 1) % 4
        self.draw(ref_xy)

    def draw(self, ref_xy=None):
        if self.box is None:
            return
        si = self.start_index(ref_xy) if ref_xy is not None or self.start_corner is not None else -1
        for k, (x, y) in enumerate(self.corners(self.box)):
            self.server.insert(self._handle(f'c{k}', x, y, START if k == si else CORNER, 0.3), feedback_callback=self._fb)
        cx, cy = (self.box[0] + self.box[2]) / 2, (self.box[1] + self.box[3]) / 2
        self.server.insert(self._handle('center', cx, cy, (*CORNER[:3], 0.5), 0.4), feedback_callback=self._fb)
        self.server.applyChanges()

    def _handle(self, name, x, y, color, size):
        im = InteractiveMarker(header=self.header_fn(), name=name, description='', scale=size * 2.5)
        im.pose.position.x, im.pose.position.y, im.pose.position.z = float(x), float(y), 0.05
        im.pose.orientation.w = 1.0
        mk = Marker(type=Marker.CYLINDER)
        mk.scale.x = mk.scale.y = size
        mk.scale.z = 0.08
        mk.color = rgba(color)
        ctrl = InteractiveMarkerControl(interaction_mode=InteractiveMarkerControl.MOVE_PLANE, always_visible=True)
        ctrl.orientation.w = ctrl.orientation.y = 0.7071068      # 平面法向 z → xy 平面内拖动
        ctrl.markers = [mk]
        im.controls.append(ctrl)
        return im

    def _fb(self, fb):
        if self.box is None:
            return
        if self.locked:
            self.draw()                                         # 执行中不允许改框：弹回
            return
        if fb.event_type not in (fb.POSE_UPDATE, fb.MOUSE_UP):
            return
        x, y = fb.pose.position.x, fb.pose.position.y
        x0, y0, x1, y1 = self.box
        if fb.marker_name == 'center':
            dx, dy = x - (x0 + x1) / 2, y - (y0 + y1) / 2
            self.box = [x0 + dx, y0 + dy, x1 + dx, y1 + dy]
        else:
            k = int(fb.marker_name[1])
            ox, oy = self.corners(self.box)[(k + 2) % 4]
            self.box = [min(x, ox), min(y, oy), max(x, ox), max(y, oy)]
            self.start_corner = None
        if fb.event_type == fb.MOUSE_UP:
            self.draw()
            self.on_change(final=True)
        else:
            self.on_change(final=False)
