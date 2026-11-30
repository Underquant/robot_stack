# -*- coding: utf-8 -*-
"""地图状态 Mixin — nav_server(点选导航) 与 segment_planner(覆盖路径) 共用的地图块

两个节点都要: 订阅 loc_server 在切换地图(0x1407)时下发的 /map_file + /map_yaml,
按 mtime 热重载(改图 / 新增删除禁区), 并按车宽/工作宽重建规划掩码。此前是两份近乎
逐字重复的实现(字段、两对回调、掩码重建、热重载判据), 任一侧改了口径另一侧不会跟着
变 —— 与 map_store 抽出 load_occupancy/plan_mask 是同一个理由, 只是这次抽的是节点侧
的状态与回调。

**载图动作本身不在这里**: 两边的日志、异常策略与派生量都不同(nav_server 失败只记错
误并置 map_loaded=False, segment_planner 失败会向上抛; 后者还要重算全图包围盒), 故
用 _reload_map() 钩子交给各自实现。

用法(在 __init__ 里, 发布者/订阅者创建顺序不受影响):
    self._init_map_state()            # 字段 + 车宽/工作宽默认值
    self._init_map_subscriptions()    # 4 个订阅 (地图三件套的路径 + 车宽/工作宽)
"""
from std_msgs.msg import Float32, String

from .map_store import map_mtime, plan_mask, snap_rings
from .protocol import (LATCHED_QOS, TOPIC_MAP_FILE, TOPIC_MAP_YAML,
                       TOPIC_ROBOT_WIDTH, TOPIC_WORKING_WIDTH)


class MapStateMixin:
    """栅格地图状态: 载图触发的热重载 + 规划掩码重建(与 map_store 同一份口径)

    混入方须实现 _reload_map(); 可覆写 _invalidate_mask_caches()。
    """

    def _init_map_state(self, robot_width: float = 2.5, working_width: float = 2.0):
        self.MAP_FILE = ''
        self.YAML_FILE = ''
        self.map_resolution = None
        self.map_origin = None
        self.obstacle_mask = None           # True=不可通行: (障碍 ∪ 分区禁区) 按安全半径膨胀后
        self.base_obstacle_mask = None      # 膨胀前的原始掩码, 车宽/工作宽变更时重算用
        self.clearance_r = 0.0              # 安全半径(m), 由 plan_mask 依车宽/工作宽算出;
                                            # 仅供 _snap_rings(区域边缘内缩已与之解耦)
        self.map_loaded = False
        self._map_mtime = 0.0               # 已加载 pgm/yaml/分区 json 的最新 mtime(热重载判据)
        self.ROBOT_WIDTH = robot_width      # 车宽/工作宽 (0x1507): 决定避障安全半径
        self.WORKING_WIDTH = working_width

    def _init_map_subscriptions(self):
        """订阅地图路径(0x1407 切换地图时由 loc_server 下发)与车宽/工作宽(0x1507)

        地图两条用 TRANSIENT_LOCAL(与 loc_server 发布侧同 QoS): 本节点后于 loc_server
        启动(ROS 栈整体重启)时也能立刻拿到最后一次下发的地图路径, 否则永久停在
        "地图未加载"(详见 protocol.LATCHED_QOS)。
        """
        self.create_subscription(String, TOPIC_MAP_FILE, self._map_file_cb, LATCHED_QOS)
        self.create_subscription(String, TOPIC_MAP_YAML, self._map_yaml_cb, LATCHED_QOS)
        self.create_subscription(Float32, TOPIC_ROBOT_WIDTH, self._rw_cb, 10)
        self.create_subscription(Float32, TOPIC_WORKING_WIDTH, self._ww_cb, 10)

    def _map_file_cb(self, msg):
        if msg.data and msg.data != self.MAP_FILE:
            self.MAP_FILE = msg.data
            if self.YAML_FILE:
                self._reload_map()

    def _map_yaml_cb(self, msg):
        if msg.data and msg.data != self.YAML_FILE:
            self.YAML_FILE = msg.data
            if self.MAP_FILE:
                self._reload_map()

    def _rw_cb(self, msg):
        """车宽(0x1507) → 立刻按新半径重建规划掩码, 并通知派生几何作废"""
        w = max(0.02, msg.data)
        if w == self.ROBOT_WIDTH:
            return
        self.ROBOT_WIDTH = w
        self._update_plan_mask()
        self._on_plan_geometry_changed()

    def _ww_cb(self, msg):
        """作业宽度(0x1507) → 同上; 它同时决定行距, 已生成的路径必须按新值重算"""
        w = max(0.02, msg.data)
        if w == self.WORKING_WIDTH:
            return
        self.WORKING_WIDTH = w
        self._update_plan_mask()
        self._on_plan_geometry_changed()

    def _on_plan_geometry_changed(self):
        """车宽/工作宽变更后的钩子(默认空操作)

        掩码已在 [_update_plan_mask] 里重建, 但"由宽度派生的几何"是否要立即重算由
        混入方决定: segment_planner 的路径行距/边界内缩/绕障半径都取自这两个值,
        不重算就会出现"改了宽度, 地图上的路径一点没变"(见其重写实现)。
        """

    def _update_plan_mask(self):
        """重建规划用掩码 = 膨胀(障碍 ∪ 禁区); 安全半径与膨胀口径见 map_store.plan_mask"""
        if self.base_obstacle_mask is None:
            self.obstacle_mask = None
            return
        self.clearance_r, self.obstacle_mask = plan_mask(
            self.base_obstacle_mask, self.ROBOT_WIDTH, self.WORKING_WIDTH,
            self.map_resolution)
        self._invalidate_mask_caches()

    def _invalidate_mask_caches(self):
        """规划掩码变更后作废节点自己的派生缓存(默认无; 见 segment_planner 的实现)"""

    def _snap_rings(self):
        return snap_rings(self.clearance_r, self.map_resolution)

    def _refresh_map_if_changed(self):
        """地图文件被 /map/erase 等接口原地改写后, 按 mtime 热重载障碍栅格

        /map_file、/map_yaml 只在路径字符串变化时回调, 同图改图不会触发重新加载;
        不重载则新加的障碍不参与规划, 路径照样穿过去。
        判据含 map_areas.json: App 里新画/删除禁区后也要重载(见 map_store.map_mtime)。
        """
        if not self.map_loaded:
            return
        mt = map_mtime(self.MAP_FILE, self.YAML_FILE)
        if mt and mt != self._map_mtime:
            self.get_logger().info(
                f"检测到地图文件变更(mtime {self._map_mtime:.0f} → {mt:.0f})，热重载障碍栅格")
            self._reload_map()

    def _reload_map(self):
        """载图动作(由混入方实现: nav_server / segment_planner 各自的 _reload_map)"""
        raise NotImplementedError
