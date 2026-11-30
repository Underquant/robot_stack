"""
Action Feedback 管理器 — 线程安全封装 SLAM/导航/定位的 feedback 状态
替代原先散落在 action_slam.py / action_nav.py 的模块级全局变量
"""

import threading

from .robot_state import _locked_prop


class ActionFeedbackManager:
    """Action Feedback 管理器 — 线程安全封装 SLAM/导航/定位的 feedback 状态"""

    def __init__(self):
        self._lock = threading.RLock()

        # ── SLAM Feedback ──
        self._slam_feedback_sub = None
        self._feedback_data_cache = None
        self._slam_fb_last_raw = None
        self._slam_fb_dup_count = 0

        # ── Nav Feedback ──
        self._nav_feedback_sub = None
        self._last_nav_feedback_time = 0.0
        self._nav_feedback_data_cache = None
        self._nav_fb_last_raw = None
        self._nav_fb_dup_count = 0
        self._nav_fb_count = 0
        self._nav_fb_last_log_time = 0.0

        # ── Loc Feedback ──
        self._loc_feedback_sub = None
        self._last_loc_feedback_time = 0.0
        self._loc_feedback_data_cache = None
        self._loc_fb_last_raw = None
        self._loc_fb_dup_count = 0

        # ── Timeout Callbacks ──
        self._timeout_callbacks = {}

    # ── SLAM Feedback ──

    slam_feedback_sub = _locked_prop("_slam_feedback_sub")
    feedback_data_cache = _locked_prop("_feedback_data_cache")
    slam_fb_last_raw = _locked_prop("_slam_fb_last_raw")
    slam_fb_dup_count = _locked_prop("_slam_fb_dup_count")

    # ── Nav Feedback ──

    nav_feedback_sub = _locked_prop("_nav_feedback_sub")
    last_nav_feedback_time = _locked_prop("_last_nav_feedback_time")
    nav_feedback_data_cache = _locked_prop("_nav_feedback_data_cache")
    nav_fb_last_raw = _locked_prop("_nav_fb_last_raw")
    nav_fb_dup_count = _locked_prop("_nav_fb_dup_count")
    nav_fb_count = _locked_prop("_nav_fb_count")
    nav_fb_last_log_time = _locked_prop("_nav_fb_last_log_time")

    def nav_fb_count_increment(self):
        with self._lock:
            self._nav_fb_count += 1
            return self._nav_fb_count

    # ── Loc Feedback ──

    loc_feedback_sub = _locked_prop("_loc_feedback_sub")
    last_loc_feedback_time = _locked_prop("_last_loc_feedback_time")
    loc_feedback_data_cache = _locked_prop("_loc_feedback_data_cache")
    loc_fb_last_raw = _locked_prop("_loc_fb_last_raw")
    loc_fb_dup_count = _locked_prop("_loc_fb_dup_count")

    # ── Timeout Callbacks ──

    def register_timeout_callback(self, name: str, callback):
        with self._lock:
            self._timeout_callbacks[name] = callback

    def get_timeout_callback(self, name: str):
        with self._lock:
            return self._timeout_callbacks.get(name)


action_fb = ActionFeedbackManager()