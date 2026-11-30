"""Contract tests for the pure segment-end speed profile."""

import importlib.util
import math
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PATH_UTILS = (
    ROOT / "sbRosPackage/robot_path_follower/robot_path_follower/path_utils.py"
)
PATH_FOLLOWER = (
    ROOT / "../../Common/python/sbkit/ros_pkg/robot_path_follower/robot_path_follower/path_follower.py"
)
LOCAL_PATH_FOLLOWER = (
    ROOT / "sbRosPackage/robot_path_follower/robot_path_follower/path_follower.py"
)
REGION_SERVER = (
    ROOT / "sbRosPackage/robot_actions/robot_actions/servers/region_server.py"
)
ACTION_BASE = ROOT / "sbRosPackage/robot_actions/robot_actions/base.py"


def _load_path_utils():
    spec = importlib.util.spec_from_file_location("path_utils_test", PATH_UTILS)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.PathUtils


class SegmentEndSpeedProfileTest(unittest.TestCase):
    def setUp(self):
        self.utils = _load_path_utils()
        self.scale = self.utils.segment_end_speed_scale

    def test_constant_speed_outside_decel_window(self):
        self.assertEqual(self.scale(0.15, 0.15, 0.35), 1.0)
        self.assertEqual(self.scale(0.50, 0.15, 0.35), 1.0)

    def test_linear_ramp_to_minimum_at_endpoint(self):
        self.assertAlmostEqual(self.scale(0.075, 0.15, 0.35), 0.675)
        self.assertAlmostEqual(self.scale(0.0, 0.15, 0.35), 0.35)
        self.assertAlmostEqual(self.scale(-0.01, 0.15, 0.35), 0.35)

    def test_zero_distance_disables_ramp(self):
        self.assertEqual(self.scale(0.0, 0.0, 0.35), 1.0)
        self.assertEqual(self.scale(0.01, -1.0, 0.35), 1.0)

    def test_non_finite_inputs_fall_back_to_constant_speed(self):
        self.assertEqual(self.scale(float("nan"), 0.15, 0.35), 1.0)
        self.assertEqual(self.scale(0.1, float("inf"), 0.35), 1.0)

    def test_node_declares_and_applies_profile(self):
        source = PATH_FOLLOWER.read_text(encoding="utf-8")
        self.assertIn("declare_parameter('turn_decel_dist_m', 0.30)", source)
        self.assertIn("declare_parameter('turn_decel_min_scale', 0.22)", source)
        self.assertIn("turn_decel_scale = PathUtils.segment_end_speed_scale(", source)
        self.assertIn("float(v) * lat_scale * turn_decel_scale", source)

    def test_row_entry_requires_cross_and_heading_closure(self):
        source = PATH_FOLLOWER.read_text(encoding="utf-8")
        self.assertIn("declare_parameter('row_entry_cross_m', 0.010)", source)
        self.assertIn("declare_parameter('row_entry_accept_m', 0.005)", source)
        self.assertIn("declare_parameter('row_entry_heading_deg', 1.0)", source)
        self.assertIn("if abs(cross) > self.row_entry_cross:", source)
        self.assertIn("elif phase == 'line_rotating':", source)
        self.assertIn("elif phase == 'line_hold':", source)
        self.assertIn("self._row_entry_cross()", source)
        self.assertIn("self._row_entry_retries < 3", source)

    def test_odom_offset_preserves_localization_source_timestamp(self):
        source = (
            ROOT.parent
            / "hl_ws/boustrophedon_navigation/"
            "boustrophedon_navigation/odom_offset.py"
        ).read_text(encoding="utf-8")
        self.assertIn("out.header.stamp = t.header.stamp", source)
        self.assertNotIn("out.header.stamp = now.to_msg()", source)

    def test_pose_lag_compensation_uses_signed_wheel_motion(self):
        fn = self.utils.compensate_pose_lag
        self.assertEqual(
            fn(1.0, 2.0, 0.0, 0.10, 0.0, 0.50, 0.6, 0.12),
            (1.05, 2.0, 0.0, 0.05),
        )
        x, y, yaw, distance = fn(
            0.0, 0.0, 0.0, 0.10, 0.20, 0.50, 0.6, 0.12)
        self.assertAlmostEqual(x, 0.049937, delta=1e-5)
        self.assertAlmostEqual(y, 0.002499, delta=1e-5)
        self.assertAlmostEqual(yaw, 0.10, delta=1e-6)
        self.assertAlmostEqual(distance, 0.05, delta=1e-6)

    def test_pose_lag_compensation_is_bounded_and_inactive_when_still(self):
        fn = self.utils.compensate_pose_lag
        self.assertEqual(
            fn(0.0, 0.0, 0.0, 0.40, 0.0, 1.0, 0.6, 0.12),
            (0.12, 0.0, 0.0, 0.12),
        )
        self.assertEqual(
            fn(1.0, 2.0, 0.3, 0.0, 0.0, 0.5, 0.6, 0.12),
            (1.0, 2.0, 0.3, 0.0),
        )

    def test_follower_declares_and_applies_pose_lag_compensation(self):
        source = LOCAL_PATH_FOLLOWER.read_text(encoding="utf-8")
        self.assertIn("declare_parameter('pose_lag_comp_enabled', True)", source)
        self.assertIn("declare_parameter('pose_lag_comp_max_s', 0.60)", source)
        self.assertIn("declare_parameter('pose_lag_comp_max_m', 0.12)", source)
        self.assertIn("PathUtils.compensate_pose_lag(", source)

    def test_long_straight_low_confidence_window_and_checkpoint_contract(self):
        follower = LOCAL_PATH_FOLLOWER.read_text(encoding="utf-8")
        region = REGION_SERVER.read_text(encoding="utf-8")
        base = ACTION_BASE.read_text(encoding="utf-8")
        self.assertIn(
            "declare_parameter('long_straight_low_conf_enabled', True)", follower)
        self.assertIn(
            "declare_parameter('long_straight_min_length_m', 20.0)", follower)
        self.assertIn(
            "declare_parameter('long_straight_checkpoint_margin_m', 6.0)",
            follower)
        self.assertIn(
            "declare_parameter('long_straight_low_conf_raw_threshold', 1.8)",
            follower)
        self.assertIn("'/lightning/confidence'", follower)
        self.assertIn("'/lightning/loc_status'", follower)
        self.assertIn("_loc_confidence_cb", follower)
        self.assertIn("ndt_low_confidence", follower)
        self.assertIn("_loc_status_following_dr()", follower)
        self.assertIn("status_ready", follower)
        self.assertIn(
            "_long_straight_checkpoint_confidence_ready()", follower)
        self.assertIn("等待长直线端点高置信", follower)
        self.assertIn("declare_parameter('long_straight_heading_align_tau_s', 4.0)",
                      follower)
        self.assertIn(
            "declare_parameter('long_straight_low_conf_exit_raw_threshold', 2.0)",
            follower)
        self.assertIn("long_straight_max_segment_dev_m", follower)
        self.assertIn("long_straight_transition_s", follower)
        self.assertIn("align_cross_over_budget", follower)
        self.assertIn("_low_observability_guidance", follower)
        self.assertIn("low_observability=low_obs", follower)
        control = (
            ROOT / "sbRosPackage/robot_path_follower/robot_path_follower/"
            "control_law.py"
        ).read_text(encoding="utf-8")
        self.assertIn("low_observability=False", control)
        self.assertIn("not low_observability", control)
        self.assertIn("long_straight_observability_safe(", follower)
        self.assertIn('"long_straight_safe": long_straight_safe', follower)
        self.assertIn("_LONG_STRAIGHT_CONF_FLOOR_PERCENT = 30", region)
        self.assertIn("_exec_long_straight_safe()", region)
        self.assertIn("allow_long_low_conf", region)
        self.assertIn("allow_long_dr", region)
        self.assertIn("LOC_FOLLOWING_DR", region)
        self.assertIn("long_straight_safe", base)
        self.assertIn("def _exec_long_straight_safe", base)
        loc_server = (
            ROOT / "sbRosPackage/robot_actions/robot_actions/servers/loc_server.py"
        ).read_text(encoding="utf-8")
        self.assertIn("状态退化但不自动重启 Lightning", loc_server)
        guard = loc_server.split("def _guard_loc(", 1)[1].split(
            "def _heal_req_cb(", 1)[0]
        self.assertNotIn("_heal_loc(", guard)
        self.assertNotIn("kill+拉起 lightning", guard)

    def test_turn_adjust_budget_covers_measured_row_entry_error(self):
        fn = self.utils.turn_adjust_budget
        angle = 0.10
        for cross in (0.075, 0.090, 0.098):
            budget = fn(cross, 1.44, 1.2, angle, 0.20)
            self.assertLessEqual(budget, 1.2)
            self.assertGreaterEqual(budget * math.sin(angle), cross)

    def test_turn_adjust_budget_is_a_maximum_and_keeps_terminal_reserve(self):
        fn = self.utils.turn_adjust_budget
        self.assertAlmostEqual(
            fn(0.01, 67.76, 1.2, 0.10, 0.20), 0.30, delta=0.001)
        self.assertAlmostEqual(fn(0.59, 67.76, 1.2, 0.10, 0.20), 1.20)
        self.assertAlmostEqual(fn(0.59, 1.0, 0.9, 0.10, 0.20), 0.80)

    def test_turn_adjust_budget_uses_actual_adjust_angle(self):
        source = LOCAL_PATH_FOLLOWER.read_text(encoding="utf-8")
        self.assertIn("self._turn_adjust_angle = abs(float(adjust))", source)
        self.assertIn("join={join*100:.1f}cm", source)
        self.assertIn("PathUtils.turn_adjust_budget(", source)

    def test_drift_reset_is_shared_with_relocalization(self):
        source = LOCAL_PATH_FOLLOWER.read_text(encoding="utf-8")
        self.assertIn("TOPIC_ODOM_CORR_RESET", source)
        self.assertIn("def _odom_corr_reset_cb", source)
        loc_server = (
            ROOT / "sbRosPackage/robot_actions/robot_actions/servers/loc_server.py"
        ).read_text(encoding="utf-8")
        self.assertIn(
            "self._pub_odom_corr_reset.publish(Empty())",
            loc_server,
        )

    def test_segment_end_uses_raw_point_not_projection_only(self):
        source = PATH_FOLLOWER.read_text(encoding="utf-8")
        self.assertIn("declare_parameter('end_point_tol_m', 0.008)", source)
        self.assertIn("raw_dist_to_end", source)
        self.assertIn("dist_to_end <= self.end_point_tol", source)
        self.assertIn("raw_dist_to_end <= self.end_point_tol * 1.5", source)
        self.assertIn("[SEG_DONE] trigger=point", source)

    def test_norm_angle_wraps_across_pi(self):
        self.assertAlmostEqual(self.utils.norm_angle(3 * 3.141592653589793 / 2),
                               -3.141592653589793 / 2)
        self.assertAlmostEqual(self.utils.norm_angle(-3 * 3.141592653589793 / 2),
                               3.141592653589793 / 2)

    def test_line_projection(self):
        seg_len, s, cross = self.utils.line_projection(
            (0.0, 0.0), (10.0, 0.0), 5.0, 1.0)
        self.assertAlmostEqual(seg_len, 10.0)
        self.assertAlmostEqual(s, 5.0)
        self.assertAlmostEqual(cross, 1.0)

    def test_line_projection_extrapolates_and_handles_degenerate_segment(self):
        _, s, _ = self.utils.line_projection(
            (0.0, 0.0), (10.0, 0.0), 12.0, 0.0)
        self.assertAlmostEqual(s, 12.0)
        self.assertEqual(
            self.utils.line_projection((1.0, 2.0), (1.0, 2.0), 1.0, 2.0),
            (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
