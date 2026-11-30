"""Contract checks for delivering planner paths to the App."""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
SEGMENT_PLANNER = (
    ROOT / "../../Common/python/sbkit/ros_pkg/robot_actions/robot_actions/segment_planner.py"
)
LOCAL_SEGMENT_PLANNER = (
    ROOT / "sbRosPackage/robot_actions/robot_actions/segment_planner.py"
)
GRINDER_BRIDGE = ROOT / "../../Common/python/sbkit/ros/vendors/grinder/bridge.py"
ROBOT_STATE = ROOT / "../../Common/python/sbkit/ros/state/robot_state.py"


class PathDisplayContractTest(unittest.TestCase):
    def test_full_path_is_latched_by_publisher(self):
        source = SEGMENT_PLANNER.read_text(encoding="utf-8")
        self.assertIn(
            "Marker, TOPIC_FULL_PATH, LATCHED_QOS", source)
        self.assertIn(
            "MarkerArray, TOPIC_SEGMENT_LABELS, LATCHED_QOS", source)

    def test_backend_uses_matching_latched_subscriptions(self):
        # SbRos2grinder routes grinder topic subscriptions through
        # GrinderBridgeMixin (vendors/grinder/bridge.py); the planner publishes
        # with LATCHED_QOS so late subscribers receive the current path.
        source = GRINDER_BRIDGE.read_text(encoding="utf-8")
        self.assertIn(
            "Marker, TOPIC_FULL_PATH, self._grinder_full_path_cb, qos",
            source,
        )
        self.assertIn(
            "MarkerArray, TOPIC_SEGMENT_LABELS, self._grinder_segment_labels_cb, qos",
            source,
        )

    def test_new_path_forces_websocket_broadcast(self):
        source = ROBOT_STATE.read_text(encoding="utf-8")
        start = source.index("def set_full_path")
        end = source.index("def set_region_polygon", start)
        block = source[start:end]
        self.assertIn("self._full_path_variant = int(self._path_variant) if out else -1", block)
        self.assertIn("self._force_broadcast = True", block)

    def test_same_region_keeps_current_path(self):
        source = ROBOT_STATE.read_text(encoding="utf-8")
        start = source.index("def set_region_polygon")
        end = source.index("def set_segment_labels", start)
        block = source[start:end]
        self.assertIn("region_changed = normalized != self._region_polygon", block)
        self.assertIn("if region_changed:", block)
        self.assertIn("self._full_path_pts = []", block)

    def test_empty_path_is_regenerated_on_same_region_or_variant(self):
        source = LOCAL_SEGMENT_PLANNER.read_text(encoding="utf-8")
        self.assertGreaterEqual(source.count("内存路径为空"), 2)
        self.assertIn("self._regenerate_path()", source)


if __name__ == "__main__":
    unittest.main()
