"""Regression tests for crossing-free coverage route repair."""

import sys
import unittest
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sbRosPackage" / "robot_actions"))

from robot_actions.plan_detour import (  # noqa: E402
    compact_obstacle_detours,
    path_crossing_pairs,
    repair_self_crossings,
)
from robot_actions.coverage_geom import (  # noqa: E402
    collapse_short_connector_chains,
)
from robot_actions.plan_geometry import compact_collinear_points  # noqa: E402


class RouteRepairTest(unittest.TestCase):
    def test_collinear_path_is_compacted_to_endpoints(self):
        points = [(float(i) * 0.1, 2.0) for i in range(101)]
        self.assertEqual(
            compact_collinear_points(points),
            [(0.0, 2.0), (10.0, 2.0)],
        )

    def test_bent_path_keeps_all_points(self):
        points = [(0.0, 0.0), (5.0, 0.1), (10.0, 0.0)]
        self.assertEqual(compact_collinear_points(points), points)

    def test_chamfered_row_connector_is_collapsed_to_one_segment(self):
        path = [
            (0.0, 0.0), (10.0, 0.0),
            (10.15, -0.15), (10.15, -0.85), (10.0, -1.0),
            (0.0, -1.0),
        ]
        self.assertEqual(
            collapse_short_connector_chains(path),
            [(0.0, 0.0), (10.0, 0.0), (10.0, -1.0), (0.0, -1.0)],
        )

    def test_single_short_connector_is_not_changed(self):
        path = [(0.0, 0.0), (10.0, 0.0), (10.0, -1.0), (0.0, -1.0)]
        self.assertEqual(collapse_short_connector_chains(path), path)

    def test_2opt_removes_crossing_without_dropping_points(self):
        path = [
            [1, 1], [9, 1], [9, 9], [5, 9], [5, 4],
            [2, 4], [2, 7], [7, 7], [7, 3], [1, 3],
        ]
        mask = np.zeros((20, 20), dtype=bool)
        self.assertTrue(path_crossing_pairs(path))

        repaired = repair_self_crossings(path, mask, [0, 0], 1.0)

        self.assertEqual(path_crossing_pairs(repaired), [])
        self.assertEqual(len(repaired), len(path))
        self.assertEqual(repaired[0], [1.0, 1.0])

    def test_crossing_free_path_is_unchanged(self):
        path = [[1, 1], [9, 1], [9, 9], [1, 9]]
        mask = np.zeros((20, 20), dtype=bool)
        repaired = repair_self_crossings(path, mask, [0, 0], 1.0)
        self.assertEqual(repaired, [[float(x), float(y)] for x, y in path])

    def test_long_connector_is_rectified_to_axis_aligned_legs(self):
        path = [[1, 1], [9, 1], [9, 9], [2, 7]]
        mask = np.zeros((20, 20), dtype=bool)
        repaired = repair_self_crossings(
            path, mask, [0, 0], 1.0,
            axis_tol_m=0.12, axis_min_len_m=3.0)

        self.assertEqual(path_crossing_pairs(repaired), [])
        self.assertGreater(len(repaired), len(path))
        long_segments = [
            (a, b) for a, b in zip(repaired, repaired[1:])
            if np.hypot(b[0] - a[0], b[1] - a[1]) >= 3.0
        ]
        for a, b in long_segments:
            dx, dy = b[0] - a[0], b[1] - a[1]
            self.assertTrue(
                abs(dx) <= 0.12 or abs(dy) <= 0.12,
                f"long connector is not axis aligned: {(a, b)}",
            )

    def _assert_clear(self, path, mask):
        from robot_actions.plan_detour import _line_is_clear

        self.assertFalse(path_crossing_pairs(path))
        for a, b in zip(path, path[1:]):
            self.assertTrue(
                _line_is_clear(a, b, mask, [0, 0], 0.1),
                f"segment crosses inflated obstacle: {(a, b)}",
            )

    def test_obstacle_micro_chain_is_replaced_by_four_points(self):
        mask = np.zeros((100, 100), dtype=bool)
        mask[35:65, 40:60] = True
        path = [
            [2.0, 5.0], [3.8, 5.0],
            [4.1, 8.0], [4.8, 8.0], [5.5, 8.0], [6.2, 7.8],
            [6.2, 5.0], [8.0, 5.0],
        ]

        compacted, stats = compact_obstacle_detours(
            path, mask, [0, 0], 0.1)

        self.assertEqual(len(stats["detours"]), 1)
        # Four-point detour plus the two unchanged normal-row tails.
        self.assertEqual(len(compacted), 6)
        self.assertEqual(compacted[0], [2.0, 5.0])
        self.assertEqual(compacted[-1], [8.0, 5.0])
        self._assert_clear(compacted, mask)

    def test_two_columns_are_compacted_separately(self):
        mask = np.zeros((100, 130), dtype=bool)
        mask[35:65, 40:60] = True
        mask[35:65, 80:100] = True
        path = [
            [2.0, 5.0], [3.8, 5.0],
            [4.1, 8.0], [4.8, 8.0], [5.5, 8.0], [6.2, 7.8],
            [6.2, 5.0], [7.8, 5.0],
            [8.1, 8.0], [8.8, 8.0], [9.5, 8.0], [10.2, 7.8],
            [10.2, 5.0], [12.0, 5.0],
        ]

        compacted, stats = compact_obstacle_detours(
            path, mask, [0, 0], 0.1)

        self.assertEqual(len(stats["detours"]), 2)
        self.assertIn([6.2, 5.0], compacted)
        self.assertIn([7.8, 5.0], compacted)
        self._assert_clear(compacted, mask)

    def test_detour_compaction_keeps_long_workable_row_tail(self):
        mask = np.zeros((100, 100), dtype=bool)
        mask[35:65, 40:60] = True
        path = [
            [2.0, 5.0], [3.0, 5.0], [3.8, 5.0],
            [4.1, 8.0], [4.8, 8.0], [5.5, 8.0], [6.2, 7.8],
            [6.2, 5.0], [7.2, 5.0], [8.0, 5.0],
        ]

        compacted, stats = compact_obstacle_detours(
            path, mask, [0, 0], 0.1)

        self.assertEqual(len(stats["detours"]), 1)
        for point in ([2.0, 5.0], [3.0, 5.0], [3.8, 5.0],
                      [6.2, 5.0], [7.2, 5.0], [8.0, 5.0]):
            self.assertIn(point, compacted)
        self._assert_clear(compacted, mask)


if __name__ == "__main__":
    unittest.main()
