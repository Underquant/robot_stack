"""Tests for chassis-center to Lightning-lidar coordinate conversion."""

import math
import unittest
from unittest import mock

from app.services import coordinate_frame


class CoordinateFrameTest(unittest.TestCase):
    def test_base_to_lidar_respects_heading(self):
        with mock.patch.object(coordinate_frame, "lidar_offsets", return_value=(-0.3769, 0.0315)):
            x0, y0 = coordinate_frame.base_to_lidar(10.0, 5.0, 0.0)
            x90, y90 = coordinate_frame.base_to_lidar(10.0, 5.0, math.pi / 2)
            x180, y180 = coordinate_frame.base_to_lidar(10.0, 5.0, math.pi)

        self.assertAlmostEqual(x0, 9.6231, places=4)
        self.assertAlmostEqual(y0, 5.0315, places=4)
        self.assertAlmostEqual(x90, 9.9685, places=4)
        self.assertAlmostEqual(y90, 4.6231, places=4)
        self.assertAlmostEqual(x180, 10.3769, places=4)
        self.assertAlmostEqual(y180, 4.9685, places=4)


if __name__ == "__main__":
    unittest.main()
