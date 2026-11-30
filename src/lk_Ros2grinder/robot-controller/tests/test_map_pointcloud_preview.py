import importlib.util
import struct
import tempfile
import unittest
from pathlib import Path

from PIL import Image


SOURCE = Path(__file__).resolve().parents[1] / "app/services/map_pointcloud.py"
SPEC = importlib.util.spec_from_file_location("map_pointcloud_for_test", SOURCE)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


class MapPointCloudPreviewTest(unittest.TestCase):
    def test_ascii_pcd_is_voxelized_and_encoded(self):
        with tempfile.TemporaryDirectory() as tmp:
            pcd = Path(tmp) / "cloud.pcd"
            pcd.write_text(
                "\n".join([
                    "# .PCD v0.7",
                    "VERSION 0.7",
                    "FIELDS x y z",
                    "SIZE 4 4 4",
                    "TYPE F F F",
                    "COUNT 1 1 1",
                    "WIDTH 4",
                    "HEIGHT 1",
                    "POINTS 4",
                    "DATA ascii",
                    "0 0 0",
                    "0.01 0.01 0.02",
                    "1 2 3",
                    "4 5 6",
                    "",
                ]),
                encoding="ascii",
            )
            payload = MODULE.build_map_pointcloud_preview(
                pcd, voxel_size=0.25, max_points=1000
            )
            thumb = Path(tmp) / "thumb_3d.png"
            MODULE.render_pointcloud_thumbnail(pcd, thumb, width=320, height=200)
            with Image.open(thumb) as image:
                self.assertEqual(image.size, (320, 200))
        magic, version, header_size, count, *rest = struct.unpack(
            "<4sHHI7f", payload[:40]
        )
        self.assertEqual(magic, b"SB3D")
        self.assertEqual(version, 1)
        self.assertEqual(header_size, 40)
        self.assertEqual(count, 3)
        self.assertEqual(len(payload), 40 + count * 12)
        self.assertEqual(rest[:3], [0.0, 0.0, 0.0])
        self.assertEqual(rest[3:6], [4.0, 5.0, 6.0])


if __name__ == "__main__":
    unittest.main()
