import tempfile
import unittest
from pathlib import Path
from unittest import mock

from sbkit.common.runtime import logging as sb_logging


class BufferedLogWriterTest(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp_dir.cleanup)
        self.patchers = [
            mock.patch.object(sb_logging, "_LOG_DIR", self.temp_dir.name),
            mock.patch.object(sb_logging, "_dir_cache_date", ""),
            mock.patch.object(sb_logging, "_dir_cache_path", ""),
            mock.patch.object(sb_logging, "_written_since_check", {}),
        ]
        for patcher in self.patchers:
            patcher.start()
            self.addCleanup(patcher.stop)

    def test_normal_lines_are_batched_and_flushable(self):
        sb_logging._write_file("app", "first")
        sb_logging._write_file("app", "second")

        self.assertTrue(sb_logging.flush_file_logs())
        path = Path(sb_logging._day_dir()) / "app.log"
        content = path.read_text(encoding="utf-8")
        self.assertIn("first", content)
        self.assertIn("second", content)

    def test_critical_line_is_written_without_background_flush(self):
        sb_logging._enqueue_file("error", "fatal survives", critical=True)
        path = Path(sb_logging._day_dir()) / "error.log"
        self.assertTrue(path.exists())
        self.assertIn("fatal survives", path.read_text(encoding="utf-8"))

    def test_burst_keeps_order_and_does_not_overflow_default_queue(self):
        for index in range(1000):
            sb_logging._enqueue_file("app", f"line-{index:04d}")

        self.assertTrue(sb_logging.flush_file_logs())
        path = Path(sb_logging._day_dir()) / "app.log"
        lines = path.read_text(encoding="utf-8").splitlines()
        self.assertEqual(lines, [f"line-{index:04d}" for index in range(1000)])


if __name__ == "__main__":
    unittest.main()
