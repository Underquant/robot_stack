"""Tests for the App-configurable odom_offset filter parameters."""

import tempfile
import unittest
from pathlib import Path
from unittest import mock

from app.services import param_apply, robot_param_apply


class OdomFilterParamsTest(unittest.TestCase):
    def test_group_is_routed_to_odom_and_guarded_as_restart(self):
        self.assertIs(
            param_apply.applier(robot_param_apply.ODOM_FILTER_GROUP),
            robot_param_apply.apply_odom_filter,
        )
        self.assertIn(
            robot_param_apply.ODOM_FILTER_GROUP,
            param_apply.RESTART_GROUPS,
        )

    def test_legacy_alpha_keys_are_migrated_without_touching_other_values(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "odom_offset.yaml"
            path.write_text(
                "odom_offset:\n"
                "  ros__parameters:\n"
                "    lidar_x: -0.3769\n"
                "    ema_alpha: 0.5\n"
                "    z_ema_alpha: 0.2\n",
                encoding="utf-8",
            )
            with mock.patch.object(
                    robot_param_apply, "odom_cfg_paths", return_value=[str(path)],
            ):
                ok, detail = robot_param_apply.patch_odom_filter(
                    {"ema_tau": 0.048, "z_ema_tau": 0.149})
            self.assertTrue(ok, detail)
            text = path.read_text(encoding="utf-8")
            self.assertIn("lidar_x: -0.3769", text)
            self.assertIn("ema_tau: 0.048", text)
            self.assertIn("z_ema_tau: 0.149", text)
            self.assertNotIn("ema_alpha", text)
            self.assertNotIn("z_ema_alpha", text)

    def test_existing_tau_keys_are_updated(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "odom_offset.yaml"
            path.write_text(
                "odom_offset:\n"
                "  ros__parameters:\n"
                "    ema_tau: 0.048\n"
                "    z_ema_tau: 0.149\n"
                "    jump_release_rate: 0.15\n"
                "    corr_ramp_rate: 0.5\n",
                encoding="utf-8",
            )
            with mock.patch.object(
                    robot_param_apply, "odom_cfg_paths", return_value=[str(path)],
            ):
                ok, detail = robot_param_apply.patch_odom_filter(
                    {
                        "ema_tau": 0.08,
                        "z_ema_tau": 0.2,
                        "jump_release_rate": 0.15,
                        "corr_ramp_rate": 0.15,
                    })
            self.assertTrue(ok, detail)
            text = path.read_text(encoding="utf-8")
            self.assertIn("ema_tau: 0.08", text)
            self.assertIn("z_ema_tau: 0.2", text)
            self.assertIn("jump_release_rate: 0.15", text)
            self.assertIn("corr_ramp_rate: 0.15", text)

    def test_stale_odom_bytecode_is_removed_before_restart(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            pkg = (
                root / "install" / "boustrophedon_navigation" / "lib" /
                "python3.10" / "site-packages" /
                "boustrophedon_navigation" / "__pycache__"
            )
            pkg.mkdir(parents=True)
            stale = pkg / "odom_offset.cpython-310.pyc"
            unrelated = pkg / "simple_mapper.cpython-310.pyc"
            stale.write_bytes(b"stale")
            unrelated.write_bytes(b"keep")
            with mock.patch.object(
                    robot_param_apply, "_find_hl_ws", return_value=str(root),
            ):
                ok, detail = robot_param_apply.clear_odom_pycache()
            self.assertTrue(ok, detail)
            self.assertFalse(stale.exists())
            self.assertTrue(unrelated.exists())


if __name__ == "__main__":
    unittest.main()
