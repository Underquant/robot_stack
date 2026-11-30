"""config.yaml 键契约：代码用 get_config 读的键，必须在包内默认配置里有。

背景：车机的 config/config.yaml 是持久化的（升级时整目录沿用），新版本新增的键靠
deploy/ensure_config_keys.py 在安装/升级时补齐 —— 真源是包内 config/config.yaml。
所以「代码加了 get_config("x") 却忘了把 x 写进 config.yaml」必须在这里拦住，
否则现场只是静默退化（读不到键 → 走代码默认值 / 功能不生效），脚本侧看不出异常。
"""

import ast
import importlib.util
import json
import re
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE_CONFIG = ROOT / "config" / "config.yaml"
ENSURE_SCRIPT = ROOT / "deploy" / "ensure_config_keys.py"

GETTERS = {
    "get_config",
    "get_config_int",
    "get_config_path",
    "get_config_path_relative",
    "get_config_bool",
}
# 故意不进包内 config.yaml 的键：由部署脚本按安装目录现写
# （update.sh 「lightning_yaml 补键」段 / install.sh 同段）
DEPLOY_TIME_KEYS = {"lightning_yaml"}
SKIP_DIRS = {"tests", "dist", "build", "__pycache__", ".git", ".venv", "venv"}


def _package_keys() -> set[str]:
    text = PACKAGE_CONFIG.read_text(encoding="utf-8")
    return {m.group(1) for m in re.finditer(r"^([A-Za-z_][\w]*)\s*:", text, re.MULTILINE)}


def _code_keys() -> dict[str, str]:
    """{key: 首个读取它的文件}"""
    keys: dict[str, str] = {}
    for py in ROOT.rglob("*.py"):
        rel = py.relative_to(ROOT)
        if SKIP_DIRS & set(rel.parts):
            continue
        try:
            tree = ast.parse(py.read_text(encoding="utf-8", errors="replace"))
        except SyntaxError:
            continue
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Call)
                and isinstance(node.func, ast.Name)
                and node.func.id in GETTERS
                and node.args
                and isinstance(node.args[0], ast.Constant)
                and isinstance(node.args[0].value, str)
            ):
                keys.setdefault(node.args[0].value, rel.as_posix())
    return keys


class ConfigKeyContractTest(unittest.TestCase):
    def test_code_keys_exist_in_package_config(self):
        code = _code_keys()
        missing = {
            key: where
            for key, where in code.items()
            if key not in _package_keys() and key not in DEPLOY_TIME_KEYS
        }
        self.assertFalse(
            missing,
            "以下键被代码读取，但没写进 config/config.yaml（升级时补不进车机）:\n"
            + "\n".join(f"  - {k} <- {v}" for k, v in sorted(missing.items())),
        )


class EnsureConfigKeysTest(unittest.TestCase):
    """补齐器本身的行为：只增不改、幂等、注释随键一起带过去"""

    def setUp(self):
        spec = importlib.util.spec_from_file_location("ensure_config_keys", ENSURE_SCRIPT)
        self.mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mod)

    def test_only_missing_keys_appended(self):
        package = (
            'a: 1\n'
            '# b 的说明\n'
            'b: 2\n'
            '# c 的说明\n'
            'c:\n'
            '  nested: 3\n'
        )
        target = 'a: 99  # 现场改过的值\n'
        with tempfile.TemporaryDirectory() as td:
            pkg_path = Path(td) / "pkg.yaml"
            dst = Path(td) / "config.yaml"
            pkg_path.write_text(package, encoding="utf-8")
            dst.write_text(target, encoding="utf-8")

            added = self.mod.sync_missing_keys(pkg_path, dst)
            self.assertEqual(added, ["b", "c"])

            text = dst.read_text(encoding="utf-8")
            self.assertIn("a: 99  # 现场改过的值", text)   # 现场值不动
            self.assertNotIn("a: 1", text)
            self.assertIn("# b 的说明", text)              # 注释随键带过去
            self.assertIn("  nested: 3", text)

            # 幂等：再跑一次不再追加
            self.assertEqual(self.mod.sync_missing_keys(pkg_path, dst), [])

    def test_dry_run_does_not_write(self):
        with tempfile.TemporaryDirectory() as td:
            pkg_path = Path(td) / "pkg.yaml"
            dst = Path(td) / "config.yaml"
            pkg_path.write_text("a: 1\nb: 2\n", encoding="utf-8")
            dst.write_text("a: 1\n", encoding="utf-8")

            self.assertEqual(self.mod.sync_missing_keys(pkg_path, dst, dry_run=True), ["b"])
            self.assertEqual(dst.read_text(encoding="utf-8"), "a: 1\n")

    def test_nested_missing_section_and_key_inserted(self):
        """lightning.yaml 场景：缺一个段 + 缺段内一个键"""
        package = (
            "common:\n"
            "  dataset: nclt\n"
            "  # 轮速话题说明\n"
            "  wheel_odom_topic: /wheel_odom\n"
            "\n"
            "# 轮式里程计段说明\n"
            "wheel_odom:\n"
            "  enable_wheel_odom: true\n"
            "  # 外参说明\n"
            "  extrinsic_T: [ 0.0, 0.0, 0.0 ]\n"
        )
        target = "common:\n  dataset: nclt\n"
        with tempfile.TemporaryDirectory() as td:
            pkg_path = Path(td) / "default_livox.yaml"
            dst = Path(td) / "lightning.yaml"
            pkg_path.write_text(package, encoding="utf-8")
            dst.write_text(target, encoding="utf-8")

            added = self.mod.merge_nested(pkg_path, dst)
            self.assertEqual(added, ["common.wheel_odom_topic", "wheel_odom"])

            text = dst.read_text(encoding="utf-8")
            self.assertIn("  # 轮速话题说明\n  wheel_odom_topic: /wheel_odom", text)
            self.assertIn("# 轮式里程计段说明\nwheel_odom:\n  enable_wheel_odom: true", text)
            self.assertIn("  # 外参说明\n  extrinsic_T:", text)
            # 新段紧跟在 common 段之后（不是甩到文件最末尾）
            self.assertGreater(text.index("\nwheel_odom:"), text.index("  wheel_odom_topic:"))
            # 幂等
            self.assertEqual(self.mod.merge_nested(pkg_path, dst), [])

    def test_json_missing_keys_filled_objects_lists_untouched(self):
        """livox 配置：对象里缺的键补上；数组（每台车的标定项）不合并、现场值不动"""
        package = json.dumps({
            "lidar_summary_info": {"lidar_type": 8},
            "MID360": {
                "lidar_net_info": {"cmd_data_port": 56100},
                # 模板里数组元素多了 new_field —— 数组不参与合并，不该被带进现场
                "host_net_info": [{"host_ip": "192.168.1.5", "new_field": 1}],
            },
            "lidar_configs": [{"ip": "192.168.1.12", "pcl_data_type": 1}],
        })
        target = json.dumps({
            "MID360": {"host_net_info": [{"host_ip": "192.168.1.99"}]},
            "lidar_configs": [{"ip": "192.168.1.77"}],
        })
        with tempfile.TemporaryDirectory() as td:
            pkg_path = Path(td) / "pkg.json"
            dst = Path(td) / "MID360_config.json"
            pkg_path.write_text(package, encoding="utf-8")
            dst.write_text(target, encoding="utf-8")

            self.assertEqual(self.mod.merge_json(pkg_path, dst, dry_run=True),
                             ["lidar_summary_info", "MID360.lidar_net_info"])
            self.assertEqual(json.loads(dst.read_text(encoding="utf-8")), json.loads(target))

            self.assertEqual(self.mod.merge_json(pkg_path, dst),
                             ["lidar_summary_info", "MID360.lidar_net_info"])
            data = json.loads(dst.read_text(encoding="utf-8"))
            self.assertEqual(data["MID360"]["lidar_net_info"]["cmd_data_port"], 56100)
            self.assertEqual(data["MID360"]["host_net_info"], [{"host_ip": "192.168.1.99"}])  # 数组不合并
            self.assertEqual(data["lidar_configs"], [{"ip": "192.168.1.77"}])
            # 幂等
            self.assertEqual(self.mod.merge_json(pkg_path, dst), [])

    def test_bom_target_first_key_not_treated_as_missing(self):
        """现场被 Windows 编辑器改过（带 BOM）时，首行键不能被当成缺失再补一份"""
        with tempfile.TemporaryDirectory() as td:
            pkg_path = Path(td) / "pkg.yaml"
            dst = Path(td) / "config.yaml"
            pkg_path.write_text("a: 1\nb: 2\n", encoding="utf-8")
            dst.write_bytes(b"\xef\xbb\xbfa: 5\n")

            self.assertEqual(self.mod.sync_missing_keys(pkg_path, dst), ["b"])
            text = dst.read_text(encoding="utf-8")
            self.assertEqual(text.count("a:"), 1)
            self.assertIn("a: 5", text)

    def test_env_missing_keys_appended_and_no_fill_skipped(self):
        """/etc/robot-controller/env：缺的键追加；@no-fill 的键（每台各自）不代填"""
        package = (
            "# @no-fill 每台各自：升级补键不代填\n"
            "ROBOT_DEVICE_ID=car_001\n"
            "ROBOT_SERVER_PORT=8000\n"
            "# DDS 隔离说明\n"
            "FASTDDS_BUILTIN_TRANSPORTS=UDPv4\n"
        )
        target = "ROBOT_SERVER_PORT=9000\nROBOT_DEVICE_ID=car_099\n"
        with tempfile.TemporaryDirectory() as td:
            pkg_path = Path(td) / "env.template"
            dst = Path(td) / "env"
            pkg_path.write_text(package, encoding="utf-8")
            dst.write_text(target, encoding="utf-8")

            added = self.mod.sync_env_keys(pkg_path, dst)
            self.assertEqual(added, ["FASTDDS_BUILTIN_TRANSPORTS"])

            text = dst.read_text(encoding="utf-8")
            self.assertIn("ROBOT_SERVER_PORT=9000", text)      # 现场值不动
            self.assertNotIn("ROBOT_SERVER_PORT=8000", text)
            self.assertIn("ROBOT_DEVICE_ID=car_099", text)     # @no-fill：不代填
            self.assertNotIn("car_001", text)
            # 幂等
            self.assertEqual(self.mod.sync_env_keys(pkg_path, dst), [])

    def test_ini_missing_key_and_section_inserted_with_substitute(self):
        """systemd unit：缺段整段追加、缺键插回本段；插入行的安装路径按实际目录替换"""
        package = (
            "[Unit]\n"
            "Description=x\n"
            "# 限流说明\n"
            "StartLimitIntervalSec=60\n"
            "StartLimitBurst=3\n"
            "\n"
            "[Service]\n"
            "ExecStart=/opt/robot-controller/start.sh\n"
            "Restart=on-failure\n"
            "ReadWritePaths=/opt/robot-controller/data\n"
            "\n"
            "[Install]\n"
            "WantedBy=multi-user.target\n"
        )
        target = (
            "[Unit]\r\n"
            "Description=现场改过\r\n"
            "\r\n"
            "[Service]\r\n"
            "ExecStart=/opt/robot-controller/start.sh\r\n"
            "\r\n"
            "[Install]\r\n"
            "WantedBy=multi-user.target\r\n"
        )
        with tempfile.TemporaryDirectory() as td:
            pkg_path = Path(td) / "pkg.service"
            dst = Path(td) / "robot-controller.service"
            pkg_path.write_text(package, encoding="utf-8")
            dst.write_bytes(target.encode("utf-8"))  # write_text 在 Windows 会把 \r\n 再翻成 \r\r\n

            added = self.mod.merge_ini(pkg_path, dst, substitutes=["/opt/robot-controller=/opt/rc"])
            self.assertEqual(added, [
                "Unit.StartLimitIntervalSec",
                "Unit.StartLimitBurst",
                "Service.Restart",
                "Service.ReadWritePaths",
            ])

            text = dst.read_text(encoding="utf-8")
            self.assertIn("Description=现场改过", text)              # 现场值不动
            raw = dst.read_bytes()                                   # read_text 会把 CRLF 翻成 LF，看原始字节
            self.assertIn("# 限流说明\r\nStartLimitIntervalSec=60".encode(), raw)  # 注释随键带过去
            self.assertIn("ReadWritePaths=/opt/rc/data".encode(), raw)  # --substitute 生效
            self.assertNotIn(b"\n", raw.replace(b"\r\n", b""))        # 保持原有 CRLF
            # 幂等
            self.assertEqual(self.mod.merge_ini(pkg_path, dst), [])


if __name__ == "__main__":
    unittest.main()
