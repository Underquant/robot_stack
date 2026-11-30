"""跨层校验 simple_mapper 建图参数，防止节点默认值与生产启动值再次漂移。"""

import ast
import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = ROOT / "sbRosPackage/robot_actions/robot_actions/protocol.py"
COMMON = ROOT / "sbRosPackage/robot_actions/robot_actions/common.py"
PARAMS = ROOT / "app/services/grinder_params.py"
PARAM_APPLY = ROOT / "app/services/robot_param_apply.py"
MAPPER = ROOT.parent / "hl_ws/boustrophedon_navigation/boustrophedon_navigation/simple_mapper.py"
MAPPER_LAUNCH_YAML = ROOT.parent / "hl_ws/boustrophedon_navigation/config/simple_mapper.yaml"

EXPECTED = {
    "resolution": 0.1,
    "z_min": 0.2,
    "z_max": 2.0,
    "hit_threshold": 3,
    "max_range": 20.0,
}


def _parse(path):
    return ast.parse(path.read_text(encoding="utf-8"))


def _assigned_dict(path, name):
    for node in _parse(path).body:
        if isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == name
            for target in node.targets
        ):
            def value(item):
                if isinstance(item, ast.Name):
                    return item.id
                if isinstance(item, ast.Tuple):
                    return tuple(value(part) for part in item.elts)
                if isinstance(item, ast.Dict):
                    return {
                        value(key): value(val)
                        for key, val in zip(item.keys, item.values)
                    }
                return ast.literal_eval(item)

            return value(node.value)
    raise AssertionError(f"{name} not found in {path}")


def _declared_mapper_defaults():
    values = {}
    for node in ast.walk(_parse(MAPPER)):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if not (
            isinstance(func, ast.Attribute)
            and func.attr == "declare_parameter"
            and len(node.args) >= 2
        ):
            continue
        key = ast.literal_eval(node.args[0])
        if key in EXPECTED:
            values[key] = ast.literal_eval(node.args[1])
    return values


def _page_defaults():
    values = {}
    for node in ast.walk(_parse(PARAMS)):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if not (
            isinstance(func, ast.Name)
            and func.id == "_num"
            and len(node.args) >= 3
        ):
            continue
        key = ast.literal_eval(node.args[0])
        node_key = {
            "map_resolution": "resolution",
            "map_z_min": "z_min",
            "map_z_max": "z_max",
            "map_hit_threshold": "hit_threshold",
            "map_max_range": "max_range",
        }.get(key)
        if node_key:
            values[node_key] = {
                "default": ast.literal_eval(node.args[2]),
                "min": ast.literal_eval(node.args[4]),
                "max": ast.literal_eval(node.args[5]),
            }
    return values


def _apply_field_mapping():
    return _assigned_dict(PARAM_APPLY, "_SIMPLE_MAPPER_FIELDS")


def _launch_yaml_values():
    values = {}
    for key in EXPECTED:
        match = re.search(
            rf"^\s*{re.escape(key)}:\s*([-+]?\d+(?:\.\d+)?)\s*$",
            MAPPER_LAUNCH_YAML.read_text(encoding="utf-8"),
            re.MULTILINE,
        )
        if match:
            values[key] = float(match.group(1))
    return values


class MappingParamDefaultsTest(unittest.TestCase):
    def test_protocol_and_mapper_defaults_match(self):
        protocol = {
            key: value[1]
            for key, value in _assigned_dict(
                PROTOCOL, "SIMPLE_MAPPER_TUNABLE"
            ).items()
        }
        self.assertEqual(protocol, EXPECTED)
        self.assertEqual(_declared_mapper_defaults(), EXPECTED)

    def test_parameter_page_and_apply_mapping_cover_all_fields(self):
        page = _page_defaults()
        self.assertEqual({key: value["default"] for key, value in page.items()}, EXPECTED)
        self.assertGreaterEqual(page["resolution"]["min"], 0.05)
        self.assertLessEqual(page["resolution"]["max"], 0.2)

        applied = _apply_field_mapping()
        self.assertEqual(set(applied), {
            "map_resolution",
            "map_z_min",
            "map_z_max",
            "map_hit_threshold",
            "map_max_range",
        })
        self.assertEqual(
            {node_key for node_key, _typ in applied.values()},
            set(EXPECTED),
        )

    def test_launch_example_and_production_comment_match(self):
        self.assertEqual(_launch_yaml_values(), EXPECTED)
        common_text = COMMON.read_text(encoding="utf-8")
        self.assertIn("下列 5 项", common_text)
        self.assertIn("resolution", common_text)


if __name__ == "__main__":
    unittest.main()
