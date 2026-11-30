"""参数页跨层契约：App 白名单、后端元信息和实际下发字段必须同步。"""

import ast
import re
import unittest
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
PARAMS = ROOT / "app/services/grinder_params.py"
LIDAR_APPLY = ROOT / "app/services/lidar_apply.py"
ROBOT_APPLY = ROOT / "app/services/robot_param_apply.py"
APP_PARAMS = (
    ROOT.parent / "app/app/src/main/java/com/subei/ros2grindmaster/"
    "ui/activity/GrinderParamsActivity.kt"
)
LIGHTNING_YAML = (
    ROOT.parent / "hl_ws/lightning-lm-master/config/default_livox.yaml"
)
ROBOT_UTILS = (
    ROOT.parents[1]
    / "Common"
    / "python"
    / "sbkit"
    / "ros"
    / "state"
    / "robot_utils.py"
)
WS_BROADCAST = ROOT / "app/routes/ws_broadcast.py"
MAP_PATH = ROOT / "app/routes/mapPath.py"
ROBOT_DATA_KT = (
    ROOT.parent / "app/app/src/main/java/com/subei/ros2grindmaster/"
    "data/model/RobotData.kt"
)
ROBOT_MANAGER_KT = (
    ROOT.parent / "app/app/src/main/java/com/subei/ros2grindmaster/"
    "widget/manager/RobotManager.kt"
)
PATH_FOLLOWER = (
    ROOT / "sbRosPackage/robot_path_follower/robot_path_follower/path_follower.py"
)
SEGMENT_PLANNER = (
    ROOT / "sbRosPackage/robot_actions/robot_actions/segment_planner.py"
)
GRINDER_REMOTE = ROOT.parent / "hl_ws/grinder_remote/grinder_remote/grinder_remote.py"
FASTLIO_YAML = (
    ROOT.parent / "livox/ws_livox/src/FAST_LIO_ROS2/config/mid360.yaml"
)


def _tree(path):
    return ast.parse(path.read_text(encoding="utf-8"))


def _group_fields():
    out = {}
    for node in ast.walk(_tree(PARAMS)):
        if not (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "_group"
            and len(node.args) >= 4
            and isinstance(node.args[3], ast.List)
        ):
            continue
        group = ast.literal_eval(node.args[0])
        fields = out.setdefault(group, {})
        for item in node.args[3].elts:
            if (
                isinstance(item, ast.Call)
                and isinstance(item.func, ast.Name)
                and item.func.id in {"_num", "_bool", "_sel", "_str", "_ro_str"}
                and item.args
            ):
                key = ast.literal_eval(item.args[0])
                try:
                    default = ast.literal_eval(item.args[2]) if len(item.args) >= 3 else None
                except (ValueError, TypeError):
                    default = None
                fields[key] = default
        if any(isinstance(item, ast.Starred) for item in node.args[3].elts):
            # 头数相关字段由 _disc_speed_fields() 动态展开
            fields.update({
                "left_disc_speed": 1200,
                "right_disc_speed": 1200,
                "front_disc_speed": 1200,
            })
    return out


def _assigned_dict_keys(path, name):
    for node in _tree(path).body:
        if not isinstance(node, ast.Assign):
            continue
        if not any(isinstance(t, ast.Name) and t.id == name for t in node.targets):
            continue
        if isinstance(node.value, ast.Dict):
            return {ast.literal_eval(k) for k in node.value.keys}
    raise AssertionError(f"{name} not found in {path}")


def _assigned_set(path, name):
    for node in _tree(path).body:
        if not isinstance(node, ast.Assign):
            continue
        if not any(isinstance(t, ast.Name) and t.id == name for t in node.targets):
            continue
        value = node.value
        if isinstance(value, ast.Call) and isinstance(value.func, ast.Name):
            value = value.args[0]
        if isinstance(value, (ast.Set, ast.List, ast.Tuple)):
            return {ast.literal_eval(v) for v in value.elts}
    raise AssertionError(f"{name} not found in {path}")


def _kotlin_string_set(text, name):
    match = re.search(
        rf"private val {name} = setOf\((.*?)\n\s*\)\n",
        text,
        re.S,
    )
    if not match:
        raise AssertionError(f"{name} not found")
    return set(re.findall(r'"([^"]+)"', match.group(1)))


def _declared_defaults(path):
    out = {}
    for node in ast.walk(_tree(path)):
        if not (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "declare_parameter"
            and len(node.args) >= 2
        ):
            continue
        try:
            key = ast.literal_eval(node.args[0])
            value = ast.literal_eval(node.args[1])
        except (ValueError, TypeError):
            continue
        out[key] = value
    return out


class ParameterContractTest(unittest.TestCase):
    def setUp(self):
        self.fields = _group_fields()
        self.lightning_vars = _assigned_dict_keys(LIDAR_APPLY, "_LIGHTNING_VARS")
        self.mapper_fields = _assigned_dict_keys(ROBOT_APPLY, "_SIMPLE_MAPPER_FIELDS")
        self.fastlio_fields = _assigned_dict_keys(ROBOT_APPLY, "_FAST_LIO_FIELDS")
        app_text = APP_PARAMS.read_text(encoding="utf-8")
        self.useful = _kotlin_string_set(app_text, "USEFUL_FIELD_KEYS")
        self.app_important = _kotlin_string_set(app_text, "KEY_FIELD_KEYS")
        self.backend_important = _assigned_set(PARAMS, "IMPORTANT_FIELD_KEYS")

    def test_app_exposes_every_actually_applied_parameter(self):
        required = {
            f"grinder_1_5_3.{key}" for key in self.lightning_vars
        }
        required |= {
            f"grinder_1_4_3.{key}" for key in self.mapper_fields
        }
        required |= {
            f"grinder_1_4_6.{key}" for key in self.fastlio_fields
        }
        required |= {
            "grinder_1_4_3.ndt_confidence_threshold",
            "grinder_1_6_1.curv_deg_per_m",
            "grinder_1_6_1.cross_filter_tau",
            "grinder_1_5_2.lidar_type",
            "grinder_1_5_2.lidar_topic",
        }
        self.assertEqual(required - self.useful, set())

    def test_important_flags_match_and_reference_real_fields(self):
        self.assertEqual(self.backend_important, self.app_important)
        known = {
            f"{group}.{field}"
            for group, fields in self.fields.items()
            for field in fields
        }
        self.assertEqual(self.backend_important - known, set())

    def test_lightning_metadata_matches_config_defaults(self):
        cfg = yaml.safe_load(LIGHTNING_YAML.read_text(encoding="utf-8"))
        page = self.fields["grinder_1_5_3"]
        expected = {
            "with_g2p5": cfg["system"]["with_g2p5"],
            "grid_map_resolution": float(cfg["g2p5"]["grid_map_resolution"]),
            "esti_floor": cfg["g2p5"]["esti_floor"],
            "lidar_height": float(cfg["g2p5"]["lidar_height"]),
            "floor_height": float(cfg["g2p5"]["floor_height"]),
            "min_th_floor": float(cfg["g2p5"]["min_th_floor"]),
            "max_th_floor": float(cfg["g2p5"]["max_th_floor"]),
            "range_max": float(cfg["roi"]["range_max"]),
            "loc_range_max": float(cfg["roi"]["loc_range_max"]),
            "force_2d": cfg["lidar_loc"]["force_2d"],
            "auto_corridor_enabled": cfg["lidar_loc"]["auto_corridor_enabled"],
            "auto_corridor_degeneracy_threshold": float(
                cfg["lidar_loc"]["auto_corridor_degeneracy_threshold"]
            ),
            "auto_corridor_trigger_frames": int(
                cfg["lidar_loc"]["auto_corridor_trigger_frames"]
            ),
            "auto_corridor_release_frames": int(
                cfg["lidar_loc"]["auto_corridor_release_frames"]
            ),
            "auto_corridor_longitudinal_weight": float(
                cfg["lidar_loc"]["auto_corridor_longitudinal_weight"]
            ),
            "auto_corridor_lateral_weight": float(
                cfg["lidar_loc"]["auto_corridor_lateral_weight"]
            ),
        }
        self.assertEqual({key: page[key] for key in expected}, expected)

    def test_simple_mapper_resolution_is_marked_and_editable(self):
        key = "grinder_1_4_3.map_resolution"
        self.assertIn("map_resolution", self.mapper_fields)
        self.assertIn(key, self.useful)
        self.assertIn(key, self.backend_important)

    def test_path_and_planning_defaults_match_node_declarations(self):
        cases = {
            "grinder_1_6_1": _declared_defaults(PATH_FOLLOWER),
            "grinder_1_6_2": _declared_defaults(SEGMENT_PLANNER),
        }
        for group, declared in cases.items():
            page = self.fields[group]
            shared = set(page) & set(declared)
            self.assertGreater(len(shared), 0)
            for key in shared:
                if page[key] is None:
                    continue
                self.assertEqual(page[key], declared[key], f"{group}.{key}")

    def test_chassis_units_and_preprocessing_match_nodes(self):
        chassis = _declared_defaults(GRINDER_REMOTE)
        page = self.fields["grinder_1_3_8"]
        serial = self.fields["grinder_1_3_7"]
        self.assertEqual(page["wheel_diameter"] / 2.0, chassis["wheel_radius"])
        self.assertEqual(page["wheel_separation"], chassis["wheel_separation"])
        self.assertEqual(page["reduction_ratio"], chassis["reduction_ratio"])
        self.assertEqual(page["drive_reverse"], chassis["drive_reverse"])
        self.assertEqual(page["use_imu_yaw"], chassis["use_imu_yaw"])
        self.assertEqual(page["imu_yaw_invert"], chassis["imu_yaw_invert"])
        self.assertEqual(page["imu_stale_timeout"], chassis["imu_stale_timeout"])
        self.assertEqual(serial["chassis_serial_port"], chassis["port"])
        self.assertEqual(serial["chassis_serial_baud"], chassis["baud"])

    def test_fastlio_page_defaults_match_mid360_config(self):
        cfg = yaml.safe_load(FASTLIO_YAML.read_text(encoding="utf-8"))
        page = self.fields["grinder_1_4_6"]
        root = cfg["/**"]["ros__parameters"]
        mapping = root["mapping"]
        pcd = root["pcd_save"]
        expected = {
            "fastlio_filter_size_surf": float(root["filter_size_surf"]),
            "fastlio_filter_size_map": float(root["filter_size_map"]),
            "fastlio_det_range": float(mapping["det_range"]),
            "fastlio_pcd_interval": int(pcd["interval"]),
        }
        self.assertEqual({key: page[key] for key in expected}, expected)

    def test_multi_tablet_speed_is_broadcast_and_applied(self):
        utils = ROBOT_UTILS.read_text(encoding="utf-8")
        ws = WS_BROADCAST.read_text(encoding="utf-8")
        route = MAP_PATH.read_text(encoding="utf-8")
        model = ROBOT_DATA_KT.read_text(encoding="utf-8")
        manager = ROBOT_MANAGER_KT.read_text(encoding="utf-8")
        self.assertIn('"work_speed": robot_state.work_speed', utils)
        self.assertIn('"turn_speed": robot_state.turn_speed', utils)
        self.assertGreaterEqual(ws.count("grinder.get('work_speed'"), 2)
        self.assertGreaterEqual(ws.count("grinder.get('turn_speed'"), 2)
        self.assertIn('@SerializedName("work_speed")', model)
        self.assertIn('@SerializedName("turn_speed")', model)
        self.assertIn(
            "ControlSpeedStore.setLinearMmS((mps * 1000f).roundToInt().toFloat())",
            manager,
        )
        self.assertIn("ControlSpeedStore.setAngularPercent(", manager)
        self.assertLess(
            route.index("send_region_command, CMD_REGION_PARAMS"),
            route.index("robot_state.set_working_params(**applied)"),
        )


if __name__ == "__main__":
    unittest.main()
