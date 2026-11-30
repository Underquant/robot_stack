"""Regression tests for the relocation handoff into odom_offset."""

from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def test_confirm_rebuilds_odom_basis_before_accepting_new_tf():
    source = (ROOT / "app/routes/mapLoc.py").read_text(encoding="utf-8")
    confirm = source[
        source.index("async def _confirm_and_verify"):
        source.index("async def _global_search")
    ]
    reset_at = confirm.index('"/odom_offset/reset_correction"')
    confirm_at = confirm.index('"/lightning/confirm_init"')

    assert reset_at < confirm_at


def test_manual_origin_uses_loc_server_and_does_not_search():
    source = (ROOT / "app/routes/mapLoc.py").read_text(encoding="utf-8")
    route = source[source.index('@loc_router.post("/origin")'):]

    assert "_auto_search" not in source
    assert "_MANUAL_SEARCH_MAX_M" not in source
    assert "_MANUAL_YAW_SEARCH_DEG" not in source
    assert '"/tf_pose"' in source
    assert "send_loc_command" in route
    assert "CMD_LOC_SWITCH" in route
    assert "CMD_LOC_START" in route
    assert "wait_result=True" in route
    assert 'target={"x": x, "y": y, "theta": theta, "strict_yaw": True}' in route
    assert "_confirm_and_verify(" not in route
    assert '"/initialpose"' not in route
    assert '"/lightning/confirm_init"' not in route
    assert "5×5m" not in route
    assert '"auto_searched": False' in route


def test_loc_start_result_is_synchronous_and_preserves_server_payload():
    action = (
        ROOT.parents[1]
        / "Common/python/sbkit/ros/actions/action_loc.py"
    ).read_text(encoding="utf-8")

    assert "_LOC_START_RESULT_TIMEOUT = 60.0" in action
    assert 'wait_result = bool(kwargs.get("wait_result", False))' in action
    assert "result_timeout=result_timeout" in action
    assert "extra or None" in action


def test_loc_server_only_succeeds_after_confirm_and_anchor_close():
    source = (
        ROOT
        / "sbRosPackage/robot_actions/robot_actions/servers/loc_server.py"
    ).read_text(encoding="utf-8")
    start = source[
        source.index("if cmd_id == CMD_LOC_START:"):
        source.index("if cmd_id == CMD_LOC_REPUBLISH:")
    ]

    assert "if not confirmed:" in start
    assert '"reason": "confirm_timeout"' in start
    assert "if not anchored:" in start
    assert '"reason": "anchor_not_closed"' in start
    assert start.index("if not anchored:") < start.index("goal_handle.succeed()")
    assert "_save_persistent_seed(" in start
    assert start.index("pose = self._last_odom_pose") < start.index(
        "_save_persistent_seed(")
    assert "pose[0], pose[1], pose[2]" in start
    assert '"source": "loc_server"' in start


def test_odom_offset_allows_explicit_relocation_jump_without_wall_override():
    source = (
        ROOT.parent
        / "hl_ws/boustrophedon_navigation/"
        "boustrophedon_navigation/odom_offset.py"
    ).read_text(encoding="utf-8")

    assert "self._relocation_until = time.monotonic() + 2.0" in source
    assert "not relocating and not self._hold" in source
    assert "if self._fx is None or relocating:" in source
    assert "self.anchor_max_total" in source
    assert "if self._raw is None or tf_ns > self._raw[2]:" in source
    assert "/wall_loc/pose" not in source
    assert "wall_pose_used" not in source


def test_relocalization_keeps_ndt_yaw_without_reapplying_manual_anchor():
    """Seed restore must close XY only; stale user yaw cannot override NDT."""
    source = (
        ROOT
        / "sbRosPackage/robot_actions/robot_actions/servers/loc_server.py"
    ).read_text(encoding="utf-8")
    align = source[
        source.index("def _align_odom_to_anchor"):
        source.index("def _reanchor_after_confirm")
    ]
    assert "_pub_odom_yaw_anchor.publish" not in align


def test_open_map_defaults_reduce_unobservable_axis_pull():
    config = (
        ROOT.parent
        / "hl_ws/lightning-lm-master/config/default_livox.yaml"
    ).read_text(encoding="utf-8")

    assert "auto_corridor_degeneracy_threshold: 0.20" in config
    assert "auto_corridor_longitudinal_weight: 0.02" in config


def test_last_confirmed_origin_is_persisted_and_restored():
    source = (
        ROOT
        / "sbRosPackage/robot_actions/robot_actions/servers/loc_server.py"
    ).read_text(encoding="utf-8")

    assert 'SEED_FILE_NAME = "localization_seed.json"' in source
    assert "self._load_persistent_seed()" in source
    assert "self._save_persistent_seed(" in source
    assert "self._restore_persistent_seed_once" in source
    assert "持久化定位恢复成功" in source


def test_healthy_localization_is_persisted_for_all_entrypoints():
    """loc_server owns persistence after any successful localization entrypoint."""
    source = (
        ROOT
        / "sbRosPackage/robot_actions/robot_actions/servers/loc_server.py"
    ).read_text(encoding="utf-8")
    policy = source[
        source.index("def _persist_healthy_seed"):
        source.index("def _restore_persistent_seed_once")
    ]

    assert "self.create_timer(1.0, self._persist_healthy_seed)" in source
    assert "self._loc_status != LOC_STATUS_GOOD" in policy
    assert "HEALTH_STATUS_STALE" in policy
    assert "SEED_PERSIST_MOVE_M" in policy
    assert "SEED_PERSIST_YAW_RAD" in policy
    assert "SEED_PERSIST_HEARTBEAT_S" in policy
    assert 'self._save_persistent_seed(' in policy
    assert '"healthy loc_status=GOOD", quiet=True' in policy

    save = source[
        source.index("def _save_persistent_seed"):
        source.index("def _persist_healthy_seed")
    ]
    assert "with self._persistent_seed_lock:" in save


def test_map_switch_invalidates_old_map_health_pose_before_persisting():
    source = (
        ROOT
        / "sbRosPackage/robot_actions/robot_actions/servers/loc_server.py"
    ).read_text(encoding="utf-8")
    update = source[
        source.index("def _update_lightning_map_path"):
        source.index("def _publish_map_files")
    ]
    invalidate_at = update.index("_invalidate_healthy_pose_cache(")
    write_at = update.index("paths.atomic_write_text(")

    assert "previous_map = self._yaml_map_name()" in update
    assert "if previous_map != map_name:" in update
    assert write_at < invalidate_at
    assert "self._loc_status = None" in update
    assert "self._seed_pose = None" in update
    assert "self._last_odom_pose = None" in update


def test_persistent_restore_retries_cold_start_and_avoids_duplicate_threads():
    source = (
        ROOT
        / "sbRosPackage/robot_actions/robot_actions/servers/loc_server.py"
    ).read_text(encoding="utf-8")

    assert "SEED_RESTORE_ATTEMPTS = 3" in source
    assert "SEED_RESTORE_CONFIRM_TIMEOUT = 20.0" in source
    assert "self._restore_seed_thread.is_alive()" in source
    assert "for attempt in range(1, SEED_RESTORE_ATTEMPTS + 1):" in source


def test_ota_stops_hl_ws_nodes_before_replacing_workspace():
    source = (ROOT / "deploy/update.sh").read_text(encoding="utf-8")
    payload_start = source.index('if [ -n "$EMBEDDED_WS_PAYLOAD" ]; then')
    stop_at = source.index(
        "hl_ws/install/lightning/lib/lightning/run_(loc|slam)_online")
    overwrite_at = source.index('_apply_hl_ws_payload', payload_start)

    assert stop_at < overwrite_at
    assert "boustrophedon_navigation.*odom_offset" in source
