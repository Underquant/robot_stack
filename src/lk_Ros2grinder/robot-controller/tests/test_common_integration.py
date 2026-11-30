"""SbRos2grinder migration smoke tests."""

import re
import time
from pathlib import Path

from fastapi.testclient import TestClient

import sbkit
import sbkit.ros as ros
import app as app_module
import app.routes.api  # noqa: F401


def test_backend_uses_sbkit_directly():
    assert ros.robot_state is sbkit.robot_state
    assert ros.send_nav_command is sbkit.send_nav_command
    vfd_hw = __import__(
        "sbkit.ros.vendors.grinder.vfd_hw",
        fromlist=["publish_vfd_speed"],
    )
    assert callable(vfd_hw.publish_vfd_speed)


def test_ros_status_endpoint_uses_common_lifecycle():
    response = TestClient(app_module.app).get("/api/v1/ros/status")
    assert response.status_code == 200
    payload = response.json()
    assert payload["status"] == "success"
    assert "healthy" in payload["data"]
    assert "motion_owner" in payload["data"]["ros_info"]


def test_application_lifespan_initializes_and_shuts_down():
    from app.database import UserEntity, db

    for _ in range(2):
        with TestClient(app_module.app) as client:
            assert client.get("/api/v1/ros/status").status_code == 200
            live = client.get("/api/v1/health/live")
            assert live.status_code == 200
            assert live.json()["data"]["status"] == "alive"
            deadline = time.monotonic() + 3.0
            while True:
                ready = client.get("/api/v1/health/ready")
                if ready.status_code == 200 or time.monotonic() >= deadline:
                    break
                time.sleep(0.05)
            assert ready.status_code == 200, ready.json()
            assert ready.json()["data"]["ready"] is True
            metrics = client.get("/metrics")
            assert metrics.status_code == 200
            assert "sbkit_db_query_total" in metrics.text
            diagnostics = client.get("/api/v1/diagnostics")
            assert diagnostics.status_code == 200
            assert "process" in diagnostics.json()["data"]
            assert db().find_by(UserEntity, username="admin")


def test_grinder_model_configuration_is_present():
    from sbkit.models import list_models, set_models_dir

    set_models_dir(str(Path(__file__).resolve().parents[1] / "config" / "models"))
    models = set(list_models())
    assert "robot_grinder_1h" in models
    assert "robot_grinder_2h" in models


def test_business_code_and_release_layout_depend_on_common():
    project = Path(__file__).resolve().parents[1]
    root = project.parent
    stale_import = re.compile(
        r"^\s*(?:from|import)\s+(?:sbRos|sbCommon)(?:\.|\s|$)|"
        r"^\s*(?:from|import)\s+sbkit\.(?:ai|db|iot)(?:\.|\s|$)|"
        r"^\s*from\s+sbkit\.common\."
        r"(?:logging|config_utils|auth|response|backoff|retry|"
        r"circuit_breaker|rate_limit|protected_call|async_worker|"
        r"http_client|http_cache|json_io|upload|protected_http|wifi|"
        r"location|process_probe|durable_json_queue|parameters|"
        r"version_lock)\s+import\b",
        re.MULTILINE,
    )
    offenders = []
    for area in ("app", "business", "sbRosMqtt", "sbRosPackage"):
        for path in (project / area).rglob("*.py"):
            if stale_import.search(path.read_text(encoding="utf-8")):
                offenders.append(str(path.relative_to(project)))
    assert offenders == []

    requirements = (project / "requirements.txt").read_text(encoding="utf-8")
    assert f"subei-sbkit=={sbkit.__version__}" in requirements
    assert ros.APP_VERSION == (project / "VERSION").read_text(
        encoding="utf-8"
    ).strip()
    setup_source = (project / "setup.py").read_text(encoding="utf-8")
    assert "'business'" in setup_source
    assert "'app'" in setup_source
    assert (project / "business" / "__init__.py").is_file()
    assert (project / "sbRosPackage" / "robot_actions" / "package.xml").is_file()

    android_build = (root / "app" / "app" / "build.gradle.kts").read_text(
        encoding="utf-8"
    )
    android_libs = root / "app" / "app" / "libs"
    for aar in ("sbmap-release.aar", "sbtools-release.aar"):
        assert f"libs/{aar}" in android_build
        assert (android_libs / aar).is_file()


def test_path_follower_auto_velocity_uses_common_safety_gate():
    project = Path(__file__).resolve().parents[1]
    source = (
        project
        / "sbRosPackage"
        / "robot_path_follower"
        / "robot_path_follower"
        / "path_follower.py"
    ).read_text(encoding="utf-8")

    assert "from sbkit.ros.motion_safety import" in source
    assert "self.cmd_pub = _GuardedTwistPublisher" in source
    assert "self._cmd_pub_raw.publish(twist)" in source
    assert source.count("self._cmd_pub_raw.publish(") == 1
    assert "'/motion_safety/command'" in source
    assert "'/motion_safety/state'" in source


def test_ota_uses_common_parameter_key_migrator():
    project = Path(__file__).resolve().parents[1]
    source = (project / "deploy" / "update.sh").read_text(encoding="utf-8")

    assert "_migrate_ota_parameters()" in source
    assert "python3 -m sbkit.deploy.ota_parameters" in source
    assert "--manifest \"$_pkg/ota_parameters.json\"" in source
    assert "--var \"install_dir=$_install\"" in source
    assert "--mode yaml" in source
    assert "--mode env" in source
    assert "if ! _migrate_ota_parameters \"$src_dir\" \"$INSTALL_DIR\"; then" in source
    assert '_fail_status "配置迁移失败"' in source
    assert source.index("if ! _migrate_ota_parameters") < (
        source.index("_deploy_ros_workspace")
    )
