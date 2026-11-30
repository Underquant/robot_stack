from deploy.config_packaging import (
    find_non_generic_identity_values,
    find_nonempty_secret_values,
    sanitize_config_file,
)


def test_sanitize_config_file_resets_identity_and_secrets(tmp_path):
    config = tmp_path / "config.yaml"
    config.write_text(
        "\n".join(
            [
                'device_id: "robot-17"  # keep comment',
                'device_no: "900000000000001"',
                'robot_name: "site robot"',
                'robot_model: "SITE-MODEL"',
                'robot_type: "robot_grinder_2h"',
                'platform_mqtt_user: "user"',
                'platform_mqtt_pass: "pass"',
                'platform_device_secret: "secret"',
                'platform_log_token: "token"',
                'amap_key: "key"',
                'platform_http_host: "https://example.invalid"',
            ]
        )
        + "\n",
        encoding="utf-8",
    )

    changed = sanitize_config_file(config)
    text = config.read_text(encoding="utf-8")

    assert "device_id" in changed
    assert '"car_001"  # keep comment' in text
    assert '"robot_grinder_2h"' in text
    assert '"https://example.invalid"' in text
    assert '"key"' in text
    assert find_nonempty_secret_values(config) == []
    assert find_non_generic_identity_values(config) == []


def test_find_nonempty_secret_values_detects_log_token(tmp_path):
    config = tmp_path / "config.yaml"
    config.write_text('platform_log_token: "token"\n', encoding="utf-8")

    assert find_nonempty_secret_values(config) == ["platform_log_token"]
