import hashlib
import io
import json
import tarfile
from pathlib import Path

import pytest

from deploy import ota_release as ota


def _write_signing_pair(root: Path) -> None:
    from cryptography.hazmat.primitives import serialization
    from cryptography.hazmat.primitives.asymmetric import rsa

    signing = root / "deploy" / "signing"
    signing.mkdir(parents=True)
    private_key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    signing.joinpath("private.pem").write_bytes(
        private_key.private_bytes(
            serialization.Encoding.PEM,
            serialization.PrivateFormat.PKCS8,
            serialization.NoEncryption(),
        )
    )
    signing.joinpath("public.pem").write_bytes(
        private_key.public_key().public_bytes(
            serialization.Encoding.PEM,
            serialization.PublicFormat.SubjectPublicKeyInfo,
        )
    )


def _write_package(root: Path, version: str) -> Path:
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import padding

    package, checksum_path, signature_path = ota._package_paths(root, version)
    package.parent.mkdir(parents=True)
    payload = b"payload\n"
    with tarfile.open(package, "w:gz") as archive:
        for name in ota._REQUIRED_PACKAGE_FILES:
            if name == "robot-controller/VERSION":
                data = f"{version}\n".encode()
            elif name == "firmware_manifest.json":
                data = json.dumps({"version": version, "robot_types": []}).encode()
            elif name == "robot-controller/MANIFEST.json":
                data = json.dumps(
                    {
                        "version": version,
                        "files": [
                            {
                                "path": "payload.txt",
                                "sha256": hashlib.sha256(payload).hexdigest(),
                            }
                        ],
                    }
                ).encode()
            else:
                data = b"required\n"
            info = tarfile.TarInfo(name)
            info.size = len(data)
            archive.addfile(info, io.BytesIO(data))
        info = tarfile.TarInfo("robot-controller/payload.txt")
        info.size = len(payload)
        archive.addfile(info, io.BytesIO(payload))

    digest = ota.sha256_file(package)
    checksum_path.write_text(f"{digest}  {package.name}\n", encoding="utf-8")
    private_key = serialization.load_pem_private_key(
        (root / "deploy" / "signing" / "private.pem").read_bytes(), password=None
    )
    signature_path.write_bytes(
        private_key.sign(package.read_bytes(), padding.PKCS1v15(), hashes.SHA256())
    )
    return package


def test_version_device_and_platform_validation():
    assert ota.bump_version("2.1.49", "patch") == "2.1.50"
    assert ota.bump_version("2.1.49", "minor") == "2.2.0"
    assert ota.bump_version("2.1.49", "major") == "3.0.0"
    with pytest.raises(ota.PublishError, match="semver"):
        ota.parse_version("2.1.49-grinder-s1")

    assert ota.validate_device_no("900000000000001") == "900000000000001"
    with pytest.raises(ota.PublishError, match="15 位"):
        ota.validate_device_no("123")

    assert (
        ota.validate_platform_host("https://z2.subei88.com/")
        == "https://z2.subei88.com"
    )
    for invalid in ("http://z2.subei88.com", "https://z2.subei88.com/api", "https://"):
        with pytest.raises(ota.PublishError):
            ota.validate_platform_host(invalid)

    assert ota.platform_url("https://example.invalid", "check").endswith("/check")
    assert ota.platform_url("https://example.invalid", "upload").endswith("/upload")
    with pytest.raises(ota.PublishError, match="不允许"):
        ota.platform_url("https://example.invalid", "upgrade")


def test_idle_preflight_rejects_active_robot():
    idle = {"robot_mode": "idle", "nav_active": False, "job_state": "ready"}
    ota.validate_remote_idle_state(idle)

    for state in (
        {},
        {"robot_mode": "navigation", "nav_active": True, "job_state": "idle"},
        {"robot_mode": "idle", "nav_active": True, "job_state": "running"},
        {"robot_mode": "idle", "nav_active": False, "job_state": "paused"},
    ):
        with pytest.raises(ota.PublishError, match="空闲"):
            ota.validate_remote_idle_state(state)


def test_platform_check_treats_no_update_as_normal(monkeypatch):
    def fake_http_json(url, method="GET", data=None, timeout=60):
        assert "/check?" in url
        return (
            {
                "success": False,
                "msg": "没有新版本",
                "data": {"deviceNo": "900000000000001", "hasUpgrade": False},
            },
            None,
            "",
        )

    monkeypatch.setattr(ota, "_http_json", fake_http_json)
    status = ota.platform_check("https://example.invalid", "900000000000001", "2.1.49")
    assert status["message"] == "没有新版本"
    assert status["hasUpgrade"] is False


def test_prebuilt_manifest_rejects_missing_and_corrupt_artifacts(tmp_path):
    version = "2.1.50"
    directory = ota._prebuilt_dir(tmp_path, version)
    artifact = directory / "pkg" / "mod.cpython-310-aarch64-linux-gnu.so"
    artifact.parent.mkdir(parents=True)
    artifact.write_bytes(b"ELF")
    manifest = {
        "version": version,
        "files": {
            "pkg/mod.py": {
                "so": artifact.name,
                "size": artifact.stat().st_size,
                "sha256": ota.sha256_file(artifact),
            }
        },
    }
    directory.joinpath("PREBUILD.json").write_text(
        json.dumps(manifest), encoding="utf-8"
    )

    assert ota.validate_prebuilt(tmp_path, version, {"pkg/mod.py"}) == 1

    artifact.write_bytes(b"corrupt")
    with pytest.raises(ota.PublishError, match="大小不符"):
        ota.validate_prebuilt(tmp_path, version, {"pkg/mod.py"})


def test_package_selfcheck_checks_hash_signature_and_manifest(tmp_path):
    version = "2.1.50"
    _write_signing_pair(tmp_path)
    package = _write_package(tmp_path, version)

    result = ota.validate_package(tmp_path, version)
    assert result["sha256"] == ota.sha256_file(package)
    assert result["manifest_files"] == 1

    package.write_bytes(package.read_bytes() + b"tampered")
    with pytest.raises(ota.PublishError, match="SHA256|签名"):
        ota.validate_package(tmp_path, version)


def test_local_only_dry_run_does_not_mutate_release_inputs(
    tmp_path, monkeypatch, capsys
):
    version = "2.1.49"
    tmp_path.joinpath("VERSION").write_text(f"{version}\n", encoding="utf-8")
    config = tmp_path / "config" / "config.yaml"
    config.parent.mkdir()
    config.write_text(
        'platform_http_host: "https://example.invalid"\n', encoding="utf-8"
    )
    _write_signing_pair(tmp_path)
    monkeypatch.setattr(ota, "PROJECT_ROOT", tmp_path)

    rc = ota.main(
        [
            "--bump",
            "patch",
            "--device-no",
            "900000000000001",
            "--dry-run",
            "--local-only",
        ]
    )

    assert rc == 0
    assert tmp_path.joinpath("VERSION").read_text(encoding="utf-8").strip() == version
    assert not (tmp_path / "dist").exists()
    assert "未编译、未上传、未下发" in capsys.readouterr().out


def test_prune_dist_counts_leftovers_outside_top_level_packages(tmp_path):
    """包已被删、只剩状态文件的旧版本也要按 keep 清理，否则 dist 会越攒越多。"""
    dist = tmp_path / "dist"
    for sub in ("installer/publish", "ota-state", "prebuilt-so", "ws-payload"):
        (dist / sub).mkdir(parents=True)
    for version in ("2.2.3", "2.2.4", "2.2.5"):
        (dist / f"robot-controller-v{version}.tar.gz").write_bytes(b"x")
    for version in ("2.1.54", "2.2.3", "2.2.4", "2.2.5"):
        (dist / "ota-state" / f"v{version}.json").write_text("{}", encoding="utf-8")
        (dist / "ws-payload" / f"v{version}.json").write_text("{}", encoding="utf-8")
    (dist / "installer" / "publish" / "robot-controller-installer-v2.1.54.bin").write_bytes(b"x")

    ota._prune_dist(tmp_path, "2.2.5", keep=3)

    assert sorted(p.name for p in (dist / "ota-state").iterdir()) == [
        "v2.2.3.json",
        "v2.2.4.json",
        "v2.2.5.json",
    ]
    assert not (dist / "ws-payload" / "v2.1.54.json").exists()
    assert not (dist / "installer" / "publish" / "robot-controller-installer-v2.1.54.bin").exists()
    assert (dist / "robot-controller-v2.2.5.tar.gz").exists()
