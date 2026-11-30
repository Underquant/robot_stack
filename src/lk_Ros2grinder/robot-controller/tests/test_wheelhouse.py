import zipfile

import pytest

from deploy.installer.wheelhouse import WheelhouseError, validate_wheelhouse


def _make_wheel(path, name, version, platform="manylinux2014_aarch64"):
    dist_info = f"{name.replace('-', '_')}-{version}.dist-info"
    metadata = f"Metadata-Version: 2.1\nName: {name}\nVersion: {version}\n\n"
    with zipfile.ZipFile(path, "w") as archive:
        archive.writestr(f"{dist_info}/METADATA", metadata)


def test_validate_wheelhouse_accepts_pure_and_aarch64_wheels(tmp_path):
    _make_wheel(tmp_path / "demo-1.0-py3-none-any.whl", "demo", "1.0", "any")
    _make_wheel(
        tmp_path / "native-1.0-cp310-cp310-manylinux2014_aarch64.whl",
        "native",
        "1.0",
    )

    assert validate_wheelhouse(tmp_path) == [
        "demo-1.0-py3-none-any.whl",
        "native-1.0-cp310-cp310-manylinux2014_aarch64.whl",
    ]


def test_validate_wheelhouse_rejects_duplicate_distribution(tmp_path):
    _make_wheel(tmp_path / "demo-1.0-py3-none-any.whl", "demo", "1.0", "any")
    _make_wheel(tmp_path / "demo-2.0-py3-none-any.whl", "demo", "2.0", "any")

    with pytest.raises(WheelhouseError, match="存在多个版本"):
        validate_wheelhouse(tmp_path)


def test_validate_wheelhouse_rejects_wrong_platform(tmp_path):
    _make_wheel(
        tmp_path / "demo-1.0-cp310-cp310-manylinux2014_x86_64.whl",
        "demo",
        "1.0",
        "manylinux2014_x86_64",
    )

    with pytest.raises(WheelhouseError, match="不是 aarch64"):
        validate_wheelhouse(tmp_path)


def test_validate_wheelhouse_rejects_corrupt_wheel(tmp_path):
    (tmp_path / "broken-1.0-py3-none-any.whl").write_bytes(b"not a zip")

    with pytest.raises(WheelhouseError, match="wheel 无法读取"):
        validate_wheelhouse(tmp_path)
