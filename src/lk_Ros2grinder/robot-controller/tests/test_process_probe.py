import os

from sbkit.common.runtime.process_probe import find_matching_processes


def write_cmdline(root, pid, cmdline):
    directory = root / str(pid)
    directory.mkdir()
    (directory / "cmdline").write_bytes(cmdline.replace(" ", "\x00").encode())


def test_find_matching_processes(tmp_path):
    write_cmdline(tmp_path, 101, "python3 robot_controller.py")
    write_cmdline(tmp_path, 102, "python3 other.py")
    write_cmdline(tmp_path, 103, "grep robot_controller.py")
    write_cmdline(tmp_path, 104, "pkill robot_controller")
    write_cmdline(tmp_path, os.getpid(), "python3 robot_controller.py")
    (tmp_path / "not-a-pid").mkdir()

    assert find_matching_processes(
        r"robot_controller", proc_root=str(tmp_path)
    ) == [("101", "python3 robot_controller.py")]


def test_find_matching_processes_distinguishes_unavailable_and_invalid(tmp_path):
    assert find_matching_processes("anything", proc_root=str(tmp_path)) == []
    assert find_matching_processes("(", proc_root=str(tmp_path)) is None
    assert find_matching_processes("anything", proc_root=str(tmp_path / "missing")) is None
