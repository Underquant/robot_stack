#!/usr/bin/env python3
"""地图下发脚本 — 将本地 maps 目录整包同步到远程机器人"""
import os
import stat
import sys

import paramiko

from config import CURRENT_ROBOT

HOST = CURRENT_ROBOT["host"]
PORT = CURRENT_ROBOT["port"]
USER = CURRENT_ROBOT["user"]
PASSWORD = CURRENT_ROBOT["password"]
MAPS_DIR = CURRENT_ROBOT["maps_dir"]

# 本文件落位后不在 sbkit 包内（资产树，装在 <工程>/deploy/），无法用相对导入。
# 工程根由环境变量 ROBOT_PROJECT_ROOT 注入，缺省回退到本文件上溯两层（<工程>/deploy/ → <工程>）。
_ENV_ROOT = os.environ.get("ROBOT_PROJECT_ROOT", "")


def project_root(cli_root: str = None) -> str:
    """工程根：命令行参数 > 环境变量 ROBOT_PROJECT_ROOT > 本文件上溯两层（历史默认）"""
    return os.path.abspath(cli_root or _ENV_ROOT or
                           os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


_LOCAL_MAPS = os.path.join(project_root(), "maps")


def _sftp_walk(sftp, remote_dir):
    """递归列出远程目录下所有 (相对路径, size, mtime)"""
    entries = []
    stack = [remote_dir]
    while stack:
        cur = stack.pop()
        try:
            listing = sftp.listdir_attr(cur)
        except FileNotFoundError:
            continue
        for attr in listing:
            rel = os.path.relpath(os.path.join(cur, attr.filename), remote_dir)
            rel = rel.replace("\\", "/")
            full = f"{cur}/{attr.filename}"
            if stat.S_ISDIR(attr.st_mode):
                stack.append(full)
            else:
                entries.append((rel, full, attr.st_size, int(attr.st_mtime)))
    return entries


def _local_walk(local_dir):
    """递归列出本地目录下所有 (相对路径, 绝对路径, size)"""
    entries = []
    for root, dirs, files in os.walk(local_dir):
        for name in files:
            abs_path = os.path.join(root, name)
            rel = os.path.relpath(abs_path, local_dir).replace("\\", "/")
            entries.append((rel, abs_path, os.path.getsize(abs_path)))
    return entries


def sync():
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    print(f"[连接] {USER}@{HOST}:{PORT}", flush=True)
    ssh.connect(HOST, PORT, USER, PASSWORD, timeout=15)

    sftp = ssh.open_sftp()
    try:
        # 确保远程目录存在
        _ensure_dir(sftp, MAPS_DIR)

        local_files = {rel: (abs_path, size) for rel, abs_path, size in _local_walk(_LOCAL_MAPS)}
        remote_files = {rel: (full, size, mtime) for rel, full, size, mtime in _sftp_walk(sftp, MAPS_DIR)}

        # 1. 上传新增/变更文件（大小不同则重新上传）
        to_upload = []
        for rel, (abs_path, size) in sorted(local_files.items()):
            if rel not in remote_files or remote_files[rel][1] != size:
                to_upload.append((rel, abs_path))

        # 2. 删除本地已不存在的远端文件
        #    （大小不一致的远端文件通过重新上传覆盖，不删除，避免误删刚上传的新文件）
        to_delete = []
        for rel, (full, size, _mtime) in remote_files.items():
            if rel not in local_files:
                to_delete.append(full)

        print(f"[比对] 本地 {len(local_files)} 个文件, 远端 {len(remote_files)} 个文件", flush=True)
        print(f"[上传] {len(to_upload)} 个文件", flush=True)
        for rel, abs_path in to_upload:
            remote_full = f"{MAPS_DIR}/{rel}"
            _ensure_dir(sftp, os.path.dirname(remote_full))
            sftp.put(abs_path, remote_full)
            print(f"  [OK] {rel}", flush=True)

        print(f"[删除] {len(to_delete)} 个文件", flush=True)
        for full in sorted(to_delete):
            try:
                sftp.remove(full)
                print(f"  [DEL] {full}", flush=True)
            except FileNotFoundError:
                pass

        # 清理空的远端目录
        _clean_empty_dirs(sftp, MAPS_DIR)

        print("=" * 50, flush=True)
        print(f"[完成] 地图已下发至 {MAPS_DIR}", flush=True)
    finally:
        sftp.close()
        ssh.close()


def _ensure_dir(sftp, path):
    """递归创建远程目录"""
    parts = path.lstrip("/").split("/")
    cur = ""
    for part in parts:
        cur = f"{cur}/{part}"
        try:
            sftp.stat(cur)
        except FileNotFoundError:
            try:
                sftp.mkdir(cur)
            except OSError:
                pass


def _clean_empty_dirs(sftp, root):
    """自底向上删除空目录（最多删到 root 本身）"""
    def _rm_empty(path):
        try:
            listing = sftp.listdir_attr(path)
        except FileNotFoundError:
            return True
        for attr in listing:
            if stat.S_ISDIR(attr.st_mode):
                if _rm_empty(f"{path}/{attr.filename}"):
                    try:
                        sftp.rmdir(f"{path}/{attr.filename}")
                    except OSError:
                        pass
            else:
                return False
        return True

    _rm_empty(root)


if __name__ == "__main__":
    try:
        sync()
    except Exception as e:
        print(f"[ERROR] 下发失败: {e}", flush=True)
        sys.exit(1)
