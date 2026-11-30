#!/usr/bin/env python3
"""远程更新脚本 — 自动升版本 → 打包 → 部署"""
import argparse
import os
import socket
import subprocess
import sys
import time

# 禁用字节码缓存写入：沙箱环境会拦截对 python-sdk 目录下 __pycache__ 的写入，
# 导致命令被误报为失败（退出码 1）。此设置对本进程及子进程均生效。
sys.dont_write_bytecode = True
os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")
# 兜底：即使有子进程（如 build.py 内调用的 setup.py）未带 -B，
# 也把字节码缓存重定向到系统临时目录，避免写入受沙箱保护的 python-sdk。
os.environ.setdefault("PYTHONPYCACHEPREFIX", os.path.join(os.environ.get("TEMP", "/tmp"), "trae-pycache"))

import paramiko
from concurrent.futures import ThreadPoolExecutor, as_completed

from config import CURRENT_ROBOT

HOST = CURRENT_ROBOT["host"]
PORT = CURRENT_ROBOT["port"]
USER = CURRENT_ROBOT["user"]
PASSWORD = CURRENT_ROBOT["password"]

INSTALL_DIR = CURRENT_ROBOT["install_dir"]

# 本文件落位后不在 sbkit 包内（资产树，装在 <工程>/deploy/），无法用相对导入。
# 工程根由环境变量 ROBOT_PROJECT_ROOT 注入，缺省回退到本文件上溯两层（<工程>/deploy/ → <工程>）。
_ENV_ROOT = os.environ.get("ROBOT_PROJECT_ROOT", "")


def project_root(cli_root: str = None) -> str:
    """工程根：命令行参数 > 环境变量 ROBOT_PROJECT_ROOT > 本文件上溯两层（历史默认）"""
    return os.path.abspath(cli_root or _ENV_ROOT or
                           os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


_PROJECT_ROOT = project_root()
_VERSION_FILE = os.path.join(_PROJECT_ROOT, "VERSION")
_BUILD_SCRIPT = os.path.join(_PROJECT_ROOT, "build.py")

_FORCE_COMPILE = False
_BUMP_TYPE = "patch"
_NO_BUILD = False


class _Tee:
    """同时输出到终端和日志文件"""
    def __init__(self, path):
        self.file = open(path, "w", encoding="utf-8", buffering=1)

    def write(self, data):
        self.file.write(data)
        self.file.flush()
        try:
            sys.__stdout__.write(data)
        except UnicodeEncodeError:
            # Windows GBK 终端无法编码某些字符（如 ✓），回退为安全写法
            safe = data.encode(sys.__stdout__.encoding or 'utf-8', errors='replace').decode(sys.__stdout__.encoding or 'utf-8')
            sys.__stdout__.write(safe)
        sys.__stdout__.flush()

    def flush(self):
        self.file.flush()
        sys.__stdout__.flush()

    def close(self):
        self.file.close()


def _build():
    """调用 build.py 自动升版本并打包（终端全量输出 + 日志文件备份）"""
    cmd = [sys.executable, "-B", _BUILD_SCRIPT, "--bump", _BUMP_TYPE]

    print("=" * 60, flush=True)
    print("  [构建] 自动升级版本 + 打包", flush=True)
    print("=" * 60, flush=True)

    _dist_dir = os.path.join(_PROJECT_ROOT, "dist")
    os.makedirs(_dist_dir, exist_ok=True)
    _log_path = os.path.join(_dist_dir, "build.log")

    env = os.environ.copy()
    env["PYTHONUNBUFFERED"] = "1"
    with open(_log_path, "w", encoding="utf-8", errors="replace") as log_fh:
        with subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
            errors='replace', env=env
        ) as proc:
            # 终端全量输出 + 写日志文件
            for line in proc.stdout:
                log_fh.write(line)
                log_fh.flush()
                print(f"  {line}", end="", flush=True)
            proc.wait()

    if proc.returncode != 0:
        print("[ERROR] 打包失败", flush=True)
        sys.exit(1)
    else:
        print(f"  [OK] 构建完成 (日志已存: dist/build.log)", flush=True)


def _resolve_package():
    """读取最新 VERSION，解析包路径及签名文件"""
    with open(_VERSION_FILE) as f:
        ver = f.read().strip()
    pkg = os.path.join(_PROJECT_ROOT, "dist", f"robot-controller-v{ver}.tar.gz")
    return ver, pkg, pkg + ".sha256", pkg + ".sig"


def _exec(ssh, cmd, timeout=120):
    stdin, stdout, stderr = ssh.exec_command(cmd, timeout=timeout)
    out = stdout.read().decode("utf-8", errors="replace")
    err = stderr.read().decode("utf-8", errors="replace")
    rc = stdout.channel.recv_exit_status()
    return out.strip(), err.strip(), rc


def _sudo(ssh, cmd, timeout=300):
    """带超时的 sudo 执行，逐行读取并实时输出"""
    chan = ssh.get_transport().open_session()
    chan.settimeout(timeout)
    chan.get_pty()
    chan.exec_command(f"sudo -S {cmd}")

    # 发送 sudo 密码
    try:
        stdin = chan.makefile('wb', -1)
        stdin.write(PASSWORD + "\n")
        stdin.flush()
    finally:
        stdin.close()

    collected = []
    try:
        stdout_fh = chan.makefile('rb', -1)
        for raw_line in stdout_fh:
            decoded = raw_line.decode("utf-8", errors="replace").rstrip("\n").rstrip("\r")
            collected.append(decoded)
            # 实时输出到终端（过滤 password 回显行）
            text = decoded.strip()
            if text and "password" not in text.lower():
                try:
                    print(f"  {text}", flush=True)
                except UnicodeEncodeError:
                    enc = getattr(sys.__stdout__, 'encoding', None) or 'utf-8'
                    safe = text.encode(enc, errors='replace').decode(enc)
                    print(f"  {safe}", flush=True)
    except (socket.timeout, OSError):
        pass

    try:
        stderr_fh = chan.makefile_stderr('rb', -1)
        err_data = stderr_fh.read()
        if err_data:
            decoded_err = err_data.decode("utf-8", errors="replace").strip()
            if decoded_err and "password" not in decoded_err.lower():
                err_line = f"[STDERR] {decoded_err}"
                collected.append(err_line)
                print(f"  {err_line}", flush=True)
    except (socket.timeout, OSError):
        pass

    try:
        rc = chan.recv_exit_status()
    except (socket.timeout, OSError):
        rc = -1
    return "\n".join(collected), rc


def _upload_file(ssh, local_path, remote_path, desc):
    """通过独立 SFTP 客户端上传文件（线程安全）"""
    transport = ssh.get_transport()
    sftp = paramiko.SFTPClient.from_transport(transport)
    try:
        sftp.put(local_path, remote_path)
        print(f"  [OK] {desc}", flush=True)
    finally:
        sftp.close()


def _fetch_diagnostics(ssh):
    """服务异常时自动拉取远程诊断日志"""
    print("\n" + "=" * 60, flush=True)
    print("  [诊断] 拉取远程日志...", flush=True)
    print("=" * 60, flush=True)

    cmds = [
        ("systemd 日志 (最后 60 行)", "journalctl -u robot-controller -n 60 --no-pager 2>&1 || echo journalctl不可用"),
        ("boot 日志", f"ls -t {INSTALL_DIR}/logs/boot/start_*.log 2>/dev/null | head -1 | xargs tail -80 2>/dev/null || echo 无boot日志"),
        ("crash 日志", f"ls -t {INSTALL_DIR}/logs/crash_*.log 2>/dev/null | head -1 | xargs cat 2>/dev/null || echo 无crash日志"),
        ("chassis 日志 (最后 20 行)", f"tail -20 {INSTALL_DIR}/logs/chassis.log 2>/dev/null || echo 无chassis日志"),
        ("Docker 日志 (最后 20 行)", f"tail -20 {INSTALL_DIR}/logs/docker_containers.log 2>/dev/null || echo 无docker日志"),
        ("端口检查", "ss -tlnp | grep -E '8000|8080' 2>/dev/null || echo 无监听端口"),
        ("进程检查", "ps aux | grep -E 'main.py|uvicorn' | grep -v grep || echo 无main.py进程"),
    ]

    for title, cmd in cmds:
        print(f"\n  --- {title} ---", flush=True)
        out, err, _ = _exec(ssh, cmd, timeout=15)
        if out:
            for line in out.splitlines():
                print(f"  | {line}", flush=True)
        if err:
            for line in err.splitlines():
                print(f"  [E] {line}", flush=True)
    print("\n" + "=" * 60, flush=True)


def deploy():
    _dist_dir = os.path.join(_PROJECT_ROOT, "dist")
    os.makedirs(_dist_dir, exist_ok=True)
    tee = _Tee(os.path.join(_dist_dir, "deploy.log"))
    old_stdout = sys.stdout
    sys.stdout = tee
    try:
        _do_deploy()
    finally:
        sys.stdout.flush()
        sys.stdout = old_stdout
        tee.close()


def _do_deploy():
    # 1. 构建
    #    --no-build: 包已由 deploy/prebuild_so.py 在车机上预编好（二进制包），此时再走
    #    build.py --bump 会自增版本并重新打一个**源码包**，把要发的二进制包绕过去。
    if _NO_BUILD:
        print("[构建] --no-build: 跳过 build.py，直接使用 dist 下当前 VERSION 的包", flush=True)
    else:
        _build()
    _VER, PACKAGE, PACKAGE_SHA256, PACKAGE_SIG = _resolve_package()
    if not os.path.isfile(PACKAGE):
        print(f"[ERROR] 包不存在: {PACKAGE}", flush=True)
        print("        （--no-build 时需先运行 python deploy/prebuild_so.py 生成）", flush=True)
        sys.exit(1)
    REMOTE_PKG_NAME = f"robot-controller-v{_VER}.tar.gz"
    REMOTE_SHA256_NAME = f"{REMOTE_PKG_NAME}.sha256"
    REMOTE_SIG_NAME = f"{REMOTE_PKG_NAME}.sig"
    remote_pkg = f"/tmp/{REMOTE_PKG_NAME}"

    # 2. SSH 连接（带重试）
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    for attempt in range(1, 4):
        try:
            ssh.connect(HOST, PORT, USER, PASSWORD, timeout=15)
            break
        except Exception as e:
            if attempt < 3:
                print(f"  [WARN] SSH连接失败 (第{attempt}次), 重试...: {e}", flush=True)
                time.sleep(5)
            else:
                raise

    # 3. 并行上传包、校验文件、签名文件
    print(f"[1-3/7] 并行上传包 ({os.path.getsize(PACKAGE)/1024:.0f} KB)、校验文件、签名文件...", flush=True)
    with ThreadPoolExecutor(max_workers=3) as pool:
        futures = []
        futures.append(pool.submit(
            _upload_file, ssh, PACKAGE, remote_pkg,
            f"包 ({os.path.getsize(PACKAGE) / 1024:.0f} KB)"))
        futures.append(pool.submit(
            _upload_file, ssh, PACKAGE_SHA256,
            f"/tmp/{REMOTE_SHA256_NAME}", "SHA256 校验文件"))
        if os.path.exists(PACKAGE_SIG):
            futures.append(pool.submit(
                _upload_file, ssh, PACKAGE_SIG,
                f"/tmp/{REMOTE_SIG_NAME}", "签名文件"))
        else:
            print("  [WARN] 无签名文件，跳过", flush=True)
        for f in as_completed(futures):
            f.result()  # 向上抛异常

    # 4. SHA256 校验
    print("[4/7] 校验包完整性...", flush=True)
    out, err, rc = _exec(ssh, f"cd /tmp && sha256sum -c {REMOTE_SHA256_NAME} 2>&1", timeout=30)
    if rc != 0:
        print(f"[ERROR] SHA256 校验失败! 输出: {out}", flush=True)
        ssh.close()
        return
    print("  [OK] SHA256 校验通过", flush=True)

    # 5. 备份旧版本号
    print("[5/7] 备份旧版本号...", flush=True)
    out, err, _ = _exec(ssh, f"cat {INSTALL_DIR}/VERSION 2>/dev/null || echo unknown", timeout=10)
    old_ver = out.strip()

    # 6. 上传 update.sh
    sftp = ssh.open_sftp()
    print("[6/7] 上传更新脚本...", flush=True)
    local_update_sh = os.path.join(os.path.dirname(os.path.abspath(__file__)), "update.sh")
    remote_script = "/tmp/robot-controller-update.sh"
    with open(local_update_sh, "rb") as f:
        data = f.read().replace(b"\r\n", b"\n")
    with sftp.open(remote_script, "wb") as f:
        f.write(data)
    sftp.chmod(remote_script, 0o755)
    sftp.close()

    # 7. 后台触发 update.sh（nohup 独立于本地 SSH，避免长连接在编译期被中断导致远端 update 被 SIGHUP 杀死）
    print(f"[7/7] 后台触发远程更新并重启 (旧版本: {old_ver})...", flush=True)
    remote_cmd = f"bash {remote_script} --local {remote_pkg}"
    if _FORCE_COMPILE:
        remote_cmd += " --force-compile"
    remote_log = "/tmp/robot-controller-update.log"
    trigger = (
        f"echo '{PASSWORD}' | sudo -S nohup bash -c '{remote_cmd}' > {remote_log} 2>&1 &"
    )
    _exec(ssh, trigger, timeout=30)
    ssh.close()

    # 轮询远程日志（每 30s，最多 60 分钟），实时打印新增行
    print("[轮询] 远程更新已在后台执行，日志: /tmp/robot-controller-update.log", flush=True)
    sudo_out = ""
    seen = 0
    start_ts = time.time()
    while time.time() - start_ts < 3600:
        time.sleep(30)
        s2 = paramiko.SSHClient()
        s2.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            s2.connect(HOST, PORT, USER, PASSWORD, timeout=15)
        except Exception as e:
            print(f"  [WARN] 轮询连接失败: {e}", flush=True)
            continue
        # 这里不能加 `| head -c N` 限流：必须一次读到文件尾，seen 才可以安全地推进到
        # wc -c 给出的总长度。曾用 head -c 6000 限流，超出部分被丢弃、seen 却仍跳到
        # 文件尾，于是 service_restarted=yes 这类标记可能永久读不到 ⟹ 发布被误判失败
        # （2026-09-19 发布 2.0.125 时实际踩到）。
        new, _, _ = _exec(
            s2,
            f"tail -c +{seen + 1} {remote_log} 2>/dev/null; "
            f"echo; echo '---LEN---'; wc -c < {remote_log} 2>/dev/null",
            timeout=20,
        )
        # rsplit：万一日志正文里也出现该字样，以末尾那个（本命令 echo 的）为准
        parts = new.rsplit("---LEN---", 1)
        if len(parts) == 2:
            chunk = parts[0].rstrip()
            try:
                seen = int(parts[1].strip())
            except ValueError:
                pass
            if chunk:
                sudo_out += chunk + "\n"
                for line in chunk.splitlines():
                    t = line.strip()
                    if t and "password" not in t.lower():
                        print(f"  {t}", flush=True)
        # 字符类技巧规避 pgrep -f 自匹配：检测命令自身的命令行也会包含
        # "robot-controller-update"，导致永远返回 1、轮询无法退出。
        alive_out, _, _ = _exec(s2, "pgrep -f 'robot-controller-update[.]sh' | wc -l", timeout=15)
        alive = alive_out.strip() not in ("", "0")
        if not alive:
            print("[轮询] 远程更新进程已结束", flush=True)
            s2.close()
            break
        s2.close()
    else:
        print("[WARN] 轮询超时（60 分钟），请手动检查远端 /tmp/robot-controller-update.log", flush=True)

    # 重新建立连接供后续验证
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(HOST, PORT, USER, PASSWORD, timeout=15)

    # 8. 验证 — 等待服务启动
    print("[验证] 等待服务启动...", flush=True)
    out, err, _ = _exec(ssh, f"cat {INSTALL_DIR}/VERSION 2>/dev/null || echo unknown", timeout=10)
    new_ver = out.strip()
    out, _, _ = _exec(ssh, f"ls -d {INSTALL_DIR}/sbkit/__init__.* 2>&1", timeout=10)

    service_status = "inactive"
    for i in range(12):  # 最多等 60 秒
        out2, _, _ = _exec(ssh, "systemctl is-active robot-controller 2>/dev/null || echo inactive", timeout=10)
        svc = out2.strip()
        if svc == "active":
            service_status = svc
            break
        if svc not in ("activating", "deactivating"):
            service_status = svc
        if i < 11:
            time.sleep(5)
    else:
        # 最后一次尝试
        out2, _, _ = _exec(ssh, "systemctl is-active robot-controller 2>/dev/null || echo inactive", timeout=10)
        service_status = out2.strip()

    restarted = "service_restarted=yes" in sudo_out or "service_started=yes" in sudo_out
    # 2026-08-24: 之前 ok = restarted or service_status=="active"，update.sh 中途失败时
    # 老服务还在跑（active）会被误判成功。现在必须同时满足：真实重启 + 版本=目标 + 服务活跃
    version_ok = new_ver == _VER
    ok = restarted and service_status == "active" and version_ok
    print(f"\n更新: {old_ver} → {new_ver} (目标 {_VER})", flush=True)
    print(f"重启标记: {'已重启' if restarted else '未重启'}", flush=True)
    print(f"版本匹配: {'[OK]' if version_ok else '[FAIL] 车机版本未更新'}", flush=True)
    print(f"服务状态: {'[OK] 运行中' if ok else '[WARN] ' + service_status}", flush=True)
    if "No such file" in out or "没有那个文件" in out or ("sbkit/__init__." not in out):
        print("核心包检查: [WARN] 未找到 sbkit 关键文件", flush=True)
    else:
        print("核心包结构: [OK]", flush=True)

    # ── 诊断：服务异常时拉取日志 ──
    if not ok:
        _fetch_diagnostics(ssh)

    ssh.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="远程更新机器人")
    parser.add_argument("--force-compile", action="store_true",
                        help="强制重新编译所有 .so（忽略增量检查）")
    parser.add_argument("--bump", choices=["patch", "minor", "major"], default="patch",
                        help="版本自增类型: patch(默认), minor, major")
    parser.add_argument("--no-build", action="store_true",
                        help="跳过 build.py，直接部署 dist 下当前 VERSION 的包（用于部署 prebuild_so.py 产出的二进制包）")
    args = parser.parse_args()
    _FORCE_COMPILE = args.force_compile
    _BUMP_TYPE = args.bump
    _NO_BUILD = args.no_build
    deploy()
