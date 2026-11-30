#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sbRosPackage ROS2 部署脚本 — 上传 ROS2 包到机器人并 colcon build

与 remote_update.py 同部署模式 (paramiko/SFTP/远程执行), 专用于 ROS2 工作区包:
  * interface_package  (CommonInterface.action 接口包, ament_cmake)
  * sb_ros_log         (日志统一入口, robot_actions / robot_path_follower 共用, ament_python)
  * robot_actions      (建图/定位/导航/区域作业 指令包: 四个 Action Server + segment_planner)
  * robot_path_follower (路径跟随执行端 path_follower, ament_python)
  * lidar_tilt_correction (雷达倾斜矫正 C++ 节点, ament_cmake — 替换 hl_ws 第三方 Python 同名节点)

部署目标: ~/ros_ws/src/{interface_package,sb_ros_log,robot_actions,robot_path_follower,lidar_tilt_correction} → colcon build
  （2026-10-14 前为 ~/sb/v2.0/ros_ws —— 那是数据面目录，工作区属程序面，已迁出；
    存量车首次由本脚本或 update.sh 触发时自动 mv 过去，见 _migrate_legacy_ws）

源码保护 (同 remote_update.py / cython_build.py 模式, 不发布源码):
  上传 cython_build_ros.py → 机器人端将 install/site-packages 下的 .py
  编译为 .so 并删除源码, 同时删除 src 下的 .py (仅保留 __init__.py / setup.py)
  以及 build/<pkg>/build/lib/ 下的 setuptools staging 副本。
  保护后追加一次残留扫描 (受保护包的 src/install/build 三棵树), 把清单打出来取证,
  仍有残留即判失败 —— 源码落到车上是禁止的。

用法:
  python deploy/ros2/remote_update_ros.py            # 上传 + 编译 + 源码保护 + 启动节点 (正式)
  python deploy/ros2/remote_update_ros.py --no-start # 仅部署 (含保护), 不启动节点
  python deploy/ros2/remote_update_ros.py --stop     # 停止四个 Action Server
  python deploy/ros2/remote_update_ros.py --status   # 查看 action 注册状态

说明: 默认部署流程最后会自动启动四个 Action Server + segment_planner + 路径跟随
      执行端 path_follower (无需 --start)。三者都从 install/ 绝对路径启动:
      运行中的进程不会随重新 colcon build 自动加载新代码, 不重启则线上仍跑旧版。
"""
import argparse
import os
import re
import sys
import time

sys.dont_write_bytecode = True

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _SCRIPT_DIR)
_DEPLOY_DIR = os.path.dirname(_SCRIPT_DIR)  # deploy/ (含 config.py)
sys.path.insert(0, _DEPLOY_DIR)

from config import CURRENT_ROBOT  # noqa: E402

HOST = CURRENT_ROBOT["host"]
PORT = CURRENT_ROBOT["port"]
USER = CURRENT_ROBOT["user"]
PASSWORD = CURRENT_ROBOT["password"]

_SRC_DIR = os.path.normpath(os.path.join(_SCRIPT_DIR, "..", "..", "sbRosPackage"))
_REMOTE_WS = "~/ros_ws"
_REMOTE_SRC = f"{_REMOTE_WS}/src"
_PKGS = ["interface_package", "sb_ros_log", "robot_actions", "robot_path_follower", "lidar_tilt_correction"]
# 需要 Cython 保护的纯 Python 包 (interface_package / lidar_tilt_correction 是 ament_cmake)
_PY_PKGS = ["sb_ros_log", "robot_actions", "robot_path_follower"]
_LOG_PATH = os.path.join(_SCRIPT_DIR, "remote_update_ros.log")

SERVERS = {
    "mapping_server": "/map_cmd_group",
    "loc_server": "/loc_cmd_group",
    "nav_server": "/nav_cmd_group",
    "region_server": "/region_cmd_group",
}

# 构建/验证用环境。必须显式 source ~/ws_livox: lidar_tilt_correction 依赖
# livox_ros_driver2, 而该包只存在于 ~/ws_livox/install。112 上之所以"不 source 也能过",
# 是因为 install/setup.bash 里被 colcon 烘焙进了构建期的前缀链
# (_colcon_prefix_chain_bash_source_script .../ws_livox/install/local_setup.bash) ——
# 新机器首次构建时该链尚不存在, 不显式 source 会直接在 CMake find_package(livox_ros_driver2) 失败。
# 顺序(humble → hl_ws → ws_livox)与 112 既有烘焙链保持一致, 重建后链的内容不变。
# 各 source 之间用 ';' 而非 '&&': 2>/dev/null 的语义是"这个前缀可以不存在",
# 而 '&&' 会让第一个缺失的前缀(如新机器上尚未构建的 ~/hl_ws)短路整条链 ——
# 后续 ws_livox / ros_ws 前缀全部丢失, 症状只是 find_package 找不到包, 极难定位。
_ENV = ("source /opt/ros/humble/setup.bash 2>/dev/null; "
        "source ~/hl_ws/install/setup.bash 2>/dev/null; "
        "source ~/ws_livox/install/setup.bash 2>/dev/null; "
        "source ~/ros_ws/install/setup.bash 2>/dev/null; "
        "if [ -r /var/lib/robot-controller/ros_domain_id ]; then "
        "export ROS_DOMAIN_ID=$(head -1 /var/lib/robot-controller/ros_domain_id); fi; "
        # 旧位置兜底: --status/--stop 不经过 step_upload 的 _migrate_legacy_ws, 存量车此时
        # 工作区还在数据面, 少了这一句 ros2 action list 会因缺前缀而报"未注册"(假阴性)。
        "source ~/sb/v2.0/ros_ws/install/setup.bash 2>/dev/null;")

_HOME = None  # 缓存远程 $HOME (paramiko SFTP 不展开 ~, 需绝对路径)


def _home(ssh):
    global _HOME
    if _HOME is None:
        out, _, _ = _exec(ssh, "echo $HOME", timeout=10)
        _HOME = (out.strip() or "/home/linaro")
    return _HOME


def log(msg):
    line = str(msg)
    print(line, flush=True)
    with open(_LOG_PATH, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def _exec(ssh, cmd, timeout=300):
    stdin, stdout, stderr = ssh.exec_command(cmd, timeout=timeout)
    out = stdout.read().decode("utf-8", errors="replace")
    err = stderr.read().decode("utf-8", errors="replace")
    rc = stdout.channel.recv_exit_status()
    return out.strip(), err.strip(), rc


def _migrate_legacy_ws(ssh):
    """存量车一次性搬运: ROS2 工作区从数据面 (~/sb/v2.0/ros_ws) 迁到程序面 (~/ros_ws)。

    2026-10-14 起工作区位置改为 ~/ros_ws(与 ~/hl_ws、~/ws_livox 同级); 旧位置在数据面
    (data/maps/logs) 里, 语义错位。同分区 mv 不是拷贝, install/build/src 连同属主一起过去。
      * 旧不在 (新车/已搬过) → 不动;
      * 新旧都在 → 不动、不删任何一个, 留人工确认(自动删有丢数据风险);
      * mv 失败 → 返回 False 中止: 继续下去会在新位置再建一份空工作区, 变成两个工作区并存。
    口径与 deploy/update.sh 的 _migrate_ros_ws_legacy 一致。
    """
    home = _home(ssh)
    old = f"{home}/sb/v2.0/ros_ws"
    new = f"{home}/ros_ws"
    script = (f'if [ -d "{old}" ]; then '
              f'  if [ -d "{new}" ]; then echo NEW_EXISTS; '
              f'  elif mv "{old}" "{new}"; then echo MIGRATED; '
              f'  else echo MIGRATE_FAILED; fi; '
              f'else echo NO_LEGACY; fi')
    out, err, rc = _exec(ssh, script, timeout=120)
    tag = out.strip().splitlines()[-1] if out.strip() else ""
    if tag == "MIGRATED":
        log(f"[迁移] ROS2 工作区已迁出数据面: {old} → {new}")
    elif tag == "NEW_EXISTS":
        log(f"[WARN] 新旧 ROS2 工作区同时存在，保持原样待人工确认: {old} / {new}")
    elif tag == "MIGRATE_FAILED":
        log(f"[FAIL] ROS2 工作区迁移失败: {old} → {new} {err}".strip())
        return False
    return True


def _upload_dir(sftp, local_dir, remote_dir):
    """递归上传目录"""
    for root, dirs, files in os.walk(local_dir):
        rel = os.path.relpath(root, local_dir)
        target = remote_dir if rel == "." else f"{remote_dir}/{rel.replace(os.sep, '/')}"
        try:
            sftp.stat(target)
        except IOError:
            sftp.mkdir(target)
        for f in files:
            if f.endswith(".pyc") or "__pycache__" in rel:
                continue
            sftp.put(os.path.join(root, f), f"{target}/{f}")


def step_upload(ssh):
    # 先收敛工作区位置（存量车还在数据面 ~/sb/v2.0/ros_ws），再往 src 里铺源码
    if not _migrate_legacy_ws(ssh):
        return False
    sftp = ssh.open_sftp()
    home = _home(ssh)
    try:
        for pkg in _PKGS:
            local = os.path.join(_SRC_DIR, pkg)
            if not os.path.isdir(local):
                log(f"[FAIL] 本地包不存在: {local}")
                return False
            remote = f"{home}/ros_ws/src/{pkg}"
            out, err, rc = _exec(ssh, f"rm -rf {remote} && mkdir -p {home}/ros_ws/src")
            if rc != 0:
                log(f"[FAIL] 清理远程目录失败: {err}")
                return False
            _upload_dir(sftp, local, remote)
            log(f"[OK] 已上传 {pkg} → {remote}")
        # 探针客户端 (带 feedback 打印) → ~/ros_ws/action_probe.py (安装位置下)
        probe = os.path.join(_SRC_DIR, "tools", "action_probe.py")
        if os.path.isfile(probe):
            sftp.put(probe, f"{home}/ros_ws/action_probe.py")
            log(f"[OK] 已上传 action_probe.py → {home}/ros_ws/action_probe.py")
    finally:
        sftp.close()
    return True


def step_build(ssh):
    log("=" * 50)
    log(f"[构建] colcon build --packages-select {' '.join(_PKGS)}")
    cmd = (f"bash -lc 'cd {_REMOTE_WS} && {_ENV} "
           f"colcon build --packages-select {' '.join(_PKGS)} 2>&1'")
    out, err, rc = _exec(ssh, cmd, timeout=900)
    tail = "\n".join(out.splitlines()[-25:])
    log(tail or "(无输出)")
    if rc != 0:
        log(f"[FAIL] colcon build 失败 (rc={rc})")
        if err:
            log("[stderr] " + err[:2000])
        return False
    log("[OK] colcon build 成功")
    return True


def _verify_script():
    """验证脚本 (上传后执行, 规避 exec_command 引号嵌套)

    两件事:
      1. import 冒烟 —— 确认编译产物可被加载 (IMPORT_OK)
      2. 残留源码扫描 —— 部署链的硬约束是"源码不落到车机上"(Cython → .so),
         这里把残留清单打出来取证。

    扫描范围**只限我们保护的包**的 src/install/build 三棵树 (外加 action_probe):
      * install/ 下 rosidl 给 interface_package 生成的 .py、colcon 在 install/
        根生成的 _local_setup_util*.py 都是构建产物, 不算业务源码, 故意不纳入;
      * build/<pkg>/build/lib/<pkg>/ 是 setuptools 的 staging 副本 —— 保护步骤
        现在会主动清理它 (见 step_protect 的 BUILD_STAGING_CLEANED);
      * build/<pkg>/prefix_override/sitecustomize.py 是 colcon 自己生成的样板,
        不含业务逻辑, 与 __pycache__ 一样排除, 不算残留。
    允许保留的只有 __init__.py (包结构必需) 与 setup.py (仅入口点声明, 无业务逻辑)。
    """
    return "\n".join([
        "#!/usr/bin/env bash",
        "source /opt/ros/humble/setup.bash 2>/dev/null",
        "source ~/hl_ws/install/setup.bash 2>/dev/null",
        "source ~/ros_ws/install/setup.bash 2>/dev/null",
        'python3 -c "import sb_ros_log.log, '
        'robot_actions.servers.mapping_server, '
        'robot_actions.servers.loc_server, '
        'robot_actions.servers.nav_server, '
        'robot_actions.servers.region_server, '
        'robot_actions.segment_planner, '
        'robot_path_follower.path_follower; '
        "print('IMPORT_OK')\"",
        "",
        "# ---- 残留源码扫描 (src / install / build 三棵树) ----",
        'WS="$HOME/ros_ws"',
        'TMP=$(mktemp)',
        "for p in sb_ros_log robot_actions robot_path_follower; do",
        '  for d in "$WS/src/$p" "$WS/install/$p" "$WS/build/$p"; do',
        '    [ -d "$d" ] || continue',
        "    find \"$d\" -name '*.py' ! -name '__init__.py' ! -name 'setup.py' "
        "! -path '*/__pycache__/*' ! -path '*/prefix_override/*' >> \"$TMP\" 2>/dev/null",
        "  done",
        "done",
        '[ -f "$WS/action_probe.py" ] && echo "$WS/action_probe.py" >> "$TMP"',
        'N=$(wc -l < "$TMP")',
        'echo "LEFTOVER_COUNT=$N"',
        "sed 's|^|    |' \"$TMP\"",
        'rm -f "$TMP"',
    ]) + "\n"


def _probe_entry_script(probe_dir):
    """action_probe 无源码可执行入口 (调用编译后的 .so)"""
    return "\n".join([
        "#!/usr/bin/env python3",
        "import os",
        "import sys",
        f"sys.path.insert(0, {probe_dir!r})",
        "from action_probe import main",
        "sys.exit(main())",
    ]) + "\n"


def step_protect(ssh):
    """源码保护: 将安装目录下 .py 编译为 .so 并删除源码 (不发布源码)

    与 remote_update.py / cython_build.py 同模式:
      1. 上传 cython_build_ros.py 保护脚本
      2. 对 install/site-packages/{sb_ros_log,robot_actions,robot_path_follower} 执行 Cython 编译 (.py → .so)
      3. 删除 src 下对应包的 .py 源码 (保留 __init__.py / setup.py / package.xml),
         并删除 build/<pkg>/build/lib/ 下 setuptools 的 staging 副本
      4. action_probe.py 同样编译, 生成无源码入口 action_probe
      5. import 验证 sb_ros_log + Action Server + segment_planner + path_follower 模块,
         并扫描受保护包的 src/install/build 三棵树 + action_probe.py, 取证"源码没落到车上";
         仍有残留即判失败 (源码落到车上是禁止的);
         扫描取不到结果 (拿不到 LEFTOVER_COUNT) 同样判失败 —— 未知不等于没残留。
         注意 action_probe 编译失败时第 4 步只打 WARN、保留 action_probe.py,
         但本步的残留扫描会把它算进清单, 所以那个 WARN 到不了"成功"
    """
    home = _home(ssh)
    ws = f"{home}/ros_ws"
    log("=" * 50)
    log(f"[保护] Cython 编译 {' + '.join(_PY_PKGS)} → .so (不发布源码)")
    # 1. 上传保护脚本
    sftp = ssh.open_sftp()
    remote_cython = f"{ws}/cython_build_ros.py"
    try:
        sftp.put(os.path.join(_SCRIPT_DIR, "cython_build_ros.py"), remote_cython)
    finally:
        sftp.close()
    # 2~4. 逐包: 定位 install 下 site-packages 目录 → 编译为 .so → 清理 src 源码
    for pkg in _PY_PKGS:
        # -path 精确锚定 '*/site-packages/<pkg>'，与 deploy/update.sh 同一判据：
        # site-packages 下的 setuptools 构建中间目录 build/temp.linux-*/<pkg> 也满足
        # 宽松的 '*/site-packages/*'，find 先命中它就会编错目录、真源码未被保护而被判残留。
        out, err, rc = _exec(ssh, "bash -lc '"
                             f"find {ws}/install/{pkg} -type d -name {pkg} "
                             f"-path \"*/site-packages/{pkg}\" | head -1'", timeout=30)
        pkg_dir = out.strip()
        if not pkg_dir:
            log(f"[FAIL] 未找到 {pkg} site-packages 包目录")
            return False
        log(f"[OK] {pkg} 包目录: {pkg_dir}")
        # 编译 install 目录 (生成 .so, 删除 .py)
        out, err, rc = _exec(ssh, f"bash -lc 'cd {ws} && python3 {remote_cython} {pkg_dir} 2>&1'", timeout=900)
        tail = "\n".join(out.splitlines()[-30:])
        log(tail or "(无输出)")
        if rc != 0:
            log(f"[FAIL] {pkg} Cython 编译失败")
            return False
        # 清理 src 下源码 (保留 __init__.py / setup.py 等构建文件)
        out, err, rc = _exec(ssh, "bash -lc '"
                             f"find {ws}/src/{pkg} -type f -name \"*.py\" "
                             f"! -name \"__init__.py\" ! -name \"setup.py\" -delete && "
                             f"echo SRC_CLEANED'", timeout=60)
        log(f"[清理] {pkg} src 源码: " + out.strip())
        # 清理 colcon/setuptools 在 build/<pkg>/build/lib/ 留下的 staging 副本
        out, err, rc = _exec(ssh, "bash -lc '"
                             f"find {ws}/build/{pkg}/build -type f -name \"*.py\" "
                             f"! -name \"__init__.py\" -delete 2>/dev/null; "
                             f"find {ws}/build/{pkg} -type d -name __pycache__ "
                             f"-exec rm -rf {{}} + 2>/dev/null; "
                             f"echo BUILD_STAGING_CLEANED'", timeout=60)
        log(f"[清理] {pkg} build staging 源码: " + out.strip())
    # 5. action_probe 保护: 编译 .so + 生成无源码入口
    probe_src = f"{ws}/action_probe.py"
    probe_dir = ws
    out, err, rc = _exec(ssh, f"bash -lc 'cd {ws} && python3 {remote_cython} --script {probe_src} 2>&1'", timeout=300)
    log((out or "(无输出)").strip())
    if rc == 0:
        sftp = ssh.open_sftp()
        try:
            with sftp.open(f"{ws}/action_probe", "w") as f:
                f.write(_probe_entry_script(probe_dir))
        finally:
            sftp.close()
        _exec(ssh, f"chmod +x {ws}/action_probe && rm -f {probe_src}", timeout=15)
        log("[OK] action_probe → .so + 无源码入口")
    else:
        # 这里只 WARN 不 return False, 但 action_probe.py 会留在车机上 —— 不是漏网:
        # 第 6 步的残留扫描专门把 $WS/action_probe.py 计入 LEFTOVER_COUNT (见 _verify_script),
        # 于是紧接着判 FAIL, 整个部署中止、服务不重启。放行到"成功"的路已经堵死。
        log("[WARN] action_probe 编译失败, 保留源码 (将由第 6 步残留扫描判失败)")
    # 6. import 验证 + 残留源码扫描取证
    sftp = ssh.open_sftp()
    verify_remote = f"{ws}/_verify_import.sh"
    try:
        with sftp.open(verify_remote, "w") as f:
            f.write(_verify_script())
    finally:
        sftp.close()
    out, err, rc = _exec(ssh, f"bash {verify_remote}", timeout=60)
    log("[验证] " + (out.strip() or err.strip()))
    if "IMPORT_OK" not in out:
        log("[FAIL] import 验证失败, 请检查编译产物")
        return False
    m = re.search(r"LEFTOVER_COUNT=(\d+)", out)
    n_left = int(m.group(1)) if m else -1
    if n_left > 0:
        log(f"[FAIL] 仍残留 {n_left} 个业务 .py (见上方列表) —— 源码保护不完整")
        log("       定位: find ~/ros_ws/{src,install,build} -name '*.py'")
        log("       源码落到车上是禁止的, 请清理干净后重新部署")
        return False
    if n_left < 0:
        # 取不到 LEFTOVER_COUNT = 扫描没跑完 = "源码有没有落车"未知。未知一律当失败:
        # 放行等于拿"没证据"冒充"没残留"。这里失败不会重启服务, 线上继续跑旧版, 无副作用。
        log("[FAIL] 残留源码扫描未返回结果 (未取到 LEFTOVER_COUNT), 无法确认源码未落车")
        log("       拒绝放行: 请手工核对 find ~/ros_ws/{src,install,build} -name '*.py'")
        return False
    log("[OK] 残留源码扫描: src/install/build 三棵树均无业务 .py (仅 __init__.py / setup.py)")
    log("[OK] 源码保护完成, 运行期仅 .so")
    return True


def _servers_script(action):
    """生成远程控制脚本 (上传后执行, 规避 exec_command 引号嵌套)

    注意: ros2 run 的 get_executable_paths 只查 lib/<pkg>/, 而 ament_python 的
    console_scripts 装在 bin/, 导致 "No executable found" — 这里直接用绝对路径。
    """
    if action == "start":
        lines = [
            "#!/usr/bin/env bash",
            "# 注意: 不要 set -u — ROS2 setup.bash 在 set -u 下会因未定义变量直接退出 rc=1",
            "source /opt/ros/humble/setup.bash 2>/dev/null",
            "source ~/hl_ws/install/setup.bash 2>/dev/null",
            "source ~/ros_ws/install/setup.bash 2>/dev/null",
            "if [ -r /var/lib/robot-controller/ros_domain_id ]; then",
            "  export ROS_DOMAIN_ID=$(head -1 /var/lib/robot-controller/ros_domain_id)",
            "fi",
            "# UDPv4: 绕开 FastDDS SHM 传输退化(open_and_lock_file failed/发布者丢失)",
            "export FASTDDS_BUILTIN_TRANSPORTS=UDPv4",
            "mkdir -p ~/sb/v2.0/logs",
            "pkill -9 -f 'install/robot_actions/bin' 2>/dev/null || true",
            "sleep 1",
            "for name in mapping_server loc_server nav_server region_server; do",
            "  nohup ~/ros_ws/install/robot_actions/bin/$name > ~/sb/v2.0/logs/robot_actions_${name}.log 2>&1 &",
            "done",
            "sleep 3",
            "echo '--- pgrep ---'",
            "pgrep -af 'install/robot_actions' || echo NO_SERVER_PROCESS",
        ]
    else:  # stop
        lines = [
            "#!/usr/bin/env bash",
            "pkill -9 -f 'install/robot_actions/bin' 2>/dev/null || true",
            "sleep 1",
            "pgrep -af 'install/robot_actions' || echo NO_SERVER_PROCESS",
        ]
    return "\n".join(lines) + "\n"


def _check_action_list(ssh, retries=3):
    """ros2 action list (daemon 可能 InvalidHandle, 重启 daemon + 重试)"""
    last = ""
    for _ in range(retries):
        _exec(ssh, "ros2 daemon stop >/dev/null 2>&1 || true", timeout=15)
        out, err, rc = _exec(
            ssh,
            f"bash -lc '{_ENV} timeout 15 ros2 action list 2>&1'",
            timeout=25,
        )
        combined = out.strip() + "\n" + err.strip()
        if "InvalidHandle" not in combined and "Traceback" not in combined:
            return out.strip()
        last = combined
        time.sleep(3)
    return last


def step_servers(ssh, action):
    sftp = ssh.open_sftp()
    home = _home(ssh)
    remote_script = f"{home}/ros_ws/robot_actions_ctl.sh"
    try:
        with sftp.open(remote_script, "w") as f:
            f.write(_servers_script(action))
    finally:
        sftp.close()
    log(f"[{action}] 执行远程脚本 {remote_script} ...")
    out, err, rc = _exec(ssh, f"bash {remote_script}", timeout=60)
    if out:
        log("[脚本输出]\n" + out.strip())
    if err:
        log("[stderr] " + err.strip()[:1000])
    if rc != 0:
        log(f"[FAIL] 脚本执行失败 rc={rc}")
    if action == "start":
        out3 = _check_action_list(ssh)
        log("[action list] " + (out3 or "(空 — server 未注册!)"))
    log(f"[OK] {action} 完成")


_SEG_PLANNER_SCRIPT = r'''#!/usr/bin/env bash
# 启动车机端 segment_planner (牛耕覆盖路径 + 障碍避让) 并发布当前地图路径
# 2026-09-08: 由 hl_ws boustrophedon_navigation 版切换为 robot_actions 版
# (同一节点名/话题, 无缝替换; 新增: 除障碍外全覆盖/贴边绕行)
# 说明: start.sh 不启动主控链路 (由主控面板管理), 这里在部署后补启无头节点,
#       使 set-variant / 框选区域后 /full_path 路径生成可用。
# 注意: 不要 set -u — hl_ws 的 install/setup.bash 引用未定义变量 COLCON_TRACE,
#        set -u 下会直接退出 rc=1 (实测 segment_planner 启动失败)。
RA=~/ros_ws/install/robot_actions/bin/segment_planner
if [ ! -x "$RA" ]; then
    echo "SKIP: robot_actions/segment_planner 未安装 (先执行 colcon build)"
    exit 0
fi
source /opt/ros/humble/setup.bash 2>/dev/null
source ~/hl_ws/install/setup.bash 2>/dev/null
source ~/ros_ws/install/setup.bash 2>/dev/null
if [ -r /var/lib/robot-controller/ros_domain_id ]; then
    export ROS_DOMAIN_ID=$(head -1 /var/lib/robot-controller/ros_domain_id)
fi
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# 必须强制 UDPv4 (与 path_follower / lidar_tilt 脚本一致): 本机 FastDDS 的 SHM 传输
# 会"匹配得上但数据不达" —— 默认传输下本节点的 /odom_base 订阅收到 0 条消息
# (2026-09-12 实测: 默认传输探针 COUNT=0, UDPv4 探针 COUNT=501), 于是 robot_x/robot_y
# 永远停在启动那一帧, 每段都误报"到位偏差 N m", 且进段规划会用过期位姿当起点。
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
pkill -9 -f 'lib/boustrophedon_navigation/segment_planner' 2>/dev/null
pkill -9 -f 'ros2 run boustrophedon_navigation segment_planner' 2>/dev/null
pkill -9 -f 'install/robot_actions/bin/segment_planner' 2>/dev/null
sleep 1
mkdir -p ~/sb/v2.0/logs
nohup "$RA" >> ~/sb/v2.0/logs/segment_planner.log 2>&1 < /dev/null &
echo "segment_planner PID=$!"
sleep 4
# 发布当前地图路径: 取 maps 下最新 (含 map.pgm + map.yaml) 的地图目录
MAPS=/home/linaro/sb/v2.0/maps
CUR=$(python3 - "$MAPS" <<'PY'
import os, sys, glob
maps = sys.argv[1]
best = ""
for d in sorted(glob.glob(os.path.join(maps, "map_*")), key=os.path.getmtime, reverse=True):
    if os.path.isfile(os.path.join(d, "map.pgm")) and os.path.isfile(os.path.join(d, "map.yaml")):
        best = os.path.basename(d)
        break
print(best)
PY
)
if [ -n "$CUR" ] && [ -f "$MAPS/$CUR/map.pgm" ]; then
    # -t N(而非 -1 一次性): 节点进程刚起(要 import numpy/cv2/rclpy, 慢), 若发布早于
    # 订阅建立/发现完成, 一次性消息直接丢失 —— 节点会一直"等地图", 框选/切方案全失效
    # ("部署成功"却不可用)。重复发几秒, 保证订阅方一定收到。
    # --qos-durability transient_local: 订阅侧(segment_planner/nav_server)用的是
    # protocol.LATCHED_QOS(TRANSIENT_LOCAL), 发布侧 offer 低一档(VOLATILE)会直接
    # QoS 不兼容、消息送不到, 必须同档。
    ros2 topic pub -t 5 --qos-durability transient_local /map_file std_msgs/msg/String "{data: '$MAPS/$CUR/map.pgm'}" >/dev/null 2>&1
    ros2 topic pub -t 5 --qos-durability transient_local /map_yaml std_msgs/msg/String "{data: '$MAPS/$CUR/map.yaml'}" >/dev/null 2>&1
    echo "map: $MAPS/$CUR"
    if tail -30 ~/sb/v2.0/logs/segment_planner.log | grep -q "地图加载完成"; then
        echo "OK: segment_planner 已加载地图"
    else
        echo "WARN: segment_planner 未确认加载地图 (看 ~/sb/v2.0/logs/segment_planner.log)"
    fi
else
    echo "WARN: 未找到可用地图 (需在 App 切换地图后由 loc_server 发布)"
fi
'''


def step_segment_planner(ssh):
    """启动车机端 segment_planner 并发布当前地图路径 (set-variant 路径生成依赖)"""
    sftp = ssh.open_sftp()
    remote_script = f"{_home(ssh)}/ros_ws/seg_planner_ctl.sh"
    try:
        with sftp.open(remote_script, "w") as f:
            f.write(_SEG_PLANNER_SCRIPT)
    finally:
        sftp.close()
    log("[segment_planner] 启动路径规划节点 + 发布地图路径 ...")
    out, err, rc = _exec(ssh, f"bash {remote_script}", timeout=90)
    if out:
        log("[脚本输出]\n" + out.strip())
    if err:
        log("[stderr] " + err.strip()[:1000])
    if rc != 0:
        log(f"[FAIL] segment_planner 启动失败 rc={rc}")


_PATH_FOLLOWER_SCRIPT = r'''#!/usr/bin/env bash
# 启动/重启路径跟随执行端 robot_path_follower (导航与区域作业共用的执行者)
# 2026-09-10: fork 自 hl_ws 第三方 boustrophedon_navigation.path_follower_pid 并纳入
#             本仓库部署链 —— 原包不在仓库、不在部署清单, 补丁只能"体外循环", 车机重刷即丢。
# 为什么必须在这里重启: 运行中的进程在 import 时已加载旧代码, colcon build 出的新 .so
#             不会自动生效 —— 不重启则"部署成功"但线上仍跑旧版, 正是要消除的脱节。
# 为什么先 pkill 第三方: 第三方 path_follower_pid 与本节点会同时订阅 /global_path、
#             同时发 /cmd_vel_auto, 互相打架, 必须确保只剩一个执行端。
# 注意: 不要 set -u — hl_ws 的 install/setup.bash 引用未定义变量 COLCON_TRACE,
#       set -u 下会直接退出 rc=1 (实测)。
PF=~/ros_ws/install/robot_path_follower/lib/robot_path_follower/path_follower
if [ ! -x "$PF" ]; then
    echo "SKIP: robot_path_follower/path_follower 未安装 (先执行 colcon build)"
    exit 0
fi
source /opt/ros/humble/setup.bash 2>/dev/null
source ~/hl_ws/install/setup.bash 2>/dev/null
source ~/ros_ws/install/setup.bash 2>/dev/null
if [ -r /var/lib/robot-controller/ros_domain_id ]; then
    export ROS_DOMAIN_ID=$(head -1 /var/lib/robot-controller/ros_domain_id)
fi
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
pkill -9 -f 'path_follower_pid' 2>/dev/null
pkill -9 -f 'path_follower_heading' 2>/dev/null
pkill -9 -f 'install/robot_path_follower/lib/robot_path_follower/path_follower' 2>/dev/null
sleep 1
mkdir -p ~/sb/v2.0/logs
# 2026-09-12: 现场手调的增益固化成启动参数。之前这几个值是手工 ros2 run -p 传的, 而部署
#             脚本不带参数 → 每次重新部署都会静默回到代码默认(kp 0.15 / kd 0.05), 线上
#             手感与"部署成功"对不上。
# 2026-09-13: 改回"单一来源" —— 整定值直接落成 path_follower.py 的 declare_parameter
#             默认值(kp_heading 0.35 / kd_heading 0.15 / correct_max_angular 0.05),
#             本脚本与 start.sh 4e-7 都**不再传 -p**。原因: 上一版把值写在本脚本命令行里
#             而 start.sh 不带参数, 冷启动(开机常驻路径)仍会退回 0.15/0.05 —— 同一台车
#             "部署启动"与"重启启动"跑在不同增益上(带宽 0.148 vs 0.097 rad/s, 蛇形周期
#             42s vs 65s)。现在两条路都读节点默认值, 不可能再漂。
#             改增益 = 改 path_follower.py 的默认值 + colcon build(本包走 Cython 上线)。
nohup "$PF" >> ~/sb/v2.0/logs/path_follower.log 2>&1 < /dev/null &
echo "path_follower PID=$!"
sleep 3
# 用 install/robot_path_follower 匹配, 避免匹配到本脚本自身路径 (含 path_follower 字样) 假阳性
pgrep -af 'install/robot_path_follower' || echo NO_PATH_FOLLOWER_PROCESS
'''


def step_path_follower(ssh):
    """启动/重启路径跟随执行端 (执行端常驻, start.sh 4e-7 同源)"""
    sftp = ssh.open_sftp()
    remote_script = f"{_home(ssh)}/ros_ws/pf_ctl.sh"
    try:
        with sftp.open(remote_script, "w") as f:
            f.write(_PATH_FOLLOWER_SCRIPT)
    finally:
        sftp.close()
    log("[path_follower] 重启路径跟随执行端 (加载本次编译产物) ...")
    out, err, rc = _exec(ssh, f"bash {remote_script}", timeout=90)
    if out:
        log("[脚本输出]\n" + out.strip())
    if err:
        log("[stderr] " + err.strip()[:1000])
    if rc != 0:
        log(f"[FAIL] path_follower 启动失败 rc={rc}")


_LIDAR_TILT_SCRIPT = r'''#!/usr/bin/env bash
# 启动/重启雷达倾斜矫正节点 (本仓库 C++ 版, 替换 hl_ws 第三方 Python 版)
# 2026-09-10: Python 版每帧 244ms 中 138ms(57%) 花在 rclpy 对 CustomMsg 的反序列化上
#             (每点在 C 层新建 PyObject, Python 层改不动), 9Hz 点云被硬闸成 4.5Hz、
#             常驻 110% CPU。C++ 版 topic 名/类型不变 (CustomMsg 进 / CustomMsg 出),
#             下游 fast_lio / lightning 零改动。
# 为什么必须 pkill 第三方: 两者都发 /cloud_tilt_corrected, 同时存在下游会收到两份点云。
# 注意: 不要 set -u — hl_ws 的 install/setup.bash 引用未定义变量 COLCON_TRACE,
#       set -u 下会直接退出 rc=1 (实测)。
LTC=~/ros_ws/install/lidar_tilt_correction/lib/lidar_tilt_correction/lidar_tilt_correction
if [ ! -x "$LTC" ]; then
    echo "SKIP: lidar_tilt_correction 未安装 (先执行 colcon build)"
    exit 0
fi
source /opt/ros/humble/setup.bash 2>/dev/null
source ~/hl_ws/install/setup.bash 2>/dev/null
source ~/ros_ws/install/setup.bash 2>/dev/null
if [ -r /var/lib/robot-controller/ros_domain_id ]; then
    export ROS_DOMAIN_ID=$(head -1 /var/lib/robot-controller/ros_domain_id)
fi
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
pkill -9 -f 'ros2 run boustrophedon_navigation lidar_tilt_correction' 2>/dev/null
pkill -9 -f 'boustrophedon_navigation/lib/boustrophedon_navigation/lidar_tilt_correction' 2>/dev/null
pkill -9 -f 'install/lidar_tilt_correction/lib/lidar_tilt_correction/lidar_tilt_correction' 2>/dev/null
sleep 1
mkdir -p ~/sb/v2.0/logs
nohup "$LTC" >> ~/sb/v2.0/logs/lidar_tilt_correction.log 2>&1 < /dev/null &
echo "lidar_tilt_correction PID=$!"
sleep 3
# 用 install/lidar_tilt_correction 匹配, 避免匹配到脚本自身路径假阳性
pgrep -af 'install/lidar_tilt_correction' || echo NO_LIDAR_TILT_PROCESS
'''


def step_lidar_tilt(ssh):
    """启动/重启雷达倾斜矫正 C++ 节点 (常驻, start.sh 4e-2 同源)"""
    sftp = ssh.open_sftp()
    remote_script = f"{_home(ssh)}/ros_ws/ltc_ctl.sh"
    try:
        with sftp.open(remote_script, "w") as f:
            f.write(_LIDAR_TILT_SCRIPT)
    finally:
        sftp.close()
    log("[lidar_tilt_correction] 重启雷达倾斜矫正节点 (加载本次编译产物) ...")
    out, err, rc = _exec(ssh, f"bash {remote_script}", timeout=90)
    if out:
        log("[脚本输出]\n" + out.strip())
    if err:
        log("[stderr] " + err.strip()[:1000])
    if rc != 0:
        log(f"[FAIL] lidar_tilt_correction 启动失败 rc={rc}")


def step_status(ssh):
    out = _check_action_list(ssh)
    log("[action list] " + (out.strip() or "(空)"))
    for name, topic in SERVERS.items():
        found = topic in out
        log(f"  {topic}: {'[OK] 已注册' if found else '[--] 未注册'}")
    out2, _, _ = _exec(ssh, "pgrep -af 'install/robot_actions' || echo NONE", timeout=10)
    log("[进程] " + (out2.strip() or "NONE"))
    out3, _, _ = _exec(ssh, "pgrep -af 'install/robot_path_follower' || echo NONE", timeout=10)
    log("[执行端] " + (out3.strip() or "NONE"))
    out4, _, _ = _exec(ssh, "pgrep -af 'lidar_tilt_correction' || echo NONE", timeout=10)
    log("[倾斜矫正] " + (out4.strip() or "NONE"))


def main():
    p = argparse.ArgumentParser(
        description="部署 sbRosPackage (interface_package + sb_ros_log + robot_actions"
                    " + robot_path_follower + lidar_tilt_correction)")
    p.add_argument("--start", action="store_true", help="启动 Action Server + 执行端 (默认行为, 保留兼容)")
    p.add_argument("--no-start", action="store_true", help="仅部署, 不启动节点")
    p.add_argument("--stop", action="store_true", help="停止四个 Action Server")
    p.add_argument("--status", action="store_true", help="仅查看 action 注册状态")
    a = p.parse_args()

    log("=" * 60)
    log(f" sbRosPackage 部署  {USER}@{HOST}:{PORT}")
    log(f" 本地: {_SRC_DIR}  →  远程: {_REMOTE_SRC}")
    log(" 模式: 源码保护 (Cython → .so + 残留扫描)")
    log("=" * 60)

    import paramiko
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        ssh.connect(HOST, PORT, USER, PASSWORD, timeout=15)
    except Exception as e:
        log(f"[FAIL] SSH 连接失败: {e}")
        return 1

    try:
        if a.status:
            step_status(ssh)
            return 0
        if a.stop:
            step_servers(ssh, "stop")
            return 0
        if not step_upload(ssh):
            return 1
        if not step_build(ssh):
            return 1
        if not step_protect(ssh):
            return 1
        if not a.no_start:
            step_servers(ssh, "start")
            step_segment_planner(ssh)
            step_path_follower(ssh)
            step_lidar_tilt(ssh)
    finally:
        ssh.close()
    log("部署完成.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
