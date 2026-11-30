"""建图进程管理 — 对齐 sbRos/actions/action_slam.py (主控资料 master_panel.py subprocess 方式)

- 启动建图: Fast-LIO(重置建图原点) → simple_mapper(2D 栅格) + lightning run_slam_online(3D SLAM) 子进程
- 保存地图: save_map 节点(2D) → /lightning/save_map 服务(3D) → 停建图进程
- 停止建图: 杀子进程 + pkill fastlio_mapping (lidar_tilt_correction 保持常驻, 定位要用)
"""
import os
import shlex
import shutil
import signal
import subprocess
import threading
import time

from . import paths, proc
from .protocol import (MAPS_DIR, TOPIC_FASTLIO_ODOM, WS_LIVOX,
                       fast_lio_launch, simple_mapper_params)

_mapper_procs: list = []
_procs_lock = threading.Lock()

# Fast-LIO 重启后等待 /Odometry 出数的上限 (launch 启动 + IMU 初始化)
FAST_LIO_WAIT_SEC = 15.0


def _pgm_is_blank(pgm_file: str) -> bool:
    """判断 PGM 地图是否空白（所有像素同值 = 无有效建图数据）

    save_map 节点在无 /map 数据时输出单一背景色；读取像素区统计颜色种类 ≤1 即视为空白。
    解析失败按空白处理（安全: 触发 save_map 重试兜底）。
    """
    try:
        with open(pgm_file, "rb") as f:
            data = f.read()
        if not data.startswith(b"P"):
            return True
        # 跳过头部 (magic / 注释 / 宽 / 高 / maxval), 定位像素区
        pos = data.find(b"\n")
        fields = 0
        while pos < len(data):
            line_end = data.find(b"\n", pos)
            if line_end < 0:
                line_end = len(data)
            line = data[pos:line_end].strip()
            pos = line_end + 1
            if line.startswith(b"#"):
                continue
            fields += len(line.split())
            if fields >= 3:
                break
        pixels = data[pos:]
        return len(set(pixels)) <= 1
    except Exception:
        return True


def _wait_proc_start(proc, wait_sec: float = 2.0) -> bool:
    """等待子进程启动并保持存活; ros2 run 环境异常/找不到包时启动器会快速退出
    返回 True=进程仍存活 (未秒退)"""
    deadline = time.time() + wait_sec
    while time.time() < deadline:
        if proc.poll() is not None:
            return False
        time.sleep(0.2)
    return True


def _stop_fast_lio() -> None:
    """停 Fast-LIO: 节点进程 + ros2 launch 父进程 (节点名 fastlio_mapping, launch 命令含 fast_lio mapping.launch.py)

    走 proc.terminate_f(先礼后兵): 先 SIGTERM 让 RCLCPP 节点干净退出, 仍在才 -9。
    本进程是会话式起停(0x1301 先杀后起 / 0x1302 停建图), 一律 -9 会在 fast_lio.log
    记下 `exit code -9`, 与真崩溃同形难辨(2026-09-30 实测: 11 次启动配 3 条 -9, 全是主动重启)。
    """
    proc.terminate_f("fastlio_mapping")
    proc.terminate_f("fast_lio mapping.launch.py")


def _odom_ready() -> bool:
    """FAST-LIO /Odometry 是否已出数 (超时 3s 内收到一条即 True)"""
    try:
        r = subprocess.run(
            ["bash", "-c",
             "source /opt/ros/humble/setup.bash >/dev/null 2>&1; "
             f"timeout 3 ros2 topic echo {TOPIC_FASTLIO_ODOM} --once >/dev/null 2>&1"],
            timeout=12, capture_output=True)
        return r.returncode == 0
    except Exception:
        return False


def ensure_fast_lio(fb=None) -> str:
    """在建图起点重启 Fast-LIO — 会话式, 与 simple_mapper/run_slam_online 同生命周期

    Fast-LIO 的世界系 camera_init 在**节点启动那一刻**固定: 若开机常驻, 原点=开机点,
    机器人被推到建图点后 /Odometry 读数=位移 D≠0, simple_mapper 的栅格原点
    (_ox = 首帧点云均值 - size/2) 与 App 建图位姿 fallback 都跟着带 D 偏移
    → 建图原点不对。故每次开始建图前先杀掉旧实例、在起点重新拉起,
    并等 /Odometry 出数(simple_mapper 的射线原点依赖它)才返回。
    """
    if not WS_LIVOX:
        raise RuntimeError("未找到 ws_livox 工作区 (install/setup.bash), 无法启动 Fast-LIO")
    if fb:
        fb("running", "重启 Fast-LIO (重置建图原点)")
    _stop_fast_lio()
    _log = open(paths.log_path("fast_lio.log"), "ab")
    subprocess.Popen(
        ["bash", "-c",
         f"cd '{WS_LIVOX}' && source install/setup.bash "
         f"&& export RMW_IMPLEMENTATION=${{RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}} "
         f"&& exec {fast_lio_launch()}"],
        start_new_session=True,
        stdout=_log, stderr=subprocess.STDOUT)
    _log.close()  # 子进程已继承该 fd, 父进程立即关闭避免句柄累积
    if fb:
        fb("running", "等待 /Odometry 就绪...")
    # 用绝对截止时间而非固定次数: _odom_ready() 自身最长约 3s(timeout 3),
    # 按次数循环的真实上限会被放大到 ~100s, 超出后端 action 客户端 30s 的等待预算
    # (sbRos/actions/action_slam.py _START_RESULT_TIMEOUT)。
    deadline = time.monotonic() + FAST_LIO_WAIT_SEC
    while time.monotonic() < deadline:
        if _odom_ready():
            return "Fast-LIO 已启动 (建图原点已对齐到当前位姿)"
        time.sleep(0.5)
    raise RuntimeError(
        f"Fast-LIO 启动后 {FAST_LIO_WAIT_SEC:.0f}s 内 /Odometry 无数据, "
        f"请检查 ~/sb/v2.0/logs/fast_lio.log")


def start_mapping(fb=None) -> str:
    """启动建图进程 (Fast-LIO + simple_mapper + run_slam_online)
    fb(status, step, detail="") 可选进度回调 (由 action server 转成 feedback)
    启动后做存活校验: ros2 run 找不到包/环境异常时进程秒退, 立即失败而非假装成功
    Fast-LIO 先重启(重置 camera_init 到建图起点), 否则建图原点会带"开机点→建图点"的位移"""
    if fb:
        fb("running", "清理旧建图进程")
    # 裸包名 pattern 是**故意**的: 建图(run_slam_online)与定位(run_loc_online)同为
    # lightning 二进制, 抢同一个 /lightning 服务不能并存, 建图前要把两者都清掉。
    # 副作用是命令行里含 "lightning" 的无关进程也会被命中(见 proc.pkill_f 的提醒)。
    proc.pkill_f("lightning")
    proc.pkill_f("simple_mapper")  # 防多次 0x1301 残留堆积 (旧 simple_mapper 同发 /map 会打架)
    # Fast-LIO 必须在 simple_mapper 之前就绪: 2D 射线填充以 /Odometry 为射线原点
    ensure_fast_lio(fb)
    if fb:
        fb("running", "启动 simple_mapper (2D 栅格)")
    _log1 = open(paths.log_path("simple_mapper.log"), "ab")
    # simple_mapper 参数内联传入(不依赖 install 里的 yaml, 该 yaml 从未被加载):
    #   下列 5 项由参数页「建图和定位设置」下发到 {ROS_WS}/params/simple_mapper.yaml, 此处现读
    #   (缺文件 / 取值非法时逐项回落默认, 见 protocol.simple_mapper_params / SIMPLE_MAPPER_TUNABLE):
    #     resolution             栅格分辨率 0.1m, 几百米厂区兼顾内存与覆盖精度
    #     z_min / z_max          平面图投影高度带 0.2~2.0m(下界剔地面与磨盘低点, 上界排除顶棚);
    #                            现场净高不同时以顶棚不入图为判定依据再微调
    #     hit_threshold          障碍确认帧数 3, 多帧确认压单帧噪点
    #     max_range              射线最长 20m, 控制室内远端噪声与穿墙长白线
    # 以下 2 项固定、不下发(刻意覆盖节点 declare 默认值, 括号内为默认值):
    #   min_obstacle_neighbors=2   3x3 邻域内至少 2 个障碍格(含自己)才算障碍(默认 2), 剔除单帧
    #                              噪点造成的孤立黑点; 成排墙线自身邻域数够 2, 不受影响
    #   sample_ratio=0.1           命中采样 10%(默认 0.1): 早期为"移动建图时墙格能被 2 帧确认"
    #                              上调到 0.5, 2026-10-13 现场反馈静止建图点位过密、扫过的面整片被判
    #                              成障碍(实心块), 回调到节点默认 0.1 降点云密度
    # ray_stop_at_obstacle 不再内联: 节点默认即 true(射线遇已确认障碍即截断, 墙后恢复未知灰)。
    ros_args = ["--ros-args"]
    for name, value in simple_mapper_params().items():
        ros_args += ["-p", f"{name}:={value!r}"]  # !r 保住类型(int 渲染成 2 而非 2.0)
    ros_args += ["-p", "min_obstacle_neighbors:=2",
                 "-p", "sample_ratio:=0.1"]
    p1 = subprocess.Popen(
        ["ros2", "run", "boustrophedon_navigation", "simple_mapper"] + ros_args,
        start_new_session=True,
        stdout=_log1, stderr=subprocess.STDOUT)
    _log1.close()  # 子进程已继承该 fd, 父进程立即关闭避免句柄累积
    if fb:
        fb("running", "启动 run_slam_online (3D SLAM)")
    _log2 = open(paths.log_path("run_slam_online.log"), "ab")
    p2 = subprocess.Popen(
        # 与定位共用**同一份** lightning 配置(真源在程序面 ${INSTALL_DIR}/config/,
        # 解析见 paths.lightning_yaml()); 不要给建图派生副本 —— 会让 map_path 两处分裂
        ["ros2", "run", "lightning", "run_slam_online", "--config", paths.lightning_yaml()],
        start_new_session=True,
        # 固定 CWD=~: lightning 按相对路径 ./data/<name>/ 保存, 落点跟随进程 CWD
        # (若继承 action server 的 CWD=/opt/robot-controller, 3D 会存到 /opt/robot-controller/data)
        cwd=os.path.expanduser("~"),
        stdout=_log2, stderr=subprocess.STDOUT)
    _log2.close()  # 子进程已继承该 fd, 父进程立即关闭避免句柄累积
    with _procs_lock:
        # 会话式模型: 上一会话的进程在保存/停止时已关闭, 这里只保留本次启动的两个
        # (clear 兜底防异常路径残留的 Popen 句柄)
        _mapper_procs.clear()
        _mapper_procs.append(p1)
        _mapper_procs.append(p2)
    # 存活校验: 任一进程秒退(找不到包/环境异常)则整体回滚, 避免 2D/3D 缺一个的半拉子建图
    dead = []
    for name, p in (("simple_mapper", p1), ("run_slam_online", p2)):
        if fb:
            fb("running", f"等待 {name} 启动...")
        if not _wait_proc_start(p):
            dead.append(f"{name} 启动失败 (退出码 {p.returncode}), 请检查 ~/sb/v2.0/logs")
    if dead:
        stop_mapping(fb)
        raise RuntimeError("; ".join(dead))
    if fb:
        fb("running", "建图进程已全部启动")
    return f"建图进程已启动 (Fast-LIO 原点已重置, simple_mapper pid={p1.pid}, run_slam_online pid={p2.pid})"


def stop_mapping(fb=None) -> str:
    """停止建图进程 (不保存)
    fb(status, step, detail="") 可选进度回调"""
    if fb:
        fb("running", "停止建图进程...")
    with _procs_lock:
        procs = list(_mapper_procs)
        _mapper_procs.clear()
    for p in procs:
        try:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)
        except Exception:
            pass
        try:
            p.wait(timeout=3)
        except Exception:
            pass
    # 会话式: 建图临时进程 + Fast-LIO 一并关闭 (Fast-LIO 下次 0x1301 在建图起点重启)
    # 常驻数据链 (LIVOX 驱动 / lidar_tilt_correction / odom_offset) 保留 — 定位要用
    proc.pkill_f("run_slam_online")
    proc.pkill_f("boustrophedon_navigation/simple_mapper")
    _stop_fast_lio()
    if fb:
        fb("running", "建图进程已全部停止")
    return "建图进程已全部停止 (Fast-LIO 已关闭)"


def save_map(map_name: str, fb=None, maps_dir: str = "") -> tuple[str, bool]:
    """保存地图: 2D(save_map 节点) + 3D(/lightning/save_map 服务) 均落在同一目录 <maps_dir>/<name>/
    map_name 为空/默认 "map" 时自动按 map_yyyyMMddHHmmss 命名 (对齐 save_map 节点默认规则)
    maps_dir: 目标目录由客户端 goal 传入 (map_path), 为空时回退到 protocol 默认业务目录 (2D/3D 不再分两个目录)
    fb(status, step, detail="") 可选进度回调: 保存各阶段(2D/3D/同步)进度
    2D 只存一份: save_map 节点以 output_dir:=<maps_dir> 直接输出 <name>/map.pgm + map.yaml
    save_pcd:=false: 3D 由本函数单独调 /lightning/save_map 后复制到同一 <name>/ 目录 (节点内自带的 3D 流程关闭, 避免重复)
    timeout 命令包裹: 保存节点等数据超时(如 /map 无数据)时自动杀掉, 避免残留子进程
    2D 重试: save_map 节点默认只等 2s 收 /map (~1.5s 一帧), 偶发漏收导致目录空, 重试兜底
    会话式模型: 保存成功后关闭建图进程 (simple_mapper/run_slam_online 随建图会话开关)
    map_name / maps_dir 由客户端 goal 传入(map_path), 一律经 shlex.quote 再拼进 bash -c:
    含空格时原先会被 shell 拆成多个参数(保存到别的目录/失败), 含 ; $() 等还能注入别的命令。
    """
    maps_dir = maps_dir or MAPS_DIR
    errs = []
    if not map_name or map_name.strip() == "" or map_name == "map":
        map_name = "map_" + time.strftime("%Y%m%d%H%M%S")
    folder = os.path.join(maps_dir, map_name)
    # 服务入参是 YAML 流式映射, 整体转义后再交给 shell
    svc_arg = shlex.quote("{map_id: %s}" % map_name)
    ok2d = False
    if fb:
        fb("running", "保存 2D 栅格地图", map_name)
    for attempt in range(1, 4):
        if fb:
            fb("running", f"2D 保存中 (尝试 {attempt}/3)")
        try:
            subprocess.run(
                ["bash", "-c",
                 f"timeout 30 ros2 run boustrophedon_navigation save_map "
                 f"--ros-args -p map_name:={shlex.quote(map_name)} "
                 f"-p output_dir:={shlex.quote(maps_dir)} -p save_pcd:=false 2>&1"],
                timeout=45, capture_output=True)
        except Exception as e:
            errs.append(f"2D 地图保存失败: {e}")
        pgm_file = os.path.join(folder, "map.pgm")
        yaml_file = os.path.join(folder, "map.yaml")
        if os.path.isfile(pgm_file) and os.path.isfile(yaml_file) and not _pgm_is_blank(pgm_file):
            ok2d = True
            break
        time.sleep(2)
    if not ok2d:
        errs.append(f"2D 地图未生成或为空白 ({folder}/map.pgm 重试3次仍无有效数据)")
    else:
        if fb:
            fb("running", "2D 栅格地图已保存", folder)
    if fb:
        fb("running", "保存 3D 点云 (lightning)", map_name)
    try:
        subprocess.run(
            ["bash", "-c",
             f"timeout 30 ros2 service call /lightning/save_map "
             f"lightning/srv/SaveMap {svc_arg} 2>&1"],
            timeout=45, capture_output=True)
    except Exception as e:
        errs.append(f"3D 点云保存失败: {e}")
    if fb:
        fb("running", "复制 3D 点云到地图目录", folder)
    _sync_3d(map_name, errs, maps_dir)
    if errs:
        return "; ".join(errs), False
    # 会话式模型: 保存成功后关闭建图进程 (simple_mapper/run_slam_online)
    stop_msg = stop_mapping(fb)
    return f"地图已保存: {map_name} (2D+3D -> {maps_dir}/{map_name}/), {stop_msg}", True


def _sync_3d(map_name: str, errs: list, maps_dir: str = MAPS_DIR) -> None:
    """把 3D 点云目录从 lightning 默认位置 (~/data/<name>) 移入同一地图目录 <maps_dir>/<name>/"""
    # start_mapping 以 CWD=~ 启动 run_slam_online, lightning 按相对路径 ./data/<name>/ 保存,
    # 故 3D 落点确定在 ~/data/<map_name>, 无需 find 全盘搜索
    src = os.path.join(os.path.expanduser("~"), "data", map_name)
    if not os.path.isdir(src):
        errs.append(f"3D 点云目录未找到: {src} (run_slam_online 可能未启动或提前退出)")
        return
    dst = os.path.join(maps_dir, map_name)
    try:
        os.makedirs(dst, exist_ok=True)
        items = os.listdir(src)
        if not items:
            errs.append(f"3D 点云目录为空: {src} (run_slam_online 可能提前退出)")
            return
        # 生产保存路径先由 save_map(save_pcd=false) 写 2D，再由本函数同步 3D。
        # 因此 g2p5 质量闸门必须在这里执行，不能只放在 save_map._save_pcd_map。
        try:
            from boustrophedon_navigation.map_quality import install_lightning_map
            decision = install_lightning_map(src, dst)
            if decision.get("g2p5_present"):
                quality = decision.get("quality") or {}
                verdict = "g2p5 通过" if decision.get("g2p5_selected") else \
                    "g2p5 拒绝，保留 simple_mapper"
                print(f"[map-quality] {verdict}: {quality.get('reason', '')}",
                      flush=True)
        except Exception as e:
            # 闸门异常时也不能无条件覆盖可用 2D 图；候选图另存为排查证据，
            # 后续仍继续同步 PCD/index 等纯 3D 文件。
            for item in ("map.pgm", "map.yaml"):
                path = os.path.join(src, item)
                if os.path.isfile(path):
                    suffix = item.rsplit(".", 1)[-1]
                    shutil.move(
                        path,
                        os.path.join(dst, f"map_g2p5_rejected.{suffix}"),
                    )
            print(f"[map-quality] 闸门异常，保留 simple_mapper: {e}",
                  flush=True)
        # 闸门可能已把 map.pgm/map.yaml 移出 src，重新取剩余 3D 文件清单。
        items = os.listdir(src)
        if not items:
            errs.append(f"3D 同步目录只剩 2D 图，未找到 PCD/index: {src}")
            return
        # 整个目录内容移入 (含子目录), 同名先清旧再覆盖, 移完清源目录避免磁盘双份
        for item in items:
            s = os.path.join(src, item)
            d = os.path.join(dst, item)
            if os.path.isdir(s):
                shutil.rmtree(d, ignore_errors=True)
                shutil.move(s, d)
            else:
                if os.path.exists(d):
                    os.remove(d)
                shutil.move(s, d)
        shutil.rmtree(src, ignore_errors=True)
    except Exception as e:
        errs.append(f"3D 点云同步失败: {e}")
