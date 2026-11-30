"""雷达纠偏 (odom_offset 的 lidar_x / lidar_y) 全自动标定

原理
    雷达(lightning 的 base_link)装在车体上, 偏离底盘旋转中心 L=(lx, ly)。原地自转时
    底盘中心在 map 下基本不动(记作 C), 雷达在 map 下的轨迹为
        x = Cx + lx*cos(yaw) - ly*sin(yaw)
        y = Cy + lx*sin(yaw) + ly*cos(yaw)
    对 (Cx, Cy, lx, ly) 是线性的 —— 转着采一串位姿做最小二乘即得 lidar_x/lidar_y。
    口径与现场脚本 _archive/_site_diag/_calib_odom_offset.py 完全一致(那份要 SSH 上车机
    + 人用 App 摇杆手动转圈), 本服务把「让车自转 → 采点 → 求解 → 自检 → 写盘 → 重启」
    整套搬进后端, App 只需一键发起。

关键
    * 采的是**原始 TF** `map→base_link`, **不能**采 /odom_base —— 后者已被旧 lidar_x/lidar_y
      扣过偏移, 采了等于自己减自己。TF 源复用 TwistPublisher.tf_buffer(ros_twist 已建好)。
    * 自转走 /cmd_vel_manual(grinder_remote 默认 manual、零速即停), 速度节流重发(200ms)
      小于手动看门狗, 中途不会断力。
    * 标定期间置「停障关」: 否则人或物被判停会让车停在半路, 采样全废。结束恢复原值。
    * 结果写 hl_ws 两份 odom_offset.yaml(install 运行期 + src 下次重编) 并重启 odom_offset;
      同时把参数库 grinder_1_6_3.lidar_y 一起更新 —— 否则下次在参数页保存「雷达倾斜矫正」
      会用旧值经单字段通道写回 odom_offset.yaml, 把刚标出来的结果覆盖掉。
    * odom_offset 的 lidar_x 在参数库里**没有**对应直写通道: 同名分组字段 lidar_x 下发的是
      lidar_tilt_correction 的**运行参数**, 标定不去改它 —— 免得标一次里程计偏移顺手动了
      倾斜矫正。lidar_x 只写 odom_offset.yaml, 并另写一份机型默认值覆盖
      (data/model_defaults.json, 见 _sync_stop_threshold), 那是参数页「恢复默认值」的来源。
    * 标定改了 lidar_x 就**必须**重算停障阈值 obstacle_threshold(口径: 前缘停障目标 + |lidar_x|)
      并下发 path_follower —— 后者拿不到 lidar_x, 只吃这个值(见 _sync_stop_threshold)。

两步向导
    本服务是一个两步向导, 由 App 分别发起(见 start(step)):
      step=spin(第一步, 自转)   —— 标 lidar_x / lidar_y(上面整段讲的就是它)
      step=straight(第二步, 直行) —— 标 crab_deg(斜走角前馈), 见下
    两步必须**分开发起**、中间由现场摆车: 自转会把车转掉 420°, 直行又要求前方有
    一段净空走廊。合成一键会让人在错误的姿态/位置就启动第二步。

第二步: 开环直行标 crab
    让车以 `apply_twist(_STRAIGHT_VX, 0, 0)`(**角速度恒等于 0**)走一段, 采 map→base_link
    原始 TF, 解两件事:

      * crab —— 「实际运动方向 − 报出偏航」。逐滑窗(_STRAIGHT_WINDOW_M)取位移方向, 减去
        窗中心偏航, 取**中位数**。这正是 control_law 里 crab_ff 的口径:
        herr = line_dir - crab_ff - yaw, 稳态下 实际运动方向 = line_dir = yaw + crab_ff。
      * 偏航漂移率 dψ/ds(°/m) —— 对 ψ~s 做最小二乘斜率。开环 ω≡0 下不是 0 就说明左右轮
        有效速度不匹配(轮比/轮径/减速比差异), 等效为行进中的恒定角速度 c·vx。

    为什么必须 **ω≡0 开环**、且必须在第一步之后做:
      * 若让 path_follower 闭环跑(A/B 对比), 闭环会自己把 crab 补偿掉, 残差里剩下的
        主要是「L 标错」造成的伪造横移 —— 2026-10-16 现场实测, 那条链的信噪比约 1:20
        (L 残差 0.75m × 0.03rad/s ≈ 2.2cm/s, 而 crab 2° 的真实横移 ≈ 0.1cm/s),
        会把 L 的残差一路标进 crab 里。开环 ω≡0 则完全没有 L 参与(采的是原始 TF, 没扣
        过 L), 只剩纯几何。
      * 所以顺序固定: 先自转标 L, 再直行标 crab。本步会在结果里带一条交叉校验
        (见 _lidar_ref_check): 当前 odom_offset.yaml 的 lidar_x 与机型基准差得离谱时,
        提示"上一轴没标对", 由现场决定要不要先重做第一步。

    两个观测量一起写回参数库 grinder_1_6_1(**整组读-改-写**)并重启 path_follower:
      * crab_deg        —— 车体斜走这个常量**偏置**, 由 control_law 的 crab_ff 直接减掉
      * curv_deg_per_m  —— 左右轮有效速度不匹配造成的**恒定角速率**, 由 control_law 的
        _w_ff() 按 ω_ff = -curv_ff·vx 实时抵消(vx 变了前馈跟着变, 见 control_law._w_ff)
    注意**绝不**在这里偷改 grinder_remote 的 wheel_separation: 那是 ω 的标度(转得对不对),
    与"直行时左右轮有效速度不等"(走不走得直)不是一回事, 改动它会同时破坏原地转向。
    换轮/换电机/换减速比后本步需要重标 —— 轮比一变压根变, 旧前馈会变成新的跑偏。
"""

import math
import threading
import time

from sbkit import log
from sbkit.ros import config as ros_config
from sbkit.ros import robot_state
from sbkit.ros.config import SIMULATION_MODE
from sbkit.ros.state.robot_node import node_holder
from sbkit.ros.state.state_defs import RobotMode
from sbkit.ros.utils.robot_ops import apply_twist, stop_twist, check_move_available
from app.services import robot_param_apply

try:
    from rclpy.time import Time as _RclpyTime
    from rclpy.duration import Duration as _RclpyDuration
except Exception:                       # 开发机无 rclpy: 只影响本模块的采点, 不影响导入
    _RclpyTime = _RclpyDuration = None

# ── 标定参数 ──
_SPIN_OMEGA = 0.12          # 自转角速度(rad/s), 约 7°/s —— 转满 420° 约 50s。
                            # 取这个值有两个依据:
                            #   1) 手感: 与 App 手动推满杆的转速同量级(ws_cmd.log 实测
                            #      angular_z=0.117), 现场不会觉得"车突然抡起来了";
                            #   2) 精度: 残差随角速度单调变差 —— 2026-09-29 现场实测,
                            #      0.35(转一圈 18.7s) 时 RMS 34~36mm, 降到 0.25(26.0s) 后
                            #      RMS 27~28mm, 仍在 20mm 门限之上, 故继续降。
                            # 采样按时间 20Hz 取, 转慢只会让单位角度的点数更多。
_MAX_TURN_DEG = 420.0       # 累计转角到量即停(一圈留 60° 余量)
_SPIN_TIMEOUT_S = 120.0     # 自转上限, 到点就停(转不够由自检判失败)。
                            # 随上值一起放宽: 0.12 rad/s 下一圈名义 50s, 留一倍余量防
                            # 「底盘比指令略慢」时被超时误判成"转不够"。
_PUB_PERIOD = 0.2           # 速度重发周期(s), 需 < manual_cmd_timeout_ms(默认 3000ms)
_SAMPLE_PERIOD = 0.05       # 采点周期(s) ≈20Hz(TF 出帧约 10Hz)
# ── 结果可信度门槛 ──
_MIN_TURN_DEG = 300.0       # 净转角下限
_MIN_ROWS = 80              # 去重后最少点数
_MIN_SECTORS = 6            # 8 个 45° 扇区里至少覆盖几个(每桶 ≥20 点)
_BUCKET_MIN = 20
_MAX_RMS_M = 0.02           # 拟合残差 RMS 理想上限(现场脚本同判据: <2cm 可信)
                            # 定位质量好的车(如 2026-09 双头机)才达得到; 达不到时
                            # 不能直接判死, 见 _half_split_radius_delta —— 2026-10-17
                            # 静止实测 map→base_link 的 x/y 抖动就有 2~6cm, 纯转
                            # 时拟合残差地板 34mm, 但这只是零均值噪声。
_MAX_RMS_HARD_M = 0.06      # 残差兜底上限: 超过它连"噪声大"都解释不了, 直接失败
_MAX_HALF_DL_M = 0.005      # 全量解半径 vs 前后半圈解半径均值的差上限(稳定性判据)
_MIN_HALF_POINTS = 100      # 半圈至少多少点才允许做稳定性判断
_MIN_HALF_TURN_DEG = 90.0   # 半圈至少转多少度
_MIN_INLIER_RATIO = 0.90    # 放行时的鲁棒内点占比下限
_DIAG_CSV = "/tmp/lidar_calib_last.csv"     # 本次采点落盘, 供「RMS 偏大」时离线复盘

_PARAM_GROUP = "grinder_1_6_3"      # 参数库里承载 lidar_y 的分组(见 robot_param_apply)
_PARAM_FIELD_Y = "lidar_y"
# 停障阈值与 lidar_x 是同一条口径的两半：obstacle_threshold = 前缘停障目标 + |lidar_x|
# （见机型 profile 的 defaults 注释）。path_follower 拿不到 lidar_x（robot_param_apply
# 的 GROUP_FIELDS 只放行 obstacle_threshold），故标定改了 lidar_x 必须同步重算本值，
# 否则停障点跟着雷达偏置漂。目标距离不在此硬编码，由 profile 那对默认值反推（见 _stop_threshold）。
_STOP_GROUP = "grinder_1_4_2"
_STOP_FIELD = "obstacle_threshold"

# ── 直线标定(第二步)参数 ──
# 速度取 0.15 m/s: 与作业速度同量级(太慢会让定位的静止/低速门限介入, 太快则一次
# 直行走得太远、走廊要求变高), 3m 名义 20s。停障在标定期间是关的(与自转同款),
# 所以这一步对场地净空的要求比自转高得多 —— 发起前必须由现场确认前方 ≥5m 无人无物。
_STRAIGHT_VX = 0.15             # 直行速度(m/s), 全程角速度恒为 0
_STRAIGHT_TARGET_M = 3.0        # 目标行进距离(m), 到量即停
_STRAIGHT_TIMEOUT_S = 90.0      # 直行上限(s), 到点就停(走不够由自检判失败)
_STRAIGHT_SETTLE_M = 0.30       # 起步段(m): 速度指令生效、姿态稳定前不计入统计
_STRAIGHT_WINDOW_M = 0.50       # 求"实际运动方向"的滑动窗口长度(m)。
                                # 为什么不取更短: 单窗方向的角度噪声 ≈ σ_定位·√2/W ——
                                # W=0.25m、σ=5mm 时就有 ≈1.6°, 比要标的 crab 还大; W=0.5m
                                # 减半。加长窗口**不会**引入曲率偏差: 恒定曲率下圆弧的弦
                                # 方向恒等于弧中点的切线方向, 与窗口长度无关。
_MIN_STRAIGHT_DIST_M = 2.0      # 有效行进距离下限(m)
_MIN_STRAIGHT_ROWS = 60         # 去重后最少点数
_MAX_CRAB_DEG = 10.0            # 与参数页 grinder_1_6_1.crab_deg 的量程一致
_CURV_WARN_DEG_PER_M = 3.0      # 偏航漂移率告警线(°/m): 见 _solve_straight 的换算
_LIDAR_X_WARN_M = 0.20          # lidar_x 与机型基准差超过它的, 提示"上一轴没标对"
_DIAG_STRAIGHT_CSV = "/tmp/lidar_calib_straight_last.csv"
_CRAB_GROUP = "grinder_1_6_1"   # crab_deg / curv_deg_per_m 所在分组(path_follower「行走控制整定」)
_CRAB_FIELD = "crab_deg"
# 偏航漂移前馈(°/m): 补左右轮有效速度不匹配, 由 control_law 的 _w_ff() 消费
# (ω_ff = -curv_ff·vx)。它与 crab_deg 同组, 一起整组读-改-写。
_CURV_FIELD = "curv_deg_per_m"


class _Abort(Exception):
    """用户取消"""


class _CalibError(Exception):
    """标定失败(带可展示原因)"""


_lock = threading.RLock()
_abort = threading.Event()
_thread: threading.Thread | None = None
_state: dict = {}


def _sector_of(yaw: float) -> int:
    """yaw(rad) 落在 8 个 45° 扇区中的第几个 —— 采点实时统计与求解自检共用同一套划分"""
    return int((math.degrees(yaw) + 360.0) % 360.0 // 45.0) % 8


def _blank_state() -> dict:
    return {
        "running": False,
        "step": "",                 # spin(自转标 lidar_x/y) / straight(直行标 crab_deg)
        "phase": "idle",            # idle/precheck/spinning/straight/solving/applying/done/failed
        "message": "",
        "error": "",
        # progress 里的 yaw_deg / buckets / sector_min 只给 App 画标定过程用:
        # 朝向落在哪个 45° 扇区、每个扇区已经采到多少点、多少点算采够(=_BUCKET_MIN)。
        # straight_* 是第二步(直行)的过程量, 第一步用不到、恒为 0。
        "progress": {"turn_deg": 0.0, "target_deg": _MAX_TURN_DEG,
                     "samples": 0, "elapsed": 0.0,
                     "yaw_deg": 0.0, "buckets": [0] * 8, "sector_min": _BUCKET_MIN,
                     "dist_m": 0.0, "target_m": _STRAIGHT_TARGET_M},
        "result": None,
        "started_at": 0.0,
        "finished_at": 0.0,
    }


with _lock:
    _state = _blank_state()


def status() -> dict:
    """当前标定状态快照(供 App 轮询)"""
    with _lock:
        s = dict(_state)
        s["progress"] = dict(_state["progress"])
        s["result"] = dict(_state["result"]) if _state["result"] else None
        return s


def is_running() -> bool:
    with _lock:
        return bool(_state["running"])


# ────────────────────────── 对外入口 ──────────────────────────

def start(step: str = "spin") -> tuple[bool, str]:
    """发起一次标定。返回 (是否已发起, 拒绝原因)

    step:
      "spin"     —— 第一步: 原地自转标 lidar_x / lidar_y(默认, 兼容旧调用)
      "straight" —— 第二步: 开环直行标 crab_deg + curv_deg_per_m
    两步各自独立发起、各自独立结束(理由见模块 docstring「两步向导」)。
    """
    global _thread
    step = (step or "spin").strip().lower()
    if step not in ("spin", "straight"):
        return False, f"未知的标定步骤: {step}"
    with _lock:
        if _state["running"]:
            return False, "已有标定在进行中"
        err = _precheck()
        if err:
            return False, err
        _abort.clear()
        _state.clear()
        _state.update(_blank_state())
        _state["running"] = True
        _state["step"] = step
        _state["phase"] = "precheck"
        _state["message"] = "准备中…"
        _state["started_at"] = time.time()
        _thread = threading.Thread(target=_run, args=(step,),
                                   name=f"lidar-calib-{step}", daemon=True)
        _thread.start()
    log("calib", "LIDAR_OFFSET", f"标定已发起: step={step}")
    return True, ""


def abort() -> tuple[bool, str]:
    """中途取消: 立即停车并放弃本次结果"""
    with _lock:
        if not _state["running"]:
            return False, "当前没有进行中的标定"
        _state["message"] = "正在取消…"
    _abort.set()
    return True, ""


# ────────────────────────── 前置检查 ──────────────────────────

def _precheck() -> str | None:
    if SIMULATION_MODE:
        return "模拟模式不支持雷达纠偏标定"
    # 作业/导航中、充电中、ROS 不健康 —— 与手动控制同一套门禁
    block = check_move_available()
    if block:
        return block
    node = node_holder.get()
    if node is None or getattr(node, "tf_buffer", None) is None:
        return "TF 监听未就绪，无法采点（请确认 ROS 与 lightning 已启动）"
    if _lookup_tf(node) is None:
        return "拿不到 map→base_link，请先完成定位/原点标定"
    return None


def _lookup_tf(node) -> tuple[float, float, float] | None:
    """查一次原始 TF map→base_link，返回 (x, y, yaw)，失败 None"""
    if _RclpyTime is None or node is None:
        return None
    try:
        tr = node.tf_buffer.lookup_transform(
            "map", "base_link", _RclpyTime(), timeout=_RclpyDuration(seconds=0.1))
    except Exception:
        return None
    p = tr.transform.translation
    q = tr.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return float(p.x), float(p.y), float(yaw)


# ────────────────────────── 主流程 ──────────────────────────

def _run(step: str = "spin") -> None:
    prev_mode = robot_state.robot_mode
    prev_obstacle = robot_state.obstacle_mode or "stop"
    result = None
    error = ""
    try:
        _set_obstacle("off")
        if step == "straight":
            result = _calibrate_straight()
            _apply_straight(result)
        else:
            result = _calibrate()
            _apply(result)
    except _Abort:
        error = "已取消"
    except _CalibError as e:
        error = str(e)
    except Exception as e:                      # noqa: BLE001 兜底: 不能把线程炸掉留个假运行态
        log("calib", "LIDAR_OFFSET_FAIL", f"{e}")
        error = f"标定异常: {e}"
    finally:
        # 无论如何都要停车、恢复停障与模式 —— 否则车会带着残余速度/停障关继续跑
        try:
            stop_twist()
            stop_twist()
        except Exception:
            pass
        try:
            _set_obstacle(prev_obstacle)
        except Exception as e:
            log("calib", "LIDAR_OFFSET_FAIL", f"恢复停障失败: {e}")
        try:
            if prev_mode == RobotMode.IDLE and robot_state.robot_mode == RobotMode.MANUAL:
                robot_state.set_mode(RobotMode.IDLE)
        except Exception:
            pass
        _finish(result, error)
        log("calib", "LIDAR_OFFSET", f"标定结束({step}): {error or '成功'} {_summarize(result)}")


def _summarize(result: dict | None) -> str:
    """一行结果摘要(写日志用)"""
    if not result:
        return ""
    if result.get("step") == "straight":
        return (f"crab={result['crab_deg']:+.2f}° "
                f"漂移={result['curv_deg_per_m']:+.2f}°/m "
                f"走的 {result['dist_m']:.2f}m / {result['samples']} 点")
    return f"lidar_x={result['lidar_x']:+.4f} lidar_y={result['lidar_y']:+.4f}"


def _calibrate() -> dict:
    node = node_holder.get()
    rows: list[tuple[float, float, float, float]] = []
    buckets = [0] * 8
    turn = 0.0
    prev_yaw = None
    last_pub = 0.0
    t0 = time.time()
    _update(phase="spinning", message=f"正在原地自转（转满 {_MAX_TURN_DEG:.0f}° 自动停）…")
    while True:
        if _abort.is_set():
            raise _Abort()
        el = time.time() - t0
        if el > _SPIN_TIMEOUT_S or abs(math.degrees(turn)) >= _MAX_TURN_DEG:
            break
        now = time.time()
        if now - last_pub >= _PUB_PERIOD:
            if not apply_twist(0.0, 0.0, _SPIN_OMEGA):
                raise _CalibError("底盘控制权被其他运动任务持有，标定自转未下发")
            last_pub = now
        tf = _lookup_tf(node)
        if tf is not None:
            x, y, yaw = tf
            if prev_yaw is not None:
                turn += (yaw - prev_yaw + math.pi) % (2 * math.pi) - math.pi
            prev_yaw = yaw
            rows.append((now, x, y, yaw))
            buckets[_sector_of(yaw)] += 1
            _update(progress={"turn_deg": round(abs(math.degrees(turn)), 1),
                              "target_deg": _MAX_TURN_DEG,
                              "samples": len(rows),
                              "elapsed": round(el, 1),
                              "yaw_deg": round(math.degrees(yaw) % 360.0, 1),
                              "buckets": list(buckets)})
        time.sleep(_SAMPLE_PERIOD)

    stop_twist()
    _update(phase="solving", message="求解中…")
    return _solve(rows, turn)


def _half_split_radius_delta(pts: list, l_full: float) -> float:
    """前/后半圈各自求解，返回「全量解半径」与「两半半径均值」之差(m)；无法分段返回 inf

    为什么不用 RMS 当判据：纯转时定位 x/y 的随机抖动是零均值噪声，只会抬高 RMS，
    不会让解产生系统偏差。2026-10-17 现场两次失败数据实测：RMS 53mm / 34mm 的
    两轮，全量与两半的半径差只有 0.7 / 0.9mm，bootstrap σ<1mm，两轮 |L| 只差
    3.7mm —— 拟合值可信，RMS 只是噪声。而人为把后半段平移 2cm 就升到 5.9mm、
    1mm/s 匀速平移升到 12.7mm，对「转的时候车真的走了」很敏感。
    """
    if len(pts) < 2 * _MIN_HALF_POINTS:
        return float("inf")
    acc = 0.0
    accs = []
    for i, r in enumerate(pts):
        if i:
            acc += abs((r[3] - pts[i - 1][3] + math.pi) % (2 * math.pi) - math.pi)
        accs.append(acc)
    if math.degrees(acc) < 2 * _MIN_HALF_TURN_DEG:
        return float("inf")
    half = acc / 2.0
    a = [r for r, v in zip(pts, accs) if v <= half]
    b = [r for r, v in zip(pts, accs) if v > half]
    if len(a) < _MIN_HALF_POINTS or len(b) < _MIN_HALF_POINTS:
        return float("inf")
    ua = _solve_ls(a)
    ub = _solve_ls(b)
    l_half = (math.hypot(ua[2], ua[3]) + math.hypot(ub[2], ub[3])) / 2.0
    return abs(l_full - l_half)


def _solve(rows: list, turn: float) -> dict:
    """去重 → 最小二乘 → 鲁棒剔离群 → 自检，返回结果 dict"""
    if len(rows) < _MIN_ROWS:
        raise _CalibError(f"有效采样点太少（{len(rows)}），请确认定位正常后重试")
    pts = _dedup(rows)
    if len(pts) < _MIN_ROWS:
        raise _CalibError(f"去重后采样点太少（{len(pts)}），车可能没真正转起来")
    net_turn = abs(math.degrees(turn))
    if net_turn < _MIN_TURN_DEG:
        raise _CalibError(f"只转了 {net_turn:.0f}°，不足 {_MIN_TURN_DEG:.0f}°，"
                          f"请确认转圈范围内无遮挡后重试")

    u = _solve_ls(pts)
    cx, cy, lx, ly = u
    rms, mx = _rms_residual(pts, u)
    ru, keep = _robust_solve(pts)
    r_rms, _ = _rms_residual(keep, ru)

    buckets = [0] * 8
    for r in pts:
        buckets[_sector_of(r[3])] += 1
    sectors = sum(1 for b in buckets if b >= _BUCKET_MIN)
    _dump_diag(pts, u, rms, mx, r_rms, len(keep), sectors, net_turn)
    if sectors < _MIN_SECTORS:
        raise _CalibError(f"朝向只覆盖 {sectors}/8 个扇区，结果不可信，请转满一整圈后重试")
    if not math.isfinite(rms) or rms > _MAX_RMS_HARD_M:
        raise _CalibError(f"拟合残差 RMS {rms * 1000:.0f}mm 过大（> {_MAX_RMS_HARD_M * 1000:.0f}mm）"
                          f"；鲁棒 {r_rms * 1000:.0f}mm / 内点 {100.0 * len(keep) / len(pts):.0f}%"
                          f" / 最大 {mx * 1000:.0f}mm / 采点 {len(pts)}，"
                          f"转的过程中可能平移了或定位跳变，请重试")
    if rms > _MAX_RMS_M:
        # 残差超理想门限：定位噪声大时 RMS 必然偏大，改用「前后半圈半径一致性」
        # 判定。噪声只抬高残差，不会让解产生系统偏差；真实平移则会让全量解与
        # 两半解不一致（见 _half_split_radius_delta 的实测数据）。
        d_l = _half_split_radius_delta(pts, math.hypot(u[2], u[3]))
        inlier = len(keep) / len(pts)
        if d_l > _MAX_HALF_DL_M or inlier < _MIN_INLIER_RATIO:
            detail = (f"全量解与前后半圈不一致 {d_l * 1000:.0f}mm" if math.isfinite(d_l)
                      else "有效转角不足以分段核验")
            raise _CalibError(f"拟合残差 RMS {rms * 1000:.0f}mm 偏大（> {_MAX_RMS_M * 1000:.0f}mm）"
                              f"且结果不稳定（{detail}，上限 {_MAX_HALF_DL_M * 1000:.0f}mm；"
                              f"内点 {inlier * 100:.0f}%），"
                              f"转的过程中可能平移了或定位跳变，请重试")

    old = _read_yaml_values()
    return {
        "lidar_x": round(ru[2], 4),
        "lidar_y": round(ru[3], 4),
        "old_lidar_x": round(old[0], 4) if old else None,
        "old_lidar_y": round(old[1], 4) if old else None,
        "rms_mm": round(rms * 1000, 1),
        "robust_rms_mm": round(r_rms * 1000, 1),
        "robust_inlier_pct": round(100.0 * len(keep) / len(pts), 0),
        "samples": len(pts),
        "sectors": sectors,
        "turn_deg": round(net_turn, 0),
        "center": [round(cx, 4), round(cy, 4)],
        "applied": False,
        "apply_detail": "",
    }


def _apply(res: dict) -> None:
    """写 hl_ws 的 odom_offset.yaml(install + src) → 同步参数库 lidar_y →
    重算停障阈值并下发 / 落机型默认值覆盖 → 重启 odom_offset

    后两步（_sync_stop_threshold）失败只记明细，不让已落盘的标定结果作废 ——
    标定本身是耗时动作，能保住多少保多少，由 App 把明细显示出来让现场决定是否重试。
    """
    _update(phase="applying", message="写入参数并重启 odom_offset…")
    ok, detail = robot_param_apply.patch_odom_lidar_xy(lx=res["lidar_x"], ly=res["lidar_y"])
    if not ok:
        raise _CalibError(f"写入 odom_offset.yaml 失败: {detail}")
    res["apply_detail"] = detail
    _sync_param_store(res["lidar_y"])
    note = _sync_stop_threshold(res["lidar_x"])
    if note:
        res["apply_detail"] = f"{detail}；{note}"
    ok, out = robot_param_apply.restart_odom_offset()
    if not ok:
        # 值已落盘, 只是没生效: 把结果一并返回, 由 App 提示"下次重启/部署后生效"
        res["apply_detail"] = f"{res['apply_detail']}；odom_offset 重启失败: {out}"
        raise _CalibError(f"值已写入但 odom_offset 未重启成功（{out}），重启后才会生效")
    res["applied"] = True


# ────────────────────────── 第二步: 开环直行标 crab ──────────────────────────

def _calibrate_straight() -> dict:
    """开环直行采点(角速度恒为 0), 到量/t超时/取消即停"""
    node = node_holder.get()
    rows: list[tuple[float, float, float, float, float]] = []   # (t, x, y, yaw, s)
    prev_xy = None
    dist = 0.0
    last_pub = 0.0
    t0 = time.time()
    _update(phase="straight",
            message=f"正在开环直行（走满 {_STRAIGHT_TARGET_M:.1f}m 自动停）…")
    while True:
        if _abort.is_set():
            raise _Abort()
        el = time.time() - t0
        if el > _STRAIGHT_TIMEOUT_S or dist >= _STRAIGHT_TARGET_M:
            break
        now = time.time()
        if now - last_pub >= _PUB_PERIOD:
            # 全程角速度恒 0: 一旦掺进转向指令, 采到的「运动方向 − 偏航」里就同时含
            # crab 与转向, 无法分离(见模块 docstring)。
            if not apply_twist(_STRAIGHT_VX, 0.0, 0.0):
                raise _CalibError("底盘控制权被其他运动任务持有，标定直行未下发")
            last_pub = now
        tf = _lookup_tf(node)
        if tf is not None:
            x, y, yaw = tf
            if prev_xy is not None:
                dist += math.hypot(x - prev_xy[0], y - prev_xy[1])
            prev_xy = (x, y)
            rows.append((now, x, y, yaw, dist))
            _update(progress={"dist_m": round(dist, 3),
                              "target_m": _STRAIGHT_TARGET_M,
                              "samples": len(rows),
                              "elapsed": round(el, 1)})
        time.sleep(_SAMPLE_PERIOD)

    stop_twist()
    _update(phase="solving", message="求解中…")
    return _solve_straight(rows)


def _solve_straight(rows: list) -> dict:
    """去重 → 剔起步段 → 解 crab(中位) 与偏航漂移率 → 自检, 返回结果 dict"""
    pts = _dedup_straight(rows)
    # 丢掉起步段: 指令刚下发时底盘还在爬速、车身姿态也未必正, 这段的运动方向不代表
    # 稳态斜走角(与第一步一样, 采样按时间取, 故这里按**行进距离**切, 不按点数)。
    pts = [p for p in pts if p[4] >= _STRAIGHT_SETTLE_M]
    if len(pts) < _MIN_STRAIGHT_ROWS:
        raise _CalibError(f"有效采样点太少（{len(pts)}），请确认定位正常后重试")
    dist = pts[-1][4] - pts[0][4]
    if dist < _MIN_STRAIGHT_DIST_M:
        raise _CalibError(f"只走了 {dist:.2f}m，不足 {_MIN_STRAIGHT_DIST_M:.1f}m，"
                          f"请确认前方有足够净空后重试")

    # 偏航漂移率 dψ/ds(°/m): 开环 ω≡0 下不为 0 = 左右轮有效速度不匹配(轮比)
    yaw0, slope = _lsq_fit([p[4] for p in pts], [p[3] for p in pts])
    curv = math.degrees(slope)

    crabs = _window_crabs(pts)
    if len(crabs) < 5:
        raise _CalibError("采样点太稀，解不出斜走角，请重试")
    crab = _median(crabs)
    if not math.isfinite(crab) or abs(crab) > _MAX_CRAB_DEG:
        raise _CalibError(f"解出的斜走角 {crab:+.2f}° 超出量程 ±{_MAX_CRAB_DEG:.0f}°，"
                          f"直行途中可能发生过避障/定位跳变，请重试")

    dev_max, dev_med = _chord_dev(pts)
    res = {
        "step": "straight",
        "crab_deg": round(crab, 2),
        "old_crab_deg": None,
        "crab_spread_deg": round(0.5 * (_pctl(crabs, 0.84) - _pctl(crabs, 0.16)), 2),
        "curv_deg_per_m": round(curv, 3),
        "old_curv_deg_per_m": None,
        "curv_omega_at_vx": round(math.radians(curv) * _STRAIGHT_VX, 4),
        "dev_max_m": round(dev_max, 4),
        "dev_median_m": round(dev_med, 4),
        "yaw_pp_deg": round(_yaw_pp(pts, yaw0, slope), 2),
        "dist_m": round(dist, 2),
        "samples": len(pts),
        "duration_s": round(pts[-1][0] - pts[0][0], 1),
        "warnings": [],
        "applied": False,
        "apply_detail": "",
    }
    _warn_straight(res)
    _dump_straight_diag(pts, res)
    return res


def _apply_straight(res: dict) -> None:
    """写参数库 grinder_1_6_1.crab_deg + curv_deg_per_m 并重启 path_follower

    两项一起写、只重启一次: 它们同组、同属一次直行采样的两个观测量(斜走角偏置 +
    偏航漂移速率), 分两次写会白重启一次节点、还可能出现"只补了 crab 没补轮比"的
    半成品状态。

    必须**整组**读-改-写: robot_param_apply 渲染的是 path_follower 参数文件的**全量**
    内容, 只传 {"crab_deg": x, "curv_deg_per_m": y} 会把「行走控制整定」其余十几个
    整定值一起抹掉(见 robot_param_apply._node_values)。
    """
    _update(phase="applying", message="写入 crab_deg / curv_deg_per_m 并重启 path_follower…")
    from app.services import grinder_params as gp
    cur = gp.get_group_values(_CRAB_GROUP)
    if not cur or _CRAB_FIELD not in cur or _CURV_FIELD not in cur:
        raise _CalibError(f"参数库缺少 {_CRAB_GROUP}.{_CRAB_FIELD}/{_CURV_FIELD}，"
                          f"无法写入前馈参数")
    res["old_crab_deg"] = round(float(cur[_CRAB_FIELD]), 2)
    res["old_curv_deg_per_m"] = round(float(cur[_CURV_FIELD]), 3)
    cur[_CRAB_FIELD] = float(res["crab_deg"])
    cur[_CURV_FIELD] = float(res["curv_deg_per_m"])
    saved, err = gp.save_group(_CRAB_GROUP, cur)
    if err:
        raise _CalibError(f"crab_deg / curv_deg_per_m 入库失败: {err}")
    # 参数库已变：版本 +1 并广播，其它在线 App 的参数页自动刷新
    robot_state.bump_params_rev()
    res["apply_detail"] += (f"crab_deg {res['old_crab_deg']:+.2f}° → {res['crab_deg']:+.2f}°；"
                            f"curv_deg_per_m {res['old_curv_deg_per_m']:+.3f} → "
                            f"{res['curv_deg_per_m']:+.3f}°/m")
    if SIMULATION_MODE:
        res["apply_detail"] += "（模拟模式：只入库未下发）"
        res["applied"] = True
        return
    rep = robot_param_apply.apply_group(_CRAB_GROUP, saved)
    if not rep.get("ok"):
        # 值已入库, 只是没生效: 结果一并返回, 由 App 提示"重启后生效"
        raise _CalibError(f"参数已入库但下发失败（{rep.get('detail') or '未知原因'}），"
                          f"重启 path_follower 后才会生效")
    res["applied"] = True


def _warn_straight(res: dict) -> None:
    """交叉校验与质量告警 —— 只提示, 不改写结果、不因此拒绝落盘"""
    w = res["warnings"]
    cur, ref = _lidar_ref_check()
    res["lidar_x_now"], res["lidar_x_ref"] = cur, ref
    if cur is not None and ref is not None and abs(cur - ref) > _LIDAR_X_WARN_M:
        w.append(f"当前 lidar_x={cur:+.4f}，与机型基准 {ref:+.4f} 差 "
                 f"{abs(cur - ref) * 1000:.0f}mm：上一轴（雷达纠偏·自转）可能没标对或被改过，"
                 f"建议先重做第一步再采信本次斜走角")
    if abs(res["curv_deg_per_m"]) > _CURV_WARN_DEG_PER_M:
        w.append(f"开环直行偏航漂移 {res['curv_deg_per_m']:+.2f}°/m"
                 f"（≈{res['curv_omega_at_vx']:+.4f} rad/s @ vx={_STRAIGHT_VX}）："
                 f"左右轮有效速度不匹配偏大。已作为前馈写进 curv_deg_per_m 由控制律"
                 f"实时抵消；若换轮/换电机后漂移方向或量级突变，需重做本步重标")
    if res["crab_spread_deg"] > 1.0:
        w.append(f"斜走角散布 ±{res['crab_spread_deg']:.2f}°，偏大：途中可能有定位跳变或"
                 f"车身摆动，结果可信度下降")
    if res["yaw_pp_deg"] > 5.0:
        w.append(f"去趋势后偏航峰峰 {res['yaw_pp_deg']:.2f}°，偏大：定位或车身在晃")


def _lidar_ref_check() -> tuple[float | None, float | None]:
    """(odom_offset.yaml 当前 lidar_x, 机型基准 lidar_x)；取不到给 None"""
    try:
        cur = _read_yaml_values()
        return (float(cur[0]) if cur else None), float(ros_config.MODEL_DEFAULTS.get("lidar_x"))
    except Exception:                           # noqa: BLE001 只是交叉校验, 取不到不影响标定
        return None, None


def _dump_straight_diag(pts: list, res: dict) -> None:
    """直行采点落盘 + 一行诊断日志(与第一步同款: 结果存疑时能离线复盘)"""
    log("calib", "STRAIGHT_CALIB_DIAG",
        f"采点 {len(pts)} 走 {res['dist_m']:.2f}m crab {res['crab_deg']:+.2f}° "
        f"散布 {res['crab_spread_deg']:.2f}° 漂移 {res['curv_deg_per_m']:+.3f}°/m "
        f"横向偏离max {res['dev_max_m'] * 1000:.1f}mm 偏航峰峰 {res['yaw_pp_deg']:.2f}°")
    try:
        with open(_DIAG_STRAIGHT_CSV, "w", encoding="utf-8") as f:
            f.write("t,x,y,yaw_deg,s_m\n")
            for t, x, y, yaw, s in pts:
                f.write(f"{t:.3f},{x:.6f},{y:.6f},{math.degrees(yaw):.4f},{s:.4f}\n")
    except OSError as e:
        log("calib", "STRAIGHT_CALIB_DIAG", f"原始采点落盘失败: {e}")


# ────────────────────────── 直行求解小工具 ──────────────────────────

def _norm_angle(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _median(v: list) -> float:
    s = sorted(v)
    n = len(s)
    if not n:
        return 0.0
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def _pctl(v: list, q: float) -> float:
    """线性插值分位数"""
    s = sorted(v)
    n = len(s)
    if n == 0:
        return 0.0
    if n == 1:
        return s[0]
    x = q * (n - 1)
    i = int(x)
    if i + 1 >= n:
        return s[-1]
    return s[i] * (1.0 - (x - i)) + s[i + 1] * (x - i)


def _lsq_fit(xs: list, ys: list) -> tuple[float, float]:
    """最小二乘 y = a + b·x, 返回 (a, b)"""
    n = len(xs)
    mx = sum(xs) / n
    my = sum(ys) / n
    den = sum((x - mx) ** 2 for x in xs)
    if den < 1e-12:
        return my, 0.0
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / den
    return my - b * mx, b


def _dedup_straight(rows: list) -> list:
    """直行采点去重: 位置 1mm 以内视为同一点(TF 缓存会把同一帧重发)"""
    out = []
    for r in rows:
        if out and abs(r[1] - out[-1][1]) < 1e-3 and abs(r[2] - out[-1][2]) < 1e-3:
            continue
        out.append(r)
    return out or rows


def _window_crabs(pts: list) -> list:
    """逐滑窗「位移方向 − 窗中心偏航」(度)

    窗口按**行进距离**取(_STRAIGHT_WINDOW_M) 而不是点数 —— TF 出帧率会抖, 按点数
    取窗口会让同一段代码在不同帧率下对应不同的空间尺度。窗口重叠(每挪一个采样点
    算一次), 序列直接取中位数即得稳健斜走角: 窗口足够短时曲率不影响该值
    (ψ 与位移方向同步随弧长转), 只有 crab 这一常量偏置留下。
    """
    out = []
    n = len(pts)
    j = 0
    for i in range(n):
        j = max(j, i)
        while j + 1 < n and pts[j + 1][4] - pts[i][4] < _STRAIGHT_WINDOW_M:
            j += 1
        dx = pts[j][1] - pts[i][1]
        dy = pts[j][2] - pts[i][2]
        if pts[j][4] - pts[i][4] < _STRAIGHT_WINDOW_M * 0.6 or math.hypot(dx, dy) < 1e-4:
            continue
        out.append(math.degrees(_norm_angle(math.atan2(dy, dx) - pts[(i + j) // 2][3])))
    return out


def _chord_dev(pts: list) -> tuple[float, float]:
    """相对首尾连线的横向偏离: (最大, 中位) 绝对值(m)"""
    x0, y0, x1, y1 = pts[0][1], pts[0][2], pts[-1][1], pts[-1][2]
    base = math.hypot(x1 - x0, y1 - y0)
    if base < 1e-6:
        return 0.0, 0.0
    devs = [abs((p[1] - x0) * (y1 - y0) - (p[2] - y0) * (x1 - x0)) / base for p in pts]
    return max(devs), _median(devs)


def _yaw_pp(pts: list, a: float, b: float) -> float:
    """扣掉偏航漂移线性部分后的峰峰值(度) —— 定位抖动/车身晃动指标"""
    r = [p[3] - (a + b * p[4]) for p in pts]
    return math.degrees(max(r) - min(r))


def _sync_param_store(ly: float) -> None:
    """把标定出的 lidar_y 同步进参数库，避免参数页保存时用旧值把结果覆盖掉

    grinder_1_6_3.lidar_y 走 robot_param_apply 的单字段通道写进 odom_offset.yaml，
    参数库不更新的话，现场下次只改个别的字段再保存，就会连带把旧 lidar_y 推回车机。
    只动这一个键(读全组现值后合并保存)，其余字段与 lidar_x 都不碰。
    """
    try:
        from app.services import grinder_params as gp
        cur = gp.get_group_values(_PARAM_GROUP)
        if _PARAM_FIELD_Y not in cur:
            return
        if abs(float(cur[_PARAM_FIELD_Y]) - ly) < 1e-9:
            return
        cur[_PARAM_FIELD_Y] = ly
        _, err = gp.save_group(_PARAM_GROUP, cur)
        if err:
            log("calib", "WARN", f"参数库 lidar_y 同步失败: {err}")
        else:
            robot_state.bump_params_rev()
    except Exception as e:                      # noqa: BLE001 参数库同步失败不该让标定整体失败
        log("calib", "WARN", f"参数库 lidar_y 同步异常: {e}")


def _stop_threshold(lx: float) -> float:
    """按新的 lidar_x 重算停障阈值（并夹进参数页量程）

    口径：obstacle_threshold = 前缘停障目标 + |lidar_x|。目标距离不硬编码 ——
    由 profile 当前那对默认值（MODEL_DEFAULTS 的 obstacle_threshold 与 lidar_x）反推差值，
    现场把前缘目标从 3.0 调成别的值（或已标定过一次）时，本函数都自动跟随。
    """
    md = ros_config.MODEL_DEFAULTS
    margin = float(md[_STOP_FIELD]) - abs(float(md["lidar_x"]))
    thr = margin + abs(float(lx))
    lo = hi = None
    from app.services import grinder_params as gp
    for f in (gp.get_group_def(_STOP_GROUP) or {}).get("fields", []):
        if f["key"] == _STOP_FIELD:
            lo, hi = f.get("min"), f.get("max")
            break
    if lo is not None and hi is not None and not lo <= thr <= hi:
        clamped = min(max(thr, lo), hi)
        log("calib", "WARN", f"停障阈值 {thr:.4f} 超出量程 [{lo}, {hi}]，按 {clamped:.4f} 处理")
        thr = clamped
    return round(thr, 4)


def _sync_stop_threshold(lx: float) -> str:
    """lidar_x 标定后：落机型默认值覆盖 + 重算停障阈值下发给 path_follower

    为什么必须一起做（机型 profile 的 defaults 注释里记的就是这条口径）：
    path_follower 拿不到 lidar_x，只吃 obstacle_threshold，而后者是**相对雷达**的前向距离 ——
    标定改了 lidar_x 却不同步本值，停障点就跟着雷达偏置漂。

    两处写入都只记明细、不抛异常（见 _apply 的说明）：
      * data/model_defaults.json —— 参数页「默认值 / 恢复默认值」的来源，必须活过升级
        （config/models/ 每次 install/update 都被包内版本整目录覆盖，写那里等于白写）
      * path_follower.yaml —— 实车真正吃的那份，由 robot_param_apply 写并重启节点

    Returns: 明细串（"" = 全部成功）
    """
    thr = _stop_threshold(lx)
    notes = []
    try:
        path = ros_config.save_model_defaults({"lidar_x": float(lx), _STOP_FIELD: thr})
        log("calib", "DEFAULTS", f"机型默认值覆盖已更新: lidar_x={lx} {_STOP_FIELD}={thr} → {path}")
    except Exception as e:
        notes.append(f"机型默认值覆盖写入失败({e})")
    try:
        from app.services import grinder_params as gp
        cur = gp.get_group_values(_STOP_GROUP)
        if not cur or _STOP_FIELD not in cur:
            notes.append("参数库缺少停障设置分组")
        elif abs(float(cur[_STOP_FIELD]) - thr) < 1e-9:
            pass          # 已是该值：不必白写文件 / 白重启节点
        else:
            cur[_STOP_FIELD] = thr
            saved, err = gp.save_group(_STOP_GROUP, cur)
            if err:
                notes.append(f"停障阈值入库失败({err})")
            else:
                # 参数库已变：版本 +1 并广播，其它在线 App 的参数页自动刷新
                robot_state.bump_params_rev()
                if SIMULATION_MODE:
                    notes.append("模拟模式：停障阈值只入库未下发")
                else:
                    rep = robot_param_apply.apply_group(_STOP_GROUP, saved)
                    if not rep.get("ok"):
                        notes.append(f"停障阈值下发失败({rep.get('detail') or '未知原因'})")
    except Exception as e:                      # noqa: BLE001 停障同步失败不该让标定整体失败
        notes.append(f"停障阈值同步异常({e})")
    log("calib", "STOP_THR", f"lidar_x={lx} → {_STOP_FIELD}={thr}"
                             + ("；" + "；".join(notes) if notes else " ok"))
    return "；".join(notes)


def reconcile_stop_threshold() -> None:
    """开机一致性校验：odom_offset.yaml 的 lidar_x 若没与停障阈值配对过，补做一次同步

    为什么需要：`_sync_stop_threshold` 只在**标定流程里**跑。老版本（≤2.0.208）的标定
    只写 odom_offset.yaml 的 lidar_x、没有这一步，升级到本版本后标定不会再自动跑 ——
    于是参数库的 obstacle_threshold 会一直停在旧值（2026-09-30 在 192.168.90.1 实测：
    odom_offset.yaml 已是 lidar_x=-0.3895，参数库 obstacle_threshold 仍是 3.4）。

    判据用 MODEL_DEFAULTS 的 lidar_x —— 每次 `_sync_stop_threshold` 成功都会把当次的
    lidar_x 一并写进 data/model_defaults.json（它是"上次配对过的 lidar_x"）：
      * 与 odom_offset.yaml 一致 = 已配对过 → 直接跳过。故**现场在参数页单独调过
        obstacle_threshold 时不会被本校验覆盖**（lidar_x 没变就不触发）。
      * 不一致 = "lidar_x 变了但没配对"（含老版本遗留）→ 按当前 lidar_x 重算并下发。
    幂等：配对成功后判据即成立，下次开机不再动作。
    """
    try:
        cur = _read_yaml_values()
        if cur is None:
            return                                  # 读不到 odom_offset.yaml（模拟模式 / 尚未部署）
        lx = float(cur[0])
        if abs(float(ros_config.MODEL_DEFAULTS.get("lidar_x", 0.0)) - lx) < 1e-4:
            return
        log("calib", "STOP_THR_RECONCILE",
            f"odom_offset lidar_x={lx:+.4f} 未与停障阈值配对，按新值重算下发")
        _sync_stop_threshold(lx)
    except Exception as e:                          # noqa: BLE001 开机自检失败不该拦住启动
        log("calib", "WARN", f"停障阈值开机校验异常: {e}")


def _set_obstacle(mode: str) -> None:
    """切停障开关(标定期间关、结束恢复)：走与 App 同一个 0x1508 通道"""
    from sbkit.ros.actions.action_region import CMD_REGION_OBSTACLE, send_region_command
    res = send_region_command(CMD_REGION_OBSTACLE, mode=mode)
    if res.get("status") != "success":
        log("calib", "WARN", f"停障开关切换为 {mode} 失败: {res.get('message', '')}")
    robot_state.obstacle_mode = mode


# ────────────────────────── 状态维护 ──────────────────────────

def _update(phase: str = None, message: str = None, progress: dict = None) -> None:
    with _lock:
        if phase:
            _state["phase"] = phase
        if message:
            _state["message"] = message
        if progress:
            _state["progress"].update(progress)


def _finish(result: dict | None, error: str) -> None:
    with _lock:
        _state["running"] = False
        _state["finished_at"] = time.time()
        _state["result"] = result
        _state["error"] = error
        _state["phase"] = "failed" if error else "done"
        _state["message"] = error if error else "标定完成"


# ────────────────────────── 拟合(与现场脚本同算法) ──────────────────────────

def _dedup(rows: list) -> list:
    """TF 缓存会把同一帧位姿重发, 1mm/0.2° 以内视为重复点去掉"""
    out = []
    for r in rows:
        if out:
            p = out[-1]
            if abs(r[1] - p[1]) < 1e-3 and abs(r[2] - p[2]) < 1e-3 and abs(r[3] - p[3]) < 3.5e-3:
                continue
        out.append(r)
    return out or rows


def _solve_ls(rows: list) -> list:
    """最小二乘解 (Cx, Cy, lx, ly)"""
    A, b = [], []
    for _, x, y, th in rows:
        c, s = math.cos(th), math.sin(th)
        A.append([1.0, 0.0, c, -s]); b.append(x)
        A.append([0.0, 1.0, s, c]); b.append(y)
    n = 4
    M = [[0.0] * n for _ in range(n)]
    v = [0.0] * n
    for i, row in enumerate(A):
        for p in range(n):
            v[p] += row[p] * b[i]
            for q in range(n):
                M[p][q] += row[p] * row[q]
    for i in range(n):                                  # 高斯消元
        k = max(range(i, n), key=lambda r: abs(M[r][i]))
        M[i], M[k] = M[k], M[i]
        v[i], v[k] = v[k], v[i]
        for r in range(i + 1, n):
            f = M[r][i] / M[i][i]
            for c in range(i, n):
                M[r][c] -= f * M[i][c]
            v[r] -= f * v[i]
    out = [0.0] * n
    for i in reversed(range(n)):
        out[i] = (v[i] - sum(M[i][j] * out[j] for j in range(i + 1, n))) / M[i][i]
    return out


def _residual_of(row: tuple, u: list) -> float:
    _, x, y, th = row
    cx, cy, lx, ly = u
    px = cx + lx * math.cos(th) - ly * math.sin(th)
    py = cy + lx * math.sin(th) + ly * math.cos(th)
    return math.hypot(x - px, y - py)


def _rms_residual(rows: list, u: list) -> tuple[float, float]:
    res = [_residual_of(r, u) for r in rows]
    return (sum(v * v for v in res) / len(res)) ** 0.5, max(res)


def _dump_diag(pts: list, u: list, rms: float, mx: float, r_rms: float,
               keep_n: int, sectors: int, net_turn: float) -> None:
    """每次求解都留诊断: 一行日志 + 本次原始采点落盘

    失败时只回一个 RMS 没法定位病因 —— 「少数定位跳变」(鲁棒 RMS 远小于 RMS、
    内点占比低) 与「整段系统性平移」(两者接近、内点占比高) 要采取完全不同的对策:
    前者该加强剔离群, 后者是定位本身在原地纯转时不收敛。落盘的 CSV 可用于离线
    复现(csv 的 residual_m 是相对全量最小二乘解的残差)。
    """
    log("calib", "LIDAR_OFFSET_DIAG",
        f"采点 {len(pts)} 扇区 {sectors}/8 净转 {net_turn:.0f}° "
        f"RMS {rms * 1000:.1f}mm 最大 {mx * 1000:.1f}mm 鲁棒RMS {r_rms * 1000:.1f}mm "
        f"内点 {100.0 * keep_n / len(pts):.0f}% "
        f"|L| {math.hypot(u[2], u[3]) * 1000:.1f}mm 圆心 ({u[0]:.3f}, {u[1]:.3f})")
    try:
        with open(_DIAG_CSV, "w", encoding="utf-8") as f:
            f.write("t,x,y,yaw_deg,residual_m\n")
            for t, x, y, th in pts:
                f.write(f"{t:.3f},{x:.6f},{y:.6f},{math.degrees(th):.4f},"
                        f"{_residual_of((t, x, y, th), u):.6f}\n")
    except OSError as e:
        log("calib", "LIDAR_OFFSET_DIAG", f"原始采点落盘失败: {e}")


def _robust_solve(rows: list, rounds: int = 3, sigma: float = 3.0) -> tuple[list, list]:
    """迭代剔除定位跳变带来的离群点, 返回 (解, 内点)"""
    cur = list(rows)
    u = _solve_ls(cur)
    for _ in range(rounds):
        u = _solve_ls(cur)
        res = [_residual_of(r, u) for r in cur]
        m = sum(res) / len(res)
        s = (sum((v - m) ** 2 for v in res) / len(res)) ** 0.5
        thr = m + sigma * s
        nxt = [r for r, v in zip(cur, res) if v <= thr]
        if len(nxt) == len(cur) or len(nxt) < 200:
            break
        cur = nxt
    return _solve_ls(cur), cur


def _read_yaml_values() -> tuple[float, float] | None:
    """读车机当前 odom_offset.yaml 的 lidar_x/lidar_y(仅用于回显新旧值对比)"""
    import re
    for p in robot_param_apply.odom_cfg_paths():
        try:
            with open(p, encoding="utf-8") as f:
                txt = f.read()
        except OSError:
            continue
        mx = re.search(r"^\s*lidar_x:\s*(-?[\d.]+)", txt, re.M)
        my = re.search(r"^\s*lidar_y:\s*(-?[\d.]+)", txt, re.M)
        if mx and my:
            return float(mx.group(1)), float(my.group(1))
    return None
