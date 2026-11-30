"""清扫作业记录服务 — sweep_record 表读写（每次作业一条记录）

记录边界（2026-09-12 起）：**一次作业 = 开始作业 → 作业跑完**
  - /job_state 由 idle/ready → running：创建 running 记录（开始时刻/路径方案/总段数；
    总段数随增量规划一路跟到最大值，收尾时即真实段数，见 tick）
  - 作业执行中：tick() 每秒累加时长
  - /job_state 回到 idle 且段进度 100%：写结束时刻、面积取选区面积、status='completed'，
    并把本次的时长/面积**一次性累加进当日统计**（daily_stats，看板数据源）
  - 作业未跑完就结束/作废（abort、暂停后结束）：收尾为 status='stopped'，不计入当日统计

手动作业（没有自动作业、直接开磨盘）保持兼容：VFD fwd 开记录、stop 收尾，
面积沿用净工效折算（无选区面积可依据）。作业记录进行中时磨盘启停不再影响该条记录 ——
记录边界是"作业"，磨盘只是作业过程的执行机构。
"""

from datetime import datetime

from app.database import db, SweepRecordEntity
from sbkit.ros import robot_state
from sbkit.ros.vendors.grinder.job_utils import parse_segment_progress, segment_count
from sbkit import log

# 统计口径常量与日期/时间格式助手从 daily_stats 复用（单一数据源）
from .daily_stats import NET_EFFICIENCY, WORK_FACTOR, _date_str, _time_str

# 面积增量：净工效(㎡/h) × 作业占比 / 3600（与 daily_stats.add_work 一致，手动作业折算用）
_AREA_STEP = NET_EFFICIENCY * WORK_FACTOR / 3600.0

# VFD 命令缓存（防抖：仅状态切换时触发开始/结束）
_last_cmd: str = "stop"
# 作业状态缓存（防抖：仅状态跳变时触发记录开始/结束）
_last_job_state: str = "idle"
# 当前 running 记录的归属："job"(作业) | "vfd"(磨盘)；空=无记录
_record_source: str = ""

# 作业状态已离开 running、等进度报文跟上的宽限拍数（见 on_job_state / tick）
#
# **拍长 1s**（由 broadcast_status 每 0.5s 循环里的 `_loop_count % 2 == 0` 驱动，见 ws_broadcast）
# ⟹ 实际宽限 **≈5s**。
# 别拿它和 p21_task_result._IDLE_GRACE_TICKS(=3) 对比后"统一"：那个 tick 挂在
# broadcast_status 的每一拍上（0.5s ⟹ ≈1.5s），两者拍长不同，5s / 1.5s 是有意取的
# 不同宽容度（协议 21 要尽快上报终态，作业记录宁可多等两拍把迟到的进度报文收全）。
_PENDING_IDLE_LIMIT = 5
_pending_idle_ticks: int = 0


def _get_running():
    """取当前进行中的清扫记录（无则返回 None）"""
    try:
        rows = db().find_by(SweepRecordEntity, status="running")
        return rows[0] if rows else None
    except Exception as e:
        log("sweep_record", "GET_RUNNING_ERR", str(e))
        return None


def _vfd_running() -> bool:
    """磨盘是否在转（VFD fwd）"""
    return str(getattr(robot_state, "vfd_cmd", "stop") or "stop").strip() == "fwd"


def _job_running() -> str:
    """当前作业状态（小写，无值按 idle）"""
    return str(getattr(robot_state, "job_state", "idle") or "idle").strip().lower()


def start_sweep(source: str = "vfd"):
    """创建一条进行中的记录（已有 running 记录则沿用，不重复建）

    @param source "job"=自动作业开始; "vfd"=手动作业开磨盘
    """
    global _record_source
    try:
        if _get_running() is not None:
            # 已有记录（如先开磨盘、后开始自动作业）：不重复建，避免同一次作业被拆成两条。
            # 作业开始则接管归属（记录边界与面积口径都按"一次作业"算），
            # 反之手动作业中开磨盘保持原归属不变。
            if source == "job":
                _record_source = "job"
            else:
                _record_source = _record_source or source
            return
        now = datetime.now()
        rec = SweepRecordEntity()
        rec.stat_date = _date_str(now)
        rec.start_time = _time_str(now)
        rec.end_time = ""
        rec.duration_sec = 0.0
        rec.area_m2 = 0.0
        rec.path_variant = int(robot_state.path_variant or 0)
        _, seg_total, seg_pct = parse_segment_progress(getattr(robot_state, "segment_progress", ""))
        # 口径换算：/segment_progress 的分母是**末段号**(车机 len(segments)-1，见
        # segment_planner._publish_progress)，而本字段列义是"总段数"(见 SweepRecordEntity)，
        # 故用 segment_count() 换算（末段号 +1）。解析不到(=0)保持 0 表示未知，不冒充成
        # "1 段"（App 那边显示 "--"）。
        # 已报 100% 的也丢掉：本函数在 job_state→running 那一刻执行，而话题里可能还留着上一次
        # 作业收尾的 "47/47 已完成 100%"，新一轮作业刚开始不可能满，拿它当段数会写死成上次的量。
        # 真实段数由 tick() 随增量规划一路跟到最大值。
        rec.segment_total = segment_count(seg_total) if seg_pct < 100 else 0
        rec.status = "running"
        db().insert(rec)
        _record_source = source
        log("sweep_record", "START",
            f"开始{'作业' if source == 'job' else '手动作业'} "
            f"{rec.stat_date} {rec.start_time} variant={rec.path_variant} 段数={rec.segment_total}")
    except Exception as e:
        log("sweep_record", "START_ERR", str(e))


def finish_sweep(status: str = "completed", area_m2: float = None, count_stats: bool = False):
    """收尾当前记录：写结束时刻 + 状态，可选把本次时长/面积一次性累加进当日统计

    @param area_m2     指定面积（作业完成时=选区面积）；None 表示沿用累计值
    @param count_stats 是否累加进当日统计（只有真正跑完才算）
    """
    global _record_source
    try:
        rec = _get_running()
        if rec is None:
            _record_source = ""
            return
        rec.end_time = _time_str(datetime.now())
        rec.status = status
        if area_m2 is not None:
            rec.area_m2 = round(float(area_m2), 2)
        db().update(rec)
        _record_source = ""
        log("sweep_record", "FINISH",
            f"结束清扫({status}) {rec.start_time}~{rec.end_time} "
            f"时长={rec.duration_sec}s 面积={rec.area_m2}㎡")
        if count_stats:
            _accrue_daily_stats(rec)
    except Exception as e:
        log("sweep_record", "FINISH_ERR", str(e))


def _accrue_daily_stats(rec):
    """把本次作业的时长与面积一次性累加进当日统计（看板今日/趋势/净工效数据源）

    真机模式下 daily_stats 平时不累加（模拟模式的 sim_data 才逐秒写），
    作业完成时一次性落账，既能更新看板又不会把待机时间算成作业时间。

    模拟模式下看板统计由 sim_data 每秒维护，这里再累加一次会翻倍，故跳过。
    """
    try:
        from sbkit.ros.config import SIMULATION_MODE
        if SIMULATION_MODE:
            return
        from . import daily_stats as _ds
        _ds.add_work(work_seconds=float(rec.duration_sec or 0.0),
                     area_m2=float(rec.area_m2 or 0.0))
        log("sweep_record", "STATS",
            f"累加当日统计 作业时长+{rec.duration_sec}s 面积+{rec.area_m2}㎡")
    except Exception as e:
        log("sweep_record", "STATS_ERR", str(e))


def _finish_job_record(status: str, count_stats: bool):
    """作业收尾：跑完时面积取选区面积，中断时不写面积（也不计入统计）"""
    area = None
    if status == "completed":
        try:
            stats = robot_state.get_region_stats()
        except Exception:
            stats = None
        if stats:
            try:
                a = float(stats.get("total_area_m2") or 0.0)
                area = a if a > 0 else None
            except (TypeError, ValueError):
                area = None
    finish_sweep(status=status, area_m2=area, count_stats=count_stats)


def on_job_state(state: str, progress: str = ""):
    """作业状态/进度 → 作业记录开始/收尾（记录边界 = 一次作业 开始→完成）

    暂停(running → paused)不收尾：那次作业还没结束，恢复后接着累计；回到 idle 才算结束。

    完成以**段进度满 100%** 为主判据（与 region_server 判定作业成功的口径一致）：
    /segment_progress 与 /job_state 是两条独立的 ROS 话题，到达后端未必同拍、甚至可能
    乱序；只按 "job_state 从 running 回 idle" 收尾，遇到 idle 先到就会把已完成的一次
    作业误判成"未跑完"（既不写完成状态、也不计当日统计）。故把进度满的判断提到状态
    跳变之前。
    """
    global _last_job_state
    s = str(state or "idle").strip().lower()
    prev = _last_job_state
    _, _, pct = parse_segment_progress(progress)

    # ① 完成：记录仍在且进度满 100%。要求当前已是 idle（而非 running），避免新一轮
    #    作业刚开始、上一条的 100% 进度报文还没被新进度覆盖时误判完成。
    if pct >= 100 and s == "idle" and _record_source == "job":
        _last_job_state = s
        _finish_job_record(status="completed", count_stats=True)
        return

    if s == prev:
        return
    _last_job_state = s
    if s == "running":
        start_sweep(source="job")
    elif s == "idle" and prev in ("running", "paused"):
        if not str(progress or "").strip():
            # 进度已清空 = 结束作业/作废（_reset_job 先清进度再置 idle），不计统计
            _finish_job_record(status="stopped", count_stats=False)
        # 进度非空但未满：可能是进度报文迟了一拍，留给下一拍按 ① 收尾；
        # tick() 有兜底（连续多拍仍没收尾按"未跑完"结束），不会永久挂 running


def on_vfd_cmd(cmd: str):
    """VFD 指令变化：fwd → 开一条手动作业记录；stop → 收尾（仅磨盘开的记录）

    作业记录（job）进行中不受磨盘影响：作业还没跑完就关磨盘，不该结束本次作业记录。
    """
    global _last_cmd
    cur = "fwd" if str(cmd).strip() == "fwd" else "stop"
    if cur == _last_cmd:
        return
    _last_cmd = cur
    if cur == "fwd":
        start_sweep(source="vfd")
    elif _record_source == "vfd":
        finish_sweep(status="completed", count_stats=True)


def _adopt_source(js: str):
    """补认记录归属：后端重启/异常时 _record_source 丢失，按当前状态认领或直接收尾"""
    global _record_source
    if _record_source:
        return
    if js == "running":
        _record_source = "job"
    elif _vfd_running():
        _record_source = "vfd"
    else:
        # 遗留的进行中记录（重启前那次作业已结束）：直接收尾，避免永久挂 running
        finish_sweep(status="stopped", count_stats=False)


def tick():
    """每秒节拍：① 作业状态机 ② 进行中记录累加时长（手动作业另按净工效折算面积）"""
    global _record_source, _pending_idle_ticks
    try:
        js = _job_running()
        on_job_state(js, getattr(robot_state, "segment_progress", "") or "")

        rec = _get_running()
        if rec is None:
            _record_source = ""
            _pending_idle_ticks = 0
            return
        _adopt_source(js)

        # 段数随增量规划跟到最大值：分母是末段号，且规划期间会一路变大（segment_planner
        # 收尾才补发真实值），只看开始那一刻的快照必然少记 —— 作业收尾时这里自然落到真实段数。
        # 只跟"作业"口径：手动作业没有路径段，话题里残留的段数不属于它。
        if _record_source == "job":
            _, seg_total, _ = parse_segment_progress(getattr(robot_state, "segment_progress", ""))
            seg_cnt = segment_count(seg_total)
            if seg_cnt > int(rec.segment_total or 0):
                rec.segment_total = seg_cnt
                db().update(rec)

        if _record_source == "vfd":
            _pending_idle_ticks = 0
            if not _vfd_running():
                # 磨盘停止 → 手动作业结束
                finish_sweep(status="completed", count_stats=True)
                return
        elif js != "running":
            # 作业已离开 running 但记录还没收尾（收尾由 on_job_state 负责）：
            # 宽限若干拍等迟到的进度报文；仍收不了尾就按"未跑完"结束，
            # 避免记录永久挂在 running。
            _pending_idle_ticks += 1
            if _pending_idle_ticks >= _PENDING_IDLE_LIMIT:
                _pending_idle_ticks = 0
                _finish_job_record(status="stopped", count_stats=False)
            return

        _pending_idle_ticks = 0
        rec.duration_sec = float(rec.duration_sec or 0.0) + 1.0
        if _record_source == "vfd":
            rec.area_m2 = round(float(rec.area_m2 or 0.0) + _AREA_STEP, 2)
        db().update(rec)
    except Exception as e:
        log("sweep_record", "TICK_ERR", str(e))


def get_records(limit: int = 20):
    """查询最近清扫记录（按创建时间倒序）"""
    try:
        rows = db().find_all(SweepRecordEntity, limit=500)
        rows.sort(key=lambda r: r.id, reverse=True)
        return rows[:limit]
    except Exception as e:
        log("sweep_record", "QUERY_ERR", str(e))
        return []


def to_dict(rec) -> dict:
    """记录 → 接口返回结构"""
    return {
        "id": rec.id,
        "stat_date": rec.stat_date or "",
        "start_time": rec.start_time or "",
        "end_time": rec.end_time or "",
        "duration_sec": round(float(rec.duration_sec or 0.0), 1),
        "area_m2": round(float(rec.area_m2 or 0.0), 2),
        "path_variant": int(rec.path_variant or 0),
        "segment_total": int(rec.segment_total or 0),
        "status": rec.status or "completed",
    }
