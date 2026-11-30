"""每日统计服务 — daily_stats 表读写（看板统计数据源）

真实场景（不逐秒写库，开机时长每天一行）：
  - record_boot()：服务启动时记录本次开机时刻（first/last_boot_time）
  - ensure_today()：1s 心跳里跨天滚动，保证每天都有且仅有一行
  - 看板读取时用 boot_seconds() 动态补上「本次运行时长」，无需周期写库
  - freeze_boot()：服务停止时把本次运行时长一次性固化进 boot_duration_sec
  - add_work()：作业完成时一次性累加作业时长与面积（作业明细另有 sweep_record 每次一行）
模拟场景：
  - seed_demo()：模拟模式启动时生成昨日/今日基准（对照设计图数值）
  - sim_data 每秒调用 add_boot_seconds(1) + add_work(1s, 净工效增量)
"""

from datetime import datetime, timedelta

from app.database import db, ReportDailyStatsEntity
from sbkit import log

# 模拟基准：净工效 156 ㎡/h（设计图 01 看板.png）
NET_EFFICIENCY = 156.0
# 作业时长占开机时长比例（模拟：其余时间为开机待机/调机）
WORK_FACTOR = 0.75

# 历史基准（过去 6 天，固定序列保证重启后趋势一致）：(开机h, 作业h, 面积㎡)
_HISTORY_DAYS = [
    (9.5, 7.2, 1120.0),
    (8.2, 6.5, 1015.0),
    (10.0, 7.8, 1216.0),
    (8.8, 6.0, 936.0),
    (9.0, 7.0, 1092.0),
    (7.5, 5.8, 905.0),
]


# 本次进程的开机时刻（仅真机 record_boot() 置位）：
# 非 None 时 boot_seconds() 会把「本次运行时长」动态补进当日开机时长，
# 这样看板不必逐秒写库也能看到开机时长在涨；模拟模式不走这条路（sim_data 自己累加）。
_boot_anchor = None


def _date_str(dt: datetime) -> str:
    return dt.strftime("%Y-%m-%d")


def _clamp_today(start: datetime, now: datetime) -> datetime:
    """把运行起点收进"今天"：跨天不停机时只统计当天 0 点之后的那部分"""
    return start if start.date() == now.date() \
        else now.replace(hour=0, minute=0, second=0, microsecond=0)


def _time_str(dt: datetime) -> str:
    return dt.strftime("%H:%M:%S")


def get_by_date(date_str: str):
    """按日期取当日统计记录（无则返回 None）"""
    try:
        rows = db().find_by(ReportDailyStatsEntity, stat_date=date_str)
        return rows[0] if rows else None
    except Exception as e:
        log("daily_stats", "GET_ERR", f"get_by_date {date_str} 失败: {e}")
        return None


def _upsert_today(now: datetime):
    """取今日记录，不存在则创建（首次开机时刻=now）"""
    date_s = _date_str(now)
    rec = get_by_date(date_s)
    if rec is None:
        rec = ReportDailyStatsEntity()
        rec.stat_date = date_s
        rec.first_boot_time = _time_str(now)
        rec.last_boot_time = _time_str(now)
        try:
            db().insert(rec)
            rec = get_by_date(date_s) or rec
        except Exception as e:
            log("daily_stats", "UPSERT_ERR", f"创建今日记录失败: {e}")
    return rec


def record_boot(now: datetime = None):
    """记录一次开机（真机：服务启动时调用一次）

    只写「本次开机时刻」，不在此后周期性写库：当日开机时长由 boot_seconds()
    按 `已固化值 + (now - 本次开机时刻)` 动态算出。
    """
    global _boot_anchor
    now = now or datetime.now()
    try:
        rec = _upsert_today(now)
        rec.last_boot_time = _time_str(now)
        db().update(rec)
        _boot_anchor = now
        log("daily_stats", "BOOT", f"记录开机时刻 {rec.stat_date} {rec.last_boot_time}")
    except Exception as e:
        log("daily_stats", "ERR", f"record_boot 失败: {e}")


def freeze_boot(now: datetime = None):
    """固化本次运行时长（真机：服务停止时调用一次）

    把「本次开机时刻 → 现在」累加进 boot_duration_sec，避免每次重启都丢掉上一段运行时长。
    不改 last_boot_time：下次 record_boot() 会把它刷新为新的开机时刻，停机期间自然不计入。
    """
    global _boot_anchor
    now = now or datetime.now()
    try:
        rec = get_by_date(_date_str(now))
        if rec is None or _boot_anchor is None:
            _boot_anchor = None
            return
        sec = max(0.0, (now - _clamp_today(_boot_anchor, now)).total_seconds())
        rec.boot_duration_sec = float(rec.boot_duration_sec or 0.0) + sec
        db().update(rec)
        log("daily_stats", "BOOT_FREEZE", f"固化本次运行时长 +{int(sec)}s")
    except Exception as e:
        log("daily_stats", "ERR", f"freeze_boot 失败: {e}")
    finally:
        _boot_anchor = None


def boot_seconds(rec=None, now: datetime = None) -> float:
    """当日开机时长（秒）= 已固化值 + 本次运行时长

    跨天不停机时，本次运行时长从当天 0 点算起（只统计"今日"那一部分）。

    @param rec 当日记录（外部已查好时传入，避免重复查库）；None 时自行按 now 查
    """
    now = now or datetime.now()
    if rec is None:
        rec = get_by_date(_date_str(now))
    base = float(rec.boot_duration_sec or 0.0) if rec else 0.0
    if _boot_anchor is None:
        return base
    return base + max(0.0, (now - _clamp_today(_boot_anchor, now)).total_seconds())


# 已确认存在的统计日期：每天第一次心跳查一次库，避免每秒查询
_today_date = ""


def ensure_today(now: datetime = None):
    """跨天滚动：保证「开机时长每天一行」（真机由 1s 心跳调用）

    车机常年不停机，跨过 0 点没人会调 record_boot()：这里把跨天前的运行时长结算进昨天的行，
    再为今天新建一行，开机锚点从 0 点起算。模拟模式跳过（seed_demo / sim_data 自己维护当日行）。
    """
    global _boot_anchor, _today_date
    try:
        from sbkit.ros.config import SIMULATION_MODE
        if SIMULATION_MODE:
            return
    except Exception:
        pass
    now = now or datetime.now()
    d = _date_str(now)
    if _today_date == d:
        return
    if get_by_date(d) is not None:
        _today_date = d
        return
    midnight = now.replace(hour=0, minute=0, second=0, microsecond=0)
    # ① 结算昨天：把跨天前的这一段时间固化进昨天的行
    if _boot_anchor is not None:
        prev = get_by_date(_date_str(midnight - timedelta(seconds=1)))
        if prev is not None:
            sec = max(0.0, (midnight - _boot_anchor).total_seconds())
            prev.boot_duration_sec = float(prev.boot_duration_sec or 0.0) + sec
            db().update(prev)
            log("daily_stats", "BOOT_ROLL", f"结算昨日开机时长 +{int(sec)}s")
    # ② 今天新起一行，开机锚点从 0 点起算
    rec = _upsert_today(now)
    rec.last_boot_time = _time_str(now)
    db().update(rec)
    _boot_anchor = midnight
    _today_date = d
    log("daily_stats", "BOOT_ROLL", f"新建当日统计行 {d}")


def add_boot_seconds(seconds: float = 1.0):
    """累加当日开机时长（模拟模式由 sim_data 每秒调用）"""
    try:
        rec = _upsert_today(datetime.now())
        rec.boot_duration_sec = float(rec.boot_duration_sec or 0.0) + seconds
        db().update(rec)
    except Exception as e:
        log("daily_stats", "ERR", f"add_boot_seconds 失败: {e}")


def add_work(work_seconds: float = 1.0, area_m2: float = 0.0):
    """累加当日作业时长与作业面积"""
    try:
        rec = _upsert_today(datetime.now())
        rec.work_duration_sec = float(rec.work_duration_sec or 0.0) + work_seconds
        rec.area_m2 = round(float(rec.area_m2 or 0.0) + area_m2, 2)
        db().update(rec)
    except Exception as e:
        log("daily_stats", "ERR", f"add_work 失败: {e}")


def _seed_day(date_s: str, first_boot: str, last_boot: str,
              boot_hours: float, work_hours: float, area_m2: float):
    """为某一天写入基准记录（仅当该日无记录时）"""
    if get_by_date(date_s) is not None:
        return
    try:
        rec = ReportDailyStatsEntity()
        rec.stat_date = date_s
        rec.first_boot_time = first_boot
        rec.last_boot_time = last_boot
        rec.boot_duration_sec = boot_hours * 3600
        rec.work_duration_sec = work_hours * 3600
        rec.area_m2 = area_m2
        db().insert(rec)
        log("daily_stats", "SEED", f"已生成 {date_s} 基准统计 (boot={boot_hours}h work={work_hours}h area={area_m2}㎡)")
    except Exception as e:
        log("daily_stats", "SEED_ERR", f"seed {date_s} 失败: {e}")


def seed_demo():
    """模拟模式：生成历史/昨日/今日基准（对照设计图 01 看板.png 数值）"""
    now = datetime.now()
    today_s = _date_str(now)
    yest_s = _date_str(now - timedelta(days=1))
    # 历史：过去 6 天正常作业（趋势图数据源，仅在无记录时写入）
    for i, (boot_h, work_h, area) in enumerate(_HISTORY_DAYS, start=2):
        d = now - timedelta(days=i)
        _seed_day(_date_str(d), "08:00:00", "18:00:00",
                  boot_hours=boot_h, work_hours=work_h, area_m2=area)
    # 昨日：开机 3h29min，无作业（设计图 0h 0min / 0% / 14%）
    _seed_day(yest_s, "08:00:00", "11:29:00", boot_hours=3 + 29 / 60, work_hours=0.0, area_m2=0.0)
    # 今日：开机 10h，作业 8h21min，面积 1303.8（设计图）
    _seed_day(today_s, "07:38:14", "12:52:39", boot_hours=10.0, work_hours=8 + 21 / 60, area_m2=1303.8)
