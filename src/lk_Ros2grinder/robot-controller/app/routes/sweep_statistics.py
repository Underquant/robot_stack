"""
看板统计接口（Dashboard Statistics）

GET /api/v1/statistics/dashboard — 返回看板页（01 侧边栏模块一 看板）全部统计数值。

返回结构（按业务语义分层）：
  data
  ├── device     设备信息（编号 / 是否模拟）
  ├── summary    汇总卡（4 大统计卡）
  │   ├── boot_time          开机时间（当日最近一次开机时刻）
  │   ├── net_efficiency_m2ph  净工效 ㎡/h
  │   └── yesterday          昨日汇总（时长 h / 占比 / 面积）
  ├── today      今日统计（开机时刻 / 时长 h / 面积 / 占比）
  ├── trends     趋势图数据（近 N 天：开机时长折线 / 作业面积柱状）
  └── realtime   实时指标（VFD 转速 / 功率）

数据来源：
  - 统计类数值：report_daily_stats 表（按天聚合，seed + sim_data 持续累加）
  - 实时 VFD：robot_state 快照（与 /api/v1/vfd/status 同源）
  - 时长单位为小时（h），前端负责文本格式化
"""

from datetime import datetime, timedelta

from fastapi import APIRouter, Depends

from sbkit import ok_result, get_current_user
from sbkit.ros import robot_state, DEVICE_NO
from sbkit.ros.config import SIMULATION_MODE
from app.services import daily_stats

router = APIRouter(prefix="/api/v1/statistics")

# 设备编号（使用启动时生成/缓存于 data/.device_no 的真实编号）
_DEVICE_NO = DEVICE_NO

# 趋势图天数
_TREND_DAYS = 7


def _sec_to_hours(sec) -> float:
    """秒 → 小时（容错 None/异常）"""
    try:
        return float(sec or 0.0) / 3600.0
    except (TypeError, ValueError):
        return 0.0


def _ratio(num_h: float, den_h: float) -> int:
    """占比（%，den=0 → 0，截断取整）"""
    if den_h <= 0:
        return 0
    return int(num_h / den_h * 100)


def _round2(v: float) -> float:
    """保留两位小数"""
    return round(v, 2)


def _round1(v: float) -> float:
    """保留一位小数"""
    return round(v, 1)


def _build_trends(now: datetime) -> dict:
    """近 7 天趋势序列：日期 / 开机时长(h) / 作业面积(㎡)"""
    dates: list = []
    boot_hours: list = []
    area_m2: list = []
    for i in range(_TREND_DAYS - 1, -1, -1):
        d = now - timedelta(days=i)
        rec = daily_stats.get_by_date(d.strftime("%Y-%m-%d"))
        dates.append(d.strftime("%m-%d"))
        # 今天：开机时长补上「本次运行时长」（真机不逐秒写库，见 daily_stats.boot_seconds）
        if i == 0:
            boot_sec = daily_stats.boot_seconds(rec, now)
        else:
            boot_sec = float(rec.boot_duration_sec or 0.0) if rec else 0.0
        boot_hours.append(_round1(_sec_to_hours(boot_sec)))
        area_m2.append(_round1(float(rec.area_m2 if rec else 0.0)))
    return {
        "days": _TREND_DAYS,
        "dates": dates,
        "boot_hours": boot_hours,
        "area_m2": area_m2,
    }


@router.get("/dashboard")
async def dashboard_stats(current_user: dict = Depends(get_current_user)):
    """看板页全部统计数值（结构化：device / summary / today / trends / realtime）"""
    now = datetime.now()
    today_s = now.strftime("%Y-%m-%d")
    yest_s = (now - timedelta(days=1)).strftime("%Y-%m-%d")

    today = daily_stats.get_by_date(today_s)
    yest = daily_stats.get_by_date(yest_s)

    # ── 今日原始值 ──
    # 开机时长含「本次运行时长」的实时推算（真机不逐秒写库，读取时动态补）
    today_boot_h = _sec_to_hours(daily_stats.boot_seconds(today, now))
    today_work_h = _sec_to_hours(today.work_duration_sec) if today else 0.0
    today_area = float(today.area_m2 or 0.0) if today else 0.0
    # 当日无记录时留空串：App 侧 DeviceFragment 用 isNotEmpty() 判空(不展示)，
    # 原先兜底 "07:38:14" 是 daily_stats 模拟种子的基准值，真机无记录时会显示假时刻
    first_boot = today.first_boot_time if today and today.first_boot_time else ""
    last_boot = today.last_boot_time if today and today.last_boot_time else first_boot

    # ── 昨日原始值 ──
    yest_boot_h = _sec_to_hours(yest.boot_duration_sec) if yest else 0.0
    yest_work_h = _sec_to_hours(yest.work_duration_sec) if yest else 0.0
    yest_area = float(yest.area_m2 or 0.0) if yest else 0.0

    # ── 净工效 = 今日面积 ÷ 今日作业时长 ──
    net_eff = _round1(today_area / today_work_h) if today_work_h > 0 else 0.0

    # ── 实时 VFD（与 /api/v1/vfd/status 同源） ──
    vfd = robot_state.get_vfd_snapshot()
    vfd_rpm = float(vfd.get("run_speed_rpm", 0.0))
    vfd_power = float(vfd.get("bus_voltage_v", 0.0)) * float(vfd.get("current_a", 0.0))

    return ok_result({
        # 设备信息
        "device": {
            "no": _DEVICE_NO,
            "simulation": SIMULATION_MODE,
        },
        # 4 大统计卡
        "summary": {
            "boot_time": last_boot,
            "net_efficiency_m2ph": net_eff,
            "yesterday": {
                "work_duration_h": _round2(yest_work_h),
                "work_ratio": _ratio(yest_work_h, yest_boot_h),
                "boot_duration_h": _round2(yest_boot_h),
                "boot_ratio": _ratio(yest_boot_h, 24.0),
                "area_m2": _round1(yest_area),
            },
        },
        # 今日统计
        "today": {
            "first_boot_time": first_boot,
            "last_boot_time": last_boot,
            "work_duration_h": _round2(today_work_h),
            "boot_duration_h": _round2(today_boot_h),
            "area_m2": _round1(today_area),
            "work_ratio": _ratio(today_work_h, today_boot_h),  # 作业/开机
            "boot_ratio": _ratio(today_boot_h, 24.0),          # 开机/全天
            "all_ratio": _ratio(today_work_h, 24.0),           # 作业/全天
        },
        # 趋势图（近 7 天）
        "trends": _build_trends(now),
        # 实时指标
        "realtime": {
            "vfd_run_speed_rpm": round(vfd_rpm, 0),
            "vfd_power_w": round(vfd_power, 1),
        },
    })
