"""报表统计实体类 - 看板统计按天聚合（开机/作业时长、作业面积）"""

from sbkit import Table, Column, BaseEntity


@Table("report_daily_stats")
class ReportDailyStatsEntity(BaseEntity):
    """每日报表统计实体类

    看板页（01 侧边栏模块一 看板）统计数据的数据库来源。
    生命周期：
    - 每天一行，按 stat_date 唯一（业务层保证）
    - 真实场景：开机时 record_boot()，运行/作业过程中持续累加时长与面积
    - 模拟场景：seed_demo() 生成基准 + sim_data 每秒累加
    """

    stat_date: str = Column("stat_date", "VARCHAR(16)", index=True)  # 统计日期 'YYYY-MM-DD'
    first_boot_time: str = Column("first_boot_time", "VARCHAR(16)", default='')  # 当日首次开机时刻 HH:mm:ss
    last_boot_time: str = Column("last_boot_time", "VARCHAR(16)", default='')    # 当日最近开机时刻 HH:mm:ss
    boot_duration_sec: float = Column("boot_duration_sec", "REAL", default=0.0)  # 当日开机累计秒
    work_duration_sec: float = Column("work_duration_sec", "REAL", default=0.0)  # 当日作业累计秒
    area_m2: float = Column("area_m2", "REAL", default=0.0)                     # 当日作业面积 ㎡

    def __init__(self, **kwargs):
        super().__init__()
        for key, value in kwargs.items():
            if hasattr(self, key):
                setattr(self, key, value)
