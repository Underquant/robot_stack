"""清扫作业记录实体类 - 每次清扫一条记录（开始/结束时间、时长、面积）"""

from sbkit import Table, Column, BaseEntity


@Table("sweep_record")
class SweepRecordEntity(BaseEntity):
    """清扫作业记录实体类

    生命周期：
    - 磨盘启动（VFD fwd）时创建记录 (status='running')
    - 磨盘运转中每秒累加 duration 和 area
    - 磨盘停止（VFD stop）时更新 end_time、status='completed'
    """

    stat_date: str = Column("stat_date", "VARCHAR(16)", index=True)      # 清扫日期 'YYYY-MM-DD'
    start_time: str = Column("start_time", "VARCHAR(16)", default='')    # 开始时刻 HH:mm:ss
    end_time: str = Column("end_time", "VARCHAR(16)", default='')        # 结束时刻 HH:mm:ss
    duration_sec: float = Column("duration_sec", "REAL", default=0.0)    # 清扫时长（秒）
    area_m2: float = Column("area_m2", "REAL", default=0.0)              # 清扫面积 ㎡
    path_variant: int = Column("path_variant", "INTEGER", default=0)     # 路径方案
    segment_total: int = Column("segment_total", "INTEGER", default=0)   # 总段数
    status: str = Column("status", "VARCHAR(16)", default='running', index=True)  # running/completed

    def __init__(self, **kwargs):
        super().__init__()
        for key, value in kwargs.items():
            if hasattr(self, key):
                setattr(self, key, value)
