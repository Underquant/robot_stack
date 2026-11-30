"""Status metadata for job control and attached equipment."""

from ..commonIot import (
    util_field as field,
    util_group as group,
    util_sel_field as sel_field,
)
from .field_meta_options import JOB_STATE_OPTIONS


def operation_groups() -> list:
    return [
        group("作业状态", 2, [
            sel_field("job_state", "作业状态", False, JOB_STATE_OPTIONS),
            field("path_variant", "number", "路径方案", False, step=1, precision=0),
            field("segment_progress", "string", "段进度", False, max_length=50),
            field("ndt_confidence.raw_score", "number", "NDT 原始分", False, precision=3),
            field(
                "ndt_confidence.confidence_percent",
                "number",
                "NDT 置信度",
                False,
                "%",
                0,
                100,
                precision=0,
            ),
            field("ndt_confidence.start_navigation_allowed", "boolean", "允许开始导航", False),
            field("loc_confidence.raw_score", "number", "定位置信度原始分", False, precision=3),
            field(
                "loc_confidence.confidence_percent",
                "number",
                "定位置信度百分比",
                False,
                "%",
                0,
                100,
                precision=0,
            ),
            field("loc_confidence.start_navigation_allowed", "boolean", "允许开始导航", False),
        ]),
        group("业务模块参数", 2, module_parameter_fields()),
        group("业务模块路径几何", 1, [
            field("module.full_path_pts", "object", "完整路径点 [[x,y],...]", False),
            field("module.segment_labels", "object", "段标签 [[idx,x,y],...]", False),
            field("module.region_polygon", "object", "区域多边形 [[x,y],...]", False),
            field("module.geometry_page", "number", "几何分页序号", False, step=1, precision=0),
            field("module.geometry_pages", "number", "几何总页数", False, step=1, precision=0),
        ]),
        group("变频器", 2, [
            sel_field("vfd.cmd", "控制指令", False, [
                {"value": "stop", "label": "停止"},
                {"value": "fwd", "label": "正转"},
            ]),
            sel_field("vfd.status", "运行状态", False, [
                {"value": "STOP", "label": "停止"},
                {"value": "RUN", "label": "运行"},
                {"value": "FAULT", "label": "故障"},
            ]),
            field("vfd.target_speed_rpm", "number", "目标转速", False, "RPM", precision=0),
            field("vfd.target_freq_hz", "number", "目标频率", False, "Hz", precision=1),
            field("vfd.run_speed_rpm", "number", "实际转速", False, "RPM", precision=0),
            field("vfd.disc_rpm", "number", "磨盘转速", False, "RPM", precision=0),
            field("vfd.left_speed_rpm", "number", "左电机转速", False, "RPM", precision=0),
            field("vfd.right_speed_rpm", "number", "右电机转速", False, "RPM", precision=0),
            field("vfd.bus_voltage_v", "number", "母线电压", False, "V", precision=1),
            field("vfd.current_a", "number", "母线电流", False, "A", precision=2),
            field("vfd.left_voltage_v", "number", "左电机电压", False, "V", precision=1),
            field("vfd.left_current_a", "number", "左电机电流", False, "A", precision=2),
            field("vfd.right_voltage_v", "number", "右电机电压", False, "V", precision=1),
            field("vfd.right_current_a", "number", "右电机电流", False, "A", precision=2),
            field("vfd.left_fault", "number", "左电机故障码", False, step=1, precision=0),
            field("vfd.right_fault", "number", "右电机故障码", False, step=1, precision=0),
            field("vfd.vfd_speed_min", "number", "转速下限", False, "RPM", precision=0),
            field("vfd.vfd_speed_max", "number", "转速上限", False, "RPM", precision=0),
            field("vfd.vfd_speed_default", "number", "默认转速", False, "RPM", precision=0),
        ]),
        group("辅助设备", 2, [
            field("aux.grind_lift", "boolean", "磨盘升降", False),
            field("aux.water", "boolean", "洒水", False),
            field("aux.fan", "boolean", "吸尘风扇", False),
            field("aux.light", "boolean", "灯光", False),
        ]),
        group(
            "数字输出 DO",
            1,
            [
                field("io.do[].name", "string", "编号", False, max_length=20),
                field("io.do[].label", "string", "名称", False, max_length=50),
                field("io.do[].value", "boolean", "状态", False),
            ],
            display_mode="card",
            title_field="label",
            card_layout=[[
                {"field": "name", "width": "80px", "format": "bold"},
                {"field": "label", "flex": 2},
                {"field": "value", "width": "80px", "align": "center"},
            ]],
        ),
        group(
            "数字输入 DI",
            1,
            [
                field("io.di[].name", "string", "编号", False, max_length=20),
                field("io.di[].label", "string", "名称", False, max_length=50),
                field("io.di[].value", "boolean", "状态", False),
            ],
            display_mode="card",
            title_field="label",
            card_layout=[[
                {"field": "name", "width": "80px", "format": "bold"},
                {"field": "label", "flex": 2},
                {"field": "value", "width": "80px", "align": "center"},
            ]],
        ),
        group("区域统计", 2, [
            field("region_stats.segment_count", "number", "已完成段数", False, step=1, precision=0),
            field("region_stats.total_segments", "number", "总段数", False, step=1, precision=0),
            field("region_stats.total_area_m2", "number", "总面积", False, "m²", precision=2),
            field("region_stats.area_m2", "number", "选区面积", False, "m²", precision=2),
            field(
                "region_stats.estimated_duration_min",
                "number",
                "预计时长",
                False,
                "min",
                precision=1,
            ),
            field("region_stats.overlap_ratio", "number", "重叠率", False, precision=3),
        ]),
    ]


def module_parameter_fields() -> list:
    return [
        field("module.path_variant", "number", "路径方案", False, step=1, precision=0),
        field("module.edge_sweep", "boolean", "贴边补扫", False),
        field("module.working_width", "number", "作业宽度", False, "m", precision=2),
        field("module.robot_width", "number", "机器人宽度", False, "m", precision=2),
        sel_field("module.obstacle_mode", "停障开关", False, [
            {"value": "stop", "label": "停障开"},
            {"value": "off", "label": "停障关"},
        ]),
        sel_field("module.servo_mode", "伺服模式", False, [
            {"value": "manual", "label": "手动"},
            {"value": "auto", "label": "自动"},
        ]),
        field("module.segment_progress", "string", "段进度", False, max_length=50),
        field("module.segment_done", "number", "已完成段数", False, step=1, precision=0),
        field("module.segment_total", "number", "总段数", False, step=1, precision=0),
        field("module.segment_percent", "number", "段完成百分比", False, "%", 0, 100, precision=1),
        sel_field("module.job_state", "作业状态", False, JOB_STATE_OPTIONS),
        field("module.ndt_confidence_raw", "number", "NDT 原始分", False, precision=3),
        field("module.ndt_confidence_percent", "number", "NDT 置信度", False, "%", 0, 100, precision=0),
        field("module.loc_confidence_raw", "number", "定位置信度原始分", False, precision=3),
        field(
            "module.loc_confidence_percent",
            "number",
            "定位置信度百分比",
            False,
            "%",
            0,
            100,
            precision=0,
        ),
        field("module.start_navigation_allowed", "boolean", "允许开始导航", False),
        field("module.full_path_variant", "number", "已生成方案", False, step=1, precision=0),
        field("module.vfd_status", "string", "变频器状态", False, max_length=30),
        field("module.head_lift_state", "number", "磨盘升降", False, step=1, precision=0),
        field("module.head_runtime_min", "number", "磨盘累计用时", False, "min", precision=1),
        field("module.head_wear_pct", "number", "磨盘磨损", False, "%", 0, 100, precision=1),
        field("module.pressure_level", "number", "压力档位", False, step=1, precision=0),
        field("module.current_pressure", "number", "当前压力", False, precision=1),
    ]


__all__ = ["module_parameter_fields", "operation_groups"]
