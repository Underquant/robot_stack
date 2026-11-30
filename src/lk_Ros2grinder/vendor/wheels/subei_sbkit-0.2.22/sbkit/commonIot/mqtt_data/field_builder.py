"""
MQTT _fieldMeta 字段元数据构建器 — 与 Android MqttConfigFieldMeta 对齐。

提供通用的元数据构建工厂函数，供各设备类型复用。

每个 section 包含 label + groups，每个 group 包含 groupLabel + groupColumns + fields，
每个 field 包含 key / type / label / editable 等描述信息，供前端动态渲染。

使用方式：
  from sbkit.commonIot.mqtt_data.field_builder import util_section, util_group, util_field, util_sel_field, util_status_field
"""


def util_section(label: str, groups: list) -> dict:
    """构建 section 节点"""
    return {"label": label, "groups": groups}


def util_group(group_label: str, group_columns: int, fields: list,
               display_mode: str | None = None,
               title_field: str | None = None,
               template: str | None = None,
               card_layout: list[list[str | dict]] | None = None) -> dict:
    """构建 group 节点

    Args:
        display_mode: 数组字段的展示模式
            - None / "table": 表格展示（默认，多行多列表格）
            - "card": 卡片展示，每个数组项渲染为独立卡片
        title_field: 卡片模式下，指定作为卡片标题的字段 key
        template:    卡片模式下，使用的 HTML 模板名（如 "topic_card"）
        card_layout: 卡片模式下，字段排布布局。
            二维数组，每行一个列表，列表内元素可为 string 或 dict。

            string 格式：字段 key（不含 []. 前缀），如 "topic"、"type"

            dict 格式（精确控制）：
            ```python
            {
                "field": "topic",       # 字段 key（不含 []. 前缀）
                "label": "地址",        # 可选，覆盖 field 中的 label
                "flex": 2,             # 可选，弹性占比（默认 1）
                "width": "200px",      # 可选，固定宽度
                "align": "center",     # 可选，对齐方式
                "format": "bold",      # 可选，预设样式：bold/large/muted/tag
                "colSpan": 2,          # 可选，跨列数
                "tag": {"online": "#22c55e", "offline": "#9ca3af"},  # 可选，值→颜色映射
                "labelPosition": "top",# 可选，标签位置：left/top/hidden
                "labelWidth": "60px",  # 可选，标签宽度
                "style": "font-size:20px;color:#ff0",  # 可选，额外 CSS
                "nowrap": True,        # 可选，禁止换行
                "ellipsis": True,      # 可选，省略号
            }
            ```

            非字段元素（不依赖数据）：
            ```python
            {
                "text": "暂无数据",    # 纯文本，不依赖字段值
                "html": "<b>自定义</b>",  # 原始 HTML，完全自定义
            }
            ```

            完整示例：
            [["topic", {"field": "type", "width": "80px", "align": "center"}],
             ["subscribed", {"text": "分隔符"}, "responsive"]]
    """
    obj = {"groupLabel": group_label, "groupColumns": group_columns, "fields": fields}
    if display_mode is not None:
        obj["displayMode"] = display_mode
    if title_field is not None:
        obj["titleField"] = title_field
    if template is not None:
        obj["template"] = template
    if card_layout is not None:
        obj["cardLayout"] = card_layout
    return obj


def util_field(key: str, typ: str, label: str, editable: bool = False,
               unit=None, vmin=None, vmax=None, step=None, precision=None,
               width=None, max_length=None,
               align=None, sortable=None, fixed=None, ellipsis=None,
               min_width=None, max_width=None, nowrap=None, visible=None) -> dict:
    """构建普通字段

    Args:
        key:        字段路径（支持嵌套，如 "chassis.soc"）
        typ:        类型（string/number/boolean/object/selection）
        label:      显示名称
        editable:   是否可编辑
        unit:       单位
        vmin/vmax:  数值范围（number 类型）
        step:       步进（number 类型）
        precision:  精度（number 类型）
        width:      列宽（表格字段专用，如 "25%"、"200rpx"、"auto"）
        max_length: 字符串最大长度（覆盖默认 200）
        align:      对齐方式：left / center / right（表格专用）
        sortable:   是否可排序（表格专用）
        fixed:      固定列：left / right / none（表格专用）
        ellipsis:   内容超出是否显示省略号（表格专用）
        min_width:  最小列宽，如 "100rpx"（表格专用）
        max_width:  最大列宽，如 "400rpx"（表格专用）
        nowrap:     是否禁止换行（表格专用）
        visible:    是否可见（表格专用）
    """
    obj = {"key": key, "type": typ, "label": label, "editable": editable}
    if unit is not None:
        obj["unit"] = unit
    if vmin is not None:
        obj["min"] = vmin
    if vmax is not None:
        obj["max"] = vmax
    if step is not None:
        obj["step"] = step
    if precision is not None:
        obj["precision"] = precision
    if width is not None:
        obj["width"] = width
    if max_length is not None:
        obj["maxLength"] = max_length
    elif typ == "string" and max_length is None:
        obj.setdefault("maxLength", 200)
    if align is not None:
        obj["align"] = align
    if sortable is not None:
        obj["sortable"] = sortable
    if fixed is not None:
        obj["fixed"] = fixed
    if ellipsis is not None:
        obj["ellipsis"] = ellipsis
    if min_width is not None:
        obj["minWidth"] = min_width
    if max_width is not None:
        obj["maxWidth"] = max_width
    if nowrap is not None:
        obj["nowrap"] = nowrap
    if visible is not None:
        obj["visible"] = visible
    return obj


def util_sel_field(key: str, label: str, editable: bool, options: list) -> dict:
    """构建选择器字段（带内联选项）

    Args:
        options: 选项列表，每项含 {"value": ..., "label": ...}
    """
    return {"key": key, "type": "selection", "label": label,
            "editable": editable, "options": options}


def util_status_field(key: str = "robot_status", label: str = "运行状态",
                      colors: dict | None = None) -> dict:
    """构建状态字段（含颜色映射）

    Args:
        key:    字段路径
        label:  显示名称
        colors: 颜色映射字典，默认 online/offline/abnormal
    """
    default_colors = {
        "online": "#22c55e",
        "offline": "#9ca3af",
        "abnormal": "#f59e0b",
        "_default": "#6b7280",
    }
    return {
        "key": key, "type": "string", "label": label,
        "editable": False,
        "colors": colors if colors is not None else default_colors,
    }
