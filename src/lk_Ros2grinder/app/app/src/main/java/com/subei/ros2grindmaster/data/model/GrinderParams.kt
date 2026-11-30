package com.subei.ros2grindmaster.data.model

import com.google.gson.annotations.SerializedName

// ═══════════════════════════════════════════════════════════
//  参数设置（需求 6.1）— 对接 /api/v1/config/params 系列接口
//  结构: 分区(Part) → 分组(Group) → 字段(Field)
//  字段类型: number / boolean / selection / string
// ═══════════════════════════════════════════════════════════

/** GET /api/v1/config/params 全量响应 */
data class ParamsAllResponse(
    val status: String = "",
    val message: String = "",
    val data: ParamsAllData? = null
)

data class ParamsAllData(
    val simulation: Boolean = false,
    /** partKey → 分区元信息（顺序即后端定义顺序） */
    val sections: Map<String, ParamSection> = emptyMap(),
    /** groupKey → {fieldKey: value} */
    val values: Map<String, Map<String, Any>> = emptyMap(),
    /** groupKey → {fieldKey: default} */
    val defaults: Map<String, Map<String, Any>> = emptyMap()
)

/** GET /api/v1/config/params/{group_key} 单组响应 */
data class ParamsGroupResponse(
    val status: String = "",
    val message: String = "",
    val data: ParamsGroupData? = null
)

data class ParamsGroupData(
    val simulation: Boolean = false,
    val group: ParamGroup? = null,
    val values: Map<String, Any> = emptyMap(),
    val defaults: Map<String, Any> = emptyMap()
)

/** PUT/POST 保存/恢复默认 响应 */
data class ParamsSaveResponse(
    val status: String = "",
    val message: String = "",
    val data: ParamsSaveData? = null
)

data class ParamsSaveData(
    @SerializedName("group_key") val groupKey: String? = null,
    val values: Map<String, Any> = emptyMap(),
    val simulation: Boolean = false
)

// ── 元信息结构 ──

data class ParamSection(
    val label: String = "",
    val groups: List<ParamGroup> = emptyList()
)

data class ParamGroup(
    @SerializedName("groupLabel") val groupLabel: String = "",
    // 后端 app/services/grinder_params.py 的 _group() 字段名即 "columns"（1=单列 / 2=双列）
    @SerializedName("columns") val groupColumns: Int = 1,
    val fields: List<ParamField> = emptyList()
)

data class ParamField(
    val key: String = "",
    /** number / boolean / selection / string */
    val type: String = "",
    val label: String = "",
    val editable: Boolean = true,
    val unit: String = "",
    val min: Double? = null,
    val max: Double? = null,
    val step: Double? = null,
    val precision: Int? = null,
    @SerializedName("maxLength") val maxLength: Int? = null,
    val options: List<ParamOption> = emptyList(),
    /** 副标题补充说明（如「实际值由作业页下发」），后端可选下发 */
    val note: String = "",
    /** 安全/标定/建图定位关键参数；后端未升级时 App 仍按固定清单兜底识别 */
    val important: Boolean = false
) {
    /** 值类型为 number 时是否整型（precision==0） */
    val isIntegerNumber: Boolean get() = type == "number" && (precision ?: 2) == 0
}

data class ParamOption(
    val value: Any = "",
    val label: String = ""
)
