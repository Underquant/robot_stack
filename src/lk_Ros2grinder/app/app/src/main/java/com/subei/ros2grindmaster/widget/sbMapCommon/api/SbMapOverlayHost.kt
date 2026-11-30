package com.subei.ros2grindmaster.widget.sbMapCommon.api

import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea

/**
 * 标注点/区域注入宿主（公用接口）。
 *
 * 继承 [SbMapMarkerHost]（标记点操作），扩展区域操作。
 * 引擎容器（SbMapOsmContainer）实现该接口，
 * 使标注点/区域渲染工具可服务于容器而无需感知具体类型。
 */
interface SbMapOverlayHost : SbMapMarkerHost {
    fun clearAreas()
    fun addArea(area: SbMapArea)
}
