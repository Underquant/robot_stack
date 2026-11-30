package com.subei.ros2grindmaster.widget.sbMapCommon.model

import android.content.Context
import com.subei.ros2grindmaster.widget.sbMapCommon.api.ISbMapEngine
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.container.SbMapOsmContainer

/**
 * 地图引擎类型 —— 已收敛为唯一实现。
 *
 * 历史上存在三套引擎：GL（单层 OpenGL）/ PRO（OSM 瓦片底图 + 透明 GL 覆盖层）/
 * LEGACY_3D（Canvas 软件渲染 3D）。全部界面现统一使用 PRO，GL 与 LEGACY_3D
 * 已删除，`app:engineType` 属性随之移除。
 *
 * 建图页不经此处：`SbMapCanvasSlamContainer` 直接包装 `SbMapCanvas3dView`。
 */
object SbMapEngineType {

    /** 创建引擎实例（OSM 双层：天际图瓦片 + 透明 GL 覆盖层） */
    fun create(context: Context): ISbMapEngine = SbMapOsmContainer(context)
}
