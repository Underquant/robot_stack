package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas

/**
 * sbMapCanvas 模块统一对外入口（Facade / API 汇聚点）。
 *
 * 设计约定
 * --------
 * - 本文件是模块**唯一**对外公开 API 的汇聚点。外部调用方只需与本文件中
 *   声明的类型交互，无需（也不应）直接依赖子包
 *   （[container] / [ui] / [view] / [render] / [core] / [utils] / [model]）中的实现细节。
 * - 子包内的实现类（渲染器、数学库、工具类等）均已标记为 `internal`，
 *   仅供本模块内部使用，属于"内容"。
 * - 受 Android 布局 XML 反射实例化的框架限制，[SbCompassView] 必须保持为具体
 *   `public` 类，XML 中以全限定名引用，无法完全收纳进本门面。
 *
 * 推荐用法（统一入口）
 * ------------------
 * ```
 * import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.SbMapCanvas.*
 * ```
 */

// ── 视图入口（XML 中以全限定名引用，此处重新导出以便 Kotlin 侧统一引用）──
typealias SbCompassView = com.subei.ros2grindmaster.widget.sbMapCommon.ui.SbCompassView

// ── 视图入口（Kotlin 侧 View / 工具，实现位于 view 子包，此处重新导出）──
typealias SbMapCanvas3dView = com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.view.SbMapCanvas3dView
typealias MapAreaUtils = com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils

// ── 渲染契约（被公开 View 实现的接口，属对外契约）──
typealias MapRenderSource = com.subei.ros2grindmaster.widget.sbMapCommon.render.MapRenderSource

// ── 数据模型 / 主题 / 枚举（对外契约）──
typealias SbGridMapData = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
typealias SbMapDiff = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapDiff
typealias SbViewTransform = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbViewTransform
typealias SbThemeColors = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
typealias SbMapMode = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
typealias SbMarkerType = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerType
typealias SbMapMarker = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker
typealias SbMapArea = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea

// ── 工具函数（委托到 model 包实现，避免外部直接依赖子包）──
inline fun landmarkTypeToMarkerType(code: Int): SbMarkerType =
    com.subei.ros2grindmaster.widget.sbMapCommon.model.landmarkTypeToMarkerType(code)

inline fun landmarkTypeLabel(code: Int): String =
    com.subei.ros2grindmaster.widget.sbMapCommon.model.landmarkTypeLabel(code)
