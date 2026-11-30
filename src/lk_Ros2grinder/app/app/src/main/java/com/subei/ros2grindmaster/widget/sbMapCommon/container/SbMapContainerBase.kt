package com.subei.ros2grindmaster.widget.sbMapCommon.container

import android.content.Context
import android.content.res.ColorStateList
import android.util.AttributeSet
import android.view.LayoutInflater
import android.view.View
import android.view.ViewOutlineProvider
import android.widget.FrameLayout
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.sbMapCommon.delegate.SbMapToolbarDelegate
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbViewTransform

/**
 * 地图容器基类 — 统一「底部工具栏转发 + 左上角尺寸卡片 + 圆角裁剪」样板。
 *
 * 4 个容器（GL / Canvas3D / Slam / OSM）共用的脚手架：
 * 1. [SbMapToolbarDelegate] 创建 + 7 个回调属性转发（onZoomInClick / onZoomOutClick / ...）。
 * 2. `sb_map_3d_dim_text` 尺寸卡片的视图引用、外部尺寸暂存、文案格式化与主题上色。
 * 3. [showZoomToolbar] / [isMapping] / [updateMapDim] 的通用默认实现（外部尺寸优先，否则按栅格 transform）。
 * 4. [cornerRadius] 圆角裁剪默认实现（GL / OSM 直接继承，Canvas 引擎覆写转发到内部视图）。
 * 5. [updateScaleLabel] 比例尺文案格式化（4 端一致）。
 *
 * 子类职责：
 * - init 中按各自层级 addView 地图视图与 HUD（基类不干预 z-order）；
 * - 提供 [mapTransform]（尺寸计算的栅格数据源）；
 * - 覆写 Host 查询与默认行为回调（isFollowActive / defaultZoomIn 等）；
 * - Canvas 引擎（建图中 tr 短暂无效需缓存）覆写 [updateMapDim]。
 */
abstract class SbMapContainerBase @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : FrameLayout(context, attrs, defStyleAttr), SbMapToolbarDelegate.Host {

    // ═══════════════════════════════════════════
    // 右侧纵向悬浮工具栏（子类 init 中 addView(toolbar.root, END|CENTER_VERTICAL 的 LayoutParams)）
    // ═══════════════════════════════════════════

    protected val toolbar = SbMapToolbarDelegate(context, this)

    // ═══════════════════════════════════════════
    // 左上角尺寸卡片（sb_map_3d_dim_text）
    // ═══════════════════════════════════════════

    protected val dimRoot: View = LayoutInflater.from(context)
        .inflate(R.layout.sb_map_3d_dim_text, this, false)
    protected val tvDimWH: TextView = dimRoot.findViewById(R.id.tv_dim_wh)
    protected val tvDimArea: TextView = dimRoot.findViewById(R.id.tv_dim_area)
    protected val tvDimScale: TextView = dimRoot.findViewById(R.id.tv_dim_scale)

    /** 长宽/面积前后的两条分隔线（无地图时随长宽一起隐藏） */
    private val dimDivWH: View = dimRoot.findViewById(R.id.dim_div_wh)
    private val dimDivArea: View = dimRoot.findViewById(R.id.dim_div_area)

    /** 外部显式传入的尺寸（来自 RobotManager.mapDimensions，优先于栅格计算） */
    protected var provWidthM = 0.0
    protected var provHeightM = 0.0
    protected var provAreaM2 = 0.0
    protected var hasProvidedDims = false

    // ═══════════════════════════════════════════
    // SbMapToolbarDelegate.Host 默认实现（子类按需覆写）
    // ═══════════════════════════════════════════

    override fun isFollowActive(): Boolean = false
    override fun toolbarIsTwoD(): Boolean = true
    override fun presetLabel(): String? = null
    override fun toolbarIsViewLocked(): Boolean = false

    override fun defaultZoomIn() {}
    override fun defaultZoomOut() {}
    override fun defaultToggleFollow() {}
    override fun defaultToggle2D3D() {}
    override fun defaultCyclePreset() {}
    override fun defaultToggleLock() {}

    // ═══════════════════════════════════════════
    // 工具条回调转发（ISbMapEngine.onXxxClick / Slam 同名属性直接继承复用）
    // ═══════════════════════════════════════════

    open var onZoomInClick: (() -> Unit)?
        get() = toolbar.onZoomInClick
        set(value) { toolbar.onZoomInClick = value }
    open var onZoomOutClick: (() -> Unit)?
        get() = toolbar.onZoomOutClick
        set(value) { toolbar.onZoomOutClick = value }
    open var onRecenterClick: (() -> Unit)? = null
    open var onResetViewClick: (() -> Unit)?
        get() = toolbar.onResetViewClick
        set(value) { toolbar.onResetViewClick = value }
    open var onFollowClick: (() -> Unit)?
        get() = toolbar.onFollowClick
        set(value) { toolbar.onFollowClick = value }
    open var on3DModeClick: (() -> Unit)?
        get() = toolbar.on3DModeClick
        set(value) { toolbar.on3DModeClick = value }
    open var onPresetClick: (() -> Unit)?
        get() = toolbar.onPresetClick
        set(value) { toolbar.onPresetClick = value }

    // ═══════════════════════════════════════════
    // 交互状态默认实现
    // ═══════════════════════════════════════════

    /** 是否处于建图中（影响尺寸显示逻辑；GL/OSM 直接继承，Canvas 引擎覆写） */
    open var isMapping: Boolean = false

    /** 底部工具栏可见性（显示时刷新尺寸卡片） */
    open var showZoomToolbar: Boolean
        get() = toolbar.isVisible
        set(value) {
            toolbar.isVisible = value
            if (value) updateMapDim()
        }

    // ═══════════════════════════════════════════
    // 尺寸卡片公共逻辑
    // ═══════════════════════════════════════════

    /** 栅格视图变换（尺寸计算的栅格数据源，各引擎转发到内部视图） */
    abstract val mapTransform: SbViewTransform

    /** 外部显式传入地图尺寸/面积（导航地图元数据，避免按栅格计算） */
    open fun setMapDimensions(widthM: Double, heightM: Double, areaM2: Double) {
        provWidthM = widthM; provHeightM = heightM; provAreaM2 = areaM2
        hasProvidedDims = true
        updateMapDim()
    }

    /**
     * 当前视图是否已渲染地图栅格。
     * 无地图时不显示左上角的长宽/面积（避免残留上一张地图的尺寸，或仅有地图列表
     * 元数据而画面里根本没有地图时也显示大小）。
     * 默认按栅格 transform 判断；OSM 引擎覆写为「栅格纹理是否已上传」。
     */
    protected open val hasMapGrid: Boolean
        get() {
            val tr = mapTransform
            return tr.valid && tr.mapW > 0 && tr.mapH > 0
        }

    /**
     * 刷新左上角尺寸卡片（宽 × 高 / 面积）。
     * 默认：外部尺寸优先，否则按栅格 transform 计算。
     * Canvas 引擎（建图中 tr 短暂无效需缓存）覆写此方法。
     */
    open protected fun updateMapDim() {
        // 无地图：长宽/面积不显示（比例尺跟随底图缩放，与栅格地图无关，保持显示）
        val hasMap = hasMapGrid
        setDimInfoVisible(hasMap)
        if (!hasMap) return

        if (!isMapping && hasProvidedDims && provWidthM > 0 && provHeightM > 0) {
            val area = if (provAreaM2 > 0) provAreaM2 else provWidthM * provHeightM
            setDimText(provWidthM, provHeightM, area)
            return
        }
        val tr = mapTransform
        if (!tr.valid || tr.mapW <= 0 || tr.mapH <= 0) return
        val wM = tr.mapW * tr.resolution
        val hM = tr.mapH * tr.resolution
        setDimText(wM, hM, wM * hM)
    }

    /** 长宽 / 面积（含其分隔线）显隐；无地图时收起 */
    protected fun setDimInfoVisible(visible: Boolean) {
        val v = if (visible) View.VISIBLE else View.GONE
        if (tvDimWH.visibility == v) return
        tvDimWH.visibility = v
        tvDimArea.visibility = v
        dimDivWH.visibility = v
        dimDivArea.visibility = v
    }

    /** 格式化并写入尺寸卡片（宽×高 | 面积） */
    protected fun setDimText(wM: Double, hM: Double, areaM2: Double) {
        val (wh, ar) = if (areaM2 >= 1_000_000) {
            Pair("%.2f × %.2f km".format(wM / 1000.0, hM / 1000.0),
                 "%.2f km²".format(areaM2 / 1_000_000.0))
        } else {
            Pair("%d × %d m".format(wM.toInt(), hM.toInt()),
                 "%d m²".format(areaM2.toInt()))
        }
        tvDimWH.text = wh
        tvDimArea.text = ar
        dimRoot.alpha = 1f
    }

    /** 尺寸卡片跟随主题上色（各引擎 applyInfoTheme 中调用） */
    protected fun applyDimTheme(t: SbThemeColors) {
        dimRoot.backgroundTintList = ColorStateList.valueOf(t.overlayBg)
        tvDimWH.setTextColor(t.overlayText)
        tvDimArea.setTextColor(t.accent)
        tvDimScale.setTextColor(t.overlayText)
    }

    /** 比例尺文字：bar 像素宽对应的真实距离 → "比例 xxx" 标签 */
    protected fun updateScaleLabel(dist: Float) {
        val label = when {
            dist < 1f -> "%.1fcm".format(dist * 100f)
            dist < 1000f -> "%.1fm".format(dist)
            else -> "%.2fkm".format(dist / 1000f)
        }
        if (tvDimScale.text != "比例 $label") tvDimScale.text = "比例 $label"
    }

    // ═══════════════════════════════════════════
    // 圆角裁剪默认实现（GL / OSM 直接继承；Canvas 引擎覆写转发到内部视图）
    // ═══════════════════════════════════════════

    open var cornerRadius: Float
        get() = 0f
        set(value) {
            outlineProvider = object : ViewOutlineProvider() {
                override fun getOutline(view: View, outline: android.graphics.Outline) {
                    outline.setRoundRect(0, 0, view.width, view.height, value)
                }
            }
            clipToOutline = value > 0f
        }
}
