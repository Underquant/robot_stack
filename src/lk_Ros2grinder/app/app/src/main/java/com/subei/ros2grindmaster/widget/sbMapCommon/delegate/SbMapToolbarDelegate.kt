package com.subei.ros2grindmaster.widget.sbMapCommon.delegate

import android.content.Context
import android.content.res.ColorStateList
import android.view.LayoutInflater
import android.view.View
import android.widget.ImageButton
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import com.subei.ros2grindmaster.widget.util.visibleIf

/**
 * 三引擎（GL / OSM / Canvas3D）地图工具栏统一委托。
 * 工具条为右侧纵向悬浮卡片（放大/缩小在最上方），由各 Container 以 END|CENTER_VERTICAL 挂载。
 *
 * 解决的问题：
 * 1. 三个 Container 中各有约 100 行完全相同的 `findViewById` + 按钮点击监听代码。
 * 2. 主题色缓存（`toolbarBgColor / toolbarTextColor / toolbarAccentColor`）三端重复。
 * 3. `applyToggleStates() / setFollowActive() / set3DModeActive()` 三端实现几乎一致。
 * 4. `updateToolbarForMode()`（选点模式隐藏跟随/锁定按钮）三端重复。
 *
 * 用法（各引擎 Container）：
 * ```kotlin
 * private val toolbar = SbMapToolbarDelegate(context, this)
 * init {
 *     addView(toolbar.root, barLp)
 *     // 隐藏本引擎不支持的按钮
 *     toolbar.btnLock.visibility = GONE      // GL 引擎
 *     toolbar.btnOrientation.visibility = GONE // PRO 引擎
 * }
 * ```
 *
 * 引擎特有能力（zoom / toggle2D3D / 切换预设等）通过 [Host] 接口回调回 Container。
 */
class SbMapToolbarDelegate(
    context: Context,
    private val host: Host
) {
    // ═══════════════════════════════════════════
    // 视图引用
    // ═══════════════════════════════════════════

    /** XML 根布局（[R.layout.sb_map_3d_toolbar]） */
    val root: View = LayoutInflater.from(context).inflate(R.layout.sb_map_3d_toolbar, null)

    val btnZoomIn: ImageButton = root.findViewById(R.id.btn_zoom_in)
    val btnZoomOut: ImageButton = root.findViewById(R.id.btn_zoom_out)
    val btnFollow: TextView = root.findViewById(R.id.btn_follow)
    val btnOrientation: TextView = root.findViewById(R.id.btn_orientation)
    val btnPerspective: TextView = root.findViewById(R.id.btn_perspective)
    val btnLock: ImageButton = root.findViewById(R.id.btn_lock)

    // ═══════════════════════════════════════════
    // 主题色缓存（applyToolbarTheme 写入，所有高亮方法读取）
    // ═══════════════════════════════════════════

    private var toolbarBgColor = 0
    private var toolbarTextColor = 0
    private var toolbarAccentColor = 0

    // ═══════════════════════════════════════════
    // Host 回调接口：各引擎实现自己的默认行为
    // ═══════════════════════════════════════════

    interface Host {
        /** @return 当前是否为跟随模式（决定 btnFollow 高亮色） */
        fun isFollowActive(): Boolean
        /** @return 当前是否为 3D 模式（决定 btnPerspective 文字/高亮色） */
        fun is3DActive(): Boolean = !toolbarIsTwoD()
        /** @return 当前是否为 2D 模式（避免与 ISbMapEngine.val isTwoD getter 冲突；与 is3DActive 互补） */
        fun toolbarIsTwoD(): Boolean = !is3DActive()
        /** @return 当前视角预设文字（显示在 btnOrientation 上）；返回 null 则不显示 */
        fun presetLabel(): String? = null
        /** @return 是否视角锁定（LEGACY_3D 专用；其他引擎返回 false） */
        fun toolbarIsViewLocked(): Boolean = false

        /** 点击放大按钮（外部 [onZoomInClick] 为 null 时调用） */
        fun defaultZoomIn() {}
        /** 点击缩小按钮（外部 [onZoomOutClick] 为 null 时调用） */
        fun defaultZoomOut() {}
        /** 点击跟随按钮（外部 [onFollowClick] 为 null 时调用） */
        fun defaultToggleFollow() {}
        /** 点击 2D/3D 按钮（外部 [on3DModeClick] 为 null 时调用） */
        fun defaultToggle2D3D() {}
        /** 点击方位/预设按钮（外部 [onPresetClick] 为 null 时调用） */
        fun defaultCyclePreset() {}
        /** 点击视角锁定按钮（LEGACY_3D 专用；其他引擎可不重写） */
        fun defaultToggleLock() {}
    }

    // ═══════════════════════════════════════════
    // 外部回调槽（由 ISbMapEngine 同名属性转发写入）
    // ═══════════════════════════════════════════

    var onZoomInClick: (() -> Unit)? = null
    var onZoomOutClick: (() -> Unit)? = null
    var onFollowClick: (() -> Unit)? = null
    var onResetViewClick: (() -> Unit)? = null
    var on3DModeClick: (() -> Unit)? = null
    var onPresetClick: (() -> Unit)? = null

    init {
        setupListeners()
    }

    // ═══════════════════════════════════════════
    // 按钮点击监听（三端统一）
    // ═══════════════════════════════════════════

    private fun setupListeners() {
        btnZoomIn.setOnClickListener {
            onZoomInClick?.invoke() ?: host.defaultZoomIn()
        }
        btnZoomOut.setOnClickListener {
            onZoomOutClick?.invoke() ?: host.defaultZoomOut()
        }
        btnFollow.setOnClickListener {
            onFollowClick?.invoke() ?: host.defaultToggleFollow()
            refreshToggleStates()
        }
        btnPerspective.setOnClickListener {
            on3DModeClick?.invoke() ?: host.defaultToggle2D3D()
            refreshToggleStates()
        }
        btnOrientation.setOnClickListener {
            onPresetClick?.invoke() ?: host.defaultCyclePreset()
            refreshToggleStates()
        }
        btnLock.setOnClickListener {
            host.defaultToggleLock()
            refreshToggleStates()
        }
    }

    // ═══════════════════════════════════════════
    // 主题应用（三端完全一致）
    // ═══════════════════════════════════════════

    /**
     * 把 [SbThemeColors] 着色到工具栏所有按钮，同时缓存颜色供后续高亮刷新使用。
     *
     * 各引擎 [applyAppTheme] / 显式 [themeColors] setter 均需调用此方法。
     */
    fun applyTheme(colors: SbThemeColors) {
        toolbarBgColor = colors.overlayBg
        toolbarTextColor = colors.overlayText
        toolbarAccentColor = colors.accent

        btnZoomIn.imageTintList = ColorStateList.valueOf(toolbarTextColor)
        btnZoomOut.imageTintList = ColorStateList.valueOf(toolbarTextColor)
        refreshToggleStates()
    }

    // ═══════════════════════════════════════════
    // 切换按钮状态同步（跟随 / 2D3D / 方位 / 锁定）
    // ═══════════════════════════════════════════

    /**
     * 刷新所有「toggle 类」按钮的文字和颜色。
     *
     * 引擎切换状态（followMode / isTwoD / viewLocked）后应调用一次；
     * 或者在工具栏首次显示（[showZoomToolbar] = true）时调用。
     */
    fun refreshToggleStates() {
        // 跟随 / 适应
        val following = host.isFollowActive()
        btnFollow.text = if (following) "跟随" else "适应"
        btnFollow.setTextColor(if (following) toolbarAccentColor else toolbarTextColor)

        // 2D / 3D
        val is3D = host.is3DActive()
        btnPerspective.text = if (is3D) "3D" else "2D"
        btnPerspective.setTextColor(if (is3D) toolbarAccentColor else toolbarTextColor)

        // 方位预设标签
        btnOrientation.text = host.presetLabel() ?: ""
        btnOrientation.setTextColor(toolbarTextColor)

        // 锁定（LEGACY_3D 专属；其他引擎 btnLock 一般是 GONE，上色也无副作用）
        btnLock.imageTintList = ColorStateList.valueOf(
            if (host.toolbarIsViewLocked()) toolbarAccentColor else toolbarTextColor
        )
    }

    /** 单独更新跟随按钮文字/颜色（外部 Host 主动驱动：`setFollowActive`） */
    fun setFollowActive(active: Boolean) {
        btnFollow.text = if (active) "跟随" else "适应"
        btnFollow.setTextColor(if (active) toolbarAccentColor else toolbarTextColor)
    }

    /** 单独更新 2D/3D 按钮文字/颜色（外部 Host 主动驱动：`set3DModeActive`） */
    fun set3DModeActive(active: Boolean) {
        btnPerspective.text = if (active) "3D" else "2D"
        btnPerspective.setTextColor(if (active) toolbarAccentColor else toolbarTextColor)
    }

    /** 单独更新方位预设文字（GL / LEGACY_3D 的 updatePresetLabel 方法） */
    fun updatePresetLabel(name: String) {
        btnOrientation.text = name
    }

    // ═══════════════════════════════════════════
    // 模式下的按钮显隐（三端完全一致）
    // ═══════════════════════════════════════════

    /**
     * 根据交互模式更新工具栏按钮显隐。
     *
     * - [SbMapMode.WAYPOINT_SELECT]：隐藏 btnFollow（选点不需要跟随）、btnLock（选点不需要锁定）
     * - 其他模式：正常显示
     *
     * 各引擎 [mode] setter 应调用 `toolbar.updateVisibilityForMode(mode)`。
     */
    fun updateVisibilityForMode(mode: SbMapMode) {
        val inWaypointSelect = mode == SbMapMode.WAYPOINT_SELECT
        btnFollow.visibleIf(!inWaypointSelect)
        btnLock.visibleIf(!inWaypointSelect)
    }

    /** 工具栏整体可见性（与 [showZoomToolbar] 属性绑定） */
    var isVisible: Boolean
        get() = root.visibility == View.VISIBLE
        set(value) {
            root.visibleIf(value)
            if (value) refreshToggleStates()
        }
}
