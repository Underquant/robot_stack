package com.subei.ros2grindmaster.ui.activity

import android.content.Intent
import android.os.Bundle
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.widget.common.AutoPanelVisibilityPref
import com.subei.ros2grindmaster.widget.common.SbInfoBannerView
import com.subei.ros2grindmaster.widget.common.SbMarkerIconPicker
import com.subei.ros2grindmaster.widget.common.SbMarkerIconPreviewView
import com.subei.ros2grindmaster.widget.common.SbRobotIconPicker
import com.subei.ros2grindmaster.widget.common.SbRobotIconPreviewView
import com.subei.ros2grindmaster.widget.common.SidebarVisibilityPref
import com.subei.ros2grindmaster.widget.common.SbSliderView
import com.subei.ros2grindmaster.widget.common.SbSliderStyle
import com.subei.ros2grindmaster.widget.common.SbSwitchView
import com.subei.ros2grindmaster.widget.common.SliderStylePref
import com.subei.ros2grindmaster.widget.manager.ThemeConfig
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.sbMapCommon.model.PathWidthPref
import com.subei.ros2grindmaster.widget.util.playEntryAnimation

/**
 * 通用设置（语言 / 皮肤 / 机器人外观 / 站点标点外观 / 滑动条样式）
 *
 * 语言：跳转独立的语言设置页（后端参数存取）。
 * 皮肤：2 套主题 × 深浅模式，点击即切换（fade 动画避免闪屏）。
 * 机器人外观 / 标点外观：行内实时预览 + 弹出选择框，切换后地图界面即时生效。
 * 滑动条样式：开关切换作业页滑条数值区样式（普通数值 ↔ 数字框带加减号）。
 *
 * 版本号与系统升级入口已移至「系统」页的「机器人版本」行。
 */
class MyThemeSettingsActivity : BaseActivity() {

    private val previewRobotIcon by lazy { findViewById<SbRobotIconPreviewView>(R.id.previewRobotIcon) }
    private val tvRobotIconName by lazy { findViewById<TextView>(R.id.tvRobotIconName) }
    private val previewMarkerStyle by lazy { findViewById<SbMarkerIconPreviewView>(R.id.previewMarkerStyle) }
    private val tvMarkerStyleName by lazy { findViewById<TextView>(R.id.tvMarkerStyleName) }
    private val switchSliderStepper by lazy {
        findViewById<SbSwitchView>(R.id.switchSliderStepper)
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_theme_settings)

        setupTopBar("通用设置")

        setupCurrentThemeBanner()
        setupLanguageRow()

        findViewById<View>(R.id.rowLanguage).setOnClickListener {
            startActivity(Intent(this, LanguageSettingsActivity::class.java))
        }

        buildThemeSelector()
        setupRobotIcon()
        setupMarkerStyle()
        setupPathWidth()
        setupSidebarVisibility()
        setupAutoPanelVisibility()
        setupSliderStyle()
        playEntryAnimation()
    }

    /** 主题切换时用 fade 动画避免闪屏 */
    private fun recreateWithFade() {
        recreate()
        overridePendingTransition(android.R.anim.fade_in, android.R.anim.fade_out)
    }

    /**
     * 顶部 InfoBanner：提示当前主题
     * - 标题：当前主题名（如"暖灰-深色"）
     * - 副标题：浅色/深色状态
     * - 类型：INFO（青色提示）
     */
    private fun setupCurrentThemeBanner() {
        val banner = findViewById<SbInfoBannerView>(R.id.bannerCurrentTheme)
        val current = ThemeConfig.ALL_THEMES.getOrNull(ThemeManager.currentCombinedIndex)
        banner.setType(SbInfoBannerView.Type.INFO)
        banner.setTitle("当前主题：${current?.name ?: "默认"}")
        banner.setSubtitle("点击下方任一卡片即时切换；所有界面 8 套皮肤可选")
    }

    /**
     * Language 行（SettingRow 集成演示）
     * - 标题：界面显示语言
     * - 右侧值：当前语言（占位"简体中文"）
     * - 右侧箭头：保留（点击进入 LanguageSettingsActivity）
     */
    private fun setupLanguageRow() {
        val row = findViewById<View>(R.id.rowLanguage)
        row.findViewById<TextView>(R.id.srTitle).text = "界面显示语言"
        row.findViewById<TextView>(R.id.srValue).also {
            it.text = "简体中文"
            it.visibility = View.VISIBLE
        }
    }

    /**
     * 每套主题一张卡，卡内并排「深色 / 浅色」两格，点选即切换对应配色。
     * 2 套主题 × 深/浅模式一目了然，不再使用全局深浅开关。
     */
    private fun buildThemeSelector() {
        val themeRow: LinearLayout = findViewById(R.id.themeRow)
        val currentIdx = ThemeManager.currentCombinedIndex

        for ((groupIdx, group) in ThemeConfig.THEME_GROUPS.withIndex()) {
            themeRow.addView(buildThemeCard(groupIdx, group, currentIdx))
        }
    }

    private fun buildThemeCard(
        groupIdx: Int,
        group: ThemeConfig.ThemeGroup,
        currentIdx: Int
    ): LinearLayout {
        val colors = ThemeManager.currentColors
        val groupSelected = currentIdx == ThemeConfig.getCombinedIndex(groupIdx, true) ||
                currentIdx == ThemeConfig.getCombinedIndex(groupIdx, false)
        val padXs = resources.getDimensionPixelSize(R.dimen.spacing_xs)
        val padSm = resources.getDimensionPixelSize(R.dimen.spacing_sm)

        return LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            layoutParams = LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f).apply {
                setPadding(padXs, padXs, padXs, padXs)
            }

            // 主题名（当前使用中的主题组带 ✓）
            addView(TextView(this@MyThemeSettingsActivity).apply {
                text = if (groupSelected) "${group.name} ✓" else group.name
                setTextAppearance(R.style.TextAppearance_SB_Value)
                gravity = Gravity.CENTER
                setTextColor(
                    if (groupSelected) colors.accentCyan else colors.textSecondary
                )
            })

            // 深浅两格
            addView(LinearLayout(this@MyThemeSettingsActivity).apply {
                orientation = LinearLayout.HORIZONTAL
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT
                ).apply {
                    topMargin = padSm
                }
                addView(buildModeCell(groupIdx, isDark = true))
                addView(buildModeCell(groupIdx, isDark = false))
            })
        }
    }

    /** 单个「深色/浅色」格：预览色条 + 模式标签，点击直接切换 */
    private fun buildModeCell(groupIdx: Int, isDark: Boolean): LinearLayout {
        val combinedIdx = ThemeConfig.getCombinedIndex(groupIdx, isDark)
        val selected = combinedIdx == ThemeManager.currentCombinedIndex
        val colors = ThemeManager.currentColors
        val previewColors = ThemeManager.getPreviewColorsForGroup(groupIdx, isDark)
        val padXs = resources.getDimensionPixelSize(R.dimen.spacing_xs)
        val padSm = resources.getDimensionPixelSize(R.dimen.spacing_sm)

        return LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            gravity = Gravity.CENTER_HORIZONTAL
            layoutParams = LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f).apply {
                if (!isDark) marginStart = padXs
            }
            setOnClickListener {
                if (combinedIdx != ThemeManager.currentCombinedIndex) {
                    ThemeManager.setThemeDirect(this@MyThemeSettingsActivity, combinedIdx)
                    recreateWithFade()
                }
            }

            // 预览色条（选中态用强调色描边）
            addView(LinearLayout(this@MyThemeSettingsActivity).apply {
                orientation = LinearLayout.HORIZONTAL
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    resources.getDimensionPixelSize(R.dimen.touch_target_min),
                )
                gravity = Gravity.CENTER
                setBackgroundColor(
                    if (selected) colors.accentCyan else colors.cardBorder
                )
                val borderPx = if (selected)
                    resources.getDimensionPixelSize(R.dimen.border_bold)
                else
                    resources.getDimensionPixelSize(R.dimen.border_normal)
                setPadding(borderPx, borderPx, borderPx, borderPx)

                for (pc in previewColors) {
                    addView(View(this@MyThemeSettingsActivity).apply {
                        setBackgroundColor(pc)
                        layoutParams = LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.MATCH_PARENT, 1f)
                    })
                }
            })

            // 模式标签 + 选中标记
            addView(LinearLayout(this@MyThemeSettingsActivity).apply {
                orientation = LinearLayout.HORIZONTAL
                gravity = Gravity.CENTER
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT
                ).apply {
                    topMargin = padSm
                }
                addView(TextView(this@MyThemeSettingsActivity).apply {
                    text = if (isDark) "深色" else "浅色"
                    setTextAppearance(R.style.TextAppearance_SB_Caption)
                    gravity = Gravity.CENTER
                    setTextColor(
                        if (selected) colors.accentCyan else colors.textSecondary
                    )
                })
                if (selected) {
                    addView(TextView(this@MyThemeSettingsActivity).apply {
                        text = " ✓"
                        setTextAppearance(R.style.TextAppearance_SB_Caption)
                        setTextColor(colors.accentCyan)
                    })
                }
            })
        }
    }

    /** 机器人图标样式：点击设置行弹出带实时预览的网格选择框 */
    private fun setupRobotIcon() {
        findViewById<View>(R.id.rowRobotIcon).setOnClickListener {
            SbRobotIconPicker.show(this) { updateRobotIconRow() }
        }
        updateRobotIconRow()
    }

    private fun updateRobotIconRow() {
        SbRobotIconPicker.bindRow(previewRobotIcon, tvRobotIconName)
    }

    /** 站点标点样式：点击设置行弹出带实时预览的网格选择框 */
    private fun setupMarkerStyle() {
        findViewById<View>(R.id.rowMarkerIcon).setOnClickListener {
            SbMarkerIconPicker.show(this) { updateMarkerStyleRow() }
        }
        updateMarkerStyleRow()
    }

    private fun updateMarkerStyleRow() {
        SbMarkerIconPicker.bindRow(previewMarkerStyle, tvMarkerStyleName)
    }

    private fun setupPathWidth() {
        findViewById<SbSliderView>(R.id.sliderPathWidth).apply {
            setStep(1f)
            value = PathWidthPref.widthPx.toFloat()
            onValueChanged = { PathWidthPref.setWidthPx(it) }
        }
    }

    /**
     * 左侧边栏显示开关。
     *
     * 侧栏属于 MainActivity 的根布局；本页保存偏好后，返回主界面时 onResume 统一应用。
     * 即使侧栏被隐藏，主界面顶栏仍保留菜单按钮，不会把用户锁在无导航状态里。
     */
    private fun setupSidebarVisibility() {
        findViewById<SbSwitchView>(R.id.switchLeftSidebar).apply {
            isChecked = SidebarVisibilityPref.isVisible(this@MyThemeSettingsActivity)
            setOnCheckedChangeListener { checked ->
                SidebarVisibilityPref.setVisible(this@MyThemeSettingsActivity, checked)
            }
        }
    }

    /** 自动页左侧任务/参数面板；返回自动页时由 Fragment 的 onResume 统一应用。 */
    private fun setupAutoPanelVisibility() {
        findViewById<SbSwitchView>(R.id.switchAutoLeftPanel).apply {
            isChecked = AutoPanelVisibilityPref.isVisible(this@MyThemeSettingsActivity)
            setOnCheckedChangeListener { checked ->
                AutoPanelVisibilityPref.setVisible(this@MyThemeSettingsActivity, checked)
            }
        }
    }

    /**
     * 滑动条样式：普通数值 ↔ 数字框带加减号。
     *
     * 只改内存值与本地配置；作业页的滑条在窗口重新可见时自行切换，无需重启页面。
     */
    private fun setupSliderStyle() {
        switchSliderStepper.apply {
            isChecked = SliderStylePref.current == SbSliderStyle.STEPPER
            setOnCheckedChangeListener { checked ->
                SliderStylePref.set(if (checked) SbSliderStyle.STEPPER else SbSliderStyle.PLAIN)
            }
        }
    }
}
