package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.content.res.TypedArray
import android.util.AttributeSet
import android.util.TypedValue
import android.view.LayoutInflater
import android.view.View
import android.view.animation.AnimationUtils
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.R

/**
 * 复用型「竖排数据格」—— 标签在上、数值在下（可带左侧强调竖条 / 单位 / 副值）。
 *
 * 解决的问题：遥控页（[R.layout.control_col_left] 等）里每个数据格都要复制
 * `SbBox(L2) > LinearLayout(horizontal) > [View 3dp 竖条, LinearLayout(vertical, center)]
 *   > [Caption 标签, Metric 数值]` 这 5 层结构，单文件 14 处、729 行，
 * 且 3dp 竖条与「0.0 A」一类占位值全是硬编码。现在调用点只剩一行：
 *
 * ```
 * <com.subei.ros2grindmaster.widget.common.SbMetricCell
 *     android:id="@+id/cellDiscRpm"
 *     android:layout_width="0dp"
 *     android:layout_height="match_parent"
 *     android:layout_weight="1"
 *     app:boxLevel="L2"
 *     app:smc_label="@string/control_3" />
 * ```
 *
 * 与 [MetricRowView]（横排「标签 | 数值」KV 行）互补：
 * KV 行用于列表式纵向铺排，数据格用于网格式 2×N 铺排。
 *
 * 数值变化脉冲：默认开启（[smc_pulseOnChange]），首次赋值不播放、值未变化不播放。
 * 缓存放在组件内部（原为 Fragment 侧 HashMap + identityHashCode），避免调用方重复实现。
 */
class SbMetricCell @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : SbBox(context, attrs, defStyleAttr) {

    private val tvLabel: TextView
    private val tvValue: TextView
    private val tvUnit: TextView
    private val tvValue2: TextView
    private val tvUnit2: TextView

    /** 数值变化是否播放脉冲动画（首次赋值不播放，见 [setValue]） */
    private var pulseOnChange = true

    /** 上次已显示的主/副数值，用于跳过无变化的 setText 与动画 */
    private var lastValue: String? = null
    private var lastValue2: String? = null

    /** 主数值 TextView（需要改颜色 / 加 Spannable 时直接取） */
    val valueView: TextView get() = tvValue

    /** 副数值 TextView */
    val value2View: TextView get() = tvValue2

    init {
        LayoutInflater.from(context).inflate(R.layout.view_metric_cell, this, true)
        val accentBar: View = findViewById(R.id.mc_accent_bar)
        tvLabel = findViewById(R.id.mc_label)
        tvValue = findViewById(R.id.mc_value)
        tvUnit = findViewById(R.id.mc_unit)
        tvValue2 = findViewById(R.id.mc_value2)
        tvUnit2 = findViewById(R.id.mc_unit2)

        val ta = context.obtainStyledAttributes(attrs, R.styleable.SbMetricCell)
        try {
            ta.getString(R.styleable.SbMetricCell_smc_label)?.let { tvLabel.text = it }
            ta.getString(R.styleable.SbMetricCell_smc_value)?.let { tvValue.text = it }
            ta.getString(R.styleable.SbMetricCell_smc_unit)?.let {
                tvUnit.text = it
                tvUnit.visibility = View.VISIBLE
            }
            ta.getString(R.styleable.SbMetricCell_smc_value2)?.let {
                tvValue2.text = it
                tvValue2.visibility = View.VISIBLE
            }
            ta.getString(R.styleable.SbMetricCell_smc_unit2)?.let {
                tvUnit2.text = it
                tvUnit2.visibility = View.VISIBLE
            }

            // 左侧强调竖条：默认显示，凹陷格（如底盘卡）传 false
            accentBar.visibility =
                if (ta.getBoolean(R.styleable.SbMetricCell_smc_accentBar, true)) View.VISIBLE else View.GONE

            // 格子高度：XML 写 wrap_content（如自动页作业监控卡）时内部跟随内容高度，
            // 写 match_parent / 固定 dp（如遥控页等高数据格）时内部撑满，内容垂直居中
            if (isWrapContentHeight(attrs)) {
                (findViewById<View>(R.id.mc_root).layoutParams as FrameLayout.LayoutParams).height =
                    LinearLayout.LayoutParams.WRAP_CONTENT
            }

            // 数值样式（默认 Metric.M / Metric.S，双值格常用 S 让两个值并排放得下）
            ta.getResourceId(R.styleable.SbMetricCell_smc_valueStyle, 0)
                .takeIf { it != 0 }?.let { tvValue.setTextAppearance(it) }
            ta.getResourceId(R.styleable.SbMetricCell_smc_value2Style, 0)
                .takeIf { it != 0 }?.let { tvValue2.setTextAppearance(it) }

            // 副值与主值（含单位）的间距，默认 spacing_xxl
            val gap = ta.getDimensionPixelSize(
                R.styleable.SbMetricCell_smc_value2Gap,
                resources.getDimensionPixelSize(R.dimen.spacing_xxl)
            )
            (tvValue2.layoutParams as LinearLayout.LayoutParams).marginStart = gap

            // 颜色支持 ?attr/主题属性（TypedArray.getColor 不解析 TYPE_ATTRIBUTE，故手动 resolve）
            resolveColorAttr(ta, R.styleable.SbMetricCell_smc_valueColor)?.let {
                tvValue.setTextColor(it)
                tvValue2.setTextColor(it)
            }
            resolveColorAttr(ta, R.styleable.SbMetricCell_smc_labelColor)?.let {
                tvLabel.setTextColor(it)
            }

            pulseOnChange = ta.getBoolean(R.styleable.SbMetricCell_smc_pulseOnChange, true)

            // 单值格（无单位、无副值）把数值撑满内容宽度：
            // TextView 宽度非 WRAP_CONTENT 时，setText 只 invalidate 不 requestLayout，
            // 实时数据每拍刷新就不会把 measure 从数值一路传播到整张卡片。
            // 带单位 / 副值的格子仍需 wrap_content 让「数值 + 单位」整体居中。
            if (tvUnit.visibility != View.VISIBLE && tvValue2.visibility != View.VISIBLE) {
                (tvValue.layoutParams as LinearLayout.LayoutParams).width =
                    LinearLayout.LayoutParams.MATCH_PARENT
            }
        } finally {
            ta.recycle()
        }
    }

    /**
     * 设置主数值。与上次显示值相同则直接返回（省一次 setText → 省一次 requestLayout）；
     * 值发生变化（且非首次赋值）时播放 value_pulse 脉冲动画。
     */
    fun setValue(text: CharSequence?) {
        applyValue(tvValue, text, isSecondary = false)
    }

    /** 设置副数值（XML 未声明 smc_value2 时自动显示该槽） */
    fun setValue2(text: CharSequence?) {
        if (tvValue2.visibility != View.VISIBLE) tvValue2.visibility = View.VISIBLE
        applyValue(tvValue2, text, isSecondary = true)
    }

    private fun applyValue(view: TextView, text: CharSequence?, isSecondary: Boolean) {
        val newText = text?.toString() ?: ""
        val last = if (isSecondary) lastValue2 else lastValue

        // 无变化：TextView.setText 同文本虽不会重排，但仍有字符串比较与失效检查开销，直接跳过
        if (view.text?.toString() == newText) return

        view.text = newText
        if (pulseOnChange && last != null && last != newText) {
            view.startAnimation(AnimationUtils.loadAnimation(context, R.anim.value_pulse))
        }
        if (isSecondary) lastValue2 = newText else lastValue = newText
    }

    /** 动态改标签（标签通常静态写在 XML 的 app:smc_label） */
    fun setLabel(text: CharSequence?) {
        tvLabel.text = text
    }

    /** XML 里 android:layout_height 是否写了 wrap_content */
    private fun isWrapContentHeight(attrs: AttributeSet?): Boolean =
        attrs?.getAttributeValue(ANDROID_NS, "layout_height") == "wrap_content"

    /**
     * 取颜色属性：支持 `?attr/xxx` 主题引用与 `#RRGGBB` 字面量，未配置返回 null。
     * TypedArray.getColor 遇到 TYPE_ATTRIBUTE 不解析，故手动 resolve。
     */
    private fun resolveColorAttr(ta: TypedArray, index: Int): Int? {
        val tv = TypedValue()
        if (!ta.getValue(index, tv)) return null
        if (tv.type == TypedValue.TYPE_ATTRIBUTE) {
            val out = TypedValue()
            return if (context.theme.resolveAttribute(tv.data, out, true)) out.data else null
        }
        if (tv.type >= TypedValue.TYPE_FIRST_COLOR_INT && tv.type <= TypedValue.TYPE_LAST_COLOR_INT) {
            return tv.data
        }
        return null
    }

    private companion object {
        const val ANDROID_NS = "http://schemas.android.com/apk/res/android"
    }
}
