package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.util.AttributeSet
import android.view.LayoutInflater
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.R

/**
 * 复用型"标签 + 数值"行 —— 替代散落在各 SbBox 卡片里的
 * `LinearLayout(horizontal) > Caption TextView + Metric TextView` KV 行模式
 * （全工程约 90+ 处）。
 *
 * 用法：
 * ```
 * <com.subei.ros2grindmaster.widget.common.MetricRowView
 *     android:id="@+id/xxxRow"
 *     android:layout_width="match_parent"
 *     android:layout_height="wrap_content"
 *     app:mrv_label="@string/xxx"
 *     app:mrv_value="--" />
 * ```
 *
 * 动态值通过 [setValue] 设置；标签通常静态（XML 属性）。
 */
class MetricRowView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : LinearLayout(context, attrs, defStyleAttr) {

    private val tvLabel: TextView
    private val tvValue: TextView

    init {
        LayoutInflater.from(context).inflate(R.layout.metric_row_view, this, true)
        tvLabel = findViewById(R.id.mrv_label)
        tvValue = findViewById(R.id.mrv_value)

        val ta = context.obtainStyledAttributes(attrs, R.styleable.MetricRowView)
        try {
            ta.getString(R.styleable.MetricRowView_mrv_label)?.let { tvLabel.text = it }
            ta.getString(R.styleable.MetricRowView_mrv_value)?.let { tvValue.text = it }
            ta.getResourceId(R.styleable.MetricRowView_mrv_labelStyle, 0)
                .takeIf { it != 0 }?.let { tvLabel.setTextAppearance(it) }
            ta.getResourceId(R.styleable.MetricRowView_mrv_valueStyle, 0)
                .takeIf { it != 0 }?.let { tvValue.setTextAppearance(it) }

            // 固定标签宽度模式：标签定宽、数值占满（覆盖默认 label 占满 + value 紧凑）
            val labelFixedWidth = ta.getDimensionPixelSize(
                R.styleable.MetricRowView_mrv_labelFixedWidth, 0)
            if (labelFixedWidth > 0) {
                (tvLabel.layoutParams as LinearLayout.LayoutParams).apply {
                    width = labelFixedWidth
                    weight = 0f
                }
                (tvValue.layoutParams as LinearLayout.LayoutParams).apply {
                    width = 0
                    weight = 1f
                }
            }
        } finally {
            ta.recycle()
        }
    }

    fun setValue(text: CharSequence?) {
        tvValue.text = text
    }

    fun setValueColor(color: Int) {
        tvValue.setTextColor(color)
    }

    /** 委托给内部数值 TextView，使 `row.text = ...`（单行/多行表达式）直接可用 */
    var text: CharSequence?
        get() = tvValue.text
        set(value) = tvValue.setText(value)

    fun setLabel(text: CharSequence?) {
        tvLabel.text = text
    }
}
