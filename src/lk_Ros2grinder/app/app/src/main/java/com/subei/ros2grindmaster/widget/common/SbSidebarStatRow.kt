package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.util.AttributeSet
import android.view.Gravity
import android.view.LayoutInflater
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.R

/**
 * 侧边栏底部「标签 + 数值」行（速度 / 角度 / 坐标X / 坐标Y / 机型）。
 *
 * 解决的问题：原先这 5 行在 `include_sidebar.xml` 里逐行复制
 * （外层 LinearLayout + 标签 TextView + 数值 TextView，各约 20 行），
 * 改字号或对齐要改 5 处。
 *
 * 用法：
 * ```
 * <com.subei.ros2grindmaster.widget.common.SbSidebarStatRow
 *     android:id="@+id/sidebar_speed"
 *     android:layout_width="match_parent"
 *     android:layout_height="wrap_content"
 *     app:ssr_label="@string/sidebar_speed" />
 * ```
 *
 * 数值通过 [setValue] 更新，未取到数据时由调用方传 "--"。
 */
class SbSidebarStatRow @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : LinearLayout(context, attrs, defStyleAttr) {

    private val labelView: TextView
    private val valueView: TextView

    init {
        orientation = HORIZONTAL
        gravity = Gravity.CENTER_VERTICAL
        LayoutInflater.from(context).inflate(R.layout.view_sidebar_stat_row, this, true)
        labelView = findViewById(R.id.stat_row_label)
        valueView = findViewById(R.id.stat_row_value)

        val ta = context.obtainStyledAttributes(attrs, R.styleable.SbSidebarStatRow)
        try {
            val label = ta.getString(R.styleable.SbSidebarStatRow_ssr_label)
            if (!label.isNullOrEmpty()) labelView.text = label
            val valueColor = ta.getColor(R.styleable.SbSidebarStatRow_ssr_value_color, 0)
            if (valueColor != 0) valueView.setTextColor(valueColor)
        } finally {
            ta.recycle()
        }
    }

    /** 更新右侧数值（如 "0.35" / "--"） */
    fun setValue(text: CharSequence?) {
        valueView.text = text
    }
}
