package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.util.AttributeSet
import android.view.View.MeasureSpec
import androidx.recyclerview.widget.RecyclerView

/**
 * 包内容高度的 RecyclerView，解决嵌套在 ScrollView 中时高度测量截断的问题。
 *
 * 原理：当 RecyclerView 位于 ScrollView 内时，父布局测量子 View 时给的
 * heightSpec 可能为 UNSPECIFIED 或 AT_MOST 但限制值过小。
 * 本类强制使用 UNSPECIFIED + 最大尺寸，让 RecyclerView 完整测量所有 item。
 */
class SbWrapContentRecyclerView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : RecyclerView(context, attrs, defStyleAttr) {

    override fun onMeasure(widthSpec: Int, heightSpec: Int) {
        val expandSpec = MeasureSpec.makeMeasureSpec(
            Int.MAX_VALUE shr 2,
            MeasureSpec.AT_MOST
        )
        super.onMeasure(widthSpec, expandSpec)
    }
}
