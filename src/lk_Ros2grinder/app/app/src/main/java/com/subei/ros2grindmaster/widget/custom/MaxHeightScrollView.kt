package com.subei.ros2grindmaster.widget.custom

import android.content.Context
import android.util.AttributeSet
import android.widget.ScrollView

/**
 * 可限制最大高度的 ScrollView：内容超过「屏高 × [maxHeightFraction]」后内部滚动。
 *
 * 弹框整体高度是 WRAP_CONTENT，ScrollView 在 WRAP_CONTENT 下不会滚动、而是把内容
 * 全部展开（同 RobotPathVariantDialog 里的处理），小屏上会把底部按钮顶出屏幕。
 * 这里在测量阶段把上限作为 AT_MOST 传给父类：内容矮时仍按内容收缩，不会留白。
 */
class MaxHeightScrollView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0,
) : ScrollView(context, attrs, defStyleAttr) {

    /** 高度上限占屏幕高度的比例；<=0 表示不限制 */
    var maxHeightFraction: Float = 0.45f

    override fun onMeasure(widthMeasureSpec: Int, heightMeasureSpec: Int) {
        val fraction = maxHeightFraction
        if (fraction <= 0f) {
            super.onMeasure(widthMeasureSpec, heightMeasureSpec)
            return
        }
        val maxHeight = (resources.displayMetrics.heightPixels * fraction).toInt()
        super.onMeasure(
            widthMeasureSpec,
            MeasureSpec.makeMeasureSpec(maxHeight, MeasureSpec.AT_MOST)
        )
    }
}
