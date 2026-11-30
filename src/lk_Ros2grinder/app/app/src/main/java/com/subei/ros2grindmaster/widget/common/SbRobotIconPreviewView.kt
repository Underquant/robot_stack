package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.graphics.Canvas
import android.util.AttributeSet
import android.view.View
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.manager.mapThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.RobotIconStylePref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbRobotIconStyle
import com.subei.ros2grindmaster.widget.sbMapCommon.render.RobotIconPainter

/**
 * 机器人图标小预览（用于“主题设置 → 机器人图标样式”的实时预览）。
 * 直接复用 [RobotIconPainter] 画法，与地图上实际渲染所见即所得。
 */
class SbRobotIconPreviewView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr) {

    /** 当前预览的样式 */
    var style: SbRobotIconStyle = RobotIconStylePref.current
        set(value) {
            field = value
            invalidate()
        }

    /** 主题强调色（宿主在主题应用后调用 setAccentColor 同步） */
    var accentColor: Int = resolveThemeColor(context, android.R.attr.colorAccent)
        set(value) {
            field = value
            invalidate()
        }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        if (width <= 0 || height <= 0) return
        // 几何坐标系范围约 ±28，按控件短边等比缩放
        val unit = minOf(width, height) / 56f
        canvas.save()
        canvas.translate(width / 2f, height / 2f)
        // 按地图底色推导描边墨色，保证预览与地图上的实际观感一致
        RobotIconPainter.draw(canvas, style, accentColor, mapThemeColors().bg, unit)
        canvas.restore()
    }
}
