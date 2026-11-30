package com.subei.ros2grindmaster.widget.sbMapCommon.render

import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RectF
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbRobotIconStyle
import com.subei.ros2grindmaster.widget.util.INK_ON_LIGHT
import com.subei.ros2grindmaster.widget.util.isDarkColor
import com.subei.ros2grindmaster.widget.util.withAlpha

/**
 * 机器人图标 Canvas 画法（单位像素，前向指向 -y 屏幕上方）
 *
 * 供两处共用，保证“所见即所得”：
 * 1. legacy 2D 引擎机器人绘制（drawRobot）；
 * 2. “主题设置 → 机器人图标样式”选择器的实时预览（SbRobotIconPreviewView）。
 * 绘制内容与 GL/PRO 引擎 RobotRenderer 的 6 套样式一致：
 * 半透明光晕 + 墨色层充当描边 + 主题色主体。
 */
object RobotIconPainter {

    private val fill = Paint(Paint.ANTI_ALIAS_FLAG)
    private val path = Path()

    /**
     * 机器人“墨色”：描边 / 前向指示灯 / 车轮等非主体配色。
     *
     * 本 App 地图为两色制 —— 未探索区 = 可行走区 = 地图底色（浅色主题白底、深色主题近黑底），
     * 障碍另色。因此墨色必须随底色深浅反相：深底用白色、浅底用深色，否则描边会糊进底色里。
     */
    fun inkOn(mapBg: Int): Int = if (mapBg.isDarkColor()) Color.WHITE else INK_ON_LIGHT

    /**
     * 在当前画布坐标原点绘制一套机器人图标。
     * 调用方负责 translate/rotate（旋转后 -y 为机器人前向）。
     *
     * 圆润轮廓家族设计：墨色层充当细描边 + 主题色机身 + 机身前缘墨色指示灯，
     * 无外伸尖角，简洁现代。
     *
     * @param mapBg 地图底色，用于推导描边/指示灯/车轮的反相墨色
     * @param unit  1 个几何单位对应的像素数；1.0 表示与 legacy 相同像素尺寸
     * @param glowAlpha 光晕透明度（0-255）。默认静态 56；建图页传入呼吸值，
     *                  与 GL/PRO 引擎的静态光晕保持同一几何、仅动效不同
     */
    fun draw(
        canvas: Canvas,
        style: SbRobotIconStyle,
        accent: Int,
        mapBg: Int,
        unit: Float = 1f,
        glowAlpha: Int = 56,
    ) {
        val ink = inkOn(mapBg)
        canvas.scale(unit, unit)

        // 半透明光晕（柔和大光圈，稍大于机身）
        fill.style = Paint.Style.FILL
        fill.color = Color.argb(
            glowAlpha.coerceIn(0, 255),
            Color.red(accent), Color.green(accent), Color.blue(accent)
        )
        canvas.drawCircle(0f, 0f, 21f, fill)

        when (style) {
            SbRobotIconStyle.TRIANGLE -> drawTeardrop(canvas, accent, ink)
            SbRobotIconStyle.DOT -> drawDot(canvas, accent, ink)
            SbRobotIconStyle.ARROW -> drawArrow(canvas, accent, ink)
            SbRobotIconStyle.AGV -> drawAgv(canvas, accent, ink)
            SbRobotIconStyle.FOUR_WHEEL -> drawFourWheel(canvas, accent, ink)
            SbRobotIconStyle.DISK_CLEANER -> drawDiskCleaner(canvas, accent, ink)
        }
    }

    /** 水滴机身：后圆头 + 前尖（前向 -y），保留“三角”的方向感但轮廓全圆润 */
    private fun drawTeardrop(canvas: Canvas, accent: Int, ink: Int) {
        // 墨色描边层：圆头(0,+2) + 前锥
        fill.color = ink
        drawCircle(canvas, 0f, 2f, 11.5f)
        path.reset()
        path.moveTo(0f, -17f)
        path.lineTo(-8.5f, -1f)
        path.lineTo(8.5f, -1f)
        path.close()
        canvas.drawPath(path, fill)
        // 主题色主体（内缩约 2px 形成描边）
        fill.color = accent
        drawCircle(canvas, 0f, 2f, 9.4f)
        path.reset()
        path.moveTo(0f, -14.2f)
        path.lineTo(-7f, -1.2f)
        path.lineTo(7f, -1.2f)
        path.close()
        canvas.drawPath(path, fill)
    }

    /** 圆点定位：圆机身 + 描边环 + 前向指示灯 */
    private fun drawDot(canvas: Canvas, accent: Int, ink: Int) {
        fill.color = ink
        canvas.drawCircle(0f, 0f, 15f, fill)
        fill.color = accent
        canvas.drawCircle(0f, 0f, 11.5f, fill)
        // 前向指示灯（机身前缘，指示航向）
        fill.color = ink
        canvas.drawCircle(0f, -13f, 3f, fill)
    }

    /** 圆头方向箭头：球头在前 + 圆尾在后 */
    private fun drawArrow(canvas: Canvas, accent: Int, ink: Int) {
        fill.color = ink
        canvas.drawCircle(0f, -10.5f, 8.5f, fill)
        canvas.drawRect(-5.5f, -8.5f, 5.5f, 8.5f, fill)
        canvas.drawCircle(0f, 10f, 5.5f, fill)
        fill.color = accent
        canvas.drawCircle(0f, -9.2f, 6.4f, fill)
        canvas.drawRect(-4f, -7.6f, 4f, 7.6f, fill)
        canvas.drawCircle(0f, 9.3f, 4f, fill)
    }

    /** 简洁机身：圆头胶囊 + 前向指示灯 */
    private fun drawAgv(canvas: Canvas, accent: Int, ink: Int) {
        fill.color = ink
        drawVertCapsule(canvas, halfLen = 9f, halfW = 7f)
        fill.color = accent
        drawVertCapsule(canvas, halfLen = 7.2f, halfW = 5.2f)
        // 前向指示灯（机身前部内）
        fill.color = ink
        canvas.drawCircle(0f, -10.8f, 2.6f, fill)
    }

    /** 纵向胶囊（前向 -y）：两端圆在 y=±halfLen、半径 halfW */
    private fun drawVertCapsule(canvas: Canvas, halfLen: Float, halfW: Float) {
        canvas.drawCircle(0f, -halfLen, halfW, fill)
        canvas.drawCircle(0f, halfLen, halfW, fill)
        canvas.drawRect(-halfW, -halfLen, halfW, halfLen, fill)
    }

    /** 方正物流 AGV：圆角矩形车身 + 四个车轮 + 前向指示灯条（俯视） */
    private fun drawFourWheel(canvas: Canvas, accent: Int, ink: Int) {
        // 墨色描边层：圆角矩形（前向 -y，长边沿 y 轴）
        fill.color = ink
        val outerBody = RectF(-8.5f, -10f, 8.5f, 10f)
        canvas.drawRoundRect(outerBody, 3f, 3f, fill)
        // 主题色主体：稍小一圈的圆角矩形
        fill.color = accent
        val innerBody = RectF(-7f, -8.5f, 7f, 8.5f)
        canvas.drawRoundRect(innerBody, 2.2f, 2.2f, fill)
        // 四角车轮（墨色，画在四个角外侧）
        fill.color = ink.withAlpha(230)
        // 前左、前右（车头 -y 侧）
        canvas.drawCircle(-7.2f, -10.2f, 2.5f, fill)
        canvas.drawCircle(7.2f, -10.2f, 2.5f, fill)
        // 后左、后右
        canvas.drawCircle(-7.2f, 10.2f, 2.5f, fill)
        canvas.drawCircle(7.2f, 10.2f, 2.5f, fill)
        // 前向指示灯条（车头 -y 侧，指明方向）
        fill.color = ink
        val frontLight = RectF(-4f, -9.5f, 4f, -7.8f)
        canvas.drawRoundRect(frontLight, 1.2f, 1.2f, fill)
    }

    private fun drawCircle(canvas: Canvas, cx: Float, cy: Float, r: Float) {
        canvas.drawCircle(cx, cy, r, fill)
    }

    /** 圆盘扫地机（俯视）：大圆机身 + 前向传感条 + 顶盖圆点 */
    private fun drawDiskCleaner(canvas: Canvas, accent: Int, ink: Int) {
        // 墨色描边层 + 主题色机身（大圆盘）
        fill.color = ink
        canvas.drawCircle(0f, 0f, 14.5f, fill)
        fill.color = accent
        canvas.drawCircle(0f, 0f, 11.6f, fill)
        // 前向传感条（墨色圆头横条，指示车头）
        fill.color = ink.withAlpha(200)
        canvas.drawRoundRect(SENSOR_RECT, 3f, 3f, fill)
        // 顶部圆点（顶盖/状态灯，仅作视觉点缀）
        fill.color = ink
        canvas.drawCircle(0f, 0f, 2.8f, fill)
    }

    private val SENSOR_RECT = RectF(-6.2f, -11.2f, 6.2f, -6.4f)
}
