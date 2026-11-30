package com.subei.ros2grindmaster.widget.sbMapCommon.render

import android.opengl.GLES20
import android.opengl.Matrix
import com.subei.ros2grindmaster.widget.sbMapCommon.model.RobotIconStylePref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbRobotIconStyle
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import java.nio.FloatBuffer
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin

/**
 * 机器人渲染器（PRO/GL 引擎共用，所有地图页统一）
 *
 * 由“主题设置 → 机器人图标样式”切换多套简洁工业风图标，
 * 渲染线程每帧读取 [RobotIconStylePref.current]，切换即时生效、无需重建界面。
 * 模型位于 XZ 平面（y=0.04 高度层），+X 为机器人前向。
 */
internal class RobotRenderer(
    private val colorProgram: Int,
    private val lineProgram: Int,
    private val colorVertexBuffer: FloatBuffer,
    private val lineVertexBuffer: FloatBuffer,
    private val modelMatrix: FloatArray,
    private val viewMatrix: FloatArray,
    private val projectionMatrix: FloatArray,
    private val mvpMatrix: FloatArray,
    private var themeColors: SbThemeColors,
) {
    // 绘制热路径复用：句柄构造期缓存（program 已链接），颜色数组复用避免每帧分配
    private val colorMvpHandle = GLES20.glGetUniformLocation(colorProgram, "uMvpMatrix")
    private val colorColorHandle = GLES20.glGetUniformLocation(colorProgram, "uColor")
    private val colorPosHandle = GLES20.glGetAttribLocation(colorProgram, "aPosition")
    private val colorArray = FloatArray(4)

    fun updateTheme(colors: SbThemeColors) {
        themeColors = colors
    }

    fun draw(
        robotX: Float,
        robotY: Float,
        robotAngle: Double,
        cameraYaw: Float,
        cameraDistance: Float,
        frameTick: Int,
    ) {
        GLES20.glUseProgram(colorProgram)

        // 正比于 cameraDistance（与标点 rCore = 0.03f * cameraDistance 同构），
        // 正交投影下保证屏幕像素恒定；透视投影（3D 俯视→斜视）天然近大远小。
        // 系数 0.06 使机器人图标比标点稍醒目（机身 ~22px @ 1080h）。
        val scale = 0.06f * cameraDistance
        val angleRad = -robotAngle.toFloat()

        // 模型矩阵：先平移到机器人位置，再绕 Y 旋转（+X 为前向，屏幕上方=航向）
        Matrix.setIdentityM(modelMatrix, 0)
        Matrix.translateM(modelMatrix, 0, robotX, 0f, robotY)
        Matrix.rotateM(modelMatrix, 0, Math.toDegrees(angleRad.toDouble()).toFloat(), 0f, 1f, 0f)

        Matrix.multiplyMM(mvpMatrix, 0, viewMatrix, 0, modelMatrix, 0)
        Matrix.multiplyMM(mvpMatrix, 0, projectionMatrix, 0, mvpMatrix, 0)

        GLES20.glUniformMatrix4fv(colorMvpHandle, 1, false, mvpMatrix, 0)

        // 墨色随地图底色反相（地图两色制：未探索 = 可行走 = 底色），保证浅底/深底都清晰
        val ink = RobotIconPainter.inkOn(themeColors.bg)

        when (RobotIconStylePref.current) {
            SbRobotIconStyle.TRIANGLE -> drawTriangleStyle(scale, ink)
            SbRobotIconStyle.DOT -> drawDotStyle(scale, ink)
            SbRobotIconStyle.ARROW -> drawArrowStyle(scale, ink)
            SbRobotIconStyle.AGV -> drawAgvStyle(scale, ink)
            SbRobotIconStyle.FOUR_WHEEL -> drawFourWheelStyle(scale, ink)
            SbRobotIconStyle.DISK_CLEANER -> drawDiskCleanerStyle(scale, ink)
        }
    }

    // ═══════════════════════════════════════════
    // 各样式绘制（与 Canvas 端 RobotIconPainter 同一套“圆润轮廓”几何，
    // 墨色层充当细描边 + 主题色机身 + 机身前缘墨色指示灯）
    // 局部坐标：+X 前向、Z 横向；单位 u = s/35（与画布 px 数值一致）
    // ═══════════════════════════════════════════

    /** 水滴机身：后圆头 + 前尖（圆润版三角，前向 +x） */
    private fun drawTriangleStyle(s: Float, ink: Int) {
        val u = s / 35f
        drawGlow(21f * u)
        // 墨色描边层
        setColor(ink, 0.95f)
        drawCircle(-2f * u, 0f, 11.5f * u, 28)
        drawTriangle(17f * u, 0f, 1f * u, -8.5f * u, 1f * u, 8.5f * u)
        // 主题色主体（内缩约 2px 形成白描边）
        setColor(themeColors.accent, 1f)
        drawCircle(-2f * u, 0f, 9.4f * u, 24)
        drawTriangle(14.2f * u, 0f, 1.2f * u, -7f * u, 1.2f * u, 7f * u)
    }

    /** 圆点定位：圆机身 + 描边环 + 前向墨色指示灯 */
    private fun drawDotStyle(s: Float, ink: Int) {
        val u = s / 35f
        drawGlow(21f * u)
        setColor(ink, 0.95f)
        drawCircle(0f, 0f, 15f * u, 32)
        setColor(themeColors.accent, 1f)
        drawCircle(0f, 0f, 11.5f * u, 32)
        // 前向指示灯（机身前缘，指示航向）
        setColor(ink, 0.95f)
        drawCircle(13f * u, 0f, 3f * u, 16)
    }

    /** 圆头方向箭头：球头在前 + 圆尾在后 */
    private fun drawArrowStyle(s: Float, ink: Int) {
        val u = s / 35f
        drawGlow(21f * u)
        // 墨色描边层
        setColor(ink, 0.95f)
        drawCircle(10.5f * u, 0f, 8.5f * u, 28)
        drawRect(-8.5f * u, -5.5f * u, 8.5f * u, 5.5f * u)
        drawCircle(-10f * u, 0f, 5.5f * u, 24)
        // 主题色主体
        setColor(themeColors.accent, 1f)
        drawCircle(9.2f * u, 0f, 6.4f * u, 24)
        drawRect(-7.6f * u, -4f * u, 7.6f * u, 4f * u)
        drawCircle(-9.3f * u, 0f, 4f * u, 20)
    }

    /** 简洁机身：圆头胶囊 + 前向墨色指示灯 */
    private fun drawAgvStyle(s: Float, ink: Int) {
        val u = s / 35f
        drawGlow(21f * u)
        // 机身（墨色描边层）
        setColor(ink, 0.95f)
        drawCapsule(9f * u, 7f * u)
        // 机身（主题色主体）
        setColor(themeColors.accent, 1f)
        drawCapsule(7.2f * u, 5.2f * u)
        // 前向指示灯（机身前部内）
        setColor(ink, 0.95f)
        drawCircle(10.8f * u, 0f, 2.6f * u, 16)
    }

    /** 方正物流 AGV：圆角矩形车身 + 四个深色车轮 + 前向墨色指示灯条（俯视） */
    private fun drawFourWheelStyle(s: Float, ink: Int) {
        val u = s / 35f
        drawGlow(21f * u)
        // 墨色描边层：圆角矩形（前向 +x，长边沿 x 轴）
        setColor(ink, 0.95f)
        drawRoundedRect(10f * u, 8.5f * u, 3f * u)
        // 主题色主体：稍小一圈
        setColor(themeColors.accent, 1f)
        drawRoundedRect(8.5f * u, 7f * u, 2.2f * u)
        // 四角车轮（墨色，画在车身四个角外侧）
        setColor(ink, 230f / 255f)
        drawCircle(10.2f * u, -7.2f * u, 2.5f * u, 16) // 前左
        drawCircle(10.2f * u, 7.2f * u, 2.5f * u, 16)  // 前右
        drawCircle(-10.2f * u, -7.2f * u, 2.5f * u, 16) // 后左
        drawCircle(-10.2f * u, 7.2f * u, 2.5f * u, 16)  // 后右
        // 前向墨色指示灯条（车头 +x 侧）
        setColor(ink, 0.95f)
        drawRect(7.8f * u, -4f * u, 9.5f * u, 4f * u)
    }

    /** 圆盘扫地机（俯视）：大圆机身 + 前向深色传感条 + 顶盖圆点 */
    private fun drawDiskCleanerStyle(s: Float, ink: Int) {
        val u = s / 35f
        drawGlow(21f * u)
        // 墨色描边层 + 主题色机身（大圆盘）
        setColor(ink, 0.95f)
        drawCircle(0f, 0f, 14.5f * u, 32)
        setColor(themeColors.accent, 1f)
        drawCircle(0f, 0f, 11.6f * u, 32)
        // 前向墨色传感器条（圆头横条，指示车头）
        setColor(ink, 200f / 255f)
        drawRect(6.4f * u, -6.2f * u, 11.2f * u, 6.2f * u)
        drawCircle(8.8f * u, -6.2f * u, 2.4f * u, 16)
        drawCircle(8.8f * u, 6.2f * u, 2.4f * u, 16)
        // 顶部圆点（顶盖/状态灯）
        setColor(ink, 0.95f)
        drawCircle(0f, 0f, 2.8f * u, 16)
    }

    /** 底部半透明光晕（柔和大光圈，稍大于机身） */
    private fun drawGlow(radius: Float) {
        setColor(themeColors.accent, 0.28f)
        drawCircle(0f, 0f, radius, 24)
    }

    // ═══════════════════════════════════════════
    // 内部绘制工具方法
    // ═══════════════════════════════════════════

    private fun setColor(color: Int, alpha: Float) {
        colorArray[0] = (color shr 16 and 0xFF) / 255f
        colorArray[1] = (color shr 8 and 0xFF) / 255f
        colorArray[2] = (color and 0xFF) / 255f
        colorArray[3] = alpha
        GLES20.glUniform4fv(colorColorHandle, 1, colorArray, 0)
    }

    /** 横置胶囊：两端半圆（圆心 x=±halfLen）+ 中间矩形，高 ±halfH */
    private fun drawCapsule(halfLen: Float, halfH: Float) {
        drawCircle(-halfLen, 0f, halfH, 20)
        drawCircle(halfLen, 0f, halfH, 20)
        drawRect(-halfLen, -halfH, halfLen, halfH)
    }

    private fun drawCircle(cx: Float, cz: Float, radius: Float, segments: Int) {
        colorVertexBuffer.position(0)
        colorVertexBuffer.put(cx); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(cz)

        for (i in 0 until segments) {
            val a = (i * 2.0 * PI / segments).toFloat()
            colorVertexBuffer.put(cx + radius * cos(a)); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(cz + radius * sin(a))
        }

        colorVertexBuffer.position(0)
        GLES20.glEnableVertexAttribArray(colorPosHandle)
        GLES20.glVertexAttribPointer(colorPosHandle, 3, GLES20.GL_FLOAT, false, 0, colorVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_FAN, 0, segments + 1)
        GLES20.glDisableVertexAttribArray(colorPosHandle)
    }

    private fun drawRect(l: Float, t: Float, r: Float, b: Float) {
        colorVertexBuffer.position(0)
        colorVertexBuffer.put(l); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(t)
        colorVertexBuffer.put(r); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(t)
        colorVertexBuffer.put(r); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(b)
        colorVertexBuffer.put(l); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(t)
        colorVertexBuffer.put(r); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(b)
        colorVertexBuffer.put(l); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(b)

        colorVertexBuffer.position(0)
        GLES20.glEnableVertexAttribArray(colorPosHandle)
        GLES20.glVertexAttribPointer(colorPosHandle, 3, GLES20.GL_FLOAT, false, 0, colorVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, 6)
        GLES20.glDisableVertexAttribArray(colorPosHandle)
    }

    /** 圆角矩形（三角扇一次绘制）：halfX=半长、halfZ=半宽、r=圆角半径，XZ 平面中心在原点 */
    private fun drawRoundedRect(halfX: Float, halfZ: Float, r: Float) {
        val cr = r.coerceAtMost(minOf(halfX, halfZ))
        val cornerSegs = 5
        val totalVerts = 1 + 4 * cornerSegs // 中心 + 4 个角的弧段
        colorVertexBuffer.position(0)
        // 中心顶点
        colorVertexBuffer.put(0f); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(0f)
        // 四个角的弧段顶点（顺序：右下角起点 → 右上角 → 左上角 → 左下角 → 回到右下角）
        // 右下：从 (halfX, halfZ-cr) 到 (halfX-cr, halfZ)，角心 (halfX-cr, halfZ-cr)，角度 -PI/2 → 0
        val corners = arrayOf(
            Triple(halfX - cr, halfZ - cr, -PI / 2),   // 右下弧角心 + 起始角
            Triple(-halfX + cr, halfZ - cr, 0.0),        // 右上
            Triple(-halfX + cr, -halfZ + cr, PI / 2),    // 左上
            Triple(halfX - cr, -halfZ + cr, PI)          // 左下
        )
        for ((cx, cz, startAngle) in corners) {
            for (i in 0 until cornerSegs) {
                val a = startAngle + (PI / 2f) * (i + 1) / cornerSegs
                val vx = cx + cr * Math.cos(a.toDouble()).toFloat()
                val vz = cz + cr * Math.sin(a.toDouble()).toFloat()
                colorVertexBuffer.put(vx); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(vz)
            }
        }
        colorVertexBuffer.position(0)
        GLES20.glEnableVertexAttribArray(colorPosHandle)
        GLES20.glVertexAttribPointer(colorPosHandle, 3, GLES20.GL_FLOAT, false, 0, colorVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_FAN, 0, totalVerts)
        GLES20.glDisableVertexAttribArray(colorPosHandle)
    }

    private fun drawTriangle(x1: Float, y1: Float, x2: Float, y2: Float, x3: Float, y3: Float) {
        colorVertexBuffer.position(0)
        colorVertexBuffer.put(x1); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(y1)
        colorVertexBuffer.put(x2); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(y2)
        colorVertexBuffer.put(x3); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(y3)

        colorVertexBuffer.position(0)
        GLES20.glEnableVertexAttribArray(colorPosHandle)
        GLES20.glVertexAttribPointer(colorPosHandle, 3, GLES20.GL_FLOAT, false, 0, colorVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, 3)
        GLES20.glDisableVertexAttribArray(colorPosHandle)
    }
}
