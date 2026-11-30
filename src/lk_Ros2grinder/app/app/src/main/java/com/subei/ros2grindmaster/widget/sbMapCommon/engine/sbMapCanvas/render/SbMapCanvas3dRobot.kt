package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.render

import android.graphics.Canvas
import com.subei.ros2grindmaster.widget.sbMapCommon.model.RobotIconStylePref
import com.subei.ros2grindmaster.widget.sbMapCommon.render.MapProjector
import com.subei.ros2grindmaster.widget.sbMapCommon.render.MapRenderSource
import com.subei.ros2grindmaster.widget.sbMapCommon.render.RobotIconPainter
import kotlin.math.*

/**
 * 机器人图标渲染器（Canvas 引擎）。
 *
 * 与 GL/PRO 引擎共用 [RobotIconPainter] 的 6 套几何与配色，样式实时读取
 * [RobotIconStylePref.current]（「主题设置 → 机器人图标样式」），
 * 保证建图页与导航/地图/自动页所见即所得。
 *
 * 位置/朝向来自 [MapRenderSource]，屏幕坐标来自 [MapProjector]，
 * 尺寸由调用方传入的 [robotScale] 控制（与叠加层 1px≈1 单位的口径一致）。
 * 同一份代码同时服务 2D 与 3D 视图。
 */
internal class SbMapCanvas3dRobot(private val source: MapRenderSource) {

    /** @return true 表示已绘制（showRobot 且投影在视口内） */
    fun draw(
        canvas: Canvas,
        project: MapProjector,
        robotScale: Float,
        frameTick: Int,
        isTwoD: Boolean,
        viewYaw2D: Float,
    ): Boolean {
        if (!source.showRobot) return false
        project.project(source.robotX.toFloat(), 0f, source.robotY.toFloat(), _pp, 0)
        val sx = _pp[0]; val sy = _pp[1]
        if (sx < -100f || sx > canvas.width + 100f || sy < -100f || sy > canvas.height + 100f) return false

        canvas.save()
        canvas.translate(sx, sy)
        if (isTwoD) {
            // 2D 视图整体左转 90°（viewYaw2D = camera.yaw + TWO_D_LEFT_ROT），
            // 车头朝向需叠加视图旋转，使小车朝向与旋转后的地图一致。
            // 由 world→view 投影推导（北在 2D 视图中朝左、东朝上）：
            //   屏幕角 = atan2(-sin(robotAngle + yaw2D), cos(robotAngle + yaw2D)) = -(θ + yaw2D)
            val a = source.robotAngle + viewYaw2D
            canvas.rotate(Math.toDegrees(atan2(-sin(a), cos(a))).toFloat())
        } else {
            canvas.rotate(Math.toDegrees(source.robotAngle).toFloat())
        }

        // 呼吸辉光：建图中由 SbMapCanvasSlamContainer 打开 animateRobot 连续重绘，
        // 光环 α 在 40~110 之间缓慢起伏；非建图页保持静态 56，与 GL/PRO 一致。
        // 图标几何约 34 单位，乘 1.4 后机身约 48px，与其它地图页 GL 机器人视觉尺寸一致。
        val breath = 0.5f + 0.5f * sin(frameTick * 0.12f)
        RobotIconPainter.draw(
            canvas = canvas,
            style = RobotIconStylePref.current,
            accent = source.theme.accent,
            mapBg = source.theme.bg,
            unit = robotScale * 1.4f,
            glowAlpha = (40 + breath * 70).toInt()
        )

        canvas.restore()
        return true
    }

    private val _pp = FloatArray(3)
}
