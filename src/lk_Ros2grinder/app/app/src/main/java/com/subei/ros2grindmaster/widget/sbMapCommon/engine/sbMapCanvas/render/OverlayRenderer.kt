package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.render

import android.graphics.*
import com.subei.ros2grindmaster.utils.GrinderUtils
import com.subei.ros2grindmaster.widget.sbMapCommon.model.MarkerIconStylePref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.MarkerPinGeometry
import com.subei.ros2grindmaster.widget.sbMapCommon.model.NavEndpointSpec
import com.subei.ros2grindmaster.widget.sbMapCommon.model.PathWidthPref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerIconStyle
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerType
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.render.MapProjector
import com.subei.ros2grindmaster.widget.sbMapCommon.render.MapRenderSource

/** 白芯定位钉上文字的固定深色（保证白底上始终可读，不随主题明暗变化） */
private val DOT_TEXT_COLOR = 0xFF2A3550.toInt()

/**
 * 地图覆盖层渲染器（marker / area / nav / trail / 机器人阴影）。
 *
 * 不再依赖具体 View：数据来自 [MapRenderSource]，坐标来自 [MapProjector]。
 * 因此同一份绘制逻辑同时用于 3D 透视投影与 2D 仿射投影，消除与 2D 视图的重复实现。
 */
internal class OverlayRenderer(private val source: MapRenderSource) {

    private val markerFill = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val markerStroke = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 2f; color = Color.WHITE }
    private val markerRing = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE }
    private val markerText = Paint(Paint.ANTI_ALIAS_FLAG).apply { textAlign = Paint.Align.CENTER; isFakeBoldText = true }
    /** 大头钉轮廓路径（每帧重置复用，避免分配） */
    private val markerPinPath = Path()

    private val areaFill = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val areaStroke = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 1.5f }
    private val areaLabelBg = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val areaLabelText = Paint(Paint.ANTI_ALIAS_FLAG).apply { textAlign = Paint.Align.CENTER; textSize = 18f; isFakeBoldText = true }
    private val areaPath = Path()

    private val trailPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 2f; strokeCap = Paint.Cap.ROUND }
    private val trailPath = Path()

    private val navGoalPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val navGoalStroke = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 2f; color = Color.WHITE }
    private val navGoalGlow = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }

    private val navOriginPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val navOriginStroke = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 2f }
    private val navOriginGlow = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }

    private val navPathPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 3f; strokeJoin = Paint.Join.ROUND }
    private val navPathObj = Path()
    private val navBuf = FloatArray(3)

    /** 路径端点标记：起点绿点 / 终点红点，均为单一实心圆 */
    private val navEndpointPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    /** 端点 1px 反色细描边：明暗底图上都能把端点从路径线里分离 */
    private val navEndpointOutline = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE; strokeWidth = 1f
    }

    /** 路径中间拐点标记：实心圆，无白芯 */
    private val navCornerPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }

    /**
     * 拐点缓存：路径内容 + 简化后的拐点（App 收到的是密化点，见 [GrinderUtils.pathCorners]）。
     * 与 GL 版同一口径：用结构相等判断"路径真的变了"才重算 RDP。
     */
    private var cornerSrc: List<Pair<Double, Double>>? = null
    private var cornerPts: List<Pair<Double, Double>> = emptyList()

    // 复用对象，避免每帧分配（导航目标箭头路径 / 原点虚线效果）
    private val navGoalPath = Path()
    private val navGoalDash = DashPathEffect(floatArrayOf(4f, 4f), 0f)
    private val navOriginDash = DashPathEffect(floatArrayOf(3f, 3f), 0f)

    private val robotShadow = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }

    fun refreshPaintsFromTheme() {
        val t = source.theme
        areaLabelBg.color = t.labelStroke
        areaLabelText.color = t.labelText
        markerText.color = t.labelText
        trailPaint.color = t.trail
        navGoalGlow.color = t.navGoal
        navGoalStroke.color = t.navGoal
        navOriginGlow.color = t.navOrigin
        navOriginStroke.color = t.navOrigin
        navPathPaint.color = t.accent
        robotShadow.color = t.robotShadow
    }

    fun drawRobotShadow(canvas: Canvas, project: MapProjector) {
        if (!source.showRobot) return
        project.project(source.robotX.toFloat(), 0f, source.robotY.toFloat(), _pp, 0)
        val sx = _pp[0]; val sy = _pp[1]; val s = _pp[2]
        if (sx < 0f || sx > canvas.width || sy < 0f || sy > canvas.height) return
        val r = (16f * s).coerceIn(5f, 70f)
        robotShadow.alpha = 60
        canvas.drawOval(sx - r, sy - r * 0.5f, sx + r, sy + r * 0.5f, robotShadow)
        robotShadow.alpha = 255
    }

    fun drawTrail(canvas: Canvas, project: MapProjector) {
        val trail = source.robotTrail
        if (trail.isEmpty()) return
        // 线宽按首点透视缩放（轨迹整体在同一距离带，近似即可）
        project.project(trail.first().first.toFloat(), 0.003f, trail.first().second.toFloat(), _pp, 0)
        trailPaint.strokeWidth = (2.5f * _pp[2]).coerceIn(1.5f, 8f)
        trailPath.reset()
        var started = false
        for ((wx, wz) in trail) {
            project.project(wx.toFloat(), 0.003f, wz.toFloat(), _pp, 0)
            val sx = _pp[0]; val sy = _pp[1]
            if (!started) { trailPath.moveTo(sx, sy); started = true } else trailPath.lineTo(sx, sy)
        }
        canvas.drawPath(trailPath, trailPaint)
    }

    fun drawNavGoal(canvas: Canvas, project: MapProjector) {
        if (!source.showNavGoal) return
        val gx = source.navGoalX ?: return
        val gy = source.navGoalY ?: return
        project.project(gx.toFloat(), 0.005f, gy.toFloat(), _pp, 0)
        val spx = _pp[0]; val spy = _pp[1]; val s = _pp[2]
        if (spx < -40f || spx > canvas.width + 40f || spy < -40f || spy > canvas.height + 40f) return

        navGoalGlow.alpha = 40
        canvas.drawCircle(spx, spy, (18f * s).coerceIn(8f, 50f), navGoalGlow)
        navGoalGlow.alpha = 255

        navGoalPaint.color = source.theme.navGoal
        navGoalPath.reset()
        val r = (10f * s).coerceIn(5f, 30f)
        navGoalPath.moveTo(spx, spy - r)
        navGoalPath.lineTo(spx - r * 0.7f, spy + r * 0.7f)
        navGoalPath.lineTo(spx, spy + r * 0.3f)
        navGoalPath.lineTo(spx + r * 0.7f, spy + r * 0.7f)
        navGoalPath.close()
        canvas.drawPath(navGoalPath, navGoalPaint)
        canvas.drawPath(navGoalPath, navGoalStroke)

        // 目标点的虚线环保持静态：此前按相位旋转（虚线在圈上跑），改成固定相位后
        // 虚线不再流动，DashPathEffect 也可以提成字段复用，不再每帧分配
        navGoalStroke.strokeWidth = 2f
        navGoalStroke.pathEffect = navGoalDash
        canvas.drawCircle(spx, spy, (14f * s).coerceIn(7f, 40f), navGoalStroke)
        navGoalStroke.pathEffect = null
    }

    fun drawNavOrigin(canvas: Canvas, project: MapProjector) {
        if (!source.showNavOrigin) return
        val ox = source.navOriginX ?: return
        val oy = source.navOriginY ?: return
        project.project(ox.toFloat(), 0.005f, oy.toFloat(), _pp, 0)
        val spx = _pp[0]; val spy = _pp[1]; val s = _pp[2]
        if (spx < -40f || spx > canvas.width + 40f || spy < -40f || spy > canvas.height + 40f) return

        navOriginGlow.alpha = 35
        canvas.drawCircle(spx, spy, (15f * s).coerceIn(7f, 40f), navOriginGlow)
        navOriginGlow.alpha = 255

        navOriginPaint.color = source.theme.navOrigin
        canvas.drawCircle(spx, spy, (6f * s).coerceIn(4f, 18f), navOriginPaint)
        canvas.drawCircle(spx, spy, (10f * s).coerceIn(6f, 28f), navOriginStroke)

        navOriginStroke.strokeWidth = 2f
        navOriginStroke.pathEffect = navOriginDash
        canvas.drawCircle(spx, spy, (14f * s).coerceIn(8f, 36f), navOriginStroke)
        navOriginStroke.pathEffect = null
    }

    fun drawNavPath(canvas: Canvas, project: MapProjector) {
        if (!source.showNavPath) return
        val path = source.navPath
        if (path.size < 2) return
        navPathObj.reset()
        var started = false
        // 分段哨兵（null）在数据层就被 GrinderUtils.extractPathPoints 过滤掉了，
        // setNavPath 的入参也是非空 List —— 这里收到的是一条连续折线，不需要再判 null
        for ((wx, wz) in path) {
            project.project(wx.toFloat(), 0.02f, wz.toFloat(), navBuf, 0)
            val sx = navBuf[0]; val sy = navBuf[1]
            if (!started) { navPathObj.moveTo(sx, sy); started = true } else navPathObj.lineTo(sx, sy)
        }
        // 单层实色（不再叠 1px 白芯）：白芯在这种细线上就是一条亮线，与 GL 版去掉的
        // "白色垫底"同理，都会让线看起来毛糙；去掉后宽度从 3px 提到 4px 补偿视觉重量
        navPathPaint.strokeWidth = PathWidthPref.widthPx.toFloat()
        navPathPaint.color = source.theme.accent
        navPathPaint.pathEffect = null
        canvas.drawPath(navPathObj, navPathPaint)
        navPathPaint.strokeWidth = 1f

        // 起点/终点标记：绿点、红点各一个实心圆（无环、无方向箭头、无白芯），画在路径之上。
        // 颜色取主题 accentGreen / accentRed（与 GL 渲染器同口径），不再硬编码
        drawPathStart(canvas, project, path.first(), source.theme.accentGreen)
        drawPathEnd(canvas, project, path.last(), source.theme.accentRed)

        // 中间拐点标记：除起点/终点外，每个拐点画一个实心小圆点。App 收到的路径是后端按段插值
        // 密化的折线（步长 0.1m、坐标取整到 1cm、上限 2000 点），逐点画点会与路径线叠成一条
        // 粗线，必须先做 RDP 收敛出真拐点 —— 口径与 GL 版统一在 GrinderUtils.pathCorners。
        if (cornerSrc != path) {
            cornerSrc = path
            cornerPts = GrinderUtils.pathCorners(path)
        }
        val corners = cornerPts
        if (corners.size > 2) {
            navCornerPaint.color = source.theme.accent
            for (i in 1 until corners.size - 1) {
                val (wx, wz) = corners[i]
                project.project(wx.toFloat(), 0.05f, wz.toFloat(), navBuf, 0)
                val csx = navBuf[0]; val csy = navBuf[1]; val cs = navBuf[2]
                if (csx < -20f || csx > canvas.width + 20f || csy < -20f || csy > canvas.height + 20f) continue
                val cr = (7f * cs).coerceIn(4f, 22f) * NavEndpointSpec.CORNER_DOT
                canvas.drawCircle(csx, csy, cr, navCornerPaint)
            }
        }
    }

    /**
     * 覆盖路径起点：绿色实心点 + 1px 反色细描边。
     *
     * 描边取主题 labelStroke（明暗两种底图/路径色上都有对比）；描边画在 r+0.5、
     * 线宽 1px，实心点随后覆盖内半圈，外沿正好留 1px。
     */
    private fun drawPathStart(
        canvas: Canvas,
        project: MapProjector,
        point: Pair<Double, Double>,
        color: Int,
    ) {
        project.project(point.first.toFloat(), 0.05f, point.second.toFloat(), navBuf, 0)
        val sx = navBuf[0]; val sy = navBuf[1]; val s = navBuf[2]
        if (sx < -30f || sx > canvas.width + 30f || sy < -30f || sy > canvas.height + 30f) return
        val r = (7f * s).coerceIn(4f, 22f) * NavEndpointSpec.START_DOT

        navEndpointOutline.color = source.theme.labelStroke
        canvas.drawCircle(sx, sy, r + 0.5f, navEndpointOutline)
        navEndpointPaint.color = color
        canvas.drawCircle(sx, sy, r, navEndpointPaint)
    }

    /**
     * 覆盖路径终点：红色实心点 + 1px 反色细描边（与起点同一画法，仅半径略小）。
     */
    private fun drawPathEnd(
        canvas: Canvas,
        project: MapProjector,
        point: Pair<Double, Double>,
        color: Int,
    ) {
        project.project(point.first.toFloat(), 0.05f, point.second.toFloat(), navBuf, 0)
        val sx = navBuf[0]; val sy = navBuf[1]; val s = navBuf[2]
        if (sx < -30f || sx > canvas.width + 30f || sy < -30f || sy > canvas.height + 30f) return
        val r = (7f * s).coerceIn(4f, 22f) * NavEndpointSpec.END_DOT

        navEndpointOutline.color = source.theme.labelStroke
        canvas.drawCircle(sx, sy, r + 0.5f, navEndpointOutline)
        navEndpointPaint.color = color
        canvas.drawCircle(sx, sy, r, navEndpointPaint)
    }

    fun drawAreas(canvas: Canvas, project: MapProjector) {
        for (area in source.areas) {
            if (area.points.size < 2) continue
            project.project(area.points.first().first.toFloat(), 0.003f, area.points.first().second.toFloat(), _pp, 0)
            areaStroke.strokeWidth = (1.5f * _pp[2]).coerceIn(1f, 5f)
            areaPath.reset()
            area.points.forEachIndexed { i, (wx, wz) ->
                project.project(wx.toFloat(), 0.003f, wz.toFloat(), _pp, 0)
                val sx = _pp[0]; val sy = _pp[1]
                if (i == 0) areaPath.moveTo(sx, sy) else areaPath.lineTo(sx, sy)
            }
            areaPath.close()

            areaFill.color = area.fillColor
            canvas.drawPath(areaPath, areaFill)

            areaStroke.color = area.color
            areaStroke.strokeWidth = 1.5f
            canvas.drawPath(areaPath, areaStroke)

            if (area.name.isNotEmpty() && area.points.size >= 3) {
                var cx = 0.0; var cz = 0.0
                area.points.forEach { (px, pz) -> cx += px; cz += pz }
                cx /= area.points.size; cz /= area.points.size
                project.project(cx.toFloat(), 0.003f, cz.toFloat(), _pp, 0)
                val centerX = _pp[0]; val centerY = _pp[1]; val s = _pp[2]

                // 区域标注跟随投影缩放，字号适配 2D/3D 双模式
                areaLabelText.textSize = (s * 2.0f).coerceIn(16f, 38f)
                areaLabelText.color = source.theme.labelText
                val tw = areaLabelText.measureText(area.name)
                val fm = areaLabelText.fontMetrics
                val textH = fm.bottom - fm.top
                val padX = 8f
                val padY = 5f
                val baseline = centerY - (fm.ascent + fm.descent) / 2f

                areaLabelBg.color = source.theme.labelStroke
                canvas.drawRoundRect(
                    centerX - tw / 2 - padX, centerY - textH / 2 - padY,
                    centerX + tw / 2 + padX, centerY + textH / 2 + padY, 6f, 6f, areaLabelBg
                )
                canvas.drawText(area.name, centerX, baseline, areaLabelText)
            }
        }
    }

    fun drawMarkers(canvas: Canvas, project: MapProjector) {
        for (marker in source.markers) {
            project.project(marker.x.toFloat(), 0.005f, marker.y.toFloat(), _pp, 0)
            val spx = _pp[0]; val spy = _pp[1]
            if (spx < -30f || spx > canvas.width + 30f || spy < -30f || spy > canvas.height + 30f) continue

            val s = _pp[2]
            val r = (when (marker.type) {
                SbMarkerType.WAYPOINT -> 7f
                SbMarkerType.CHARGING -> 16f
                SbMarkerType.START -> 11f
                SbMarkerType.END -> 11f
                SbMarkerType.ROBOT -> 10f
                SbMarkerType.PICKUP -> 7f
                SbMarkerType.DROPOFF -> 7f
                SbMarkerType.CUSTOM -> 9f
            } * s).coerceIn(3f, 40f)

            // 有名字/数字时，圆半径自适应文字大小
            val drawR: Float
            if (marker.name.isNotEmpty()) {
                markerText.textSize = (s * 1.0f).coerceIn(28f, 72f)
                val tw = markerText.measureText(marker.name)
                val fm = markerText.fontMetrics
                val textH = fm.bottom - fm.top
                val minR = (kotlin.math.max(tw, textH)) / 2f + 5f
                drawR = r.coerceIn(minR, minR * 2.5f)
            } else {
                drawR = r
            }

            // 站点标点样式（大头钉家族：尖尾指向标点坐标、头朝屏幕上方），颜色由类型决定；
            // 大头钉本体自带白描边，不再额外绘制锚点光晕（旧几何样式才需要）
            val style = MarkerIconStylePref.current

            // 大头钉头部中心（名字/中心点位置）
            val (hOffX, hOffUp) = MarkerPinGeometry.headCenter(style, drawR)
            val hcx = spx + hOffX
            val hcy = spy - hOffUp

            // 大头钉轮廓路径
            markerPinPath.reset()
            var pinFirst = true
            for ((lx, ly) in MarkerPinGeometry.silhouettePoints(style, drawR)) {
                if (pinFirst) {
                    markerPinPath.moveTo(spx + lx, spy - ly)
                    pinFirst = false
                } else {
                    markerPinPath.lineTo(spx + lx, spy - ly)
                }
            }
            markerPinPath.close()

            when (style) {
                SbMarkerIconStyle.PIN_SOLID -> {
                    // 经典大头钉：实心水滴 + 白描边
                    markerFill.color = marker.color
                    canvas.drawPath(markerPinPath, markerFill)
                    markerStroke.strokeWidth = (drawR * 0.12f).coerceIn(1.5f, 6f)
                    canvas.drawPath(markerPinPath, markerStroke)
                }
                SbMarkerIconStyle.PIN_RING -> {
                    // 空心图钉：主题色轮廓 + 细白边；无名字时头部中心留白点
                    markerRing.color = marker.color
                    markerRing.strokeWidth = (drawR * 0.2f).coerceIn(2f, 14f)
                    canvas.drawPath(markerPinPath, markerRing)
                    markerStroke.strokeWidth = 2f
                    canvas.drawPath(markerPinPath, markerStroke)
                    if (marker.name.isEmpty()) {
                        markerFill.color = Color.WHITE
                        canvas.drawCircle(hcx, hcy, drawR * 0.3f, markerFill)
                    }
                }
                SbMarkerIconStyle.PIN_DOT -> {
                    // 白心定位钉：实心 + 白色圆芯（名字写在白芯上）
                    markerFill.color = marker.color
                    canvas.drawPath(markerPinPath, markerFill)
                    markerStroke.strokeWidth = (drawR * 0.12f).coerceIn(1.5f, 6f)
                    canvas.drawPath(markerPinPath, markerStroke)
                    markerFill.color = Color.WHITE
                    canvas.drawCircle(hcx, hcy, drawR * 0.62f, markerFill)
                }
                SbMarkerIconStyle.PIN_BADGE -> {
                    // 方牌挂牌钉：实心方形挂牌 + 白描边
                    markerFill.color = marker.color
                    canvas.drawPath(markerPinPath, markerFill)
                    markerStroke.strokeWidth = (drawR * 0.12f).coerceIn(1.5f, 6f)
                    canvas.drawPath(markerPinPath, markerStroke)
                }
            }

            if (marker.name.isNotEmpty()) {
                // 白芯定位钉文字固定深色（白底可读）；其余样式用主题文字色
                markerText.color = if (style == SbMarkerIconStyle.PIN_DOT) DOT_TEXT_COLOR else source.theme.labelText
                val fm = markerText.fontMetrics
                val baseline = hcy - (fm.ascent + fm.descent) / 2f
                canvas.drawText(marker.name, hcx, baseline, markerText)
            }
        }
    }

    private val _pp = FloatArray(3)
}
