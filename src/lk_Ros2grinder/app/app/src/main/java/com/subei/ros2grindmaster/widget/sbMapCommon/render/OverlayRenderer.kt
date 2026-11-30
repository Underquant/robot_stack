package com.subei.ros2grindmaster.widget.sbMapCommon.render

import android.opengl.GLES20
import android.opengl.Matrix
import com.subei.ros2grindmaster.utils.GrinderUtils
import com.subei.ros2grindmaster.widget.sbMapCommon.model.MarkerIconStylePref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.MarkerPinGeometry
import com.subei.ros2grindmaster.widget.sbMapCommon.model.NavEndpointSpec
import com.subei.ros2grindmaster.widget.sbMapCommon.model.PathWidthPref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarker
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerIconStyle
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerType
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbNavExecRange
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbRenderArea
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_EDGE_MARKER_ID_PREFIX
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_MARKER_ID_PREFIX
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_MOVE_HANDLE_COLOR
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_MOVE_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_HEIGHT_HANDLE_COLOR
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_HEIGHT_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_ROTATE_HANDLE_COLOR
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_ROTATE_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_WIDTH_HANDLE_COLOR
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_WIDTH_HANDLE_ID
import java.nio.FloatBuffer
import kotlin.math.*

/**
 * 覆盖层渲染器
 *
 * 从 [SbMapRenderer] 中提取标注点、区域、导航目标和路径、轨迹的绘制逻辑。
 * 支持通过 [MapRenderSource] 接口解耦数据源，如果 source 不为 null 则优先使用接口数据。
 */
internal class OverlayRenderer(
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
    // ═══════════════════════════════════════════
    // 绘制热路径复用资源
    // ═══════════════════════════════════════════
    // 原先每帧在绘制热路径里按字符串查表（glGetUniformLocation / glGetAttribLocation，
    // 覆盖层每帧 20+ 次），且每次 setColor 都新建 float 数组。这里改为构造期缓存句柄 +
    // 复用颜色/顶点缓冲。构造函数由 SbMapRenderer.onSurfaceCreated 调用，program 已链接。
    private val colorMvpHandle = GLES20.glGetUniformLocation(colorProgram, "uMvpMatrix")
    private val colorColorHandle = GLES20.glGetUniformLocation(colorProgram, "uColor")
    private val colorPosHandle = GLES20.glGetAttribLocation(colorProgram, "aPosition")
    private val lineMvpHandle = GLES20.glGetUniformLocation(lineProgram, "uMvpMatrix")
    private val lineColorHandle = GLES20.glGetUniformLocation(lineProgram, "uColor")
    private val linePosHandle = GLES20.glGetAttribLocation(lineProgram, "aPosition")

    /** RGBA 颜色暂存（复用，避免 setColor 每次分配数组） */
    private val colorArray = FloatArray(4)

    /** 多边形顶点暂存：x/z 交错（世界坐标），避免每帧新建 Pair / List */
    private var polyXZ = FloatArray(256)

    companion object {
        /**
         * 区域整体操作手柄图标的绘制层高：高于标点(0.03)/路径(0.04)/提示(0.05)。
         * 注意 GL 未开深度测试，层叠顺序实际由绘制顺序决定（手柄单独一遍画在最后），
         * 这里的 y 只用于保持与其它覆盖层一致的层级语义。
         */
        private const val HANDLE_GLYPH_Y = 0.06f
    }

    /**
     * 视口高度（px），由宿主在 onSurfaceChanged 时写入。
     * 导航路径按"屏幕像素恒定宽度"的几何带绘制时，用它把像素宽度换算成世界尺寸。
     */
    var viewportHeightPx: Float = 0f

    /** 可选的数据源接口，如果设置则优先使用 */
    var renderSource: MapRenderSource? = null

    /**
     * 拐点缓存：路径内容 + 简化后的拐点（App 收到的是密化点，见 [GrinderUtils.pathCorners]）。
     * 用结构相等判断"路径真的变了"——抽样指纹一旦碰撞就会一直显示上一条路径的珠子。
     */
    private var cornerSrc: List<Pair<Double, Double>>? = null
    private var cornerPts: List<Pair<Double, Double>> = emptyList()

    fun updateTheme(colors: SbThemeColors) {
        themeColors = colors
    }

    private fun ensurePolyCapacity(n: Int) {
        if (polyXZ.size < n * 2) polyXZ = FloatArray(n * 2)
    }

    private fun setColorUniform(handle: Int, color: Int, alpha: Float) {
        colorArray[0] = (color shr 16 and 0xFF) / 255f
        colorArray[1] = (color shr 8 and 0xFF) / 255f
        colorArray[2] = (color and 0xFF) / 255f
        colorArray[3] = alpha
        GLES20.glUniform4fv(handle, 1, colorArray, 0)
    }

    // ═══════════════════════════════════════════
    // 公共绘制入口
    // ═══════════════════════════════════════════

    fun drawMarkers(markers: List<SbMarker>, cameraDistance: Float, cameraYaw: Float = 0f) {
        if (markers.isEmpty()) return
        // 屏幕像素恒定：正交投影下世界尺寸 ∝ cameraDistance，
        // 核心半径 = 视口高度的 3%（约 12px），保证 PRO(OSM) 高 zoom 下标点依然可见
        // （旧实现 10f/cameraDistance 在 PRO 模式下被钳制到 0.1，标点缩到不足 1px 不可见）
        val rCore = 0.03f * cameraDistance
        val style = MarkerIconStylePref.current
        // 图钉头朝屏幕上方：世界几何先按相机偏航反向预旋转，抵消 view 的 Ry(-yaw)
        // （地图转动时图标保持“站立”在屏幕上，尖尾始终指向标点坐标）
        val cosY = cos(cameraYaw)
        val sinY = sin(cameraYaw)

        for (marker in markers) {
            // 区域整体操作手柄是「控件」不是标注点，走独立图标绘制（见下方第二遍）
            if (isAreaHandleId(marker.id)) continue
            // 区域编辑的顶点/边中点贴在地图轮廓线上，走圆点绘制（见下方 drawAreaPointDots）
            if (isAreaPointId(marker.id)) continue
            val mx = marker.x.toFloat()
            val mz = marker.y.toFloat()
            val r = when (marker.type) {
                SbMarkerType.CHARGING -> rCore * 1.4f
                SbMarkerType.START -> rCore * 1.2f
                else -> rCore
            }

            // 大头钉图钉本体自带白描边，不再额外绘制锚点光晕（旧几何样式才需要）

            // 大头钉轮廓：世界坐标 = 锚点 + Ry(yaw)·局部偏移。
            // 顶点直接写入复用缓冲 polyXZ，避免每帧、每个标点都新建 Pair / List
            val localPts = MarkerPinGeometry.silhouettePoints(style, r)
            val ptCount = localPts.size
            ensurePolyCapacity(ptCount)
            var pi = 0
            for ((lx, ly) in localPts) {
                polyXZ[pi++] = mx + lx * cosY + ly * sinY
                polyXZ[pi++] = mz - lx * sinY + ly * cosY
            }
            val (hx, hy) = MarkerPinGeometry.headCenter(style, r)
            val headX = mx + hx * cosY + hy * sinY
            val headZ = mz - hx * sinY + hy * cosY

            when (style) {
                // 经典大头钉：实心水滴 + 白描边
                SbMarkerIconStyle.PIN_SOLID -> {
                    beginColorBatch()
                    setColor(marker.color, 1f)
                    drawPolygonBuffer(ptCount)
                    drawPolygonLineBuffer(ptCount, 0xFFFFFFFF.toInt(), 2.6f)
                }
                // 空心图钉：镂空轮廓（无名字时头部中心留白点）
                SbMarkerIconStyle.PIN_RING -> {
                    drawPolygonLineBuffer(ptCount, marker.color, 3.2f)
                    if (marker.name.isEmpty()) {
                        beginColorBatch()
                        setColor(0xFFFFFFFF.toInt(), 1f)
                        drawCircleAt(headX, headZ, r * 0.3f)
                    }
                }
                // 白心定位钉：实心 + 白色圆芯（名字/编号写在白芯上）
                SbMarkerIconStyle.PIN_DOT -> {
                    beginColorBatch()
                    setColor(marker.color, 1f)
                    drawPolygonBuffer(ptCount)
                    drawPolygonLineBuffer(ptCount, 0xFFFFFFFF.toInt(), 2.6f)
                    beginColorBatch()
                    setColor(0xFFFFFFFF.toInt(), 1f)
                    drawCircleAt(headX, headZ, r * 0.62f)
                }
                // 方牌挂牌钉：实心方形挂牌 + 白描边
                SbMarkerIconStyle.PIN_BADGE -> {
                    beginColorBatch()
                    setColor(marker.color, 1f)
                    drawPolygonBuffer(ptCount)
                    drawPolygonLineBuffer(ptCount, 0xFFFFFFFF.toInt(), 2.6f)
                }
            }
        }
    }

    /**
     * 区域整体操作手柄（移动 / 旋转 / 横向尺寸 / 纵向尺寸）。
     *
     * 必须由宿主在区域填充、轮廓、编辑点圆点**之后**调用：GL 未开深度测试，绘制顺序即层叠顺序，
     * 手柄若画在区域填充之前，会被半透明填充与描边压在上面（图标忽明忽暗、像在闪）。
     */
    fun drawAreaHandles(markers: List<SbMarker>, cameraDistance: Float) {
        if (markers.isEmpty()) return
        val handleR = 0.03f * cameraDistance * 1.5f
        for (marker in markers) {
            when (marker.id) {
                TEMP_AREA_MOVE_HANDLE_ID ->
                    drawAreaMoveHandle(marker.x.toFloat(), marker.y.toFloat(), handleR)
                TEMP_AREA_ROTATE_HANDLE_ID ->
                    drawAreaRotateHandle(marker.x.toFloat(), marker.y.toFloat(), handleR)
                TEMP_AREA_WIDTH_HANDLE_ID ->
                    drawAreaWidthHandle(marker.x.toFloat(), marker.y.toFloat(), handleR)
                TEMP_AREA_HEIGHT_HANDLE_ID ->
                    drawAreaHeightHandle(marker.x.toFloat(), marker.y.toFloat(), handleR)
            }
        }
    }

    /** 是否为区域编辑点标记（顶点 / 边中点，见 MapAreaEditor）：都落在区域轮廓线上 */
    private fun isAreaPointId(id: String): Boolean =
        id.startsWith(TEMP_AREA_MARKER_ID_PREFIX) || id.startsWith(TEMP_AREA_EDGE_MARKER_ID_PREFIX)

    /**
     * 区域编辑点用圆点画，不用图钉：这些点都贴在地图上已有的轮廓线上，
     * 图钉是"从线外立起来"的语义（尖尾锚点、钉头悬在线上方），一圈点下来会像在
     * 区域边上插了一排钉子；而且数量多（每条边中点各一个），越界遮挡区域本身。
     *
     * 画法与路径拐点标记同口径：实心圆 + 白色内芯（主色环凸出白芯之外，主题明暗
     * 两种底图上都看得清），半径随缩放屏幕像素恒定。
     * 顶点比边中点大一圈：顶点是主操作点，边中点是「就地加点」的辅操作点。
     * 颜色由编辑器写进 marker.color（顶点橙 / 选中青 / 边中点灰蓝），渲染层不参与配色。
     *
     * 必须由宿主在区域填充/轮廓之后调用：GL 未开深度测试，绘制顺序即层叠顺序，
     * 先画圆点会被随后绘制的区域轮廓线横穿。
     */
    fun drawAreaPointDots(markers: List<SbMarker>, cameraDistance: Float) {
        if (markers.none { isAreaPointId(it.id) }) return
        // 与 drawMarkers 同口径的屏幕像素恒定半径（核心半径 = 视口高度 3% 的一半）
        val rDot = 0.03f * cameraDistance * 0.5f
        // 先铺一圈彩色实心，再叠白色内芯：中途换色即可，无需分批
        beginColorBatch()
        for (marker in markers) {
            if (!isAreaPointId(marker.id)) continue
            setColor(marker.color, 1f)
            drawCircleAt(marker.x.toFloat(), marker.y.toFloat(), areaPointRadius(marker.id, rDot))
        }
        setColor(0xFFFFFFFF.toInt(), 1f)
        for (marker in markers) {
            if (!isAreaPointId(marker.id)) continue
            drawCircleAt(
                marker.x.toFloat(),
                marker.y.toFloat(),
                areaPointRadius(marker.id, rDot) * 0.5f
            )
        }
    }

    /** 区域编辑点的半径：顶点（顶点标记 id 前缀）比边中点大一档 */
    private fun areaPointRadius(id: String, rDot: Float): Float =
        if (id.startsWith(TEMP_AREA_MARKER_ID_PREFIX)) rDot * 1.25f else rDot * 0.8f

    /** 是否为区域整体操作手柄（见 MapAreaEditor / TEMP_AREA_*_HANDLE_ID） */
    private fun isAreaHandleId(id: String): Boolean =
        id == TEMP_AREA_MOVE_HANDLE_ID ||
            id == TEMP_AREA_ROTATE_HANDLE_ID ||
            id == TEMP_AREA_WIDTH_HANDLE_ID ||
            id == TEMP_AREA_HEIGHT_HANDLE_ID

    // ── 区域整体操作手柄图标 ──
    // 手柄是「操作控件」而非标注点：图钉的语义是"某处的落点/目标"，表达不了
    // "整体搬动 / 整体转动 / 单轴改尺寸"，因此不复用图钉几何，单独画图标。
    // 图标全部由凸多边形三角化拼成，不使用 glLineWidth —— 多数 GLES 驱动会把线宽
    // 钳到 1px，靠细线画出来的图标会糊成一根线。

    /** 移动手柄：白色圆底 + 四向箭头（十字臂 + 四个实心箭头） */
    private fun drawAreaMoveHandle(x: Float, z: Float, r: Float) {
        drawHandleBase(x, z, r, TEMP_AREA_MOVE_HANDLE_COLOR)
        val arm = r * 0.38f
        val bar = r * 0.07f
        val tip = r * 0.78f
        val base = r * 0.38f
        val wing = r * 0.18f
        fillQuad(x - arm, z - bar, x + arm, z - bar, x + arm, z + bar, x - arm, z + bar)
        fillQuad(x - bar, z - arm, x + bar, z - arm, x + bar, z + arm, x - bar, z + arm)
        fillTriangle(x, z - tip, x - wing, z - base, x + wing, z - base)
        fillTriangle(x, z + tip, x - wing, z + base, x + wing, z + base)
        fillTriangle(x - tip, z, x - base, z - wing, x - base, z + wing)
        fillTriangle(x + tip, z, x + base, z - wing, x + base, z + wing)
    }

    /** 旋转手柄：白色圆底 + 缺口圆环（285° 圆弧带）+ 末端箭头 */
    private fun drawAreaRotateHandle(x: Float, z: Float, r: Float) {
        drawHandleBase(x, z, r, TEMP_AREA_ROTATE_HANDLE_COLOR)
        val ringR = r * 0.50f
        val from = Math.toRadians(50.0).toFloat()
        val sweep = Math.toRadians(285.0).toFloat()
        fillArcRibbon(x, z, ringR, r * 0.105f, from, sweep)

        // 箭头贴在圆弧末端、沿切线指出去（切线方向 = 角度增大方向），读作"绕圈转"
        val aEnd = from + sweep
        val ca = cos(aEnd.toDouble()).toFloat()
        val sa = sin(aEnd.toDouble()).toFloat()
        val px = x + ringR * ca
        val pz = z + ringR * sa
        val tx = -sa
        val tz = ca
        fillTriangle(
            px + tx * r * 0.34f, pz + tz * r * 0.34f,
            px - tx * r * 0.12f - ca * r * 0.22f, pz - tz * r * 0.12f - sa * r * 0.22f,
            px - tx * r * 0.12f + ca * r * 0.22f, pz - tz * r * 0.12f + sa * r * 0.22f
        )
    }

    /** 横向尺寸手柄：白色圆底 + 水平双箭头（↔，读作「左右拉宽 / 缩窄」） */
    private fun drawAreaWidthHandle(x: Float, z: Float, r: Float) {
        drawAreaAxisHandle(x, z, r, TEMP_AREA_WIDTH_HANDLE_COLOR, 1f, 0f)
    }

    /** 纵向尺寸手柄：白色圆底 + 竖直双箭头（↕，读作「上下拉高 / 压扁」） */
    private fun drawAreaHeightHandle(x: Float, z: Float, r: Float) {
        drawAreaAxisHandle(x, z, r, TEMP_AREA_HEIGHT_HANDLE_COLOR, 0f, 1f)
    }

    /**
     * 单轴尺寸图标：沿 (dx, dz) 方向的双箭头，两头顶开朝外。
     * 横向/纵向手柄共用这一份几何，只换方向向量与颜色：d 为轴向量，n 为其法向量。
     */
    private fun drawAreaAxisHandle(x: Float, z: Float, r: Float, color: Int, dx: Float, dz: Float) {
        drawHandleBase(x, z, r, color)
        val nx = -dz
        val nz = dx
        val arm = r * 0.52f   // 杆半长（两端箭头的根部）
        val bar = r * 0.085f  // 杆半厚
        val wing = r * 0.22f  // 箭头半宽
        val tip = r * 0.88f   // 箭尖距中心距离
        fillQuad(
            x - dx * arm - nx * bar, z - dz * arm - nz * bar,
            x + dx * arm - nx * bar, z + dz * arm - nz * bar,
            x + dx * arm + nx * bar, z + dz * arm + nz * bar,
            x - dx * arm + nx * bar, z - dz * arm + nz * bar
        )
        // 两个箭尖朝外（分别指向 +d 与 -d），两头顶开才读得出"能大能小"
        fillTriangle(
            x + dx * tip, z + dz * tip,
            x + dx * arm - nx * wing, z + dz * arm - nz * wing,
            x + dx * arm + nx * wing, z + dz * arm + nz * wing
        )
        fillTriangle(
            x - dx * tip, z - dz * tip,
            x - dx * arm - nx * wing, z - dz * arm - nz * wing,
            x - dx * arm + nx * wing, z - dz * arm + nz * wing
        )
    }

    /**
     * 手柄底：彩色圆 + 白色内芯，并把画笔留在手柄色上供后续图标使用。
     * 彩色外圈保证手柄落在浅色底图/浅色分区上时依然有轮廓。
     */
    private fun drawHandleBase(x: Float, z: Float, r: Float, color: Int) {
        beginColorBatch()
        setColor(color, 1f)
        drawCircleAt(x, z, r, HANDLE_GLYPH_Y)
        setColor(0xFFFFFFFF.toInt(), 1f)
        drawCircleAt(x, z, r * 0.82f, HANDLE_GLYPH_Y)
        setColor(color, 1f)
    }

    /**
     * 以三角带绘制一段有宽度的圆弧（用当前已设置的颜色）。
     * 与 strokeNavRibbon 同理：不依赖 glLineWidth。
     */
    private fun fillArcRibbon(
        cx: Float,
        cz: Float,
        radius: Float,
        halfW: Float,
        from: Float,
        sweep: Float,
    ) {
        val steps = 24
        if ((steps + 1) * 6 > colorVertexBuffer.capacity()) return
        colorVertexBuffer.position(0)
        for (i in 0..steps) {
            val a = from + sweep * i / steps
            val ca = cos(a.toDouble()).toFloat()
            val sa = sin(a.toDouble()).toFloat()
            colorVertexBuffer.put(cx + (radius - halfW) * ca)
            colorVertexBuffer.put(HANDLE_GLYPH_Y)
            colorVertexBuffer.put(cz + (radius - halfW) * sa)
            colorVertexBuffer.put(cx + (radius + halfW) * ca)
            colorVertexBuffer.put(HANDLE_GLYPH_Y)
            colorVertexBuffer.put(cz + (radius + halfW) * sa)
        }
        colorVertexBuffer.position(0)
        GLES20.glEnableVertexAttribArray(colorPosHandle)
        GLES20.glVertexAttribPointer(colorPosHandle, 3, GLES20.GL_FLOAT, false, 0, colorVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, (steps + 1) * 2)
        GLES20.glDisableVertexAttribArray(colorPosHandle)
    }

    /** 以 [polyXZ] 为缓冲填充一个凸四边形（手柄图标由凸多边形拼成） */
    private fun fillQuad(x1: Float, z1: Float, x2: Float, z2: Float, x3: Float, z3: Float, x4: Float, z4: Float) {
        ensurePolyCapacity(4)
        polyXZ[0] = x1; polyXZ[1] = z1
        polyXZ[2] = x2; polyXZ[3] = z2
        polyXZ[4] = x3; polyXZ[5] = z3
        polyXZ[6] = x4; polyXZ[7] = z4
        drawPolygonBuffer(4, HANDLE_GLYPH_Y)
    }

    /** 以 [polyXZ] 为缓冲填充一个实心三角形 */
    private fun fillTriangle(x1: Float, z1: Float, x2: Float, z2: Float, x3: Float, z3: Float) {
        ensurePolyCapacity(3)
        polyXZ[0] = x1; polyXZ[1] = z1
        polyXZ[2] = x2; polyXZ[3] = z2
        polyXZ[4] = x3; polyXZ[5] = z3
        drawPolygonBuffer(3, HANDLE_GLYPH_Y)
    }

    /** 把 List<Pair> 顶点填入复用缓冲（x/z 交错） */
    private fun fillPolyFromFloatPairs(points: List<Pair<Float, Float>>) {
        ensurePolyCapacity(points.size)
        var i = 0
        for (p in points) {
            polyXZ[i++] = p.first
            polyXZ[i++] = p.second
        }
    }

    /** 把 List<Pair<Double,Double>> 顶点填入复用缓冲（x/z 交错） */
    private fun fillPolyFromDoublePairs(points: List<Pair<Double, Double>>) {
        ensurePolyCapacity(points.size)
        var i = 0
        for (p in points) {
            polyXZ[i++] = p.first.toFloat()
            polyXZ[i++] = p.second.toFloat()
        }
    }

    /** 以指定颜色沿多边形轮廓描线（无辉光，用于标点白描边），顶点取自 [polyXZ] */
    private fun drawPolygonLineBuffer(ptCount: Int, color: Int, width: Float) {
        if (ptCount < 2) return
        lineVertexBuffer.position(0)
        for (i in 0 until ptCount) {
            val nx = (i + 1) % ptCount
            lineVertexBuffer.put(polyXZ[i * 2]); lineVertexBuffer.put(0.03f); lineVertexBuffer.put(polyXZ[i * 2 + 1])
            lineVertexBuffer.put(polyXZ[nx * 2]); lineVertexBuffer.put(0.03f); lineVertexBuffer.put(polyXZ[nx * 2 + 1])
        }
        lineVertexBuffer.position(0)
        GLES20.glUseProgram(lineProgram)
        GLES20.glUniformMatrix4fv(lineMvpHandle, 1, false, mvpMatrix, 0)
        setColorUniform(lineColorHandle, color, 1f)
        GLES20.glEnableVertexAttribArray(linePosHandle)
        GLES20.glVertexAttribPointer(linePosHandle, 3, GLES20.GL_FLOAT, false, 0, lineVertexBuffer)
        GLES20.glLineWidth(width)
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, ptCount * 2)
        GLES20.glDisableVertexAttribArray(linePosHandle)
        GLES20.glLineWidth(1f)
    }

    /**
     * 绘制中的区域顶点预览：把临时顶点依次连成折线，≥3 点时闭合 + 半透明填充。
     * 顶点数据来自 [com.subei.ros2grindmaster.widget.sbMapCommon.ui.MapAreaEditor]
     * 添加的 `area_temp_` 标记点（见 [TEMP_AREA_MARKER_ID_PREFIX]）。
     */
    fun drawAreaDrawingPreview(points: List<Pair<Float, Float>>, color: Int) {
        if (points.size < 2) return
        fillPolyFromFloatPairs(points)
        val n = points.size
        if (n >= 3) {
            beginColorBatch()
            setColor(color, 0.25f)
            drawPolygonBuffer(n)
        }
        beginLineBatch()
        drawPolygonOutlineBuffer(n, color)
    }

    fun drawAreas(areas: List<SbRenderArea>) {
        if (areas.isEmpty()) return
        for (area in areas) {
            val n = area.points.size
            if (n < 3) continue
            // 每个区域单独重绑 colorProgram：上一个区域的描边已切到 lineProgram，
            // 若不复用 colorProgram，填充会由 lineProgram 用描边色(alpha=1)绘制成不透明色块
            beginColorBatch()

            // 顶点直接从 Double 对填入复用缓冲，避免每帧为每个区域新建两份 Pair 列表
            fillPolyFromDoublePairs(area.points)

            setColor(area.fillColor, 0.5f)
            drawPolygonBuffer(n)

            drawPolygonOutlineBuffer(n, area.color)
        }
    }

    fun drawNavGoal(
        navGoalX: Float,
        navGoalY: Float,
        cameraDistance: Float,
    ) {
        // 屏幕像素恒定（与 drawMarkers 一致）：rCore = 视口高度的 3%
        val rCore = 0.03f * cameraDistance
        beginColorBatch()

        // 目标点光圈为静态（此前按 frameTick 做半径+透明度的呼吸：常驻动画既让目标点一直在跳，
        // 也持续触发重绘。alpha 取原两层呼吸圈叠加后的中值，静态观感与原来平均亮度一致）
        setColor(themeColors.navGoal, 0.45f)
        drawCircleAt(navGoalX, navGoalY, rCore * 1.6f)

        setColor(themeColors.navGoal, 1f)
        val r = rCore * 0.9f
        colorVertexBuffer.position(0)
        colorVertexBuffer.put(navGoalX); colorVertexBuffer.put(0.05f); colorVertexBuffer.put(navGoalY - r)
        colorVertexBuffer.put(navGoalX - r * 0.7f); colorVertexBuffer.put(0.05f); colorVertexBuffer.put(navGoalY + r * 0.7f)
        colorVertexBuffer.put(navGoalX); colorVertexBuffer.put(0.05f); colorVertexBuffer.put(navGoalY + r * 0.3f)
        colorVertexBuffer.put(navGoalX + r * 0.7f); colorVertexBuffer.put(0.05f); colorVertexBuffer.put(navGoalY + r * 0.7f)

        colorVertexBuffer.position(0)
        GLES20.glEnableVertexAttribArray(colorPosHandle)
        GLES20.glVertexAttribPointer(colorPosHandle, 3, GLES20.GL_FLOAT, false, 0, colorVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_FAN, 0, 4)
        GLES20.glDisableVertexAttribArray(colorPosHandle)
    }

    fun drawNavOrigin(
        navOriginX: Float,
        navOriginY: Float,
        cameraDistance: Float,
    ) {
        // 屏幕像素恒定（与 drawMarkers 一致）：rCore = 视口高度的 3%
        val rCore = 0.03f * cameraDistance
        beginColorBatch()

        setColor(themeColors.navOrigin, 0.14f)
        drawCircleAt(navOriginX, navOriginY, rCore * 1.4f)

        setColor(themeColors.navOrigin, 1f)
        drawCircleAt(navOriginX, navOriginY, rCore * 0.6f)

        setColor(themeColors.navOrigin, 1f)
        drawCircleOutlineAt(navOriginX, navOriginY, rCore)
    }

    fun drawNavPath(
        navPath: List<Pair<Double, Double>>,
        cameraDistance: Float,
        segExec: SbNavExecRange? = null,
    ) {
        if (navPath.size < 2) return

        // 路径一律用主题强调色纯色描线（此前执行段按 frameTick 做 alpha 呼吸，
        // 在只有"底色 + 障碍色 + 路径色"的地图上反而干扰"哪条是要走的"的判读）
        val accentColor = themeColors.accent
        // "已走完"的段用完成色（与起点标记同色，语义一致：从起点一路走过来的部分）
        val doneColor = themeColors.accentGreen

        // 本次作业的着色区间（含端点，段号=折线边序号，由 AutoFragment 换算后传入）：
        // [0, from) 与 (to, 末尾] 本次不执行 → 灰；[from, to] 本次执行 → doneTo 之前已完成、
        // 之后待执行。null / 退化 / 整条同色且无完成段时等价于"整条都执行"，走下面单色分支，
        // 绘制调用与改动前完全一致 → 结果逐像素相同。
        val last = navPath.size - 1
        val execFrom = (segExec?.from ?: 0).coerceIn(0, last)
        val execTo = (segExec?.to ?: last).coerceIn(0, last)
        // 已走完的终点（含）；< execFrom 表示还没有走完的段
        val doneEnd = (segExec?.doneTo ?: -1).coerceIn(-1, execTo)
        val split = execFrom > 0 || execTo < last || doneEnd >= execFrom

        if (!split) {
            // 单层实色描线（半宽 2px）。
            // 原先用"白色外描边(半宽 3px) + 主色(半宽 1.5px)"双层垫底，是为了压过与路径同色的
            // 作业区域填充；但无 MSAA 时露出的白边只能按像素取整落地，两侧宽度不等、还会与
            // 底图纹理混色，观感就是"线周围一圈白边/杂色"。既然区域填充已淡到约 12%，直接单层即可。
            strokeNavRibbon(navPath, accentColor, 1f, cameraDistance)
        } else {
            // 按三段边界切成最多 4 段子折线：跳过段(灰) → 完成段(完成色) → 待执行段(强调色)
            // → 跳过段(灰)。相邻子折线端点重叠 1 个点（共享拐点）：子折线的端点在
            // strokeNavRibbon 里按"只有单侧方向"处理，不会在接缝处丢顶点或生成断口。
            // 不做双层垫底：理由同上，多色区分已足够，白边只会引入多余颜色和一圈杂色
            if (execFrom > 0) {
                strokeNavRibbon(navPath.subList(0, execFrom + 1), themeColors.textDim, 1f, cameraDistance)
            }
            if (execTo < last) {
                strokeNavRibbon(navPath.subList(execTo, navPath.size), themeColors.textDim, 1f, cameraDistance)
            }
            if (doneEnd >= execFrom) {
                // 已完成 [from, doneEnd]；待执行 [doneEnd, to]（doneEnd==to 时待执行段为空）
                strokeNavRibbon(navPath.subList(execFrom, doneEnd + 1), doneColor, 1f, cameraDistance)
                if (doneEnd < execTo) {
                    strokeNavRibbon(navPath.subList(doneEnd, execTo + 1), accentColor, 1f, cameraDistance)
                }
            } else {
                strokeNavRibbon(navPath.subList(execFrom, execTo + 1), accentColor, 1f, cameraDistance)
            }
        }

        // 起点/终点标记：绿点、红点各一个实心圆（无环、无方向箭头、无白芯），
        // 屏幕像素恒定（rCore 口径与 drawNavGoal/drawMarkers 一致），
        // 画在路径之上（y=0.05 > 路径的 0.04）。
        // 段范围作业时绿点落在"本次出发点"（execFrom）、红点落在"本次终点"（execTo），
        // 而不是折线首尾 —— 否则选了第 3 段开始，绿点仍挂在第 1 段起点，视觉上等于从第 1 段出发。
        val rCore = 0.03f * cameraDistance
        // 端点 1px 反色细描边的世界尺寸：正交投影下 1px = 2·cameraDistance/视口高度
        // （与 strokeNavRibbon 的像素→世界换算同一口径）
        val viewH = if (viewportHeightPx > 0f) viewportHeightPx else 1080f
        val edgeWorld = 2f * cameraDistance / viewH
        drawPathStart(navPath[execFrom].first.toFloat(), navPath[execFrom].second.toFloat(),
            themeColors.accentGreen, rCore, edgeWorld)
        drawPathEnd(navPath[execTo].first.toFloat(), navPath[execTo].second.toFloat(),
            themeColors.accentRed, rCore, edgeWorld)

        // 中间拐点标记：除起点/终点外，每个拐点画一个实心小圆点。
        // 关键：App 收到的路径是后端按段插值密化的折线（步长 = path_point_density = 0.1m，
        // 坐标取整到 1cm，上限 2000 点），逐点画点会与同色主色线叠成一条粗线 —— 必须先做
        // RDP 收敛出真拐点（见 GrinderUtils.pathCorners）。实心、无白芯，半径随缩放屏幕像素恒定。
        val rDot = rCore * NavEndpointSpec.CORNER_DOT
        if (cornerSrc != navPath) {
            cornerSrc = navPath
            cornerPts = GrinderUtils.pathCorners(navPath)
        }
        val corners = cornerPts
        if (corners.size > 2) {
            beginColorBatch()
            setColor(themeColors.accent, 1f)
            for (i in 1 until corners.size - 1) {
                drawCircleAt(corners[i].first.toFloat(), corners[i].second.toFloat(), rDot)
            }
        }
    }

    /**
     * 覆盖路径起点：绿色实心点 + 1px 反色细描边。
     *
     * 描边用 [SbThemeColors.labelStroke]（明暗两种底图/路径色上都有对比），
     * 先用描边色画大一圈的圆再压实心点，得到无锯齿依赖的细环。
     */
    private fun drawPathStart(x: Float, z: Float, color: Int, rCore: Float, edgeWorld: Float) {
        beginColorBatch()
        setColor(themeColors.labelStroke, 1f)
        drawCircleAt(x, z, rCore * NavEndpointSpec.START_DOT + edgeWorld)
        setColor(color, 1f)
        drawCircleAt(x, z, rCore * NavEndpointSpec.START_DOT)
    }

    /**
     * 覆盖路径终点：红色实心点 + 1px 反色细描边（与起点同一画法，仅半径略小）。
     */
    private fun drawPathEnd(x: Float, z: Float, color: Int, rCore: Float, edgeWorld: Float) {
        beginColorBatch()
        setColor(themeColors.labelStroke, 1f)
        drawCircleAt(x, z, rCore * NavEndpointSpec.END_DOT + edgeWorld)
        setColor(color, 1f)
        drawCircleAt(x, z, rCore * NavEndpointSpec.END_DOT)
    }

    /**
     * 以屏幕像素恒定宽度描出导航折线。
     *
     * 为什么不用 GL_LINE_STRIP + glLineWidth：多数 Android GLES 驱动
     * （GL_ALIASED_LINE_WIDTH_RANGE = [1,1]）会静默把 glLineWidth 钳到 1px，
     * 线宽完全不可控。这里改成把折线展开成有宽度的三角带，宽度只取决于几何，
     * 与设备线宽能力无关。
     *
     * @param halfWidthPx 半宽（屏幕像素）
     */
    private fun strokeNavRibbon(
        navPath: List<Pair<Double, Double>>,
        color: Int,
        alpha: Float,
        cameraDistance: Float,
    ) {
        val n = navPath.size
        if (n < 2) return
        // 2D 正俯视用正交投影，可视世界纵向范围 = 2*cameraDistance（见 SbMapRenderer.updateCamera），
        // 故 1px 对应 2*cameraDistance/viewportHeight 个世界单位。
        val viewH = if (viewportHeightPx > 0f) viewportHeightPx else 1080f
        val pathHalfWidthPx = PathWidthPref.widthPx / 2f
        val halfWorld = pathHalfWidthPx * 2f * cameraDistance / viewH
        // 三角带需要 2 个顶点/点、3 个 float/顶点
        if (n * 6 > colorVertexBuffer.capacity()) return

        beginColorBatch()
        setColor(color, alpha)

        colorVertexBuffer.position(0)
        for (i in 0 until n) {
            val cur = navPath[i]
            val cx = cur.first.toFloat()
            val cz = cur.second.toFloat()

            // 前后段单位方向（端点只有单侧方向）
            var inDx = 0f; var inDz = 0f
            var outDx = 0f; var outDz = 0f
            if (i > 0) {
                val prev = navPath[i - 1]
                inDx = cx - prev.first.toFloat(); inDz = cz - prev.second.toFloat()
                val len = hypot(inDx, inDz)
                if (len > 1e-6f) { inDx /= len; inDz /= len } else { inDx = 0f; inDz = 0f }
            }
            if (i < n - 1) {
                val next = navPath[i + 1]
                outDx = next.first.toFloat() - cx; outDz = next.second.toFloat() - cz
                val len = hypot(outDx, outDz)
                if (len > 1e-6f) { outDx /= len; outDz /= len } else { outDx = 0f; outDz = 0f }
            }

            // 顶点切线：中间点取前后方向之和（拐角处形成斜接），端点取单侧方向
            var tx: Float
            var tz: Float
            if (i > 0 && i < n - 1) { tx = inDx + outDx; tz = inDz + outDz } else if (i < n - 1) {
                tx = outDx; tz = outDz
            } else {
                tx = inDx; tz = inDz
            }
            val tLen = hypot(tx, tz)
            if (tLen < 1e-6f) { tx = if (i < n - 1) outDx else inDx; tz = if (i < n - 1) outDz else inDz }
            else { tx /= tLen; tz /= tLen }

            // 法线（XZ 平面内左转 90°）
            var nx = -tz
            var nz = tx

            // 斜接补偿 1/cos(半转角)，限幅 2.5 倍，避免锐角/掉头处带宽炸开
            if (i > 0 && i < n - 1) {
                val cosHalf = tx * inDx + tz * inDz
                val scale = 1f / cosHalf.coerceAtLeast(0.4f)
                nx *= scale
                nz *= scale
            }

            colorVertexBuffer.put(cx + nx * halfWorld); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(cz + nz * halfWorld)
            colorVertexBuffer.put(cx - nx * halfWorld); colorVertexBuffer.put(0.04f); colorVertexBuffer.put(cz - nz * halfWorld)
        }

        colorVertexBuffer.position(0)
        GLES20.glEnableVertexAttribArray(colorPosHandle)
        GLES20.glVertexAttribPointer(colorPosHandle, 3, GLES20.GL_FLOAT, false, 0, colorVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, n * 2)
        GLES20.glDisableVertexAttribArray(colorPosHandle)
    }

    fun drawTrail(robotTrail: List<Pair<Double, Double>>) {
        if (robotTrail.isEmpty()) return

        lineVertexBuffer.position(0)
        for (point in robotTrail) {
            lineVertexBuffer.put(point.first.toFloat())
            lineVertexBuffer.put(0.02f)
            lineVertexBuffer.put(point.second.toFloat())
        }

        lineVertexBuffer.position(0)
        GLES20.glUseProgram(lineProgram)
        beginLineBatch()

        setColorUniform(lineColorHandle, themeColors.trail, 0.8f)

        GLES20.glEnableVertexAttribArray(linePosHandle)
        GLES20.glVertexAttribPointer(linePosHandle, 3, GLES20.GL_FLOAT, false, 0, lineVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_LINE_STRIP, 0, robotTrail.size)
        GLES20.glDisableVertexAttribArray(linePosHandle)
    }

    // ═══════════════════════════════════════════
    // 内部绘制工具方法
    // ═══════════════════════════════════════════

    private fun beginLineBatch() {
        Matrix.setIdentityM(modelMatrix, 0)
        Matrix.multiplyMM(mvpMatrix, 0, viewMatrix, 0, modelMatrix, 0)
        Matrix.multiplyMM(mvpMatrix, 0, projectionMatrix, 0, mvpMatrix, 0)
        GLES20.glUniformMatrix4fv(lineMvpHandle, 1, false, mvpMatrix, 0)
    }

    private fun beginColorBatch() {
        GLES20.glUseProgram(colorProgram)
        Matrix.setIdentityM(modelMatrix, 0)
        Matrix.multiplyMM(mvpMatrix, 0, viewMatrix, 0, modelMatrix, 0)
        Matrix.multiplyMM(mvpMatrix, 0, projectionMatrix, 0, mvpMatrix, 0)
        GLES20.glUniformMatrix4fv(colorMvpHandle, 1, false, mvpMatrix, 0)
    }

    fun setColor(color: Int, alpha: Float) {
        setColorUniform(colorColorHandle, color, alpha)
    }

    /** 以指定世界坐标位置绘制填充圆（使用 COLOR_PROGRAM） */
    fun drawCircleAt(x: Float, z: Float, radius: Float, y: Float = 0.05f) {
        val segments = 12
        colorVertexBuffer.position(0)
        colorVertexBuffer.put(x); colorVertexBuffer.put(y); colorVertexBuffer.put(z)

        // GL_TRIANGLE_FAN 不会把最后一个顶点自动连回第一个顶点：以圆心为扇心的圆必须
        // 多写一个与 0° 重合的顶点（i in 0..segments）补齐闭合三角形，否则会缺
        // 360/segments 的一个扇形（表现为"吃豆人"缺口）。
        for (i in 0..segments) {
            val angle = (i * 2 * PI / segments).toFloat()
            colorVertexBuffer.put(x + radius * cos(angle.toDouble()).toFloat())
            colorVertexBuffer.put(y)
            colorVertexBuffer.put(z + radius * sin(angle.toDouble()).toFloat())
        }

        colorVertexBuffer.position(0)
        GLES20.glEnableVertexAttribArray(colorPosHandle)
        GLES20.glVertexAttribPointer(colorPosHandle, 3, GLES20.GL_FLOAT, false, 0, colorVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_FAN, 0, segments + 2)
        GLES20.glDisableVertexAttribArray(colorPosHandle)
    }

    /** 以指定世界坐标位置绘制圆轮廓（使用 LINE_PROGRAM；默认白色，可指定主题色） */
    private fun drawCircleOutlineAt(x: Float, z: Float, radius: Float, color: Int = 0xFFFFFFFF.toInt()) {
        val segments = 24
        lineVertexBuffer.position(0)

        for (i in 0 until segments) {
            val angle = (i * 2 * PI / segments).toFloat()
            val nextAngle = ((i + 1) * 2 * PI / segments).toFloat()

            lineVertexBuffer.put(x + radius * cos(angle.toDouble()).toFloat())
            lineVertexBuffer.put(0.05f)
            lineVertexBuffer.put(z + radius * sin(angle.toDouble()).toFloat())
            lineVertexBuffer.put(x + radius * cos(nextAngle.toDouble()).toFloat())
            lineVertexBuffer.put(0.05f)
            lineVertexBuffer.put(z + radius * sin(nextAngle.toDouble()).toFloat())
        }

        lineVertexBuffer.position(0)
        GLES20.glUseProgram(lineProgram)

        GLES20.glUniformMatrix4fv(lineMvpHandle, 1, false, mvpMatrix, 0)

        setColorUniform(lineColorHandle, color, 1f)

        GLES20.glEnableVertexAttribArray(linePosHandle)
        GLES20.glVertexAttribPointer(linePosHandle, 3, GLES20.GL_FLOAT, false, 0, lineVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, segments * 2)
        GLES20.glDisableVertexAttribArray(linePosHandle)
    }

    /** 以 [polyXZ] 中的前 [ptCount] 个顶点绘制填充多边形（COLOR_PROGRAM） */
    private fun drawPolygonBuffer(ptCount: Int, y: Float = 0.03f) {
        if (ptCount < 3) return

        colorVertexBuffer.position(0)
        for (i in 0 until ptCount) {
            colorVertexBuffer.put(polyXZ[i * 2])
            colorVertexBuffer.put(y)
            colorVertexBuffer.put(polyXZ[i * 2 + 1])
        }

        colorVertexBuffer.position(0)
        GLES20.glEnableVertexAttribArray(colorPosHandle)
        GLES20.glVertexAttribPointer(colorPosHandle, 3, GLES20.GL_FLOAT, false, 0, colorVertexBuffer)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_FAN, 0, ptCount)
        GLES20.glDisableVertexAttribArray(colorPosHandle)
    }

    /** 以 [polyXZ] 中的前 [ptCount] 个顶点绘制轮廓（主描边 + 半透明辉光，LINE_PROGRAM） */
    private fun drawPolygonOutlineBuffer(ptCount: Int, color: Int) {
        if (ptCount < 2) return

        lineVertexBuffer.position(0)
        for (i in 0 until ptCount) {
            val nx = (i + 1) % ptCount
            lineVertexBuffer.put(polyXZ[i * 2]); lineVertexBuffer.put(0.03f); lineVertexBuffer.put(polyXZ[i * 2 + 1])
            lineVertexBuffer.put(polyXZ[nx * 2]); lineVertexBuffer.put(0.03f); lineVertexBuffer.put(polyXZ[nx * 2 + 1])
        }

        lineVertexBuffer.position(0)
        GLES20.glUseProgram(lineProgram)

        GLES20.glUniformMatrix4fv(lineMvpHandle, 1, false, mvpMatrix, 0)

        // 主描边
        setColorUniform(lineColorHandle, color, 1f)
        GLES20.glEnableVertexAttribArray(linePosHandle)
        GLES20.glVertexAttribPointer(linePosHandle, 3, GLES20.GL_FLOAT, false, 0, lineVertexBuffer)
        GLES20.glLineWidth(3f)
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, ptCount * 2)
        GLES20.glDisableVertexAttribArray(linePosHandle)

        // 半透明辉光
        setColorUniform(lineColorHandle, color, 0.3f)
        GLES20.glEnableVertexAttribArray(linePosHandle)
        GLES20.glVertexAttribPointer(linePosHandle, 3, GLES20.GL_FLOAT, false, 0, lineVertexBuffer)
        GLES20.glLineWidth(8f)
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, ptCount * 2)
        GLES20.glDisableVertexAttribArray(linePosHandle)
        GLES20.glLineWidth(1f)
    }
}
