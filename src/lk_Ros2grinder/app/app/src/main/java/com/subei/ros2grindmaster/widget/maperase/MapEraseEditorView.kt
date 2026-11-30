package com.subei.ros2grindmaster.widget.maperase

import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.Rect
import android.graphics.RectF
import android.util.AttributeSet
import android.view.MotionEvent
import android.view.View
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.mapThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.sp
import java.util.Base64
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * 地图改图编辑器：加载当前地图栅格，提供三种模式——
 *  - 擦除：按住拖动，圆形橡皮滑过的【障碍】格被整格涂成底色，一擦即消失；
 *  - 设置障碍（画线）：按住拖动，像画笔一样沿手指轨迹把【空闲/未知】格涂成
 *    1 格宽的连续障碍线（相邻触点间插值 + 对角补格，格子始终边缘相邻、不断线）；
 *    未知格恒可涂（未知→障碍是更保守的改法），提交时自动带 erase_unknown；
 *  - 移动：单指拖动看地图，不会误改。
 *
 * 双指始终用于缩放/移动；撤销按段（手指一次拖动）；保存时把"被擦格子/被涂障碍格子"
 * 分别按行合并成矩形提交后端 /map/erase（erase shapes + paint_rects 一次调用）。
 * 格子状态三态：原样 / 已擦(→底色) / 已涂障碍(→障碍色)，互斥且支持交叉反悔。
 */
class MapEraseEditorView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    companion object {
        const val TOOL_ERASE = 0
        const val TOOL_MOVE = 1
        const val TOOL_PAINT = 2

        const val DEFAULT_BRUSH_DIAMETER_M = 0.6f
        const val MIN_BRUSH_DIAMETER_M = 0.1f
        const val MAX_BRUSH_DIAMETER_M = 3.0f
        const val BRUSH_STEP_M = 0.2f

        private const val MIN_SCALE = 0.02f     // 每索引(格)最小像素
        private const val MAX_SCALE = 220f      // 每索引(格)最大像素
        // 单次编辑的格子预算：超过则先整数倍降采样再编辑，不再拒绝加载
        // （底图 ARGB_8888 每格 4 字节，800 万格约 32MB，留足解码与缓存余量）
        private const val MAX_CELLS = 8_000_000

        /** 障碍占据在 occupancy 字节中的数值（与后端 pgm 0=黑 对应） */
        private const val OCC_OCCUPIED = 100

        /** 格子相对原图的三态 */
        private const val STATE_BASE = 0
        private const val STATE_ERASED = 1
        private const val STATE_PAINTED = 2

        private const val GESTURE_NONE = 0
        private const val GESTURE_ERASE = 1
        private const val GESTURE_MOVE = 2
        private const val GESTURE_PINCH = 3
        private const val GESTURE_PAINT = 4
    }

    /** 状态回调 */
    interface Listener {
        fun onMapLoaded(ok: Boolean, message: String?)
        fun onChanged(erasedCells: Int, paintedCells: Int, canUndo: Boolean)
    }

    var listener: Listener? = null

    // ═══════════════════════════════════════════════════════════
    //  地图几何 / 数据
    // ═══════════════════════════════════════════════════════════

    private var mapW = 0
    private var mapH = 0
    private var resolution = 0.05
    private var originX = 0.0
    private var originY = 0.0
    private var rawBytes: ByteArray? = null

    private var baseBitmap: Bitmap? = null

    /** 擦除时是否连未知(255)一起擦成底色；涂障恒允许未知（未知涂成障碍是更保守的改法） */
    private var eraseUnknown = false

    /** 当前工具：擦除 / 移动 / 设置障碍 */
    var toolMode = TOOL_ERASE
        private set

    /** 橡皮直径（米） */
    var brushDiameterMeters = DEFAULT_BRUSH_DIAMETER_M
        private set

    val hasMap: Boolean get() = baseBitmap != null && mapW > 0 && mapH > 0

    // ═══════════════════════════════════════════════════════════
    //  修改记录（相对原图的三态集合）
    //  - erased:  原障碍 → 已擦成底色
    //  - painted: 原空闲/未知 → 已涂成障碍
    //  - strokes: 每段手指拖动各自的变化，供逐段撤销（cells + 变化前状态）
    // ═══════════════════════════════════════════════════════════

    private val erased = HashSet<Int>()
    private val painted = HashSet<Int>()

    private data class Stroke(val cells: IntArray, val before: ByteArray)

    private val strokes = ArrayList<Stroke>()
    private var curCells: ArrayList<Int>? = null
    private var curBefore: ArrayList<Byte>? = null
    private var curSeen: HashSet<Int>? = null

    val eraseCellCount: Int get() = erased.size
    val paintCellCount: Int get() = painted.size
    val canUndo: Boolean get() = strokes.isNotEmpty()

    // ═══════════════════════════════════════════════════════════
    //  视口变换：屏幕 px = tx + 索引 * scale
    // ═══════════════════════════════════════════════════════════

    private var scale = 1f
    private var tx = 0f
    private var ty = 0f
    private var fittedOnce = false

    // ═══════════════════════════════════════════════════════════
    //  触摸
    // ═══════════════════════════════════════════════════════════

    private val pointers = HashMap<Int, FloatArray>() // pointerId -> [x,y]
    private var activeId = -1
    private var gesture = GESTURE_NONE
    private var lastX = 0f
    private var lastY = 0f

    private var pinchBaseDist = 1f
    private var pinchBaseMidX = 0f
    private var pinchBaseMidY = 0f
    private var pinchBaseTx = 0f
    private var pinchBaseTy = 0f
    private var pinchBaseScale = 1f

    /** 画笔光标（最后落笔位置） */
    private var cursorX = -1f
    private var cursorY = -1f
    private var cursorVisible = false

    /** 画线模式（障碍）本段上一个采样点（格坐标），NaN 表示本段尚未落笔 */
    private var strokeLastI = Float.NaN
    private var strokeLastJ = Float.NaN

    private var busyLoading = false

    /**
     * 主题变更监听：跟随深浅主题重建底图（颜色跟随深浅主题；改动格保持底色/障碍色）。
     * 随 View 附着/分离注册与注销——ThemeManager 是单例，若只注册不移除会长期持有已销毁的 View。
     */
    private val themeListener: () -> Unit = {
        if (hasMap) {
            rebuildBaseBitmap()
            invalidate()
        }
    }

    init {
        isClickable = true
        isFocusable = true
    }

    override fun onAttachedToWindow() {
        super.onAttachedToWindow()
        // 先移除再注册，避免重复附着时累积重复回调
        ThemeManager.removeChangeListener(themeListener)
        ThemeManager.addChangeListener(themeListener)
    }

    override fun onDetachedFromWindow() {
        ThemeManager.removeChangeListener(themeListener)
        super.onDetachedFromWindow()
    }

    // ═══════════════════════════════════════════════════════════
    //  对外 API
    // ═══════════════════════════════════════════════════════════

    fun setToolMode(mode: Int) {
        if (mode != TOOL_ERASE && mode != TOOL_MOVE && mode != TOOL_PAINT) return
        if (mode == toolMode) return
        toolMode = mode
        if (mode == TOOL_MOVE) {
            cursorVisible = false
        }
        invalidate()
    }

    fun setBrushDiameterMeters(d: Float) {
        brushDiameterMeters = d.coerceIn(MIN_BRUSH_DIAMETER_M, MAX_BRUSH_DIAMETER_M)
        invalidate()
    }

    fun setEraseUnknown(enabled: Boolean) {
        if (eraseUnknown == enabled) return
        eraseUnknown = enabled
        // 只影响后续操作；已改动的格子保持原样
    }

    fun zoomBy(factor: Float) {
        if (!hasMap || width <= 0) return
        val ns = (scale * factor).coerceIn(MIN_SCALE, MAX_SCALE)
        if (abs(ns - scale) < 1e-4f) return
        val ratio = ns / scale
        scale = ns
        val cx = width / 2f
        val cy = height / 2f
        tx = cx - (cx - tx) * ratio
        ty = cy - (cy - ty) * ratio
        invalidate()
    }

    /** 撤销最近一段改动（手指一次拖动的范围） */
    fun undo(): Boolean {
        if (strokes.isEmpty()) return false
        val s = strokes.removeAt(strokes.size - 1)
        val cells = s.cells
        val before = s.before
        for (i in cells.indices) {
            val idx = cells[i]
            erased.remove(idx)
            painted.remove(idx)
            when (before[i].toInt()) {
                STATE_ERASED -> erased.add(idx)
                STATE_PAINTED -> painted.add(idx)
            }
            paintCellState(idx) // 只恢复这一段格子，避免整图重建
        }
        notifyChanged()
        invalidate()
        return true
    }

    /** 按当前 erased/painted 集合把单个格子刷到底图上 */
    private fun paintCellState(idx: Int) {
        val bmp = baseBitmap ?: return
        if (idx < 0 || idx >= mapW * mapH) return
        val color = when {
            erased.contains(idx) -> bgColor()
            painted.contains(idx) -> occColor()
            else -> baseColorOf(cellValueAt(idx))
        }
        bmp.setPixel(idx % mapW, idx / mapW, color)
    }

    /** 清空全部改动 */
    fun clearAll() {
        if (erased.isEmpty() && painted.isEmpty() && strokes.isEmpty()) return
        erased.clear()
        painted.clear()
        strokes.clear()
        curCells = null
        curBefore = null
        curSeen = null
        rebuildBaseBitmap()
        notifyChanged()
        invalidate()
    }

    /**
     * 组装"擦除"形状列表：把被擦格子按【行】合并成连续列段，每段生成一个 rect。
     */
    fun buildShapesBody(): List<LinkedHashMap<String, Any>> =
        mergeCellsToRects(erased)

    /**
     * 组装"设置障碍"矩形列表：把被涂障碍格子按【行】合并成连续列段。
     */
    fun buildPaintRectsBody(): List<LinkedHashMap<String, Any>> =
        mergeCellsToRects(painted)

    /** 被涂障碍的格子里是否含原"未知"格 —— 提交时据此决定后端的 erase_unknown */
    fun paintTouchedUnknown(): Boolean {
        for (idx in painted) if (cellValueAt(idx) == -1) return true
        return false
    }

    /** 把格子集合按行合并为世界坐标 rect（与后端 floor 语义对齐） */
    private fun mergeCellsToRects(cells: Collection<Int>): List<LinkedHashMap<String, Any>> {
        val out = ArrayList<LinkedHashMap<String, Any>>()
        if (!hasMap || cells.isEmpty()) return out

        val byRow = HashMap<Int, ArrayList<Int>>()
        for (idx in cells) {
            val row = idx / mapW
            val col = idx - row * mapW
            byRow.getOrPut(row) { ArrayList() }.add(col)
        }

        // 边界内缩量：后端按 floor((x-ox)/res) / floor((...)/res + 1e-6) 反算原生格，
        // 取原生格的 1e-3 作为内缩（远大于后端 1e-6 的微调、远小于一格），
        // 保证左右/上下边界都稳稳落在目标格内，不会因浮点误差多吃一格。
        val eps = resolution * 1e-3
        for ((row, cols) in byRow) {
            cols.sort()
            var runStart = cols[0]
            var prev = runStart
            for (k in 1..cols.size) {
                val c = if (k < cols.size) cols[k] else Int.MAX_VALUE
                if (c != prev + 1) {
                    // 行 row 上 [runStart, prev] 连续 → 一个矩形
                    val c0 = runStart
                    val c1 = prev
                    val x0 = originX + c0 * resolution + eps
                    val x1 = originX + (c1 + 1) * resolution - eps
                    // 行 row：图像顶部世界 y = originY + (mapH-1)*res
                    val yTop = originY + (mapH - 1) * resolution - row * resolution - eps
                    val yBottom = originY + (mapH - 1) * resolution - (row + 1) * resolution + eps
                    out.add(LinkedHashMap<String, Any>().apply {
                        put("type", "rect")
                        put("x0", x0)
                        put("y0", yBottom)
                        put("x1", x1)
                        put("y1", yTop)
                    })
                    runStart = c
                }
                prev = c
            }
        }
        return out
    }

    fun release() {
        baseBitmap?.recycle()
        baseBitmap = null
        rawBytes = null
        erased.clear()
        painted.clear()
        strokes.clear()
        curCells = null
        curBefore = null
        curSeen = null
    }

    /**
     * 加载地图栅格数据并异步构建底图。解码在后台线程完成。
     */
    fun loadGrid(data: SbGridMapData?) {
        if (data == null || !data.available) {
            listener?.onMapLoaded(false, "地图数据不可用")
            return
        }
        if (data.width <= 0 || data.height <= 0) {
            listener?.onMapLoaded(false, "地图尺寸无效")
            return
        }
        if (busyLoading) return
        busyLoading = true

        Thread {
            try {
                val decoded = Base64.getDecoder().decode(data.data)
                val size = data.width * data.height
                if (decoded.size < size) {
                    postMapLoaded(false, "地图数据不完整")
                    return@Thread
                }

                // 超出编辑预算的栅格不拒绝：按 scale×scale 块保守降采样后再编辑，
                // 语义与后端 fit_occupancy_size 一致（块内有障碍→100，否则有空闲→0，其余→未知）。
                // 世界坐标用降采样后的 resolution/originY 反算，提交的 rect 仍与后端对齐。
                var w = data.width
                var h = data.height
                var res = data.resolution
                var oy = data.originY
                val bytes: ByteArray
                val n = data.width.toLong() * data.height
                if (n > MAX_CELLS) {
                    val scale = downsampleScale(n)
                    val ds = downsampleGrid(decoded, data.width, data.height, scale)
                    if (ds == null) {
                        postMapLoaded(false, "地图尺寸无效")
                        return@Thread
                    }
                    w = ds.width
                    h = ds.height
                    res = data.resolution * scale
                    // 行 0 对齐原图顶部：originY 必须随降采样平移，
                    // 否则世界坐标会整体错行（与后端 origin_y_ds 同一公式）
                    oy = data.originY + (data.height - 1) * data.resolution - (h - 1) * res
                    bytes = ds.bytes
                } else {
                    bytes = if (decoded.size == size) decoded else decoded.copyOfRange(0, size)
                }
                post {
                    mapW = w
                    mapH = h
                    resolution = res
                    originX = data.originX
                    originY = oy
                    rawBytes = bytes
                    erased.clear()
                    painted.clear()
                    strokes.clear()
                    curCells = null
                    curBefore = null
                    curSeen = null
                    cursorVisible = false
                    fittedOnce = false
                    busyLoading = false
                    rebuildBaseBitmap()
                    fitToMap()
                    invalidate()
                    notifyChanged()
                    listener?.onMapLoaded(true, null)
                }
            } catch (e: OutOfMemoryError) {
                postMapLoaded(false, "地图数据过大，设备内存不足")
            } catch (e: Exception) {
                postMapLoaded(false, "地图解码失败: ${e.message ?: "未知错误"}")
            }
        }.start()
    }

    private fun postMapLoaded(ok: Boolean, msg: String) {
        post {
            busyLoading = false
            listener?.onMapLoaded(ok, msg)
        }
    }

    /** 降采样后的栅格（格数已压到 [MAX_CELLS] 内） */
    private class DownsampledGrid(val bytes: ByteArray, val width: Int, val height: Int)

    /** 取满足 w*h/scale² ≤ MAX_CELLS 的最小整数降采样倍数（至少 2） */
    private fun downsampleScale(n: Long): Int {
        var s = ceil(sqrt(n.toDouble() / MAX_CELLS)).toInt()
        if (s < 2) s = 2
        return s
    }

    /**
     * 按 scale×scale 块保守降采样：
     * 块内有任意障碍 → 100；否则有空闲 → 0；其余全未知 → -1(255)。
     * 与后端 fit_occupancy_size 同语义，保证改图粒度与后端原有的降采样一致。
     */
    private fun downsampleGrid(src: ByteArray, w: Int, h: Int, scale: Int): DownsampledGrid? {
        val nw = w / scale
        val nh = h / scale
        if (nw < 1 || nh < 1) return null
        val out = ByteArray(nw * nh)
        for (ry in 0 until nh) {
            val yEnd = (ry + 1) * scale
            val outRow = ry * nw
            for (rx in 0 until nw) {
                val x0 = rx * scale
                var occupied = false
                var free = false
                var y = ry * scale
                while (y < yEnd && !occupied) {
                    val base = y * w + x0
                    var k = 0
                    while (k < scale) {
                        val v = src[base + k].toInt() and 0xFF
                        if (v == OCC_OCCUPIED) {
                            occupied = true
                            break
                        }
                        if (v == 0) free = true
                        k++
                    }
                    y++
                }
                out[outRow + rx] = when {
                    occupied -> OCC_OCCUPIED.toByte()
                    free -> 0.toByte()
                    else -> (-1).toByte()
                }
            }
        }
        return DownsampledGrid(out, nw, nh)
    }

    // ═══════════════════════════════════════════════════════════
    //  底图构建
    //  - 原始格按 rawBytes 上色（空闲/未知=底色，障碍=障碍色）
    //  - erased 格整格涂底色、painted 格整格涂障碍色 → 所见即所得，无半透明残留
    // ═══════════════════════════════════════════════════════════

    private fun baseColorOf(v: Int): Int {
        val theme = mapThemeColors()
        return when {
            v == -1 -> theme.bg
            v == 0 -> theme.bg
            else -> theme.occupied
        }
    }

    private fun bgColor(): Int {
        val bg = mapThemeColors().bg
        return (0xFF shl 24) or (bg and 0xFFFFFF)
    }

    private fun occColor(): Int {
        val occ = mapThemeColors().occupied
        return (0xFF shl 24) or (occ and 0xFFFFFF)
    }

    private fun rebuildBaseBitmap() {
        val bytes = rawBytes ?: return
        val w = mapW
        val h = mapH
        if (w <= 0 || h <= 0) return
        // 配色必须在循环外取一次：mapThemeColors() 每次调用都会 new 两个 SbThemeColors
        // （fromThemeColors 分配 + copy 分配），放在逐格分支里就是千万次分配
        val theme = mapThemeColors()
        val cellBg = theme.bg
        val cellOcc = theme.occupied
        // 逐行写入：只为一行分配 Int 缓冲，避免整幅 IntArray(w*h) 再占 4 字节/格的峰值内存
        val row = IntArray(w)
        val bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        for (r in 0 until h) {
            val off = r * w
            for (c in 0 until w) {
                val bv = bytes[off + c].toInt() and 0xFF
                val v = if (bv > 127) bv - 256 else bv
                row[c] = if (v == -1 || v == 0) cellBg else cellOcc
            }
            bmp.setPixels(row, 0, w, 0, r, w, 1)
        }
        val bg = (0xFF shl 24) or (cellBg and 0xFFFFFF)
        for (idx in erased) bmp.setPixel(idx % w, idx / w, bg)
        val occ = (0xFF shl 24) or (cellOcc and 0xFFFFFF)
        for (idx in painted) bmp.setPixel(idx % w, idx / w, occ)
        baseBitmap?.recycle()
        // 必须是可变位图，改图时才能 setPixel
        baseBitmap = bmp
    }

    private fun notifyChanged() {
        listener?.onChanged(erased.size, painted.size, strokes.isNotEmpty())
    }

    // ═══════════════════════════════════════════════════════════
    //  格子判定（镜像后端 erase_map_pgm 的 floor / 数值语义）
    // ═══════════════════════════════════════════════════════════

    private fun cellValue(col: Int, row: Int): Int {
        val b = rawBytes?.get(row * mapW + col)?.toInt() ?: return 0
        val bv = b and 0xFF
        return if (bv > 127) bv - 256 else bv
    }

    private fun cellValueAt(idx: Int): Int {
        val b = rawBytes?.get(idx)?.toInt() ?: return 0
        val bv = b and 0xFF
        return if (bv > 127) bv - 256 else bv
    }

    /** 擦除目标：障碍；勾"连未知"时含未知 */
    private fun isEraseTarget(col: Int, row: Int): Boolean {
        val v = cellValue(col, row)
        return v == OCC_OCCUPIED || (eraseUnknown && v == -1)
    }

    /** 涂障碍目标：空闲 + 未知（未知涂成障碍更保守，恒允许；障碍格不重复涂） */
    private fun isPaintTarget(col: Int, row: Int): Boolean {
        val v = cellValue(col, row)
        return v == 0 || v == -1
    }

    // ═══════════════════════════════════════════════════════════
    //  布局 / 适配
    // ═══════════════════════════════════════════════════════════

    override fun onSizeChanged(w: Int, h: Int, oldw: Int, oldh: Int) {
        super.onSizeChanged(w, h, oldw, oldh)
        if (hasMap && !fittedOnce && w > 0 && h > 0) fitToMap()
    }

    private fun fitToMap() {
        if (!hasMap || width <= 0 || height <= 0) return
        val pad = dp(10f)
        // 整图完整可见并居中，边距紧凑
        val s = min(
            (width - pad * 2) / mapW,
            (height - pad * 2) / mapH
        ).coerceIn(MIN_SCALE, MAX_SCALE)
        scale = s
        tx = (width - mapW * s) / 2f
        ty = (height - mapH * s) / 2f
        fittedOnce = true
        invalidate()
    }

    // ═══════════════════════════════════════════════════════════
    //  绘制
    // ═══════════════════════════════════════════════════════════

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val theme = mapThemeColors()
        val ui = ThemeManager.currentColors
        canvas.drawColor(theme.bg)

        if (!hasMap) {
            val p = Paint(Paint.ANTI_ALIAS_FLAG)
            p.color = ui.textSecondary
            p.textSize = sp(14f)
            val text = if (busyLoading) "正在加载地图..." else "请选择一张地图开始改图"
            val tw = p.measureText(text)
            canvas.drawText(text, (width - tw) / 2f, height / 2f, p)
            return
        }

        drawBaseMap(canvas)
        if (scale >= 22f) drawGrid(canvas)

        // 画笔光标：半透明填充 + 描边 + 中心点，直观显示实际影响范围
        if (cursorVisible && (toolMode == TOOL_ERASE || toolMode == TOOL_PAINT)) {
            val accent = if (toolMode == TOOL_ERASE) ui.accentCyan else ui.accentRed
            if (toolMode == TOOL_ERASE) {
                // 橡皮擦：圆盘 = 实际笔刷直径
                val radiusPx = (brushDiameterMeters / 2f / resolution.toFloat()) * scale
                cursorFill.color = (accent and 0xFFFFFF) or 0x4D000000.toInt() // 约 30% 透明填充
                canvas.drawCircle(cursorX, cursorY, radiusPx, cursorFill)
                cursorStroke.color = accent
                canvas.drawCircle(cursorX, cursorY, radiusPx, cursorStroke)
                cursorDot.color = accent
                canvas.drawCircle(cursorX, cursorY, dp(2.5f), cursorDot)
            } else {
                // 画线：1 格宽细线，准星套住当前格子（缩小时限最小可见半径）
                val radiusPx = max(0.5f * scale, dp(4f))
                cursorStroke.color = accent
                canvas.drawCircle(cursorX, cursorY, radiusPx, cursorStroke)
                cursorDot.color = accent
                canvas.drawCircle(cursorX, cursorY, dp(2.5f), cursorDot)
            }
        }
    }

    /** 放大到能看清格子时画浅网格参考线（仅可视范围内） */
    private fun drawGrid(canvas: Canvas) {
        val s = scale
        val left = (0f - tx) / s
        val top = (0f - ty) / s
        val right = (width - tx) / s
        val bottom = (height - ty) / s
        if (right < 0 || bottom < 0 || left > mapW || top > mapH) return
        val c0 = max(0, floor(left).toInt())
        val c1 = min(mapW, ceil(right).toInt())
        val r0 = max(0, floor(top).toInt())
        val r1 = min(mapH, ceil(bottom).toInt())
        if (c1 - c0 > 200 || r1 - r0 > 200) return // 格太多时不画，避免开销
        gridPaint.color = if (ThemeManager.isDarkMode) 0x0FFFFFFF else 0x0D000000
        val t = max(0f, ty)
        val b = min(height.toFloat(), ty + mapH * s)
        val l = max(0f, tx)
        val r = min(width.toFloat(), tx + mapW * s)
        for (c in c0..c1) {
            val x = tx + c * s
            if (x in l..r) canvas.drawLine(x, t, x, b, gridPaint)
        }
        for (row in r0..r1) {
            val y = ty + row * s
            if (y in t..b) canvas.drawLine(l, y, r, y, gridPaint)
        }
    }

    private fun drawBaseMap(canvas: Canvas) {
        val bmp = baseBitmap ?: return
        val s = scale
        val i0 = (0f - tx) / s
        val i1 = (width - tx) / s
        val j0 = (0f - ty) / s
        val j1 = (height - ty) / s
        if (i0 >= mapW || i1 <= 0 || j0 >= mapH || j1 <= 0) return

        val srcL = max(0, floor(i0).toInt())
        val srcR = min(mapW, ceil(i1).toInt())
        val srcT = max(0, floor(j0).toInt())
        val srcB = min(mapH, ceil(j1).toInt())
        if (srcR <= srcL || srcB <= srcT) return

        val src = Rect(srcL, srcT, srcR, srcB)
        val dst = RectF(tx + srcL * s, ty + srcT * s, tx + srcR * s, ty + srcB * s)
        canvas.drawBitmap(bmp, src, dst, bitmapPaint)
    }

    // ═══════════════════════════════════════════════════════════
    //  触摸：单指 = 当前模式的画笔/拖动；双指 = 缩放/移动
    // ═══════════════════════════════════════════════════════════

    override fun onTouchEvent(event: MotionEvent): Boolean {
        if (!hasMap || busyLoading) return true
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                activeId = event.getPointerId(0)
                pointers[activeId] = floatArrayOf(event.x, event.y)
                lastX = event.x
                lastY = event.y
                if (toolMode == TOOL_ERASE) {
                    beginStroke(true)
                } else if (toolMode == TOOL_PAINT) {
                    beginStroke(false)
                } else {
                    gesture = GESTURE_MOVE
                    cursorVisible = false
                }
                invalidate()
                return true
            }
            MotionEvent.ACTION_POINTER_DOWN -> {
                val idx = event.actionIndex
                val id = event.getPointerId(idx)
                pointers[id] = floatArrayOf(event.getX(idx), event.getY(idx))
                if (pointers.size == 2) {
                    commitStroke()
                    cursorVisible = false
                    beginPinch()
                }
                invalidate()
                return true
            }
            MotionEvent.ACTION_MOVE -> {
                for (p in 0 until event.pointerCount) {
                    pointers[event.getPointerId(p)] = floatArrayOf(event.getX(p), event.getY(p))
                }
                if (pointers.size >= 2 && gesture == GESTURE_PINCH) {
                    doPinch()
                } else {
                    val pi = event.findPointerIndex(activeId)
                    if (pi >= 0) {
                        val x = event.getX(pi)
                        val y = event.getY(pi)
                        when (gesture) {
                            GESTURE_ERASE -> strokeAt(x, y)
                            GESTURE_PAINT -> paintLineTo(x, y)
                            GESTURE_MOVE -> {
                                tx += x - lastX
                                ty += y - lastY
                                lastX = x
                                lastY = y
                            }
                        }
                    }
                }
                invalidate()
                return true
            }
            MotionEvent.ACTION_POINTER_UP -> {
                val idx = event.actionIndex
                pointers.remove(event.getPointerId(idx))
                if (pointers.size == 1) {
                    // 双指缩放到剩一指 → 回到单指手势
                    val id = pointers.keys.first()
                    val pos = pointers[id]
                    if (pos != null) {
                        activeId = id
                        lastX = pos[0]
                        lastY = pos[1]
                        if (toolMode == TOOL_ERASE) {
                            beginStroke(true)
                        } else if (toolMode == TOOL_PAINT) {
                            beginStroke(false)
                        } else {
                            gesture = GESTURE_MOVE
                            cursorVisible = false
                        }
                    }
                }
                invalidate()
                return true
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                commitStroke()
                pointers.clear()
                activeId = -1
                gesture = GESTURE_NONE
                invalidate()
                return true
            }
        }
        return super.onTouchEvent(event)
    }

    private fun beginStroke(eraseBrush: Boolean) {
        gesture = if (eraseBrush) GESTURE_ERASE else GESTURE_PAINT
        curCells = ArrayList()
        curBefore = ArrayList()
        curSeen = HashSet()
        strokeLastI = Float.NaN
        strokeLastJ = Float.NaN
        if (eraseBrush) strokeAt(lastX, lastY)
        else paintLineTo(lastX, lastY)
    }

    private fun commitStroke() {
        val cells = curCells
        val before = curBefore
        if (cells != null && before != null && cells.isNotEmpty()) {
            strokes.add(Stroke(cells.toIntArray(), before.toByteArray()))
            notifyChanged()
        }
        curCells = null
        curBefore = null
        curSeen = null
    }

    /**
     * 擦除模式：在屏幕坐标 (sx, sy) 处把橡皮圆内的格子更新——
     * 障碍→底色；划过已涂障碍格则恢复原图（反悔涂障）。
     */
    private fun strokeAt(sx: Float, sy: Float) {
        cursorX = sx
        cursorY = sy
        cursorVisible = true

        val centerI = (sx - tx) / scale
        val centerJ = (sy - ty) / scale
        val ri = (brushDiameterMeters / 2f) / resolution
        if (ri <= 0f || !hasMap) return

        val c0 = floor(centerI - ri).toInt()
        val c1 = floor(centerI + ri).toInt()
        val r0 = floor(centerJ - ri).toInt()
        val r1 = floor(centerJ + ri).toInt()
        val r2 = ri * ri
        var changed = false

        for (row in max(0, r0) until min(mapH, r1 + 1)) {
            for (col in max(0, c0) until min(mapW, c1 + 1)) {
                val di = col - centerI
                val dj = row - centerJ
                if (di * di + dj * dj > r2) continue
                if (applyCell(col, row, true)) changed = true
            }
        }
        if (changed) {
            notifyChanged()
            invalidate()
        }
    }

    /**
     * 画线模式（障碍）：从本段上一个采样点到 (sx, sy) 沿轨迹逐格涂障碍。
     * 相邻触点间按 0.4 格步长插值（每轴最多差 1 格），斜向跨格时补一格正交格，
     * 保证结果是 4 连通（边缘相邻）的连续线，而非只对角相接的断续阶梯。
     */
    private fun paintLineTo(sx: Float, sy: Float) {
        cursorX = sx
        cursorY = sy
        cursorVisible = true
        if (!hasMap) return

        val ci = (sx - tx) / scale
        val cj = (sy - ty) / scale
        var changed = false
        if (strokeLastI.isNaN()) {
            // 本段落笔第一点：只涂当前格
            if (applyCell(floor(ci).toInt(), floor(cj).toInt(), false)) changed = true
        } else {
            val di = ci - strokeLastI
            val dj = cj - strokeLastJ
            val steps = max(1, ceil(hypot(di, dj) / 0.4f).toInt())
            var lastCol = floor(strokeLastI).toInt()
            var lastRow = floor(strokeLastJ).toInt()
            for (s in 1..steps) {
                val t = s.toFloat() / steps
                val col = floor(strokeLastI + di * t).toInt()
                val row = floor(strokeLastJ + dj * t).toInt()
                if (col == lastCol && row == lastRow) continue
                if (col != lastCol && row != lastRow) {
                    // 对角跨格：补一格正交格，避免两格只在对角相接（屏幕上表现为断续）
                    if (applyCell(lastCol, row, false)) changed = true
                }
                if (applyCell(col, row, false)) changed = true
                lastCol = col
                lastRow = row
            }
        }
        strokeLastI = ci
        strokeLastJ = cj
        if (changed) {
            notifyChanged()
            invalidate()
        }
    }

    /**
     * 把单个格子按当前画笔更新三态与底图像素，记入本段撤销列表。
     *  - eraseBrush=true  擦除：障碍→底色；划过已涂障碍格则恢复原图（反悔涂障）
     *  - eraseBrush=false 涂障：空闲/未知→障碍色；划过已擦格则恢复原图（反悔擦除）
     * 返回该格是否发生了变化。
     */
    private fun applyCell(col: Int, row: Int, eraseBrush: Boolean): Boolean {
        if (col < 0 || row < 0 || col >= mapW || row >= mapH) return false
        val bmp = baseBitmap
        val seen = curSeen
        val cells = curCells
        val beforeList = curBefore
        if (bmp == null || seen == null || cells == null || beforeList == null) return false

        val idx = row * mapW + col
        if (!seen.add(idx)) return false

        val inErased = erased.contains(idx)
        val inPainted = painted.contains(idx)
        if ((eraseBrush && inErased) || (!eraseBrush && inPainted)) {
            seen.remove(idx)
            return false
        }

        val before: Int
        val after: Int
        if (eraseBrush) {
            when {
                inPainted -> { before = STATE_PAINTED; after = STATE_BASE }
                isEraseTarget(col, row) -> { before = STATE_BASE; after = STATE_ERASED }
                else -> { seen.remove(idx); return false }
            }
        } else {
            when {
                inErased -> { before = STATE_ERASED; after = STATE_BASE }
                isPaintTarget(col, row) -> { before = STATE_BASE; after = STATE_PAINTED }
                else -> { seen.remove(idx); return false }
            }
        }

        // 更新集合与底图像素
        erased.remove(idx)
        painted.remove(idx)
        when (after) {
            STATE_ERASED -> erased.add(idx)
            STATE_PAINTED -> painted.add(idx)
        }
        val color = when (after) {
            STATE_ERASED -> bgColor()
            STATE_PAINTED -> occColor()
            else -> baseColorOf(cellValueAt(idx)) // 恢复原图颜色
        }
        bmp.setPixel(col, row, color)
        cells.add(idx)
        beforeList.add(before.toByte())
        return true
    }

    private fun beginPinch() {
        if (pointers.size < 2) return
        val (idA, idB) = pointers.keys.take(2)
        val a = pointers[idA]!!
        val b = pointers[idB]!!
        pinchBaseMidX = (a[0] + b[0]) / 2f
        pinchBaseMidY = (a[1] + b[1]) / 2f
        pinchBaseDist = max(hypot(b[0] - a[0], b[1] - a[1]), 1f)
        pinchBaseTx = tx
        pinchBaseTy = ty
        pinchBaseScale = scale
        gesture = GESTURE_PINCH
    }

    private fun doPinch() {
        if (pointers.size < 2) return
        val (idA, idB) = pointers.keys.take(2)
        val a = pointers[idA]!!
        val b = pointers[idB]!!
        val dist = max(hypot(b[0] - a[0], b[1] - a[1]), 1f)
        val midX = (a[0] + b[0]) / 2f
        val midY = (a[1] + b[1]) / 2f
        val ns = (pinchBaseScale * dist / pinchBaseDist).coerceIn(MIN_SCALE, MAX_SCALE)
        val ratio = ns / pinchBaseScale
        scale = ns
        tx = midX - (pinchBaseMidX - pinchBaseTx) * ratio
        ty = midY - (pinchBaseMidY - pinchBaseTy) * ratio
    }

    // ═══════════════════════════════════════════════════════════
    //  Paint
    // ═══════════════════════════════════════════════════════════

    // 最近邻（关闭双线性过滤）：格子边缘锐利，1 格宽的障碍线缩放时不会被糊成浅灰断续
    private val bitmapPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { isFilterBitmap = false }
    private val cursorStroke = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(2f)
    }
    private val cursorFill = Paint(Paint.ANTI_ALIAS_FLAG)
    private val cursorDot = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
    }
    private val gridPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1f
    }
}
