package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.render

import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.Path
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Mat4
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Viewport
import kotlin.math.max
import kotlin.math.min

/**
 * 按需分配的 Quad buffer，地面渲染的顶点数据容器。
 *
 * 静止帧数组为空（0 内存），地面缓存重建时按可见 cell 数 + subDiv 估算容量，
 * 一次分配到位，缓存完成后释放。
 */
internal class QuadBuffer {

    val MAX_QUADS = 192000
    val QUAD_MARGIN = 400

    private val MIN_QUAD_CAPACITY = 2048

    var quadV0 = FloatArray(0); internal set
    var quadV1 = FloatArray(0); internal set
    var quadV2 = FloatArray(0); internal set
    var quadV3 = FloatArray(0); internal set
    var quadColors = IntArray(0); internal set
    var quadDepths = FloatArray(0); internal set
    var quadIndices = IntArray(0); internal set
    var quadCapacity = 0; internal set
    var totalQuads = 0; internal set

    var sortBuf = IntArray(0); internal set

    fun reset() {
        totalQuads = 0
    }

    fun ensureCapacity(needed: Int) {
        if (needed <= quadCapacity) return
        var newCap = max(needed, max(quadCapacity * 2, MIN_QUAD_CAPACITY))
        newCap = min(newCap, MAX_QUADS)
        quadV0 = quadV0.copyOf(newCap * 3)
        quadV1 = quadV1.copyOf(newCap * 3)
        quadV2 = quadV2.copyOf(newCap * 3)
        quadV3 = quadV3.copyOf(newCap * 3)
        quadColors = quadColors.copyOf(newCap)
        quadDepths = quadDepths.copyOf(newCap)
        quadIndices = quadIndices.copyOf(newCap)
        sortBuf = sortBuf.copyOf(newCap)
        quadCapacity = newCap
    }

    /** 地面缓存完成后释放，静止帧 0 内存占用 */
    fun release() {
        if (quadCapacity == 0) return
        quadV0 = FloatArray(0)
        quadV1 = FloatArray(0)
        quadV2 = FloatArray(0)
        quadV3 = FloatArray(0)
        quadColors = IntArray(0)
        quadDepths = FloatArray(0)
        quadIndices = IntArray(0)
        sortBuf = IntArray(0)
        quadCapacity = 0
        totalQuads = 0
    }

    fun emitQuad(
        vx0: Float, vy0: Float, vz0: Float, vx1: Float, vy1: Float, vz1: Float,
        vx2: Float, vy2: Float, vz2: Float, vx3: Float, vy3: Float, vz3: Float,
        color: Int, depth: Float,
    ) {
        ensureCapacity(totalQuads + 1)
        if (totalQuads >= quadCapacity) return
        val i = totalQuads
        quadV0[i * 3] = vx0; quadV0[i * 3 + 1] = vy0; quadV0[i * 3 + 2] = vz0
        quadV1[i * 3] = vx1; quadV1[i * 3 + 1] = vy1; quadV1[i * 3 + 2] = vz1
        quadV2[i * 3] = vx2; quadV2[i * 3 + 1] = vy2; quadV2[i * 3 + 2] = vz2
        quadV3[i * 3] = vx3; quadV3[i * 3 + 1] = vy3; quadV3[i * 3 + 2] = vz3
        quadColors[i] = color
        quadDepths[i] = depth
        totalQuads++
    }

    private val _p = FloatArray(12)  // 4 顶点投影缓存（NDC 坐标 xyz*4），避免每 quad 分配 Vec3

    /** 用世界坐标直接提交，避免调用方每 quad 构造 4 个 Vec3 */
    fun tryEmitQuad(
        x0: Float, y0: Float, z0: Float,
        x1: Float, y1: Float, z1: Float,
        x2: Float, y2: Float, z2: Float,
        x3: Float, y3: Float, z3: Float,
        color: Int, mvp: Mat4,
    ): Boolean {
        val p = _p
        mvp.projectInto(x0, y0, z0, p, 0)
        mvp.projectInto(x1, y1, z1, p, 3)
        mvp.projectInto(x2, y2, z2, p, 6)
        mvp.projectInto(x3, y3, z3, p, 9)
        // 6-face NDC cull（margin=0.08f 防止边界浮点抖动导致闪烁）
        if (p[0] < -1.08f && p[3] < -1.08f && p[6] < -1.08f && p[9] < -1.08f) return false
        if (p[0] > 1.08f && p[3] > 1.08f && p[6] > 1.08f && p[9] > 1.08f) return false
        if (p[1] < -1.08f && p[4] < -1.08f && p[7] < -1.08f && p[10] < -1.08f) return false
        if (p[1] > 1.08f && p[4] > 1.08f && p[7] > 1.08f && p[10] > 1.08f) return false
        if (p[2] < -1.08f && p[5] < -1.08f && p[8] < -1.08f && p[11] < -1.08f) return false
        if (p[2] > 1.08f && p[5] > 1.08f && p[8] > 1.08f && p[11] > 1.08f) return false
        val depth = (p[2] + p[5] + p[8] + p[11]) / 4f
        emitQuad(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11], color, depth)
        return true
    }

    private val _pd = FloatArray(12)  // 投影缓冲（屏幕坐标），drawQuadIdx 复用，避免每 quad 分配 Vec3/ProjPt

    /** 将第 [idx] 个 quad 投影到 viewport 后绘制到 [canvas]（零分配） */
    fun drawQuadIdx(canvas: Canvas, idx: Int, vp: Viewport, fillPaint: Paint, path: Path) {
        val i = idx * 3
        vp.projectInto(quadV0[i], quadV0[i + 1], quadV0[i + 2], _pd, 0)
        vp.projectInto(quadV1[i], quadV1[i + 1], quadV1[i + 2], _pd, 3)
        vp.projectInto(quadV2[i], quadV2[i + 1], quadV2[i + 2], _pd, 6)
        vp.projectInto(quadV3[i], quadV3[i + 1], quadV3[i + 2], _pd, 9)
        val p0x = _pd[0]; val p0y = _pd[1]
        val p1x = _pd[3]; val p1y = _pd[4]
        val p2x = _pd[6]; val p2y = _pd[7]
        val p3x = _pd[9]; val p3y = _pd[10]
        val vw = vp.w; val vh = vp.h
        if (p0x < 0f && p1x < 0f && p2x < 0f && p3x < 0f) return
        if (p0x > vw && p1x > vw && p2x > vw && p3x > vw) return
        if (p0y < 0f && p1y < 0f && p2y < 0f && p3y < 0f) return
        if (p0y > vh && p1y > vh && p2y > vh && p3y > vh) return
        path.reset()
        path.moveTo(p0x, p0y)
        path.lineTo(p1x, p1y)
        path.lineTo(p2x, p2y)
        path.lineTo(p3x, p3y)
        path.close()
        fillPaint.color = quadColors[idx]
        canvas.drawPath(path, fillPaint)
    }

    /** 3D 下按深度降序排序（画家算法），用基本类型避免 Int? 装箱 */
    fun sortByDepthDesc() {
        val n = totalQuads
        if (n <= 1) { for (i in 0 until n) quadIndices[i] = i; return }
        for (i in 0 until n) sortBuf[i] = i
        quickSortDepth(0, n - 1)
        for (i in 0 until n) quadIndices[i] = sortBuf[i]
    }

    private fun quickSortDepth(lo: Int, hi: Int) {
        if (lo >= hi) return
        val d = quadDepths
        val a = sortBuf[lo]; val b = sortBuf[(lo + hi) ushr 1]; val c = sortBuf[hi]
        // 三数取中，避免已近似有序时退化为 O(n^2)
        val pivot = if (d[a] > d[b]) {
            if (d[b] > d[c]) b else if (d[a] > d[c]) c else a
        } else {
            if (d[a] > d[c]) a else if (d[b] > d[c]) c else b
        }
        var i = lo; var j = hi
        while (i <= j) {
            while (d[sortBuf[i]] > d[pivot]) i++
            while (d[sortBuf[j]] < d[pivot]) j--
            if (i <= j) {
                val t = sortBuf[i]; sortBuf[i] = sortBuf[j]; sortBuf[j] = t
                i++; j--
            }
        }
        quickSortDepth(lo, j)
        quickSortDepth(i, hi)
    }
}
