package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.render

import android.graphics.*
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.view.SbMapCanvas3dView
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Mat4
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Viewport
import kotlin.math.*

/**
 * 地面层渲染 — 占据栅格 cell→quad 投影、子像素双线性插值、网格线。
 *
 * 依赖 [QuadBuffer] 存储顶点数据，通过 [view] 读取地图原始字节。
 */
internal class GroundRenderer(
    private val view: SbMapCanvas3dView,
    private val quadBuf: QuadBuffer,
) {

    // ── 光照方向（由主渲染器每帧传入）──
    var lightDirY = 0.7f
    var lightDirXZ = 0.5f

    /** 收集所有地面 quad（cell + 侧面）到 [quadBuf] */
    fun collectGroundQuads(mvp: Mat4, patchSize: Int, subDiv: Int) {
        val bytes = view.rawBytes ?: return
        val mw = view.mapW; val mh = view.mapH
        val res = view.tr.resolution.toFloat()
        val ox = view.tr.originX.toFloat(); val oy = view.tr.originY.toFloat()
        if (bytes.size < mw * mh) return

        val patchRes = res * patchSize
        val is2D = view.isTwoD

        val subRes = if (subDiv > 1 && patchSize == 1) res / subDiv else res
        val maxQ = maxOf(1, quadBuf.quadCapacity - quadBuf.QUAD_MARGIN)

        // —— 相机视锥体裁剪 ——
        val camX = view.camera.targetX; val camZ = view.camera.targetZ
        val cullMargin = if (view.isInteracting) 2.5f else 2.2f
        var visR = (view.camera.distance * cullMargin + 1.5f).coerceAtLeast(3f)
        
        // 3D斜视模式下，沿视线深度的可见范围被压缩，需要按 1/sin(pitch) 放大
        if (!is2D) {
            val sinPitch = maxOf(sin(view.camera.pitch.toDouble()), 0.2)
            visR = (visR / sinPitch).toFloat()
        }
        
        val visCells = maxOf(1, (visR / res).toInt()).coerceAtMost(maxOf(mw, mh))
        val tCol = ((camX - ox) / res).toInt().coerceIn(0, mw - 1)
        val tRow = (mh - 1 - ((camZ - oy) / res).toInt()).coerceIn(0, mh - 1)
        val rowStart: Int; val rowEndRange: Int; val colStart: Int; val colEndRange: Int
        if (visCells > maxOf(mw, mh) * 3 / 4) {
            rowStart = 0; rowEndRange = mh - 1
            colStart = 0; colEndRange = mw - 1
        } else {
            rowStart = maxOf(0, tRow - visCells)
            rowEndRange = minOf(mh - 1, tRow + visCells)
            colStart = maxOf(0, tCol - visCells)
            colEndRange = minOf(mw - 1, tCol + visCells)
        }

        for (row0 in rowStart..rowEndRange step patchSize) {
            if (quadBuf.totalQuads >= maxQ) break
            val rowEnd = minOf(row0 + patchSize, mh)
            val z0 = oy + (mh - 1 - rowEnd + 1) * res
            val z1 = z0 + patchRes

            for (col0 in colStart..colEndRange step patchSize) {
                if (quadBuf.totalQuads >= maxQ) break
                val colEnd = minOf(col0 + patchSize, mw)

                // —— 子像素细分模式 ——
                if (subDiv > 1 && patchSize == 1) {
                    collectSubPixelQuads(mvp, bytes, mw, mh, res, ox, subDiv, row0, col0, z0, subRes, is2D, maxQ)
                    continue
                }

                // —— 普通 patch 模式 ——
                collectPatchQuad(mvp, bytes, mw, mh, res, ox, row0, col0, rowEnd, colEnd, z0, z1, is2D, patchRes)
            }
        }
    }

    private fun collectSubPixelQuads(
        mvp: Mat4, bytes: ByteArray, mw: Int, mh: Int, res: Float, ox: Float,
        subDiv: Int, r: Int, c: Int, z0: Float, subRes: Float, is2D: Boolean, maxQ: Int,
    ) {
        val nc00 = safeCellToColor(bytes, mw, mh, r, c)
        val nc10 = safeCellToColor(bytes, mw, mh, r, c + 1)
        val nc01 = safeCellToColor(bytes, mw, mh, r + 1, c)
        val nc11 = safeCellToColor(bytes, mw, mh, r + 1, c + 1)
        val cellH = if (is2D) 0f else {
            val bv = bytes[r * mw + c].toInt() and 0xFF
            val cv = if (bv > 127) bv - 256 else bv
            if (cv > 0) cellToHeight(cv) else 0f
        }

        for (sr in 0 until subDiv) {
            if (quadBuf.totalQuads >= maxQ) break
            val fy = (sr + 0.5f) / subDiv
            val sz0 = z0 + sr * subRes
            val sz1 = sz0 + subRes
            for (subCol in 0 until subDiv) {
                if (quadBuf.totalQuads >= maxQ) break
                val fx = (subCol + 0.5f) / subDiv
                val sx0 = ox + c * res + subCol * subRes
                val sx1 = sx0 + subRes
                val subColor = nearestCellColor(nc00, nc10, nc01, nc11, fx, fy)
                if (cellH > 0.01f) {
                    quadBuf.tryEmitQuad(sx0, cellH, sz0, sx1, cellH, sz0,
                        sx1, cellH, sz1, sx0, cellH, sz1, subColor, mvp)
                } else {
                    quadBuf.tryEmitQuad(sx0, 0f, sz0, sx1, 0f, sz0,
                        sx1, 0f, sz1, sx0, 0f, sz1, subColor, mvp)
                }
            }
        }
    }

    private fun collectPatchQuad(
        mvp: Mat4, bytes: ByteArray, mw: Int, mh: Int, res: Float, ox: Float,
        row0: Int, col0: Int, rowEnd: Int, colEnd: Int,
        z0: Float, z1: Float, is2D: Boolean, patchRes: Float,
    ) {
        var occCnt = 0
        var maxH = 0f
        for (r in row0 until rowEnd) {
            val ro = r * mw
            for (c in col0 until colEnd) {
                val bv = bytes[ro + c].toInt() and 0xFF
                val cell = if (bv > 127) bv - 256 else bv
                // 与 SbMapCanvas3dView.cellToColor 严格同口径：只有 cell==100 才是障碍
                if (cell == 100) {
                    occCnt++
                    maxH = max(maxH, cellToHeight(cell))
                }
            }
        }
        val total = (rowEnd - row0) * (colEnd - col0)
        if (total <= 0) return

        // 两色制：远景 patch 不能把障碍与空地做加权平均（会得到灰墙 + 灰色糊边）。
        // 面积阈值过滤孤立噪点；2D 建图远景再增加"贯穿 patch 的细墙"判据：
        // 8x8 patch 里一条 1 格厚直墙只有 12.5%，按 25% 会整条消失。
        // 要求短边格数对应的连续占用，可保留细墙，同时仍过滤 patch 内部的单点。
        val theme = view.theme
        val patchRows = rowEnd - row0
        val patchCols = colEnd - col0
        val occupied = shouldFillPatch(
            occCnt = occCnt,
            total = total,
            patchRows = patchRows,
            patchCols = patchCols,
            is2D = is2D,
        )
        val dominantColor = if (occupied) theme.occupiedHot else theme.unknown

        val x0 = ox + col0 * res; val x1 = ox + colEnd * res
        val h = if (is2D) 0f else maxH

        if (h > 0.01f) {
            quadBuf.tryEmitQuad(x0, h, z0, x1, h, z0,
                x1, h, z1, x0, h, z1, dominantColor, mvp)
            if (!is2D) {
                val faceCol = litColor(dominantColor, 0f, 0f, -1f, 0.7f)
                quadBuf.tryEmitQuad(x0, 0f, z0, x1, 0f, z0,
                    x1, h, z0, x0, h, z0, faceCol, mvp)
                val faceColE = litColor(dominantColor, 1f, 0f, 0f, 0.7f)
                quadBuf.tryEmitQuad(x1, 0f, z0, x1, 0f, z1,
                    x1, h, z1, x1, h, z0, faceColE, mvp)
            }
        } else {
            quadBuf.tryEmitQuad(x0, 0f, z0, x1, 0f, z0,
                x1, 0f, z1, x0, 0f, z1, dominantColor, mvp)
        }
    }

    /** 网格线 */
    fun addWorldGridLines(mvp: Mat4) {
        val tr = view.tr; if (!tr.valid) return
        val res = tr.resolution.toFloat()
        val ox = tr.originX.toFloat(); val oy = tr.originY.toFloat()
        val mapEndX = ox + tr.mapW * res; val mapEndZ = oy + tr.mapH * res
        val gridColor = view.theme.grid
        val gridColorMaj = view.theme.gridMinor

        val step = when {
            view.camera.distance < 8f -> 0.5f
            view.camera.distance < 15f -> 1f
            else -> 2f
        }
        val ceiling = quadBuf.MAX_QUADS - quadBuf.QUAD_MARGIN
        var wx = floor(ox / step) * step
        while (wx <= mapEndX && quadBuf.totalQuads < ceiling) {
            val rem = wx % 5f; val isMajor = rem in -0.02f..0.02f || rem > 4.98f || rem < -4.98f
            val col = if (isMajor) gridColorMaj else gridColor
            quadBuf.tryEmitQuad(
                wx, 0.002f, oy, wx + 0.03f, 0.002f, oy,
                wx + 0.03f, 0.002f, mapEndZ, wx, 0.002f, mapEndZ, col, mvp)
            wx += step
        }
        var wz = floor(oy / step) * step
        while (wz <= mapEndZ && quadBuf.totalQuads < ceiling) {
            val rem = wz % 5f; val isMajor = rem in -0.02f..0.02f || rem > 4.98f || rem < -4.98f
            val col = if (isMajor) gridColorMaj else gridColor
            quadBuf.tryEmitQuad(
                ox, 0.002f, wz, mapEndX, 0.002f, wz,
                mapEndX, 0.002f, wz + 0.03f, ox, 0.002f, wz + 0.03f, col, mvp)
            wz += step
        }
    }

    // ── helpers ──

    private fun safeCell(bytes: ByteArray, mw: Int, mh: Int, row: Int, col: Int): Int {
        val r = row.coerceIn(0, mh - 1)
        val c = col.coerceIn(0, mw - 1)
        val bv = bytes[r * mw + c].toInt() and 0xFF
        return if (bv > 127) bv - 256 else bv
    }

    private fun safeCellToColor(bytes: ByteArray, mw: Int, mh: Int, row: Int, col: Int): Int {
        return view.cellToColor(safeCell(bytes, mw, mh, row, col))
    }

    /** 最近邻采样：栅格只有两种颜色（障碍/底色），
     *  双线性插值会在边界产生灰色中间色，视觉上呈现细碎小障碍噪点。 */
    private fun nearestCellColor(c00: Int, c10: Int, c01: Int, c11: Int, fx: Float, fy: Float): Int =
        if (fy < 0.5f) {
            if (fx < 0.5f) c00 else c10
        } else {
            if (fx < 0.5f) c01 else c11
        }

    fun litColor(baseColor: Int, nx: Float, ny: Float, nz: Float, ambientScale: Float = 0.6f): Int {
        val dotNL = (nx * lightDirXZ + ny * lightDirY + nz * lightDirXZ * 0.5f).coerceIn(0f, 1f)
        val factor = ambientScale + (1f - ambientScale) * dotNL
        return Color.rgb(
            (((baseColor shr 16 and 0xFF) * factor).toInt()).coerceIn(0, 255),
            (((baseColor shr 8 and 0xFF) * factor).toInt()).coerceIn(0, 255),
            (((baseColor and 0xFF) * factor).toInt()).coerceIn(0, 255))
    }

    companion object {
        /**
         * 远景 patch 是否应显示为障碍。
         *
         * - 常规：障碍占比 >=25%，过滤孤立噪点。
         * - 2D 且 patch 至少 4 格：障碍数达到 patch 短边长度，视为一条贯穿细墙。
         *   例如 8x8 内 8 个障碍格可保留墙线，而 1~2 个离散噪点仍被过滤。
         */
        internal fun shouldFillPatch(
            occCnt: Int,
            total: Int,
            patchRows: Int,
            patchCols: Int,
            is2D: Boolean,
        ): Boolean {
            if (occCnt <= 0 || total <= 0) return false
            if (occCnt * 4 >= total) return true
            val shortSide = minOf(patchRows, patchCols)
            return is2D && shortSide >= 4 && occCnt >= shortSide
        }

        fun cellToHeight(cell: Int): Float = when {
            cell <= 0 -> 0f
            else -> (cell.coerceIn(1, 100) / 100f) * 0.7f + 0.05f
        }
    }
}
