package com.subei.ros2grindmaster.ui.activity

import android.util.Base64
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.min
import kotlin.math.roundToInt
import kotlin.math.sin

/**
 * 用当前栅格地图给 2D 激光点云做朝向匹配。
 *
 * “自动朝向”不能只回填雷达 yaw：标定点可能偏离雷达当前位置，必须围绕用户选中的
 * X/Y 旋转点云，让落点尽量贴到地图墙体上。
 */
object LocalizationScanMatcher {

    data class Result(
        val angleRad: Double,
        val score: Double,
        val matchedPoints: Int,
        val totalPoints: Int,
        val corrected: Boolean = true,
        val priorScore: Double = score,
        val scoreGain: Double = 0.0,
        val centerX: Double = 0.0,
        val centerY: Double = 0.0,
        val candidateAngleRad: Double = angleRad,
        val candidateCenterX: Double = centerX,
        val candidateCenterY: Double = centerY,
        val candidateCoverage: Double = 0.0,
        val correctionDeg: Double = 0.0,
        val correctionM: Double = 0.0,
    )

    private data class ScanPoint(
        val x: Double,
        val y: Double,
        val weight: Double,
    )

    private data class Score(
        val value: Double,
        val hits: Int,
        val coverage: Double,
    )

    private const val MAX_SCORE_POINTS = 500
    private const val COARSE_STEP_DEG = 0.5
    private const val REFINE_STEP_DEG = 0.05
    private const val MAX_CORRECTION_DEG = 15.0
    private const val MAX_XY_CORRECTION_M = 0.50
    private const val COARSE_XY_STEP_M = 0.25
    private const val REFINE_XY_STEP_M = 0.05
    private const val REFINE_XY_RADIUS_M = 0.20
    private const val MAX_MATCH_DISTANCE_CELLS = 12
    private const val FAR_DISTANCE = MAX_MATCH_DISTANCE_CELLS + 1
    private const val MIN_POINTS = 20
    private const val DENSITY_RADIUS_M = 0.8
    private const val DENSITY_SATURATION = 4.0
    private const val MIN_CORRECTION_SCORE = 0.30
    private const val MIN_SCORE_GAIN = 0.06
    private const val MIN_COVERAGE = 0.35
    private const val MIN_CORRECTION_HITS = 20

    fun match(
        scanPoints: List<List<Double>>,
        centerX: Double,
        centerY: Double,
        grid: SbGridMapData,
        priorAngleRad: Double,
    ): Result? {
        if (!grid.available || grid.width <= 0 || grid.height <= 0 || grid.data.isBlank()) return null
        val bytes = runCatching { Base64.decode(grid.data, Base64.DEFAULT) }.getOrNull() ?: return null
        if (bytes.isEmpty()) return null

        val validPoints = scanPoints
            .asSequence()
            .mapNotNull { point ->
                val x = point.getOrNull(0) ?: return@mapNotNull null
                val y = point.getOrNull(1) ?: return@mapNotNull null
                if (!x.isFinite() || !y.isFinite()) null else x to y
            }
            .toList()
        if (validPoints.size < MIN_POINTS) return null

        val weighted = assignPrimaryWeights(validPoints)
        val stride = ceil(weighted.size.toDouble() / MAX_SCORE_POINTS).toInt().coerceAtLeast(1)
        val sampled = if (stride == 1) weighted else weighted.filterIndexed { index, _ ->
            index % stride == 0
        }
        if (sampled.size < MIN_POINTS) return null
        val distances = buildDistanceTransform(bytes, grid.width, grid.height)

        val priorAngle = normalizeAngle(priorAngleRad)
        val priorScore = score(
            sampled,
            centerX,
            centerY,
            priorAngle,
            grid,
            distances,
        )

        // 人工给出的 X/Y/θ 是基准。只在附近小范围寻找更贴合的主云特征，
        // 不重新做全局定位。
        var bestAngle = priorAngle
        var bestScore = priorScore
        var bestX = centerX
        var bestY = centerY
        val coarseXySteps = (MAX_XY_CORRECTION_M / COARSE_XY_STEP_M).roundToInt()
        var coarseDeg = -MAX_CORRECTION_DEG
        while (coarseDeg <= MAX_CORRECTION_DEG) {
            val angle = normalizeAngle(priorAngle + Math.toRadians(coarseDeg))
            for (ix in -coarseXySteps..coarseXySteps) {
                for (iy in -coarseXySteps..coarseXySteps) {
                    val dx = ix * COARSE_XY_STEP_M
                    val dy = iy * COARSE_XY_STEP_M
                    if (hypot(dx, dy) > MAX_XY_CORRECTION_M + 1e-6) continue
                    val candidateX = centerX + dx
                    val candidateY = centerY + dy
                    val scored = score(sampled, candidateX, candidateY, angle, grid, distances)
                    if (scored.value > bestScore.value) {
                        bestScore = scored
                        bestAngle = angle
                        bestX = candidateX
                        bestY = candidateY
                    }
                }
            }
            coarseDeg += COARSE_STEP_DEG
        }

        val refineXySteps = (REFINE_XY_RADIUS_M / REFINE_XY_STEP_M).roundToInt()
        val coarseBestAngle = bestAngle
        val coarseBestX = bestX
        val coarseBestY = bestY
        var refineDeg = -0.45
        while (refineDeg <= 0.45) {
            val angle = normalizeAngle(coarseBestAngle + Math.toRadians(refineDeg))
            for (ix in -refineXySteps..refineXySteps) {
                for (iy in -refineXySteps..refineXySteps) {
                    val dx = ix * REFINE_XY_STEP_M
                    val dy = iy * REFINE_XY_STEP_M
                    if (hypot(dx, dy) > REFINE_XY_RADIUS_M + 1e-6) continue
                    val candidateX = coarseBestX + dx
                    val candidateY = coarseBestY + dy
                    if (hypot(candidateX - centerX, candidateY - centerY) >
                        MAX_XY_CORRECTION_M + 1e-6
                    ) {
                        continue
                    }
                    val scored = score(sampled, candidateX, candidateY, angle, grid, distances)
                    if (scored.value > bestScore.value) {
                        bestScore = scored
                        bestAngle = angle
                        bestX = candidateX
                        bestY = candidateY
                    }
                }
            }
            refineDeg += REFINE_STEP_DEG
        }

        val correctionDeg = abs(normalizeAngle(bestAngle - priorAngle)) * 180.0 / Math.PI
        val correctionM = hypot(bestX - centerX, bestY - centerY)
        val scoreGain = bestScore.value - priorScore.value
        val hasCorrection = correctionDeg >= 0.2 || correctionM >= 0.05
        val corrected = hasCorrection &&
            correctionDeg <= MAX_CORRECTION_DEG - COARSE_STEP_DEG &&
            correctionM <= MAX_XY_CORRECTION_M - REFINE_XY_STEP_M &&
            bestScore.value >= MIN_CORRECTION_SCORE &&
            bestScore.coverage >= MIN_COVERAGE &&
            bestScore.hits >= MIN_CORRECTION_HITS &&
            scoreGain >= MIN_SCORE_GAIN

        val applied = if (corrected) bestScore else priorScore
        return Result(
            angleRad = if (corrected) bestAngle else priorAngle,
            score = applied.value.coerceIn(0.0, 1.0),
            matchedPoints = applied.hits,
            totalPoints = sampled.size,
            corrected = corrected,
            priorScore = priorScore.value.coerceIn(0.0, 1.0),
            scoreGain = scoreGain,
            centerX = if (corrected) bestX else centerX,
            centerY = if (corrected) bestY else centerY,
            candidateAngleRad = bestAngle,
            candidateCenterX = bestX,
            candidateCenterY = bestY,
            candidateCoverage = bestScore.coverage,
            correctionDeg = correctionDeg,
            correctionM = correctionM,
        )
    }

    private fun score(
        points: List<ScanPoint>,
        centerX: Double,
        centerY: Double,
        angle: Double,
        grid: SbGridMapData,
        distances: ShortArray,
    ): Score {
        val c = cos(angle)
        val s = sin(angle)
        var alignedWeight = 0.0
        var hitWeight = 0.0
        var totalWeight = 0.0
        var hits = 0

        for (point in points) {
            val wx = centerX + c * point.x - s * point.y
            val wy = centerY + s * point.x + c * point.y
            val col = floor((wx - grid.originX) / grid.resolution).toInt()
            val yPx = floor((wy - grid.originY) / grid.resolution).toInt()
            // 数组首行对应世界 Y 上边界，因此栅格行号需要翻转。
            val row = grid.height - 1 - yPx
            val distance = if (col in 0 until grid.width && row in 0 until grid.height) {
                distances[row * grid.width + col].toInt()
            } else {
                FAR_DISTANCE
            }
            totalWeight += point.weight
            if (distance > MAX_MATCH_DISTANCE_CELLS) continue
            val proximity = 1.0 - distance.toDouble() / (MAX_MATCH_DISTANCE_CELLS + 1.0)
            alignedWeight += proximity * point.weight
            hitWeight += point.weight
            if (distance <= 2) hits++
        }

        if (totalWeight <= 0.0) return Score(0.0, 0, 0.0)
        val coverage = hitWeight / totalWeight
        val alignment = if (hitWeight > 0.0) alignedWeight / hitWeight else 0.0
        return Score(
            value = (alignment * coverage).coerceIn(0.0, 1.0),
            hits = hits,
            coverage = coverage.coerceIn(0.0, 1.0),
        )
    }

    /**
     * 人看的是连续回波形成的主云，而不是零散反光点。先按方位角均匀抽样，
     * 再按邻域支持度加权：主墙、转角和连续轮廓保留高权重，孤立点自然降权。
     *
     * 只在人工初值附近微调 X/Y/θ；人工拖动出来的定位仍作为基准。
     */
    private fun assignPrimaryWeights(
        points: List<Pair<Double, Double>>,
    ): List<ScanPoint> {
        val sorted = points.sortedWith(
            compareBy<Pair<Double, Double>> { atan2(it.second, it.first) }
                .thenBy { hypot(it.first, it.second) }
        )
        val buckets = HashMap<Long, MutableList<Int>>(sorted.size * 2)
        for (index in sorted.indices) {
            val key = bucketKey(
                floor(sorted[index].first / DENSITY_RADIUS_M).toInt(),
                floor(sorted[index].second / DENSITY_RADIUS_M).toInt(),
            )
            buckets.getOrPut(key) { ArrayList() }.add(index)
        }

        return sorted.mapIndexed { _, point ->
            val bx = floor(point.first / DENSITY_RADIUS_M).toInt()
            val by = floor(point.second / DENSITY_RADIUS_M).toInt()
            var support = 0
            for (dx in -1..1) {
                for (dy in -1..1) {
                    buckets[bucketKey(bx + dx, by + dy)].orEmpty().forEach { candidate ->
                        val other = sorted[candidate]
                        val ddx = other.first - point.first
                        val ddy = other.second - point.second
                        if (ddx * ddx + ddy * ddy <= DENSITY_RADIUS_M * DENSITY_RADIUS_M) {
                            support++
                        }
                    }
                }
            }
            val radius = hypot(point.first, point.second)
            val distanceWeight = 0.5 + min(radius, 12.0) / 12.0
            val supportRatio = ((support - 1).coerceAtLeast(0) / DENSITY_SATURATION)
                .coerceIn(0.0, 1.0)
            val densityWeight = 0.25 + 0.75 * supportRatio
            ScanPoint(
                x = point.first,
                y = point.second,
                weight = distanceWeight * densityWeight,
            )
        }
    }

    private fun bucketKey(cellX: Int, cellY: Int): Long =
        (cellX.toLong() shl 32) xor (cellY.toLong() and 0xffffffffL)

    /** 两遍 chamfer 距离变换：每个栅格到最近障碍格的近似距离。 */
    private fun buildDistanceTransform(
        bytes: ByteArray,
        width: Int,
        height: Int,
    ): ShortArray {
        val size = width * height
        val distance = ShortArray(size) { FAR_DISTANCE.toShort() }
        val len = min(size, bytes.size)
        for (i in 0 until len) {
            if (bytes[i].toInt() >= 50) distance[i] = 0
        }

        // 正向：左、上、左上、右上。
        for (y in 0 until height) {
            val base = y * width
            for (x in 0 until width) {
                val index = base + x
                var d = distance[index].toInt()
                if (x > 0) d = min(d, distance[index - 1] + 1)
                if (y > 0) {
                    d = min(d, distance[index - width] + 1)
                    if (x > 0) d = min(d, distance[index - width - 1] + 1)
                    if (x + 1 < width) d = min(d, distance[index - width + 1] + 1)
                }
                distance[index] = min(d, FAR_DISTANCE).toShort()
            }
        }

        // 反向：右、下、右下、左下。
        for (y in height - 1 downTo 0) {
            val base = y * width
            for (x in width - 1 downTo 0) {
                val index = base + x
                var d = distance[index].toInt()
                if (x + 1 < width) d = min(d, distance[index + 1] + 1)
                if (y + 1 < height) {
                    d = min(d, distance[index + width] + 1)
                    if (x + 1 < width) d = min(d, distance[index + width + 1] + 1)
                    if (x > 0) d = min(d, distance[index + width - 1] + 1)
                }
                distance[index] = min(d, FAR_DISTANCE).toShort()
            }
        }
        return distance
    }

    private fun normalizeAngle(angle: Double): Double {
        val twoPi = Math.PI * 2.0
        var result = angle % twoPi
        if (result > Math.PI) result -= twoPi
        if (result < -Math.PI) result += twoPi
        return result
    }

    fun headingDeg(angleRad: Double): Double =
        Math.toDegrees(atan2(sin(angleRad), cos(angleRad)))
}
