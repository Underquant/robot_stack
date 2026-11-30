package com.subei.ros2grindmaster.widget.map

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.util.AttributeSet
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import android.view.View
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

data class PointCloud3DData(
    val xyz: FloatArray,
    val bounds: FloatArray,
    val voxelSize: Float,
) {
    val pointCount: Int get() = xyz.size / 3
}

object PointCloud3DParser {
    private const val HEADER_SIZE = 40

    fun parse(bytes: ByteArray): PointCloud3DData {
        require(bytes.size >= HEADER_SIZE) { "3D点云数据不完整" }
        val buffer = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN)
        val magic = ByteArray(4).also(buffer::get)
        require(String(magic, Charsets.US_ASCII) == "SB3D") { "3D点云格式不匹配" }
        val version = buffer.short.toInt() and 0xffff
        require(version == 1) { "不支持的3D点云版本: $version" }
        val headerSize = buffer.short.toInt() and 0xffff
        require(headerSize == HEADER_SIZE) { "3D点云头长度不匹配" }
        val count = buffer.int
        require(count in 0..500_000) { "3D点云点数异常: $count" }
        require(bytes.size >= HEADER_SIZE + count * 12) { "3D点云坐标数据截断" }
        val bounds = FloatArray(6) { buffer.float }
        val voxel = buffer.float
        val xyz = FloatArray(count * 3)
        buffer.asFloatBuffer().get(xyz)
        return PointCloud3DData(xyz, bounds, voxel)
    }
}

class PointCloud3DView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0,
) : View(context, attrs, defStyleAttr) {
    private val pointPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeCap = Paint.Cap.ROUND
        strokeWidth = 1.8f
    }
    private val gridPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1f
    }
    private val axisPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
    }
    private val scaleDetector = ScaleGestureDetector(
        context,
        object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
            override fun onScale(detector: ScaleGestureDetector): Boolean {
                zoom = (zoom * detector.scaleFactor).coerceIn(0.25f, 8f)
                invalidate()
                return true
            }
        },
    )
    private val bucketColors = intArrayOf(
        Color.rgb(91, 196, 255),
        Color.rgb(65, 210, 180),
        Color.rgb(105, 220, 125),
        Color.rgb(220, 210, 90),
        Color.rgb(255, 170, 70),
        Color.rgb(245, 105, 100),
        Color.rgb(220, 105, 210),
        Color.rgb(180, 155, 255),
    )
    private val buckets = Array(bucketColors.size) { IntArray(0) }

    private var cloud: PointCloud3DData? = null
    private var yaw = -0.65f
    private var elevation = 0.62f
    private var zoom = 1f
    private var lastX = 0f
    private var lastY = 0f

    init {
        setLayerType(LAYER_TYPE_HARDWARE, null)
    }

    fun setPointCloud(data: PointCloud3DData) {
        cloud = data
        val zMin = data.bounds[2]
        val zMax = data.bounds[5]
        val span = max(0.01f, zMax - zMin)
        val lists = Array(bucketColors.size) { ArrayList<Int>() }
        for (i in 0 until data.pointCount) {
            val normalized = ((data.xyz[i * 3 + 2] - zMin) / span).coerceIn(0f, 0.9999f)
            val bucket = (normalized * bucketColors.size).toInt()
            lists[bucket].add(i)
        }
        for (i in buckets.indices) buckets[i] = lists[i].toIntArray()
        resetCamera()
    }

    fun resetCamera() {
        val data = cloud ?: return
        yaw = -0.65f
        elevation = 0.62f
        zoom = 1f
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(ThemeManager.currentColors.mapBg)
        val data = cloud ?: return
        if (width <= 0 || height <= 0 || data.pointCount == 0) return

        val centerX = (data.bounds[0] + data.bounds[3]) * 0.5f
        val centerY = (data.bounds[1] + data.bounds[4]) * 0.5f
        val centerZ = (data.bounds[2] + data.bounds[5]) * 0.5f
        val spanX = max(1f, data.bounds[3] - data.bounds[0])
        val spanY = max(1f, data.bounds[4] - data.bounds[1])
        val spanZ = max(1f, data.bounds[5] - data.bounds[2])
        val worldSpan = max(spanX, max(spanY, spanZ))
        val baseScale = min(width, height) * 0.82f / worldSpan
        val scale = baseScale * zoom
        val cosYaw = cos(yaw)
        val sinYaw = sin(yaw)
        val cosElevation = cos(elevation)
        val sinElevation = sin(elevation)

        fun projectX(dx: Float, dy: Float): Float = (dx * cosYaw - dy * sinYaw) * scale
        fun projectY(dy: Float, dz: Float): Float =
            -(dz * cosElevation + dy * sinElevation) * scale

        drawGroundGrid(
            canvas, data.bounds, centerX, centerY, centerZ,
            ::projectX, ::projectY,
        )
        val output = FloatArray(data.pointCount * 2)
        for (bucketIndex in buckets.indices) {
            val indices = buckets[bucketIndex]
            var out = 0
            val color = bucketColors[bucketIndex]
            pointPaint.color = color
            pointPaint.alpha = 225
            for (index in indices) {
                val dx = data.xyz[index * 3] - centerX
                val dy = data.xyz[index * 3 + 1] - centerY
                val dz = data.xyz[index * 3 + 2] - centerZ
                val sx = width * 0.5f + projectX(dx, dy)
                val sy = height * 0.5f + projectY(dy, dz)
                if (sx in -2f..(width + 2f) && sy in -2f..(height + 2f)) {
                    output[out++] = sx
                    output[out++] = sy
                }
            }
            if (out > 0) canvas.drawPoints(output, 0, out, pointPaint)
        }
    }

    private fun drawGroundGrid(
        canvas: Canvas,
        bounds: FloatArray,
        centerX: Float,
        centerY: Float,
        centerZ: Float,
        projectX: (Float, Float) -> Float,
        projectY: (Float, Float) -> Float,
    ) {
        val minX = kotlin.math.floor(bounds[0] / 5f) * 5f
        val maxX = kotlin.math.ceil(bounds[3] / 5f) * 5f
        val minY = kotlin.math.floor(bounds[1] / 5f) * 5f
        val maxY = kotlin.math.ceil(bounds[4] / 5f) * 5f
        val z = bounds[2]
        gridPaint.color = ThemeManager.currentColors.textMuted
        gridPaint.alpha = 75
        var x = minX
        while (x <= maxX) {
            val dx = x - centerX
            val p0x = width * 0.5f + projectX(dx, minY - centerY)
            val p0y = height * 0.5f + projectY(minY - centerY, z - centerZ)
            val p1x = width * 0.5f + projectX(dx, maxY - centerY)
            val p1y = height * 0.5f + projectY(maxY - centerY, z - centerZ)
            canvas.drawLine(p0x, p0y, p1x, p1y, gridPaint)
            x += 5f
        }
        var y = minY
        while (y <= maxY) {
            val dy = y - centerY
            val p0x = width * 0.5f + projectX(minX - centerX, dy)
            val p0y = height * 0.5f + projectY(dy, z - centerZ)
            val p1x = width * 0.5f + projectX(maxX - centerX, dy)
            val p1y = height * 0.5f + projectY(dy, z - centerZ)
            canvas.drawLine(p0x, p0y, p1x, p1y, gridPaint)
            y += 5f
        }
        axisPaint.color = ThemeManager.currentColors.accentCyan
        canvas.drawLine(
            width * 0.5f, height * 0.5f,
            width * 0.5f + projectX(5f, 0f),
            height * 0.5f + projectY(0f, 0f),
            axisPaint,
        )
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        scaleDetector.onTouchEvent(event)
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                lastX = event.x
                lastY = event.y
            }
            MotionEvent.ACTION_MOVE -> {
                if (!scaleDetector.isInProgress) {
                    yaw += (event.x - lastX) * 0.008f
                    elevation = (elevation + (event.y - lastY) * 0.006f)
                        .coerceIn(-0.15f, 1.48f)
                    lastX = event.x
                    lastY = event.y
                    invalidate()
                }
            }
            MotionEvent.ACTION_UP -> performClick()
        }
        return true
    }

    override fun performClick(): Boolean {
        super.performClick()
        return true
    }
}
