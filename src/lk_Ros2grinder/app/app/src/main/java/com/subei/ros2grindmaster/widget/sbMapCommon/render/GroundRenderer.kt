package com.subei.ros2grindmaster.widget.sbMapCommon.render

import android.opengl.GLES20
import android.opengl.Matrix
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import java.nio.FloatBuffer
import kotlin.math.max

/**
 * 地面网格渲染器
 *
 * 从 [SbMapRenderer] 中提取地面（Ground Plane）绘制逻辑，
 * 支持 2D 细密网格 / 3D 自适应疏密网格。
 */
internal class GroundRenderer(
    private val lineProgram: Int,
    private val lineVertexBuffer: FloatBuffer,
    private val maxLineVertices: Int,
    private val modelMatrix: FloatArray,
    private val viewMatrix: FloatArray,
    private val projectionMatrix: FloatArray,
    private val mvpMatrix: FloatArray,
    private var themeColors: SbThemeColors,
) {
    // ═══════════════════════════════════════════
    // 标准网格步长列表
    // ═══════════════════════════════════════════
    private val standardSteps = floatArrayOf(0.5f, 1f, 2f, 5f, 10f, 20f, 50f)

    // 绘制热路径复用：句柄构造期缓存（program 已链接），颜色数组复用避免每帧分配
    private val mvpHandle = GLES20.glGetUniformLocation(lineProgram, "uMvpMatrix")
    private val colorHandle = GLES20.glGetUniformLocation(lineProgram, "uColor")
    private val posHandle = GLES20.glGetAttribLocation(lineProgram, "aPosition")
    private val colorArray = FloatArray(4)

    fun updateTheme(colors: SbThemeColors) {
        themeColors = colors
    }

    fun draw(
        cameraTargetX: Float,
        cameraTargetZ: Float,
        cameraDistance: Float,
        cameraPitch: Float,
        mapWidthM: Float,
        mapHeightM: Float,
    ) {
        val groundSize = max(mapWidthM, mapHeightM) * 2f

        // 根据缩放级别自适应网格密度（2D模式下更精细）
        val is2D = cameraPitch < 10f
        val baseGridStep = if (is2D) 0.5f else 1.0f
        val distanceFactor = cameraDistance / 30f
        var gridStep = baseGridStep * distanceFactor
        gridStep = standardSteps.firstOrNull { it >= gridStep } ?: standardSteps.last()

        GLES20.glUseProgram(lineProgram)

        Matrix.setIdentityM(modelMatrix, 0)
        Matrix.multiplyMM(mvpMatrix, 0, viewMatrix, 0, modelMatrix, 0)
        Matrix.multiplyMM(mvpMatrix, 0, projectionMatrix, 0, mvpMatrix, 0)

        GLES20.glUniformMatrix4fv(mvpHandle, 1, false, mvpMatrix, 0)

        // 2D模式下网格线更清晰
        val alpha = if (is2D) 0.4f else 0.3f
        colorArray[0] = (themeColors.grid shr 16 and 0xFF) / 255f
        colorArray[1] = (themeColors.grid shr 8 and 0xFF) / 255f
        colorArray[2] = (themeColors.grid and 0xFF) / 255f
        colorArray[3] = alpha
        GLES20.glUniform4fv(colorHandle, 1, colorArray, 0)

        val halfSize = groundSize / 2f
        val startX = cameraTargetX - halfSize
        val endX = cameraTargetX + halfSize
        val startZ = cameraTargetZ - halfSize
        val endZ = cameraTargetZ + halfSize

        lineVertexBuffer.position(0)
        var vertexCount = 0

        var z = startZ - (startZ % gridStep)
        while (z <= endZ && vertexCount < maxLineVertices / 3 - 2) {
            lineVertexBuffer.put(startX); lineVertexBuffer.put(-0.01f); lineVertexBuffer.put(z)
            lineVertexBuffer.put(endX); lineVertexBuffer.put(-0.01f); lineVertexBuffer.put(z)
            vertexCount += 2
            z += gridStep
        }

        var x = startX - (startX % gridStep)
        while (x <= endX && vertexCount < maxLineVertices / 3 - 2) {
            lineVertexBuffer.put(x); lineVertexBuffer.put(-0.01f); lineVertexBuffer.put(startZ)
            lineVertexBuffer.put(x); lineVertexBuffer.put(-0.01f); lineVertexBuffer.put(endZ)
            vertexCount += 2
            x += gridStep
        }

        if (vertexCount > 0) {
            lineVertexBuffer.position(0)
            GLES20.glEnableVertexAttribArray(posHandle)
            GLES20.glVertexAttribPointer(posHandle, 3, GLES20.GL_FLOAT, false, 0, lineVertexBuffer)
            GLES20.glDrawArrays(GLES20.GL_LINES, 0, vertexCount)
            GLES20.glDisableVertexAttribArray(posHandle)
        }
    }
}
