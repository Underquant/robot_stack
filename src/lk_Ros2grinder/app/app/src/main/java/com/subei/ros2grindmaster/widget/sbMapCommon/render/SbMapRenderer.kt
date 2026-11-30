package com.subei.ros2grindmaster.widget.sbMapCommon.render

import android.content.Context
import android.util.Log
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.graphics.BitmapFactory
import android.graphics.Bitmap
import java.io.ByteArrayOutputStream
import java.io.ByteArrayInputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import android.opengl.Matrix
import android.opengl.GLUtils
import com.subei.ros2grindmaster.widget.manager.mapThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.*
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
import kotlin.math.*

/**
 * OpenGL 地图主渲染器（编排器）
 *
 * 负责 OpenGL 上下文管理（shader/纹理/缓冲区/相机/MVP），
 * 将具体绘制委托给模块化子渲染器 [GroundRenderer] / [RobotRenderer] / [OverlayRenderer]。
 */
class SbMapRenderer(
    private val context: Context,
) : GLSurfaceView.Renderer {

    // ═══════════════════════════════════════════
    // Shader 源码
    // ═══════════════════════════════════════════
    companion object {
        // ── Shader 源码 ──
        const val COLOR_VERTEX_SHADER = """
            uniform mat4 uMvpMatrix;
            attribute vec4 aPosition;
            void main() {
                gl_Position = uMvpMatrix * aPosition;
            }
        """
        const val COLOR_FRAGMENT_SHADER = """
            precision mediump float;
            uniform vec4 uColor;
            void main() {
                gl_FragColor = uColor;
            }
        """
        const val LINE_VERTEX_SHADER = """
            uniform mat4 uMvpMatrix;
            attribute vec4 aPosition;
            void main() {
                gl_Position = uMvpMatrix * aPosition;
            }
        """
        const val LINE_FRAGMENT_SHADER = """
            precision mediump float;
            uniform vec4 uColor;
            void main() {
                gl_FragColor = uColor;
            }
        """
        const val TEX_VERTEX_SHADER = """
            uniform mat4 uMvpMatrix;
            attribute vec4 aPosition;
            attribute vec2 aTexCoord;
            varying vec2 vTexCoord;
            void main() {
                gl_Position = uMvpMatrix * aPosition;
                vTexCoord = aTexCoord;
            }
        """
        const val TEX_FRAGMENT_SHADER = """
            precision mediump float;
            uniform sampler2D uTexture;
            uniform float uAlpha;
            varying vec2 vTexCoord;
            void main() {
                vec4 c = texture2D(uTexture, vTexCoord);
                gl_FragColor = vec4(c.rgb, c.a * uAlpha);
            }
        """

        // ── 7 个预设视角: (distance, yaw, pitch) ──
        val PRESETS = arrayOf(
            floatArrayOf(20f, 0f, 0f),                           // 俯视 (top)
            floatArrayOf(20f, -(PI.toFloat()) / 4f, 0.9f),      // 斜视 (oblique)
            floatArrayOf(20f, -(PI.toFloat()) / 2f, 1.0f),      // 前视 (front)
            floatArrayOf(20f, (PI.toFloat()) / 2f, 1.0f),        // 后视 (back)
            floatArrayOf(20f, PI.toFloat(), 1.0f),               // 左视
            floatArrayOf(20f, 0f, 1.0f),                         // 右视
            floatArrayOf(40f, -(PI.toFloat()) / 4f, 1.2f),      // 全景 (pano)
        )
        val PRESET_NAMES = arrayOf("俯视", "斜视", "前视", "后视", "左视", "右视", "全景")

        private const val TAG = "SbMapRenderer"

        /**
         * 全量纹理上传失败后的重试间隔（拍）。
         *
         * [applyDiff] 在 `mapTextureValid == false` 时会重新触发全量上传，而一次全量上传要
         * 重新烘焙整幅像素（整图 2000² = 400 万格）并上传约 16MB。失败若持续（纹理内存不足、
         * GL 状态异常），不节流就等于每个地图推送周期都在 GL 线程上白做一次全量烘焙。
         */
        private const val FULL_UPLOAD_RETRY_INTERVAL = 10
    }

    // ═══════════════════════════════════════════
    // OpenGL 资源
    // ═══════════════════════════════════════════
    private var colorProgram: Int = 0
    private var lineProgram: Int = 0
    private var texProgram: Int = 0

    private var mapTextureId: Int = 0
    private var mapTextureWidth: Int = 0
    private var mapTextureHeight: Int = 0
    private var mapTextureValid: Boolean = false

    // 地图纹理仅颜色数据（供全量更新复用）
    private var mapColorBitmap: Bitmap? = null

    /**
     * 当前栅格原始像素（PGM 单通道字节）。
     *
     * 供 surface 重建（[onSurfaceCreated] 因未开 setPreserveEGLContextOnPause，每次
     * surface 重建都要重传纹理）与主题切换（[updateThemeColors] 需按新主题色重新烘焙）
     * 重新构建纹理。与 [com.subei.ros2grindmaster.widget.sbMapCommon.view.SbMapView] 的
     * `rawBytes` 指向同一个数组，不额外占用内存。
     *
     * 原先此处保存的是 base64 字符串：`setMapData` 拿到字节 → `Base64.encodeToString`
     * （整幅 ≈5.3MB 字符串、O(w*h) 遍历）→ 上传前又 `Base64.decode` 回同一份字节
     * （再一次 O(w*h) 遍历 + ≈4MB 分配）。整图（如 2000×2000 = 400 万格）时
     * 两次纯冗余拷贝各需数十毫秒，且每帧上下文/主题变更都会重跑。改为直接持有字节。
     */
    private var mapRawBytes: ByteArray? = null

    /**
     * 全量重建纹理时的像素暂存数组（复用，按需扩容）。
     *
     * w*h 个 ARGB_8888 像素在整图（如 2000×2000）上是 16MB，每次全量更新都新建一份
     * 会造成明显的分配/GC 抖动，而全量更新在高频推送（编辑地图、主题切换、首次加载）时会被反复触发。
     */
    private var mapPixelBuffer: IntArray = IntArray(0)

    /**
     * 增量 diff 包围盒的像素暂存数组与复用位图（见 [applyIncrementalDiff]）。
     *
     * 增量只覆盖地图的局部，把这一小块取出来改完再局部上传，就不必每包都碰整幅
     * （2000×2000 ≈ 16MB）。两者都按包围盒尺寸复用：数组只在盒变大时扩容，
     * 位图只在盒尺寸变化时重建。
     */
    private var diffBoxBuffer: IntArray = IntArray(0)
    private var diffBoxBitmap: Bitmap? = null

    /**
     * 全量纹理上传的连续失败次数与重试节流计数（见 [applyDiff] / [decodeAndUploadFull]）。
     * 成功即清零；失败期间每 [FULL_UPLOAD_RETRY_INTERVAL] 拍才放行一次重试。
     */
    private var fullUploadFailures = 0
    private var fullUploadRetryTick = 0

    // 顶点缓冲（复用，不频繁分配）
    private val colorVertexBuffer: FloatBuffer = ByteBuffer
        .allocateDirect(8 * 1024 * 1024).order(ByteOrder.nativeOrder()).asFloatBuffer()
    private val lineVertexBuffer: FloatBuffer = ByteBuffer
        .allocateDirect(8 * 1024 * 1024).order(ByteOrder.nativeOrder()).asFloatBuffer()
    private val texVertexBuffer: FloatBuffer = ByteBuffer
        .allocateDirect(128).order(ByteOrder.nativeOrder()).asFloatBuffer()
    private val maxLineVertices = 200000

    // ═══════════════════════════════════════════
    // 矩阵
    // ═══════════════════════════════════════════
    private val modelMatrix = FloatArray(16)
    private val viewMatrix = FloatArray(16)
    private val projectionMatrix = FloatArray(16)
    private val mvpMatrix = FloatArray(16)

    // 纹理 program 的句柄（onSurfaceCreated 中 program 链接后解析一次，避免每帧按字符串查表）
    private var texMvpHandle = -1
    private var texTextureHandle = -1
    private var texAlphaHandle = -1
    private var texPosHandle = -1
    private var texTexCoordHandle = -1

    // ═══════════════════════════════════════════
    // 相机状态
    // ═══════════════════════════════════════════
    // @Volatile：这些字段在 GL 线程（onDrawFrame）读取，
    // 在主线程（SbMapGlContainer 缩放、SbMapOsmView Choreographer 同步）写入，
    // volatile 保证跨线程可见性（单字段原子读写，无需复合原子性）
    @Volatile
    var cameraTargetX: Float = 0f
        internal set
    @Volatile
    var cameraTargetZ: Float = 0f
        internal set
    @Volatile
    var cameraDistance: Float = 20f
        internal set
    @Volatile
    var cameraYaw: Float = 0f
        internal set
    @Volatile
    var cameraPitch: Float = 0f
        internal set

    // 预设视角索引
    var presetIndex: Int = 0
        internal set

    // ═══════════════════════════════════════════
    // 主题
    // ═══════════════════════════════════════════
    var themeColors: SbThemeColors = mapThemeColors()
        private set

    /**
     * 栅格值 → ARGB 颜色查表（256 项，按无符号字节索引）。
     *
     * 全图烘焙时逐像素执行 `when` 分支在大地图（2000×2000 ≈ 400 万像素）上是可观开销，
     * 改为一次数组取值。主题色变化时由 [rebuildColorLut] 重建。
     */
    private val colorLut = IntArray(256)

    private fun rebuildColorLut() {
        val obstacle = themeColors.occupiedHot
        val base = themeColors.unknown
        for (v in 0..255) colorLut[v] = if (v == 100) obstacle else base
    }

    init {
        rebuildColorLut()
    }

    // ═══════════════════════════════════════════
    // 子渲染器
    // ═══════════════════════════════════════════
    private lateinit var groundRenderer: GroundRenderer
    private lateinit var overlayRenderer: OverlayRenderer
    private lateinit var robotRenderer: RobotRenderer
    private lateinit var hudRenderer: HudRenderer

    /** 视图尺寸（onSurfaceChanged 更新） */
    var viewWidth: Int = 0; private set
    var viewHeight: Int = 0; private set

    // ═══════════════════════════════════════════
    // 栅格地图数据
    // ═══════════════════════════════════════════
    var gridMapData: SbGridMapData = SbGridMapData()
        private set

    var markers: List<SbMarker> = emptyList()
    var areas: List<SbRenderArea> = emptyList()

    var showRobot: Boolean = true
    var robotX: Double = 0.0
    var robotY: Double = 0.0
    var robotAngle: Double = 0.0
    var robotTrail: List<Pair<Double, Double>> = emptyList()

    var navGoalX: Float? = null
    var navGoalY: Float? = null
    var navOriginX: Float? = null
    var navOriginY: Float? = null
    var navPath: List<Pair<Double, Double>> = emptyList()
    /** 本次作业的路径着色区间（含端点）；null = 整条路径都用强调色 */
    var navSegExec: SbNavExecRange? = null
    var showNavGoal: Boolean = false
    var showNavPath: Boolean = false
    var showNavOrigin: Boolean = false

    var showScaleBar: Boolean = true
    var showCompass: Boolean = true

    var frameTick: Int = 0
        private set
    var showPickCrosshair: Boolean = false

    /** 透明背景模式（为 sbMapOsm 提供 OSM 底图上的叠加层）*/
    var transparentBackground: Boolean = false

    /** 透明模式下是否仍绘制栅格纹理（默认 false，避免遮挡 OSM 底图） */
    var showTextureInTransparentMode: Boolean = false

    /** 透明模式下栅格纹理的叠加透明度（0~1；无 GPS 锚点退化模式设为 1 全不透明） */
    var transparentTextureAlpha: Float = 0.55f

    /**
     * 透明模式下强制不透明渲染（深色皮肤专用）。
     * 为 true 时：清屏色用主题背景色（不透明 alpha=1），栅格纹理全不透明，
     * GL 层完全覆盖下方 OSM 底图 —— 消除透明 GL 层与 OSM 合成导致的闪烁，
     * 同时让地图配色（bg/free/unknown/occupied）完全跟随主题。
     */
    var forceOpaqueInTransparent: Boolean = false

    // 回调
    var onRenderComplete: (() -> Unit)? = null

    /** 可选的 [MapRenderSource] 实现，设置后子渲染器可从中获取数据 */
    var renderSource: MapRenderSource? = null
        set(value) {
            field = value
            // overlayRenderer 在 onSurfaceCreated 中创建，GL 就绪前仅缓存字段
            if (::overlayRenderer.isInitialized) {
                overlayRenderer.renderSource = value
            }
        }

    // ═══════════════════════════════════════════
    // GLSurfaceView.Renderer 实现
    // ═══════════════════════════════════════════

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        frameTick = 0
        if (transparentBackground) {
            GLES20.glClearColor(0f, 0f, 0f, 0f)
        } else {
            GLES20.glClearColor(
                themeColors.bg.redFloat(),
                themeColors.bg.greenFloat(),
                themeColors.bg.blueFloat(),
                1f
            )
        }
        GLES20.glEnable(GLES20.GL_BLEND)
        GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA)
        // 关掉 GL 抖动（默认是开启的）：本渲染器只有少量纯色（底图两色 + 路径/标记色），
        // dither 会把颜色量化误差抖成细密噪点，在路径白边与底图交界这种邻近色阶处最明显，
        // 观感就是"线的周围一圈杂色"。
        GLES20.glDisable(GLES20.GL_DITHER)

        colorProgram = createProgram(COLOR_VERTEX_SHADER, COLOR_FRAGMENT_SHADER)
        lineProgram = createProgram(LINE_VERTEX_SHADER, LINE_FRAGMENT_SHADER)
        texProgram = createProgram(TEX_VERTEX_SHADER, TEX_FRAGMENT_SHADER)

        // 纹理 program 句柄一次解析（每帧 drawGroundTexture 原先按字符串查表 8 次）
        texMvpHandle = GLES20.glGetUniformLocation(texProgram, "uMvpMatrix")
        texTextureHandle = GLES20.glGetUniformLocation(texProgram, "uTexture")
        texAlphaHandle = GLES20.glGetUniformLocation(texProgram, "uAlpha")
        texPosHandle = GLES20.glGetAttribLocation(texProgram, "aPosition")
        texTexCoordHandle = GLES20.glGetAttribLocation(texProgram, "aTexCoord")

        // 栅格方片顶点（位置 xyz + UV）恒定，一次写入复用缓冲，无需每帧重建
        texVertexBuffer.position(0)
        texVertexBuffer.put(floatArrayOf(0f, 0f, 0f, 0f, 0f))
        texVertexBuffer.put(floatArrayOf(1f, 0f, 0f, 1f, 0f))
        texVertexBuffer.put(floatArrayOf(1f, 0f, 1f, 1f, 1f))
        texVertexBuffer.put(floatArrayOf(0f, 0f, 0f, 0f, 0f))
        texVertexBuffer.put(floatArrayOf(1f, 0f, 1f, 1f, 1f))
        texVertexBuffer.put(floatArrayOf(0f, 0f, 1f, 0f, 1f))

        groundRenderer = GroundRenderer(
            lineProgram, lineVertexBuffer, maxLineVertices,
            modelMatrix, viewMatrix, projectionMatrix, mvpMatrix,
            themeColors
        )
        overlayRenderer = OverlayRenderer(
            colorProgram, lineProgram,
            colorVertexBuffer, lineVertexBuffer,
            modelMatrix, viewMatrix, projectionMatrix, mvpMatrix,
            themeColors
        )
        robotRenderer = RobotRenderer(
            colorProgram, lineProgram,
            colorVertexBuffer, lineVertexBuffer,
            modelMatrix, viewMatrix, projectionMatrix, mvpMatrix,
            themeColors
        )
        hudRenderer = HudRenderer(context, themeColors)

        // 纹理上传可能发生在 GL 上下文就绪之前（queueEvent 在 surface 创建前执行时
        // GL 调用静默失败，texId 恒为 0 且纹理不可见），上下文就绪后重放一次。
        // 注意：GLSurfaceView 未启用 setPreserveEGLContextOnPause，每次 surface 重建
        // （如从选点页确认返回）都会创建全新上下文，旧纹理 ID 已失效；mapTextureValid
        // 不会因上下文销毁而复位，若沿用旧条件会跳过重传，旧 ID 指向空纹理 → 地图整块变黑，
        // 因此这里无条件重置纹理状态并重新上传。
        mapTextureId = 0
        mapTextureValid = false
        // 全新 GL 上下文，历史失败计数不参与节流（否则切回本页要等若干拍才重传纹理）
        fullUploadFailures = 0
        fullUploadRetryTick = 0
        if (gridMapData.available) {
            decodeAndUploadFull()
        }
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        viewWidth = width; viewHeight = height
        GLES20.glViewport(0, 0, width, height)
        // 覆盖层按"屏幕像素恒定宽度"绘制（如导航路径几何带）时用它换算世界尺寸
        if (::overlayRenderer.isInitialized) {
            overlayRenderer.viewportHeightPx = height.toFloat()
        }
        // 投影矩阵不再在此构建：相机距离/俯仰角可能在 surface 建立后变化
        // （如自动取景、缩放、OSM 同步），一次性构建会导致投影过期、画面比例失真，
        // 因此在 updateCamera 中每帧按当前状态重建。
    }

    override fun onDrawFrame(gl: GL10?) {
        frameTick++

        // 更新相机
        updateCamera()

        val scope = renderSource
        val tw = if (scope != null) scope.theme else themeColors

        // ── 统一每帧设置清屏色，防止 GL 状态缓存/主题切换后未同步导致外围发黑 ──
        if (transparentBackground) {
            // 深色皮肤强制不透明：用主题背景色清屏（alpha=1），GL 层覆盖 OSM 底图，
            // 避免透明合成闪烁，且整图配色完全跟随主题（unknown 像素透明 → 露出主题 bg）
            if (forceOpaqueInTransparent) {
                GLES20.glClearColor(
                    themeColors.bg.redFloat(),
                    themeColors.bg.greenFloat(),
                    themeColors.bg.blueFloat(),
                    1f
                )
            } else {
                GLES20.glClearColor(0f, 0f, 0f, 0f)
            }
        } else {
            // 非透明模式：清屏色 = 地图底色（mapBg），每帧重设以确保主题切换时
            // 不再残留 onSurfaceCreated 的旧清屏色（尤其是从深色→浅色后仍为黑色）
            GLES20.glClearColor(
                themeColors.bg.redFloat(),
                themeColors.bg.greenFloat(),
                themeColors.bg.blueFloat(),
                1f
            )
        }
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT)

        // ── 透明模式下可选绘制栅格纹理（showTextureInTransparentMode 控制） ──
        if (transparentBackground) {
            if (showTextureInTransparentMode && mapTextureValid) {
                drawGroundTexture()
            }
        } else {
            // 栅格纹理原先在此先画一次、网格之后再画一次。纹理在非透明模式下 alpha = 1
            // （见 drawGroundTexture 的 texAlpha），后一次已完全覆盖前一次，
            // 所以前一次是纯重复的整幅纹理绘制（每帧 +1 次四边形提交与矩阵/uniform 计算）——删掉。
            // ── 1. 绘制地面网格（委托 GroundRenderer）──
            groundRenderer.updateTheme(tw)
            groundRenderer.draw(
                cameraTargetX, cameraTargetZ,
                cameraDistance, cameraPitch,
                mapWidthM(), mapHeightM()
            )

            // ── 2. 绘制栅格地图纹理（覆盖在网格之上）──
            drawGroundTexture()
        }

        // ── 4. 绘制 markers / areas / nav / trail（委托 OverlayRenderer）──
        overlayRenderer.updateTheme(tw)
        overlayRenderer.drawMarkers(markers, cameraDistance, cameraYaw)
        // 区域绘制中的顶点预览：把临时顶点连成折线并闭合（前缀见 MapAreaEditor）
        // 颜色使用固定常量，不取顶点标记色（选中顶点会换高亮色，避免预览色跳变）
        val tempAreaMarkers = MapAreaUtils.tempAreaMarkersOrdered(markers) { it.id }
        if (tempAreaMarkers.size >= 2) {
            overlayRenderer.drawAreaDrawingPreview(
                tempAreaMarkers.map { Pair(it.x.toFloat(), it.y.toFloat()) },
                TEMP_AREA_PREVIEW_COLOR
            )
        }
        overlayRenderer.drawAreas(areas)
        // 区域编辑点（顶点 / 边中点）圆点：必须画在区域轮廓之后，
        // 否则轮廓线会横穿圆点中心（GL 未开深度测试，绘制顺序即层叠顺序）
        overlayRenderer.drawAreaPointDots(markers, cameraDistance)
        // 整体操作手柄画得最晚，保证不被区域填充/描边压住（半透明填充盖上去会忽明忽暗）
        overlayRenderer.drawAreaHandles(markers, cameraDistance)
        navGoalX?.let { gx ->
            navGoalY?.let { gy ->
                if (showNavGoal) overlayRenderer.drawNavGoal(gx, gy, cameraDistance)
            }
        }
        navOriginX?.let { ox ->
            navOriginY?.let { oy ->
                if (showNavOrigin) overlayRenderer.drawNavOrigin(ox, oy, cameraDistance)
            }
        }
        if (showNavPath && navPath.size >= 2) {
            overlayRenderer.drawNavPath(navPath, cameraDistance, navSegExec)
        }
        if (robotTrail.isNotEmpty()) {
            overlayRenderer.drawTrail(robotTrail)
        }

        // ── 5. 绘制机器人（委托 RobotRenderer）──
        robotRenderer.updateTheme(tw)
        if (showRobot) {
            robotRenderer.draw(
                robotX.toFloat(), robotY.toFloat(), robotAngle,
                cameraYaw, cameraDistance, frameTick
            )
        }

        // ── 6. HUD（十字准星、比例尺）─ 由 view 层处理 ──
        onRenderComplete?.invoke()
    }

    // ═══════════════════════════════════════════
    // 相机控制
    // ═══════════════════════════════════════════

    private fun updateCamera() {
        // 每帧基于当前相机状态重建投影矩阵（与 viewport 尺寸、距离、俯仰角保持同步）
        val aspect = if (viewWidth > 0 && viewHeight > 0) viewWidth.toFloat() / viewHeight.toFloat() else 1f
        if (cameraPitch < 0.05f) {
            // ── 2D 正俯视 ──
            // 旧实现用 setLookAtM(eye=(*, dist, *+dist), up=(0,1,0))，相机有 +Z 偏移且
            // up 与 forward 接近平行 → 屏幕上方对应 -Z（栅格 y 减小=向南），与 OSM 底图
            // （屏幕上方=向北）方向相反，导致叠加层与底图南北颠倒、拖动不同步。
            //
            // 正确做法：用 rotateM 构建 view 矩阵，让栅格坐标 (x, y) 直接映射到屏幕
            // （x 向右=向东，y 向上=向北），并支持绕中心旋转（跟随 OSM mapOrientation）。
            Matrix.orthoM(projectionMatrix, 0,
                -aspect * cameraDistance, aspect * cameraDistance,
                -cameraDistance, cameraDistance,
                0.1f, 3000f
            )
            // viewMatrix = T(0,0,-dist) * Rx(-90) * Ry(-yaw) * T(-cx,0,-cz)
            // 变换顺序（作用于点 P）：
            //   1. T(-cx,0,-cz):  把相机目标移到原点
            //   2. Ry(-yaw):     绕 Y 轴旋转 -yaw（对应 OSM 顺时针旋转）
            //   3. Rx(-90):       世界 Z → 观察 Y（栅格 y 向北显示在屏幕上方）
            //   4. T(0,0,-dist):  平移到相机空间（相机在 +Z 方向，距离 dist）
            val yawDeg = Math.toDegrees(cameraYaw.toDouble()).toFloat()
            Matrix.setIdentityM(viewMatrix, 0)
            Matrix.translateM(viewMatrix, 0, 0f, 0f, -cameraDistance)
            Matrix.rotateM(viewMatrix, 0, -90f, 1f, 0f, 0f)
            Matrix.rotateM(viewMatrix, 0, -yawDeg, 0f, 1f, 0f)
            Matrix.translateM(viewMatrix, 0, -cameraTargetX, 0f, -cameraTargetZ)
        } else {
            // ── 3D 透视投影 ──
            Matrix.perspectiveM(projectionMatrix, 0, 45f, aspect, 0.1f, 500f)
            val eyeX = cameraTargetX + cameraDistance * cos(cameraPitch) * sin(cameraYaw)
            val eyeY = cameraDistance * sin(cameraPitch)
            val eyeZ = cameraTargetZ + cameraDistance * cos(cameraPitch) * cos(cameraYaw)
            Matrix.setLookAtM(
                viewMatrix, 0,
                eyeX, eyeY, eyeZ,
                cameraTargetX, 0f, cameraTargetZ,
                0f, 1f, 0f
            )
        }
    }

    /**
     * 从原始字节数据设置栅格地图（用于 SbMapView 直接调用）
     *
     * 原始像素直接存入 [mapRawBytes]，不再编码为 base64（见 [mapRawBytes] 注释）。
     */
    fun setMapData(data: ByteArray, width: Int, height: Int, originX: Float = 0f, originY: Float = 0f, resolution: Float = 0.05f) {
        gridMapData = SbGridMapData(
            available = true,
            width = width,
            height = height,
            resolution = resolution.toDouble(),
            originX = originX.toDouble(),
            originY = originY.toDouble(),
            data = ""
        )
        mapRawBytes = data
        decodeAndUploadFull()
    }

    /**
     * 清除地图纹理
     */
    fun clearMap() {
        release()
    }

    /**
     * 应用预设视角（0-6）
     */
    fun applyPreset(index: Int) {
        val i = index.coerceIn(0, PRESETS.lastIndex)
        presetIndex = i
        val p = PRESETS[i]
        cameraDistance = p[0]
        cameraYaw = p[1]
        cameraPitch = p[2]
    }

    /** 切换到下一个预设视角 */
    fun nextPreset() {
        applyPreset((presetIndex + 1) % PRESETS.size)
    }

    fun pan(dx: Float, dy: Float) {
        val factor = cameraDistance * 0.002f
        cameraTargetX += dx * factor
        cameraTargetZ += dy * factor
    }

    /**
     * 20 级等比缩放（0=最远, 19=最近）
     */
    fun zoomLevel(level: Int) {
        cameraDistance = SbZoomSpec.distanceForLevel(level)
            .coerceIn(SbZoomSpec.MIN_DIST, SbZoomSpec.MAX_DIST)
    }

    fun zoom(factor: Float) {
        cameraDistance = (cameraDistance / factor)
            .coerceIn(SbZoomSpec.MIN_DIST, SbZoomSpec.MAX_DIST)
    }

    fun zoomTo(dist: Float) {
        cameraDistance = dist.coerceIn(SbZoomSpec.MIN_DIST, SbZoomSpec.MAX_DIST)
    }

    /** 当前缩放级别（0-19） */
    val currentZoomLevel: Int get() = SbZoomSpec.levelForDistance(cameraDistance)

    fun rotate(deltaYaw: Float) {
        cameraYaw += deltaYaw
    }

    fun setTarget(x: Float, z: Float) {
        cameraTargetX = x
        cameraTargetZ = z
    }

    fun setYaw(yaw: Float) {
        cameraYaw = yaw
    }

    fun setPitch(pitch: Float) {
        cameraPitch = pitch.coerceIn(0f, PI.toFloat() / 2f - 0.05f)
    }

    fun set2DMode() {
        cameraPitch = 0f
        cameraYaw = 0f
    }

    fun set3DMode() {
        if (cameraPitch < 0.1f) {
            applyPreset(1) // 默认斜视
        }
    }

    val is3DMode: Boolean get() = cameraPitch > 0.05f

    // ═══════════════════════════════════════════
    // 主题更新
    // ═══════════════════════════════════════════

    fun updateThemeColors(colors: SbThemeColors) {
        val changed = colors != themeColors
        themeColors = colors
        if (changed) rebuildColorLut()
        // 子渲染器在 onSurfaceCreated 中创建；GL 上下文就绪前调用时仅缓存主题色
        if (!::groundRenderer.isInitialized) return
        groundRenderer.updateTheme(colors)
        overlayRenderer.updateTheme(colors)
        robotRenderer.updateTheme(colors)
        hudRenderer.updateTheme(colors)
        // 清屏色跟随主题（透明模式保持全透明，不参与）
        if (!transparentBackground) {
            GLES20.glClearColor(
                colors.bg.redFloat(),
                colors.bg.greenFloat(),
                colors.bg.blueFloat(),
                1f
            )
        }
        // 主题色变化后重建栅格纹理颜色（纹理像素在 decode 时按主题色烘焙）。
        // 配色未变时不重烘焙：大地图整幅重建 + 重传（2000² ≈ 16MB）代价很高，
        // 而主题回调在页面切换/重复设置时会被多次触发。
        if (changed && mapTextureValid && gridMapData.available) {
            decodeAndUploadFull()
        }
    }

    // ═══════════════════════════════════════════
    // 栅格地图数据处理
    // ═══════════════════════════════════════════

    fun applyDiff(diff: SbMapDiff) {
        if (!mapTextureValid || diff.full) {
            // 纹理未建立/已失效，只能整幅重建。失败过则按 [FULL_UPLOAD_RETRY_INTERVAL] 退避重试：
            // 一次失败不该让地图永久空白，但持续失败也不该按推送频率反复烘焙整幅。
            if (gridMapData.available && shouldRetryFullUpload()) {
                decodeAndUploadFull()
            }
            return
        }
        applyIncrementalDiff(diff)
    }

    /**
     * 全量上传的重试门控：未失败过时每次放行（首次加载、正常全量更新）；
     * 一旦失败过，则每 [FULL_UPLOAD_RETRY_INTERVAL] 拍才放行一次。
     *
     * 由 [applyDiff] 每次调用推进节拍，因此节流粒度跟随地图推送频率（常态约 2Hz）。
     */
    private fun shouldRetryFullUpload(): Boolean {
        if (fullUploadFailures == 0) return true
        if (++fullUploadRetryTick < FULL_UPLOAD_RETRY_INTERVAL) return false
        fullUploadRetryTick = 0
        return true
    }

    /**
     * 记一次全量上传失败：累计次数并按需输出日志（首次 + 每 [FULL_UPLOAD_RETRY_INTERVAL] 次），
     * 使"地图空白"这类只表现为结果的现象在日志里有线索可查 —— 原先异常对象被直接吞掉，
     * 失败原因（数据长度不符 / GL 异常）完全不可见。
     */
    private fun onFullUploadFailed(reason: String) {
        fullUploadFailures++
        if (fullUploadFailures == 1 || fullUploadFailures % FULL_UPLOAD_RETRY_INTERVAL == 0) {
            Log.w(TAG, "全量纹理上传失败（连续 $fullUploadFailures 次）: $reason")
        }
    }

    private fun decodeAndUploadFull() {
        val gd = gridMapData
        // 数据尚未到达（引擎刚建/地图刚清空）：不算失败，下次推送再试
        val bytes = mapRawBytes ?: return
        try {
            if (bytes.size != gd.width * gd.height) {
                onFullUploadFailed("栅格数据长度 ${bytes.size} 与尺寸 ${gd.width}x${gd.height} 不符")
                return
            }

            if (mapTextureId == 0) {
                val texIds = IntArray(1)
                GLES20.glGenTextures(1, texIds, 0)
                mapTextureId = texIds[0]
            }

            val bitmap = buildMapColorBitmap(gd.width, gd.height, bytes)
            mapColorBitmap = bitmap

            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, mapTextureId)
            // 使用 NEAREST 硬边采样：栅格地图只有两种颜色（障碍/底色），
            // LINEAR 插值会在边界产生灰色中间色，视觉上呈现"细碎小障碍"噪点
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_NEAREST)
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_NEAREST)
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE)
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE)
            GLUtils.texImage2D(GLES20.GL_TEXTURE_2D, 0, bitmap, 0)
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, 0)

            mapTextureWidth = gd.width
            mapTextureHeight = gd.height
            mapTextureValid = true
            if (fullUploadFailures > 0) {
                Log.w(TAG, "全量纹理上传在连续失败 $fullUploadFailures 次后恢复")
                fullUploadFailures = 0
            }
        } catch (e: Exception) {
            mapTextureValid = false
            onFullUploadFailed("GL 上传异常: ${e.message}")
        }
    }

    /**
     * 应用增量 diff。
     *
     * 后端增量包是 `[idx, value]` **两元素**线性索引布局（robot-controller/sbRos/core/
     * gridmap.py `_diff_data`：`k = row * w + col`），与 [com.subei.ros2grindmaster.data.model.MapDiffData.toFullByteArray]
     * 及 Canvas 引擎（SbMapCanvas3dView.applyDiff）一致。原先此处按 `[col, row, value]`
     * 三元素读取，与所有生产者都不符，`if (cell.size < 3) continue` 会把每一格都跳过，
     * 增量静默不生效（地图停在上一帧全量）。
     *
     * 同时把值写回 [mapRawBytes]：位图是从 rawBytes 烘焙出来的，只改位图的话，
     * 切主题或纹理失效后重建（decodeAndUploadFull）会拿旧字节重烘焙，把已应用的增量整体回退。
     *
     * ## 局部化（性能）
     * 本函数运行在 GL 渲染线程（[com.subei.ros2grindmaster.widget.sbMapCommon.view.SbMapView.applyMapDiff]
     * 用 `queueEvent` 投递）。后端单包最多 `_MAX_DIFF` = 20000 格，逐格 `Bitmap.setPixel` 就是
     * 20000 次 JNI，末尾再 `texSubImage2D(..., 0, 0, bitmap)` 上传整幅位图（整图 2000² ≈ 16MB），
     * 直接卡住渲染线程。改为**包围盒**：先扫一遍求所有变化格的最小外接矩形，只把这一小块
     * `getPixels` 出来、改完 `setPixels` 回去，最后只上传这个盒。JNI 从 N 次降到 4 次，
     * 上传量从整幅降到盒面积（建图增量集中在局部，盒远小于整图）。
     */
    private fun applyIncrementalDiff(diff: SbMapDiff) {
        val bitmap = mapColorBitmap ?: return
        val bw = bitmap.width
        val bh = bitmap.height
        val bytes = mapRawBytes

        // ── 1. 第一遍：写回 rawBytes，并求包围盒（Bitmap 行序，已翻转）──
        var minCol = bw
        var maxCol = -1
        var minRow = bh
        var maxRow = -1
        diff.forEachCell { idx, rawValue ->
            if (idx < 0 || idx >= bw * bh) return@forEachCell
            val value = rawValue and 0xFF
            if (bytes != null && idx < bytes.size) bytes[idx] = value.toByte()
            val col = idx % bw
            val row = bh - 1 - idx / bw   // 增量 row 为 PGM 行序（row 0=北/顶部），Bitmap 行序相反
            if (col < minCol) minCol = col
            if (col > maxCol) maxCol = col
            if (row < minRow) minRow = row
            if (row > maxRow) maxRow = row
        }
        if (maxCol < 0) return   // 没有任何可用格

        val boxW = maxCol - minCol + 1
        val boxH = maxRow - minRow + 1

        try {
            // 盒已接近整图（≥ 1/4 面积）时局部上传失去意义，还要多占一张同样大的位图；
            // 直接按已在第一遍更新过的 rawBytes 重烘焙整幅。
            if (boxW.toLong() * boxH * 4L >= bw.toLong() * bh) {
                decodeAndUploadFull()
                return
            }

            val need = boxW * boxH
            if (diffBoxBuffer.size < need) diffBoxBuffer = IntArray(need)
            val box = diffBoxBuffer
            bitmap.getPixels(box, 0, boxW, minCol, minRow, boxW, boxH)

            // ── 2. 第二遍：按格改盒内像素 ──
            diff.forEachCell { idx, rawValue ->
                if (idx < 0 || idx >= bw * bh) return@forEachCell
                val local = (bh - 1 - idx / bw - minRow) * boxW + (idx % bw - minCol)
                box[local] = pixelForValue(rawValue and 0xFF)
            }
            // 主位图保持与 rawBytes 一致（后续整幅重烘焙/校验都依赖它）
            bitmap.setPixels(box, 0, boxW, minCol, minRow, boxW, boxH)

            // ── 3. 只上传包围盒 ──
            val boxBitmap = obtainDiffBoxBitmap(boxW, boxH)
            boxBitmap.setPixels(box, 0, boxW, 0, 0, boxW, boxH)
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, mapTextureId)
            GLUtils.texSubImage2D(GLES20.GL_TEXTURE_2D, 0, minCol, minRow, boxBitmap)
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, 0)
        } catch (_: Exception) { }
    }

    /**
     * 取一张尺寸为 [boxW]×[boxH] 的复用位图（尺寸变化才重建，旧图立即回收）。
     *
     * 用独立位图（而非主位图的子图）配合 [GLUtils.texSubImage2D] 上传：GLUtils 的 native 实现
     * 按位图自身的 width/height 直接读其像素内存、不认父图的行距，子图会传成乱码；
     * 独立位图行距必等于 width×4，与整幅上传走的是同一条格式推导（ARGB_8888 → GL_RGBA /
     * GL_UNSIGNED_BYTE），配色不会被通道序影响。
     */
    private fun obtainDiffBoxBitmap(boxW: Int, boxH: Int): Bitmap {
        val old = diffBoxBitmap
        if (old != null && !old.isRecycled && old.width == boxW && old.height == boxH) return old
        old?.recycle()
        return Bitmap.createBitmap(boxW, boxH, Bitmap.Config.ARGB_8888).also { diffBoxBitmap = it }
    }

    /**
     * 把 PGM 字节按当前主题色烘焙进像素缓冲，并写入可复用的 Bitmap。
     *
     * 复用策略（原先每次全量更新都新建 Bitmap + IntArray，两份 w*h*4 字节同时存活）：
     * - 像素数组只在容量不足时扩容；
     * - Bitmap 尺寸未变时原地覆盖（[Bitmap.setPixels] 全量写入，无需先清空）；
     *   尺寸变化才重建，并立即 recycle 旧图 —— 旧像素已提交给 GL 纹理，
     *   回收源 Bitmap 不影响已上传的纹理。
     */
    private fun buildMapColorBitmap(w: Int, h: Int, bytes: ByteArray): Bitmap {
        val need = w * h
        if (mapPixelBuffer.size < need) mapPixelBuffer = IntArray(need)
        val pixels = mapPixelBuffer
        val lut = colorLut
        // 翻转行序：PGM row r（row 0=北/顶部）→ Bitmap row (h-1-r)
        // 使 PGM 顶部（北）落到 Bitmap 底部（GL v=0），与覆盖层世界坐标 y 方向对齐。
        // 内层只做一次查表（颜色已按主题预烘焙进 LUT），去掉逐像素分支。
        var src = 0
        var dst = (h - 1) * w
        for (r in 0 until h) {
            for (c in 0 until w) {
                pixels[dst + c] = lut[bytes[src + c].toInt() and 0xFF]
            }
            src += w
            dst -= w
        }
        val old = mapColorBitmap
        val bmp = if (old != null && !old.isRecycled && old.width == w && old.height == h) {
            old
        } else {
            old?.recycle()
            Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        }
        bmp.setPixels(pixels, 0, w, 0, 0, w, h)
        return bmp
    }

    private fun pixelForValue(v: Int): Int = colorLut[v and 0xFF]

    private fun lerpColor(a: Int, b: Int, t: Float): Int {
        val r = (a.redInt() + (b.redInt() - a.redInt()) * t).toInt().coerceIn(0, 255)
        val g = (a.greenInt() + (b.greenInt() - a.greenInt()) * t).toInt().coerceIn(0, 255)
        val bl = (a.blueInt() + (b.blueInt() - a.blueInt()) * t).toInt().coerceIn(0, 255)
        return android.graphics.Color.rgb(r, g, bl)
    }

    // ═══════════════════════════════════════════
    // 栅格地图纹理绘制
    // ═══════════════════════════════════════════

    private fun drawGroundTexture() {
        if (!mapTextureValid || mapTextureId == 0) return

        val gd = gridMapData
        val mapWM = (gd.width * gd.resolution).toFloat()
        val mapHM = (gd.height * gd.resolution).toFloat()
        val originXM = gd.originX.toFloat() - 0f
        val originZM = gd.originY.toFloat() - 0f

        GLES20.glUseProgram(texProgram)
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0)
        GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, mapTextureId)
        GLES20.glUniform1i(texTextureHandle, 0)
        // 透明模式叠加到 OSM 底图时半透明显示；强制不透明（深色皮肤）或非透明模式保持全不透明
        val texAlpha = if (transparentBackground && showTextureInTransparentMode && !forceOpaqueInTransparent) {
            transparentTextureAlpha
        } else {
            1f
        }
        GLES20.glUniform1f(texAlphaHandle, texAlpha)

        Matrix.setIdentityM(modelMatrix, 0)
        Matrix.translateM(modelMatrix, 0, originXM, -0.005f, originZM)
        Matrix.scaleM(modelMatrix, 0, mapWM, 1f, mapHM)
        Matrix.multiplyMM(mvpMatrix, 0, viewMatrix, 0, modelMatrix, 0)
        Matrix.multiplyMM(mvpMatrix, 0, projectionMatrix, 0, mvpMatrix, 0)

        GLES20.glUniformMatrix4fv(texMvpHandle, 1, false, mvpMatrix, 0)

        // 栅格数据 Bitmap 已在 buildMapColorBitmap 中完成行序翻转（PGM row 0=北 →
        // Bitmap row h-1=北，即 GL 纹理 v=0=北/底部），与覆盖层世界坐标 y 方向对齐，
        // 因此这里使用正常 UV 坐标（v 从 0 底部到 1 顶部），不再翻转。
        // 顶点/UV 数据恒定，已在 onSurfaceCreated 中一次性写入 texVertexBuffer
        texVertexBuffer.position(0)
        GLES20.glVertexAttribPointer(texPosHandle, 3, GLES20.GL_FLOAT, false, 20, texVertexBuffer)
        GLES20.glEnableVertexAttribArray(texPosHandle)
        texVertexBuffer.position(3)
        GLES20.glVertexAttribPointer(texTexCoordHandle, 2, GLES20.GL_FLOAT, false, 20, texVertexBuffer)
        GLES20.glEnableVertexAttribArray(texTexCoordHandle)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, 6)
        GLES20.glDisableVertexAttribArray(texPosHandle)
        GLES20.glDisableVertexAttribArray(texTexCoordHandle)
    }

    // ═══════════════════════════════════════════
    // 坐标转换
    // ═══════════════════════════════════════════

    fun screenToWorld(screenX: Float, screenY: Float, viewW: Float, viewH: Float): Pair<Float, Float>? {
        if (!mapTextureValid) return null
        val gd = gridMapData
        if (gd.width == 0 || gd.height == 0) return null

        if (is3DMode) {
            return screenToWorld3D(screenX, screenY, viewW, viewH)
        }

        val mapW = (gd.width * gd.resolution).toFloat()
        val mapH = (gd.height * gd.resolution).toFloat()

        val ndcX = (screenX / viewW) * 2f - 1f
        val ndcZ = -((screenY / viewH) * 2f - 1f)

        val worldX = cameraTargetX + ndcX * cameraDistance
        val worldZ = cameraTargetZ + ndcZ * cameraDistance

        val ox = gd.originX.toFloat()
        val oy = gd.originY.toFloat()
        if (worldX < ox || worldX > ox + mapW || worldZ < oy || worldZ > oy + mapH) return null

        return Pair(worldX, worldZ)
    }

    private fun screenToWorld3D(sx: Float, sy: Float, vw: Float, vh: Float): Pair<Float, Float>? {
        val ndcX = (sx / vw) * 2f - 1f
        val ndcY = -((sy / vh) * 2f - 1f)

        // 从近平面射线出发，与 y=0 平面求交
        val invProj = FloatArray(16)
        Matrix.invertM(invProj, 0, projectionMatrix, 0)
        val invView = FloatArray(16)
        Matrix.invertM(invView, 0, viewMatrix, 0)

        val near = FloatArray(4)
        Matrix.multiplyMV(near, 0, invProj, 0, floatArrayOf(ndcX, ndcY, -1f, 1f), 0)
        val far = FloatArray(4)
        Matrix.multiplyMV(far, 0, invProj, 0, floatArrayOf(ndcX, ndcY, 1f, 1f), 0)

        val nearW = floatArrayOf(0f, 0f, 0f, 0f)
        Matrix.multiplyMV(nearW, 0, invView, 0, floatArrayOf(near[0] / near[3], near[1] / near[3], near[2] / near[3], 1f), 0)
        val farW = floatArrayOf(0f, 0f, 0f, 0f)
        Matrix.multiplyMV(farW, 0, invView, 0, floatArrayOf(far[0] / far[3], far[1] / far[3], far[2] / far[3], 1f), 0)

        val dirX = farW[0] - nearW[0]
        val dirY = farW[1] - nearW[1]
        val dirZ = farW[2] - nearW[2]

        if (abs(dirY) < 1e-7f) return null
        val t = -nearW[1] / dirY
        if (t <= 0f) return null

        return Pair(nearW[0] + dirX * t, nearW[2] + dirZ * t)
    }

    fun worldToScreen(wx: Float, wz: Float, viewW: Float, viewH: Float): Pair<Float, Float>? {
        val vec = floatArrayOf(wx, 0f, wz, 1f)
        val ndc = FloatArray(4)
        Matrix.multiplyMV(ndc, 0, viewMatrix, 0, vec, 0)
        Matrix.multiplyMV(ndc, 0, projectionMatrix, 0, ndc, 0)
        if (ndc[3] == 0f) return null
        ndc[0] /= ndc[3]; ndc[1] /= ndc[3]; ndc[2] /= ndc[3]

        val sx = (ndc[0] * 0.5f + 0.5f) * viewW
        val sy = (0.5f - ndc[1] * 0.5f) * viewH
        return Pair(sx, sy)
    }

    private fun mapWidthM(): Float {
        val d = gridMapData; return if (d.available) (d.width * d.resolution).toFloat() else 10f
    }
    private fun mapHeightM(): Float {
        val d = gridMapData; return if (d.available) (d.height * d.resolution).toFloat() else 10f
    }

    // ═══════════════════════════════════════════
    // Shader 工具
    // ═══════════════════════════════════════════

    private fun createProgram(vs: String, fs: String): Int {
        val vsId = compileShader(GLES20.GL_VERTEX_SHADER, vs)
        val fsId = compileShader(GLES20.GL_FRAGMENT_SHADER, fs)
        val prog = GLES20.glCreateProgram().also {
            GLES20.glAttachShader(it, vsId); GLES20.glAttachShader(it, fsId)
            GLES20.glLinkProgram(it)
        }
        GLES20.glDeleteShader(vsId); GLES20.glDeleteShader(fsId)
        return prog
    }

    private fun compileShader(type: Int, source: String): Int {
        val shader = GLES20.glCreateShader(type)
        GLES20.glShaderSource(shader, source)
        GLES20.glCompileShader(shader)
        return shader
    }

    // ═══════════════════════════════════════════
    // 资源释放
    // ═══════════════════════════════════════════

    fun release() {
        if (mapTextureId != 0) {
            GLES20.glDeleteTextures(1, intArrayOf(mapTextureId), 0)
            mapTextureId = 0
        }
        mapTextureValid = false
        mapColorBitmap?.recycle()
        mapColorBitmap = null
        mapPixelBuffer = IntArray(0)
        diffBoxBitmap?.recycle()
        diffBoxBitmap = null
        diffBoxBuffer = IntArray(0)
        // 整图原始字节（2000² ≈ 3.8MB）与栅格元数据也一并松开：纹理/位图/暂存数组上面已释放，
        // 这两个引用若留着，renderer 只要还被谁多持有一份引用，就等于白留一份整图数据。
        mapRawBytes = null
        gridMapData = SbGridMapData()
        // 失败计数随资源一起归零：新地图/新引擎不该被上一轮的历史失败节流
        fullUploadFailures = 0
        fullUploadRetryTick = 0
    }

    // ═══════════════════════════════════════════
    // 颜色扩展
    // ═══════════════════════════════════════════
    private fun Int.redInt() = (this shr 16) and 0xFF
    private fun Int.greenInt() = (this shr 8) and 0xFF
    private fun Int.blueInt() = this and 0xFF
    private fun Int.redFloat() = redInt() / 255f
    private fun Int.greenFloat() = greenInt() / 255f
    private fun Int.blueFloat() = blueInt() / 255f
}

/**
 * 20 级等比缩放规范
 */
object SbZoomSpec {
    /** 最小距离（最近视野） */
    const val MIN_DIST = 1.5f
    /** 最大距离（最远视野） */
    const val MAX_DIST = 80f
    /** 总级数 */
    const val LEVELS = 20

    private val q = (MAX_DIST / MIN_DIST).toDouble().pow(1.0 / (LEVELS - 1)).toFloat()

    /** level (0-19) → camera distance */
    fun distanceForLevel(level: Int): Float {
        val lvl = level.coerceIn(0, LEVELS - 1)
        return MIN_DIST * q.pow(lvl.toFloat())
    }

    /** camera distance → level (0-19) */
    fun levelForDistance(dist: Float): Int {
        val d = dist.coerceIn(MIN_DIST, MAX_DIST)
        val lvl = (ln(d / MIN_DIST) / ln(q.toDouble())).toInt()
        return lvl.coerceIn(0, LEVELS - 1)
    }
}
