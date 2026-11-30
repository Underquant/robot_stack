package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.render

import android.graphics.*
import android.graphics.PorterDuff
import android.graphics.PorterDuffXfermode
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.view.SbMapCanvas3dView
import com.subei.ros2grindmaster.widget.sbMapCommon.render.MapProjector
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Mat4
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Vec3
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Viewport
import kotlin.math.*

/**
 * 3D 场景渲染器 — 纯软件投影，无任何 3D 引擎依赖
 *
 * 编排器：负责帧循环、子模块协调、地面缓存管理。
 * 各层绘制已拆分到独立模块：
 * - [GroundRenderer] 地面 cell 着色 + 网格线
 * - [OverlayRenderer] 标注/轨迹/导航目标
 * - [HudRenderer] 锁定指示 / HUD
 * - [SbCompassView] 罗盘（HUD XML 承载）
 * - [SbMapCanvas3dRobot] 机器人模型
 * - [QuadBuffer]  按需分配顶点缓冲
 *
 * 优化策略:
 * - 动态 LOD：远距离合并更大 patch（8→32），近距离精细（4→8）
 * - 按需分配 Quad buffer：延迟到首次需要时分配，地面缓存完成后释放（静止帧 0 内存占用）
 * - 帧率节流：最多 ~30fps
 */
internal class SbMapCanvas3dRenderer(
    private val view: SbMapCanvas3dView,
) {

    companion object {
        /** 垂直视场角 — 增大以增强透视深度感（近大远小更明显）*/
        const val FOV = 65f
        val TAN_HALF_FOV = tan(Math.toRadians(FOV.toDouble()) / 2.0).toFloat()

        /** 逐格烘焙上限：超过该数量时整图 LOD 重建比逐格投影叠加更快，避免主线程卡顿 */
        private const val MAX_BAKE_CELLS = 3000
    }

    // ── 子渲染器 ──
    val quadBuf = QuadBuffer()
    val groundRenderer = GroundRenderer(view, quadBuf)
    val overlayRenderer = OverlayRenderer(view)
    val hudRenderer = HudRenderer()

    // ── 机器人渲染子模块（由旧 SbMapCanvas3dView 原本创建，现保持内部持有）──
    val robotRenderer = SbMapCanvas3dRobot(view)

    // ── 地面快照缓存 ──
    var groundDirty = true
    private var groundCache: Bitmap? = null
    private var groundCacheCanvas: Canvas? = null
    internal var groundCacheThemeGen = -1
    private var groundCacheW = 0
    private var groundCacheH = 0
    private var groundCamYaw = Float.MAX_VALUE
    private var groundCamPitch = Float.MAX_VALUE
    private var groundCamDist = Float.MAX_VALUE
    private var groundCamTX = Float.MAX_VALUE
    private var groundCamTZ = Float.MAX_VALUE
    private val groundTransform = Matrix()

    /** 交互期间延迟释放 quad 缓冲（见 render 中地面层收尾），静止后首个帧释放 */
    private var groundReleasePending = false

    // ── Frame tick ──
    var frameTick = -1L

    // ── Paints（持有以复用对象）──
    private val fillPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val strokePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 2f }
    private val pathBuf = Path()
    /** 增量 cell 烘焙时投影 4 个顶点的复用缓冲（NDC→屏幕坐标，12 floats） */
    private val projScratch = FloatArray(12)
    // 缩放时半透明覆盖，旧帧内容逐帧淡化 → 渐进清晰效果
    private val fadePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        xfermode = PorterDuffXfermode(PorterDuff.Mode.SRC_OVER)
    }

    /** 当前有效的 subDiv */
    var lastEffectiveSubDiv = 1

    // ── 线程安全 ──
    private var rendering = false
    var lock = Any()

    // ── 复用投影器（含透视缩放因子，随 MVP 缓存一同重建）──
    private var projector: MapProjector? = null
    private val _robotScaleBuf = FloatArray(3)

    // ── MVP 缓存：相机/视口尺寸不变时复用，减少每帧分配与矩阵运算 ──
    private var cachedMvp: Mat4? = null
    private var cachedVp: Viewport? = null
    private var cacheKeyW = -1
    private var cacheKeyH = -1
    private var cacheKeyYaw = 0f
    private var cacheKeyPitch = 0f
    private var cacheKeyDist = 0f
    private var cacheKeyTX = 0f
    private var cacheKeyTZ = 0f

    fun invalidateGround() { groundDirty = true }

    fun refreshPaintsFromTheme() {
        groundRenderer.lightDirY = 0.7f
        groundRenderer.lightDirXZ = 0.5f
        overlayRenderer.refreshPaintsFromTheme()
        hudRenderer.refreshPaintsFromTheme()
        groundDirty = true
    }

    /** 主绘制入口（由 SbMapCanvas3dView.onDraw 调用）；[frameCounter] 为单调递增帧计数，驱动虚线/呼吸动画 */
    fun render(canvas: Canvas, w: Float, h: Float, frameCounter: Long) {
        synchronized(lock) {
            if (rendering) return
            rendering = true
        }
        try {
            frameTick = frameCounter
            val cam = view.camera

            // 大批量增量（建图扩界、首帧或全量拉取后的补差）逐格烘焙要逐格投影 + drawPath，
            // 比整图 LOD 重建更慢且容易在主线程掉帧；直接丢弃逐格队列、走整图重建一次。
            if (view.pendingCellUpdates.size > MAX_BAKE_CELLS) {
                view.pendingCellUpdates.clear()
                groundDirty = true
            }

            // ── 计算 MVP（相机/视口尺寸不变时复用缓存，避免每帧分配 Mat4/Vec3 与矩阵运算）──
            // 关键：MVP 缓存判定阈值必须与下面 groundCache 复用判定完全一致，
            // 否则会出现 MVP 是新相机的、而 groundCache bitmap 仍是旧相机的，
            // 导致叠加层（机器人/轨迹）投影与地面错位，表现为「小车不在白色区域」
            // 以及增量烘焙 cell 画到错误像素形成「重复图案」。
            var mvp = cachedMvp
            var vp = cachedVp
            val mvpDistTh = if (view.isTwoD) 0.15f else 0.08f
            val mvpTargetTh = if (view.isTwoD) 0.02f else 0.02f
            val camChanged = abs(cacheKeyYaw - cam.yaw) > 0.001f
                || abs(cacheKeyPitch - cam.pitch) > 0.001f
                || abs(cacheKeyDist - cam.distance) > mvpDistTh
                || abs(cacheKeyTX - cam.targetX) > mvpTargetTh
                || abs(cacheKeyTZ - cam.targetZ) > mvpTargetTh
            if (mvp == null || vp == null || camChanged || cacheKeyW != w.toInt() || cacheKeyH != h.toInt()) {
                val aspect = maxOf(1f, w) / maxOf(1f, h)
                val proj = Mat4.perspective(FOV, aspect, 0.1f, 160f)
                // 2D 俯视用显式视图矩阵（lookAt 在 pitch≈90° 时 gimbal lock 导致方向错误）
                val viewMat = if (view.isTwoD) view.build2DViewMatrix(cam)
                    else Mat4.lookAt(cam.eye(), Vec3(cam.targetX, 0f, cam.targetZ), Vec3(0f, 1f, 0f))
                mvp = proj * viewMat
                vp = Viewport(0f, 0f, w, h)
                cachedMvp = mvp; cachedVp = vp
                cacheKeyW = w.toInt(); cacheKeyH = h.toInt()
                cacheKeyYaw = cam.yaw; cacheKeyPitch = cam.pitch; cacheKeyDist = cam.distance
                cacheKeyTX = cam.targetX; cacheKeyTZ = cam.targetZ
                // 投影器复用同一 MVP，并预计算参考缩放（相机注视点处），
                // 使叠加层/机器人尺寸随相机距离近大远小。
                val md = mvp.data()
                val wRef = md[3] * cam.targetX + md[7] * 0f + md[11] * cam.targetZ + md[15]
                val refScale = if (wRef > 1e-4f) (h * 0.5f / TAN_HALF_FOV) / wRef else 1f
                projector = makeProjector(mvp, vp, refScale)
            }

            val is2D = view.isTwoD

            // ── 缓存失效判断 ──
            // 注意：阈值必须与 MVP 缓存判定保持同步，避免 MVP 已更新但 groundCache 仍复用（导致地面与叠加层投影错位）
            // 摇杆移动期间：camera target 每帧跟随机器人变化，若每帧都重建 ground cache 会导致闪屏。
            // 策略：增大 target 阈值（0.02→0.15），允许小位移复用旧缓存，仅在较大位移时重建。
            val targetTh = if (view.isDriving) 0.15f else if (is2D) 0.02f else 0.02f
            // 简化渲染模式：强制每帧全量重建，不走 ground cache
            val fullRecache = view.simpleRenderMode
                || groundDirty
                || groundCacheW != w.toInt() || groundCacheH != h.toInt()
                || groundCacheThemeGen != view.themeGen
                || abs(groundCamYaw - cam.yaw) > 0.001f
                || abs(groundCamPitch - cam.pitch) > 0.001f
                || abs(groundCamDist - cam.distance) > (if (is2D) 0.15f else 0.08f)
                || abs(groundCamTX - cam.targetX) > targetTh
                || abs(groundCamTZ - cam.targetZ) > targetTh
                // 交互/相机动画进行中：地面随相机连续重算，避免缓存残留旧画面导致错位或白屏
                || view.isInteracting

            val orientationChanged =
                abs(groundCamYaw - cam.yaw) > 0.001f ||
                    abs(groundCamPitch - cam.pitch) > 0.001f
            val canTransformInteraction =
                view.isInteracting &&
                    groundCache != null &&
                    !groundDirty &&
                    groundCacheW == w.toInt() &&
                    groundCacheH == h.toInt() &&
                    groundCacheThemeGen == view.themeGen &&
                    !orientationChanged
            val needRecache = !canTransformInteraction && fullRecache

            // ── 1. 地面层 ──
            if (needRecache) {
                // 距离 LOD 基础档位
                var patchSize = if (cam.distance < 6f) 1 else if (cam.distance < 18f) 2 else 4

                // 预算感知：全屏覆盖优先，quad 不够时降 subDiv 而不是缩裁剪区
                val res = view.tr.resolution.toFloat().coerceAtLeast(1e-4f)
                val visCellsForBudget = maxOf(1, (cam.distance * 5.0f / res).toInt())
                val mapCells = view.mapW.toLong() * view.mapH
                val visibleCells = minOf(
                    (2L * visCellsForBudget + 1) * (2L * visCellsForBudget + 1),
                    mapCells
                ).coerceAtLeast(1L)
                val maxQ = quadBuf.MAX_QUADS - quadBuf.QUAD_MARGIN

                // 大地图远景保护：仅降 subDiv 解决不了 patch 数量本身超限 ——
                // collectGroundQuads 在 totalQuads 达上限时会直接 break，表现为只画出部分地图。
                // 这里按预算放大 patchSize（4→8→16→32），保证可见区整体都能发出 quad。
                if (patchSize > 1) {
                    while (patchSize < 32) {
                        val patches = visibleCells / (patchSize.toLong() * patchSize)
                        // 3D 下障碍 patch 还会带侧面 quad，按 2 倍预留
                        val estimate = if (is2D) patches else patches * 2
                        if (estimate <= maxQ) break
                        patchSize *= 2
                    }
                }

                val idealSubDiv = if (patchSize > 1) 1
                    else if (cam.distance < 4f) 6 else if (cam.distance < 10f) 4 else if (cam.distance < 20f) 2 else 1
                var subDiv = idealSubDiv
                if (idealSubDiv > 1) {
                    val budgetMaxSubDiv = maxOf(1, sqrt(maxQ.toDouble() / visibleCells).toInt())
                    subDiv = minOf(idealSubDiv, budgetMaxSubDiv)
                }

                var effectiveSubDiv = subDiv
                // 按需预分配：patch 数（而非 cell 数）× 每 patch 的 quad 数估算容量，
                // 避免 emit 时逐次扩容，也避免远景放大 patch 后仍按 cell 数申请近上限的数组。
                val cellDiv = if (effectiveSubDiv > 1) effectiveSubDiv.toLong() else patchSize.toLong()
                val estPatches = (visibleCells / (cellDiv * cellDiv)).coerceAtLeast(64L)
                val estQuads = (estPatches * (if (is2D) 1 else 2))
                    .coerceAtMost(maxQ.toLong()).toInt() + 500
                quadBuf.ensureCapacity(maxOf(estQuads, 64))
                quadBuf.reset()
                groundRenderer.collectGroundQuads(mvp, patchSize, effectiveSubDiv)
                // 仍超容量时逐级降级：先降 subDiv，再放大 patchSize（大地图远景兜底）
                val capMargin = maxOf(0, quadBuf.quadCapacity - quadBuf.QUAD_MARGIN)
                while (quadBuf.totalQuads >= capMargin && (effectiveSubDiv > 1 || patchSize < 32)) {
                    if (effectiveSubDiv > 1) {
                        effectiveSubDiv = maxOf(1, effectiveSubDiv / 2)
                    } else {
                        patchSize *= 2
                    }
                    quadBuf.reset()
                    groundRenderer.collectGroundQuads(mvp, patchSize, effectiveSubDiv)
                }
                lastEffectiveSubDiv = effectiveSubDiv

                // 网格线：3D 远视跳过避免 quad 爆；2D 模式必须有网格
                if (cam.distance < 30f && quadBuf.totalQuads < 12000) groundRenderer.addWorldGridLines(mvp)

                // 排序（按深度降序，复用预分配数组，基本类型避免装箱）；2D 俯视所有地面 quad 深度相同，跳过
                if (is2D) {
                    for (i in 0 until quadBuf.totalQuads) quadBuf.quadIndices[i] = i
                } else {
                    quadBuf.sortByDepthDesc()
                }

                // 地面绘制到离屏缓存（仅交互/动画帧发生一次）。
                // 防御：若本帧未收集到任何 quad（如相机处于边界、地图数据暂缺），
                // 保留上一帧有效缓存，避免 drawARGB 清空后无内容导致白屏。
                if (quadBuf.totalQuads > 0) {
                    if (view.simpleRenderMode) {
                        // 简化模式：直接在 canvas 上画 quads，不走 ground cache bitmap
                        val fillP = fillPaint
                        for (idx in 0 until quadBuf.totalQuads) {
                            quadBuf.drawQuadIdx(canvas, quadBuf.quadIndices[idx], vp, fillP, pathBuf)
                        }
                    } else {
                        ensureGroundCache(w, h)
                        // 全清空缓存位图后绘制本帧 quad，避免旧帧残留导致拖拽/缩放时地图消失
                        if (view.transparentBackground) {
                            groundCacheCanvas!!.drawARGB(0, 0, 0, 0)
                        } else {
                            groundCacheCanvas!!.drawColor(view.theme.unknown)
                        }
                        val fillP = fillPaint
                        for (idx in 0 until quadBuf.totalQuads) {
                            quadBuf.drawQuadIdx(groundCacheCanvas!!, quadBuf.quadIndices[idx], vp, fillP, pathBuf)
                        }
                    }

                    // 保存快照，标记为已缓存
                    groundDirty = false
                    groundCacheW = w.toInt(); groundCacheH = h.toInt()
                    groundCacheThemeGen = view.themeGen
                    groundCamYaw = cam.yaw; groundCamPitch = cam.pitch
                    groundCamDist = cam.distance
                    groundCamTX = cam.targetX; groundCamTZ = cam.targetZ
                    // 全量重建已基于最新 bytes，清空待烘焙的增量 cell
                    view.pendingCellUpdates.clear()
                }
                // 地面已缓存到 bitmap（或保留旧缓存）。
                // 交互期间不释放 quad 数据：拖拽/缩放每帧都会重算，释放后下一帧又要
                // copyOf 扩容（满容量约 9MB），持续分配会造成 GC 抖动；交互结束后的静止帧再释放。
                if (view.isInteracting) {
                    groundReleasePending = true
                } else {
                    quadBuf.release()
                    groundReleasePending = false
                }
            } else if (groundReleasePending) {
                // 交互结束后首个静止帧：释放地面 quad 数据，回到静止帧 0 占用
                quadBuf.release()
                groundReleasePending = false
            }

            // 背景已由 SbMapCanvas3dView.onDraw 在渲染器之前铺满；这里重复 drawColor
            // 会让每个拖动帧多一次全屏填充，地图缓存本身已是透明位图。

            // 复用旧缓存时若相机已偏移，缓存会经 groundTransform 平移/缩放对齐。
            // 此时若用「当前 MVP」把增量 cell 烘进缓存，坐标属于缓存重建时的旧相机，
            // 之后整张缓存又被平移一次 → 新格子错位，建图中拖拽会看到重影（重复图案）。
            // 因此仅在缓存与当前相机严格对齐时逐格烘焙；其余留到拖拽结束后的静止帧
            // （那时 isInteracting=false 会触发一次全量重建，直接按最新 bytes 对齐渲染）。
            val cam2 = view.camera
            val txDelta = cam2.targetX - groundCamTX
            val tzDelta = cam2.targetZ - groundCamTZ
            val scale = if (view.isInteracting && groundCamDist > 0f && cam2.distance > 0f) {
                (groundCamDist / cam2.distance).coerceIn(0.35f, 2.5f)
            } else {
                1f
            }
            val cacheShifted = abs(scale - 1f) > 0.001f ||
                abs(txDelta) > 0.001f ||
                abs(tzDelta) > 0.001f

            // 增量 cell 烘焙：简化模式跳过（每帧已全量重绘）；正常模式才烘焙
            if (!view.simpleRenderMode && view.pendingCellUpdates.isNotEmpty() &&
                !groundDirty && !cacheShifted
            ) {
                bakePendingCells(mvp, vp)
            }

            // 绘制地面缓存（简化模式已直接画到 canvas，跳过 drawBitmap）
            if (!view.simpleRenderMode && groundCache != null) {
                // 摇杆移动/拖拽期间复用旧 ground cache 时，camera target 可能已偏移。
                // 通过 MVP 矩阵计算屏幕补偿位移，确保旧缓存对齐新相机位置。
                if (cacheShifted) {
                    val mvpData = mvp.data()
                    val newSx = projectX(mvpData, cam2.targetX, 0f, cam2.targetZ, w)
                    val newSy = projectY(mvpData, cam2.targetX, 0f, cam2.targetZ, h)
                    val oldSx = projectX(mvpData, groundCamTX, 0f, groundCamTZ, w)
                    val oldSy = projectY(mvpData, groundCamTX, 0f, groundCamTZ, h)
                    groundTransform.setScale(scale, scale, w * 0.5f, h * 0.5f)
                    groundTransform.postTranslate(newSx - oldSx, newSy - oldSy)
                    canvas.drawBitmap(groundCache!!, groundTransform, null)
                } else {
                    canvas.drawBitmap(groundCache!!, 0f, 0f, null)
                }
            }

            // ── 2. 动态叠加层 ──
            // projector 复用 MVP 缓存（含 world→屏幕的透视缩放因子，输出到 out[2]），
            // 使 overlay / 机器人尺寸随相机距离近大远小（与 3D 透视一致）。
            val projector = this.projector
                ?: makeProjector(mvp ?: Mat4.identity(), vp ?: Viewport(w.toInt(), h.toInt()), 1f)
                    .also { projector = it }
            projector.project(view.robotX.toFloat(), 0f, view.robotY.toFloat(), _robotScaleBuf, 0)
            // 限制 robotScale 最小为 0.15，避免相机远距离/机器人在视口边缘时 scale 变为 0，
            // 导致机器人小车渲染成 1 像素肉眼看不见（轨迹首点正常因此能画出）
            val robotScale = _robotScaleBuf[2].coerceIn(0.15f, 80f)
            overlayRenderer.drawRobotShadow(canvas, projector)
            overlayRenderer.drawTrail(canvas, projector)
            overlayRenderer.drawNavGoal(canvas, projector)
            overlayRenderer.drawNavOrigin(canvas, projector)
            overlayRenderer.drawAreas(canvas, projector)
            overlayRenderer.drawMarkers(canvas, projector)
            // 导航路径固定最后绘制（在分区/标注之上）：分区为半透明填充，
            // 若先画路径会被其覆盖导致路径线看不清（与 GL / Canvas2D 引擎顺序保持一致）
            overlayRenderer.drawNavPath(canvas, projector)

            // ── 3. 机器人 ──
            // 2D 视图整体左转 90°，小车朝向需叠加视图旋转（viewYaw2D = camera.yaw + TWO_D_LEFT_ROT）
            val robotYaw2D = if (view.isTwoD) view.camera.yaw + SbMapCanvas3dView.TWO_D_LEFT_ROT else 0f
            robotRenderer.draw(canvas, projector, robotScale, frameTick.toInt(), view.isTwoD, robotYaw2D)

            // ── 4. HUD ──

            // 工具条与选点 UI 现已由 SbMapCanvas3dContainer 的 XML 视图层负责

        } finally {
            synchronized(lock) { rendering = false }
        }
    }

    /**
     * 构建 3D 透视投影器：world→屏幕像素，并把「该点处每世界单位对应的屏幕像素数」
     * 相对参考尺度归一化后写入 [out][off+2]，供叠加层/机器人按透视近大远小缩放尺寸。
     */
    private fun makeProjector(mvp: Mat4, vp: Viewport, refScale: Float): MapProjector {
        return object : MapProjector {
            private val tmp = FloatArray(3)
            override fun project(wx: Float, wy: Float, wz: Float, out: FloatArray, off: Int) {
                mvp.projectInto(wx, wy, wz, tmp, 0)
                vp.projectInto(tmp[0], tmp[1], tmp[2], out, off)
                // 透视缩放因子：屏幕像素/世界单位（沿垂直方向），refScale 归一到注视点处≈1
                val md = mvp.data()
                val w = md[3] * wx + md[7] * wy + md[11] * wz + md[15]
                val sc = if (w > 1e-4f) (vp.h * 0.5f / TAN_HALF_FOV) / w else 1f
                out[off + 2] = if (refScale > 1e-4f) sc / refScale else 1f
            }
        }
    }

    /**
     * 把自上次地面重建后经增量更新的 cell 直接烘焙进地面缓存位图。
     * 仅在「本帧未全量重建（groundDirty=false）且地面缓存有效」时调用；
     * 全量重建路径已基于最新 bytes 并清空 [SbMapCanvas3dView.pendingCellUpdates]。
     *
     * 2D 俯视（建图默认）下所有地面 quad 共面，逐格覆盖绘制结果与全量重建一致；
     * 3D 下仅更新顶面（建图少见，且下次相机移动全量重建即修正）。
     */
    private fun bakePendingCells(mvp: Mat4, vp: Viewport) {
        val cacheCanvas = groundCacheCanvas ?: run { view.pendingCellUpdates.clear(); return }
        val bytes = view.rawBytes ?: run { view.pendingCellUpdates.clear(); return }
        val mw = view.mapW; val mh = view.mapH
        if (mw <= 0 || mh <= 0 || bytes.size < mw * mh) { view.pendingCellUpdates.clear(); return }
        val res = view.tr.resolution.toFloat()
        val ox = view.tr.originX.toFloat()
        val oy = view.tr.originY.toFloat()
        val fill = fillPaint
        val p = projScratch
        val path = pathBuf

        val pending = view.pendingCellUpdates
        for (i in 0 until pending.size) {
            val idx = pending[i]
            if (idx < 0 || idx >= bytes.size) continue
            val col = idx % mw
            val row = idx / mw
            val bv = bytes[idx].toInt() and 0xFF
            val cell = if (bv > 127) bv - 256 else bv
            val color = view.cellToColor(cell)
            val x0 = ox + col * res
            val x1 = x0 + res
            val z1 = oy + (mh - 1 - row) * res
            val z0 = z1 - res
            // 3D 下 occupied cell 有高度，画顶面；2D 平面平铺
            val hgt = if (view.isTwoD || cell <= 0) 0f else GroundRenderer.cellToHeight(cell)
            mvp.projectInto(x0, hgt, z0, p, 0)
            mvp.projectInto(x1, hgt, z0, p, 3)
            mvp.projectInto(x1, hgt, z1, p, 6)
            mvp.projectInto(x0, hgt, z1, p, 9)
            vp.projectInto(p[0], p[1], p[2], p, 0)
            vp.projectInto(p[3], p[4], p[5], p, 3)
            vp.projectInto(p[6], p[7], p[8], p, 6)
            vp.projectInto(p[9], p[10], p[11], p, 9)
            path.reset()
            path.moveTo(p[0], p[1])
            path.lineTo(p[3], p[4])
            path.lineTo(p[6], p[7])
            path.lineTo(p[9], p[10])
            path.close()
            fill.color = color
            cacheCanvas.drawPath(path, fill)
        }
        view.pendingCellUpdates.clear()
    }

    private fun ensureGroundCache(w: Float, h: Float) {
        val bw = maxOf(1, w.toInt())
        val bh = maxOf(1, h.toInt())
        val targetConfig = if (view.transparentBackground) {
            Bitmap.Config.ARGB_8888
        } else {
            Bitmap.Config.RGB_565
        }
        if (groundCache == null || groundCache!!.width != bw ||
            groundCache!!.height != bh || groundCache!!.config != targetConfig
        ) {
            groundCache?.recycle()
            groundCache = Bitmap.createBitmap(bw, bh, targetConfig)
            groundCacheCanvas = Canvas(groundCache!!)
        }
    }

    /** 世界坐标 → 屏幕 X 坐标（通过 MVP 矩阵投影） */
    private fun projectX(mvp: FloatArray, x: Float, y: Float, z: Float, w: Float): Float {
        val cx = mvp[0] * x + mvp[4] * y + mvp[8] * z + mvp[12]
        val cw = mvp[3] * x + mvp[7] * y + mvp[11] * z + mvp[15]
        return if (cw != 0f) (cx / cw * 0.5f + 0.5f) * w else 0f
    }

    /** 世界坐标 → 屏幕 Y 坐标（通过 MVP 矩阵投影） */
    private fun projectY(mvp: FloatArray, x: Float, y: Float, z: Float, h: Float): Float {
        val cy = mvp[1] * x + mvp[5] * y + mvp[9] * z + mvp[13]
        val cw = mvp[3] * x + mvp[7] * y + mvp[11] * z + mvp[15]
        return if (cw != 0f) (1f - cy / cw * 0.5f - 0.5f) * h else 0f
    }

    /** 退出时释放 bitmap */
    fun release() {
        groundCache?.recycle()
        groundCache = null
        groundCacheCanvas = null
        quadBuf.release()
    }
}
