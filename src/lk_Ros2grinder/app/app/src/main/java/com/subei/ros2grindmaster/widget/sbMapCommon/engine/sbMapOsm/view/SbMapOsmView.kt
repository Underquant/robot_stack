package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.view

import android.annotation.SuppressLint
import android.content.Context
import android.os.Build
import android.os.SystemClock
import android.util.AttributeSet
import android.util.Log
import android.view.Choreographer
import android.view.MotionEvent
import android.view.View
import android.view.ViewConfiguration
import android.widget.FrameLayout
import android.graphics.Color
import com.subei.ros2grindmaster.BuildConfig
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.tilesource.TianDiTuTileSource
import com.subei.ros2grindmaster.widget.sbMapCommon.model.*
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
import com.subei.ros2grindmaster.widget.sbMapCommon.view.SbMapView
import com.subei.ros2grindmaster.widget.util.dp
// SbMapOsmCoordinateConverter 和 SbOsmTileSource 已通过 model.* 通配导入
import org.osmdroid.config.Configuration
import org.osmdroid.events.ScrollEvent
import org.osmdroid.events.ZoomEvent
import org.osmdroid.tileprovider.tilesource.ITileSource
import org.osmdroid.tileprovider.tilesource.TileSourceFactory
import org.osmdroid.util.GeoPoint
import org.osmdroid.views.MapView
import java.io.File
import kotlin.math.*
import org.osmdroid.events.MapAdapter as OsmMapAdapter

/**
 * SbMapOsmView — 双层地图核心
 *
 * 由下至上：
 * 1. [org.osmdroid.views.MapView] — OpenStreetMap 瓦片底图
 * 2. [SbMapView] — 透明 OpenGL 覆盖层（标记/机器人/轨迹/区域/导航路径）
 *
 * 两层通过 [SbMapOsmCoordinateConverter] 同步相机位置。
 * OSM 手势事件（拖动/缩放）自动驱动 GL 相机跟随；
 * 以编程方式调用 setMapCenter/setZoom 同样触发同步。
 */
class SbMapOsmView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
) : FrameLayout(context, attrs) {

    // ═══════════════════════════════════════════
    // 常量
    // ═══════════════════════════════════════════
    companion object {
        /** 单击判定最大时长（ms） */
        private const val CLICK_TIME_MS = 300L

        /**
         * osmdroid 及天地图 key 校验请求使用的 User-Agent。
         *
         * 天地图前置的 CloudWAF 会拦截不含浏览器标识的 UA：UA 为 "osmdroid" 或纯包名
         * （com.subei.ros2grindmaster/1.0）时，瓦片接口固定返回 HTTP 403（116 字节），
         * 与 tk 是否有效无关。旧实现因此把有效 key 误判为无效并回退 ArcGIS。
         * 故采用浏览器 UA 前缀，末尾追加应用标识以满足 OSM 对 UA 需含应用名的要求。
         */
        private val HTTP_USER_AGENT =
            "Mozilla/5.0 (Linux; Android 13) AppleWebKit/537.36 (KHTML, like Gecko) " +
                "Chrome/120.0.0.0 Mobile Safari/537.36 " +
                "${BuildConfig.APPLICATION_ID}/${BuildConfig.VERSION_NAME}"

        /** 双击间隔：单击延迟派发窗口（ms），窗口内再次按下则取消 */
        private const val DOUBLE_TAP_TIME_MS = 250L

        /**
         * 拖动限制区域相对视口的最小倍数。
         * osmdroid 的 getScrollableOffset 在限制区域小于屏幕时会把地图中心锁定在该方向
         * （区域居中固定、无法拖动）。限制区域取视口的 1.5 倍 → 中心仍可移动约 0.5 个视口，
         * 保证窄/长条地图（如标原点选点页）在水平/垂直方向都能拖动。
         */
        private const val SCROLL_LIMIT_VIEWPORT_MARGIN = 1.5

        /**
         * 可行走区适应时地图占屏幕的比例（0.85 = 四周各留约 7.5% 边距）。
         * 留边距是为了单指拖动有移动空间；铺满 100% 时地图无横向移动余量，
         * 轻轻一拖即滑出视野（配合 applyScrollLimit 地图边缘即停）。
         */
        private const val FIT_MARGIN = 0.85f

        /**
         * 最小缩放在「整幅栅格地图铺满屏幕」基础上再放宽的级数。
         *
         * 区域顶点可以拖到栅格地图之外（世界坐标无边界），只缩到整幅地图刚好铺满时，
         * 超出地图的那部分区域永远进不了视野 —— 表现为「怎么缩小区域都显示不全」。
         * 放宽 2 级 = 视野放大 4 倍，足以看到画到地图外的顶点。
         */
        private const val MIN_ZOOM_OUT_MARGIN = 2.0

        /**
         * GL 相机距离上限（米），必须与 SbMapOsmCoordinateConverter.osmZoomToGlDistance
         * 的 clamp 上限一致：OSM 缩到 GL 同步不了的级别时，GL 层（栅格纹理、区域多边形、
         * 标记）会停在原地而 OSM 瓦片继续缩小，两层错位比「缩不下去」更糟。
         */
        private const val GL_SYNC_MAX_DIST = 2500f

        /**
         * 逐帧同步窗口默认时长（ms）：覆盖一次触摸手势与其惯性收尾，
         * 手势期间每次触摸事件、每次 MapListener 回调都会把窗口顺延。
         */
        private const val VIEW_SYNC_HOLD_MS = 400L

        /** 程序化相机动画（animateTo / zoomToBoundingBox）后的同步窗口（ms），需覆盖动画时长本身 */
        private const val VIEW_SYNC_ANIM_HOLD_MS = 700L

        /**
         * 可行走区包围盒扫描线程（共享单线程：每次新地图数据只扫一次，串行即可）。
         * 放在 companion 里是避免每个引擎实例各起一条常驻线程。
         */
        private val boundsScanExecutor: java.util.concurrent.ExecutorService =
            java.util.concurrent.Executors.newSingleThreadExecutor { r ->
                Thread(r, "SbMapOsmWalkableBounds").apply { isDaemon = true }
            }

        // ── 天地图 key 校验（进程级状态）──

        /** key 未校验 */
        private const val TIANDITU_UNKNOWN = 0

        /** key 校验通过 */
        private const val TIANDITU_VALID = 1

        /** key 校验失败（应使用 ArcGIS 卫星底图） */
        private const val TIANDITU_INVALID = 2

        /**
         * 天地图 key 校验结果（进程级：跨引擎实例复用）。
         *
         * 该状态原先是实例字段，而切换 Tab 会销毁并重建引擎
         * （[com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapHostContainer.setMapVisible]
         * 的 false 分支 → destroyCurrentEngine），于是每次进地图页都要重发一次校验请求、
         * 重等一次最长 10s 的 connect+read 超时（5s + 5s）；key 无效时校验完成前
         * 一直显示 403 空白瓦片，每次进页面都要重看一遍。
         */
        @Volatile
        private var tiandituKeyState = TIANDITU_UNKNOWN

        /** 校验发起守卫（CAS）：并发创建多个引擎时，全进程只发一条校验请求 */
        private val tiandituVerifyStarted = java.util.concurrent.atomic.AtomicBoolean(false)

        /**
         * 正在等待校验结果的 MapView（弱引用，引擎销毁后不强留）。
         *
         * 校验是进程级单次的，而 MapView 随引擎更替 ⟹ 校验失败时必须回退**所有**等待中的
         * 实例，只回退发起校验的那一个会让后建实例停在无效图源上（地图全灰）。
         */
        private val pendingFallbackViews =
            java.util.concurrent.CopyOnWriteArrayList<java.lang.ref.WeakReference<MapView>>()

        /**
         * 校验结果回主线程落地用。
         * 不用 `View.post`：未 attach 的 View 其 Runnable 会一直排队不执行，
         * 而校验期间引擎可能已被销毁（MapView 仍存活但已 detach）。
         */
        private val mainHandler = android.os.Handler(android.os.Looper.getMainLooper())

        /** osmdroid 全局配置是否已加载（进程级一次性，见 init 中「osmdroid 全局配置」段） */
        @Volatile
        private var osmdroidConfigured = false
    }

    // ═══════════════════════════════════════════
    // 子视图
    // ═══════════════════════════════════════════

    /** OSM 瓦片底图 */
    val osmMapView: MapView

    /** 透明 OGL 叠加层（标记/机器人/轨迹/区域） */
    val glMapView: SbMapView

    /** 深色皮肤下压暗 OSM 底图瓦片的半透明黑色遮罩（浅色皮肤下全透明） */
    private val darkTintView: android.view.View

    // ═══════════════════════════════════════════
    // 坐标转换
    // ═══════════════════════════════════════════

    /**
     * 坐标转换器。
     * - [SbMapOsmCoordinateConverter.originLat]/[SbMapOsmCoordinateConverter.originLng]
     *   表示栅格地图原点 (0,0) 对应的 GPS 经纬度
     * - [SbMapOsmCoordinateConverter.resolution] 表示每个栅格单位的实际米数
     * 可在运行时根据已知 GPS 锚点调整 originLat/originLng。
     */
    val coordinateConverter: SbMapOsmCoordinateConverter = SbMapOsmCoordinateConverter()

    /**
     * GPS 锚点是否已显式设置（[setMapGpsOrigin] / [SbGridMapData.originLat/originLng]）。
     * 默认 false：未显式设置锚点时（如纯预览的 MAP_MANAGEMENT 模式），
     * [coordinateConverter] 使用默认原点 (31.2304, 121.4737)，算出的 BoundingBox
     * 与栅格地图实际显示位置无关，此时 [applyScrollLimit] 跳过限制，允许自由拖动浏览。
     * OSM 底图可见性由 [setMapData] / [setMapGpsOrigin] 直接控制，不依赖本字段。
     */
    internal var gpsAnchorSet: Boolean = false
        private set

    /** 是否启用 OSM → GL 相机同步（默认启用） */
    var syncEnabled: Boolean = true

    /** 设置 OSM 底图瓦片加载前的背景色（跟随主题） */
    fun setOsmBackgroundColor(color: Int) {
        osmMapView.setBackgroundColor(color)
    }

    /** 地图区域背景透明：去掉底色露出卡片背景（同时让深色遮罩失效） */
    var transparentBackground: Boolean = false
        set(value) {
            field = value
            updateDarkTint()
        }

    /**
     * 深色皮肤下压暗 OSM 底图瓦片：半透明黑色遮罩叠在瓦片之上（浅色皮肤全透明）。
     * 瓦片本身是标准亮色风格，遮罩可让深色皮肤下地图不刺眼且与栅格层对比协调。
     * 透明背景模式下遮罩强制透明，避免压暗层盖住卡片底色。
     */
    fun updateDarkTint() {
        val isDark = com.subei.ros2grindmaster.widget.manager.ThemeManager.isDarkMode
        val alpha = if (isDark && !transparentBackground) 170 else 0
        darkTintView.setBackgroundColor(Color.argb(alpha, 0, 0, 0))
    }

    /**
     * 透明模式下是否显示栅格地图纹理。
     * 默认 false（避免不透明纹理遮挡 OSM 底图），
     * 设置为 true 可在 OSM 上方叠加半透明栅格地图。
     */
    var showGridTexture: Boolean = false
        set(value) {
            field = value
            glMapView.renderer.showTextureInTransparentMode = value
            if (value) glMapView.requestMapRender()
        }

    /** 同步锁，防止 OSM↔GL 循环触发 */
    private var syncLock = false

    /** OSM 视图同步 Choreographer 帧回调（旋转/缩放动画过程中每帧同步，避免重影） */
    private var viewSyncFrame: Choreographer.FrameCallback? = null

    /**
     * 逐帧同步窗口的截止时刻（[SystemClock.uptimeMillis]）。
     *
     * 窗口内才逐帧检测 OSM 相机变化，窗口结束且本帧无变化即停止投递 —— 静止的地图
     * 不再占用每帧回调（原先是无条件自投递，常驻 60fps，与点击事件抢主线程）。
     */
    private var syncPollUntil = 0L

    /**
     * 暂停标记：onPause 置位后禁止再启动逐帧同步循环。
     * 防止隐藏 Fragment 的地图引擎在收到地图数据/GPS 原点时通过
     * [setMapGpsOrigin]/[setMapData] 重启循环，持续空转占满主线程导致 ANR。
     */
    private var paused = false

    private var lastRotation = 0f
    private var lastZoom = 0.0
    private var lastCenterLat = 0.0
    private var lastCenterLng = 0.0

    /** 自适应后的初始缩放级别（已知区铺满屏幕），未适应时为 -1 */
    private var fitZoomLevel: Double = -1.0

    /** 自适应后的最小缩放级别（整幅栅格地图铺满屏幕），未适应时为 -1 */
    private var fitMinZoomLevel: Double = -1.0

    /**
     * 是否已应用过保存的视角（引擎销毁重建后恢复）。
     * 恢复的视角不是按可行走区算出来的，[fitZoomLevel] 仍为 -1，
     * 但它同样属于"已取景"：不能再被自动适应覆盖，且下次隐藏必须允许保存。
     */
    private var viewRestored = false

    /** 已应用的地图数据指纹，重复设置相同数据时跳过 fit/scroll limit（防相机反复重置） */
    private var lastMapDataSig: String? = null

    /**
     * 已应用的地图几何指纹（尺寸/原点/分辨率/GPS 锚点）。
     *
     * 与 [lastMapDataSig] 的区别：后者在像素内容变化时也会变（WS 推送新一帧栅格即变），
     * 用它来决定是否重新适应视图会导致作业中每次数据刷新都把用户视角拉回全图。
     * 只有几何变化（切换地图、建图扩界）才需要重新适应；同图内容刷新只更新纹理。
     */
    private var lastMapGeometrySig: String? = null

    /** 可行走区扫描代际：仅最新一次结果允许回主线程取景（防止异步结果乱序覆盖新相机） */
    private var boundsScanGeneration = 0

    /** 等待布局完成的 fit 重试次数（防无限 post 空转） */
    private var fitRetryCount = 0

    /**
     * 是否已完成取景（自动适应过，或已恢复保存的视角）。
     * 未取景时（无地图/适应中）的视角是默认视角，不应被保存/恢复，
     * 否则切 Tab 返回会覆盖 setMapData 的自动适应。
     */
    val hasFitZoom: Boolean get() = fitZoomLevel > 0 || viewRestored

    // ═══════════════════════════════════════════
    // 初始化
    // ═══════════════════════════════════════════

    init {
        // ── 同步 OSM 瓦片 DPI 缩放因子到坐标转换器 ──
        // isTilesScaledToDpi=true 时 OSM 实际显示 mpp = 理论 mpp / density，
        // GL cameraDistance 必须匹配实际 mpp，否则拖动时标注与底图错位。
        coordinateConverter.densityScale = resources.displayMetrics.density

        // ── osmdroid 全局配置（进程级一次性）──
        // Configuration 是 osmdroid 的全局单例，同一进程内所有 MapView 共用同一份配置值。
        // 原先每次创建引擎都重跑一遍：load() 读 SharedPreferences + 两次 mkdirs() 文件系统调用，
        // 全部落在主线程；而切换 Tab 就会销毁/重建引擎 ⟹ 每次进地图页都在主线程白跑一遍。
        // 仍在主线程执行（保证 MapView 构造时配置已就绪），只是不再重复。
        if (!osmdroidConfigured) {
            Configuration.getInstance().apply {
                load(
                    context,
                    context.getSharedPreferences("osmdroid", Context.MODE_PRIVATE)
                )
                // osmdroid 请求 UA：必须含浏览器标识，否则天地图 CloudWAF 直接 403（见 HTTP_USER_AGENT）
                userAgentValue = HTTP_USER_AGENT
                osmdroidBasePath = File(context.filesDir, "osmdroid")
                osmdroidTileCache = File(osmdroidBasePath, "tiles")
                // ⚠️ OSMDroid 不自动创建缓存目录，首次运行必须手动 mkdirs
                //    否则瓦片下载会因文件创建失败静默失败（地图全灰/空白）
                runCatching {
                    osmdroidBasePath.mkdirs()
                    osmdroidTileCache.mkdirs()
                }
                Log.d("SbMapOsm", "osmdroid config: userAgent=$userAgentValue, " +
                        "cacheDir=${osmdroidTileCache?.absolutePath}, " +
                        "cacheDirExists=${osmdroidTileCache?.exists()}, " +
                        "cacheDirWritable=${osmdroidTileCache?.canWrite()}")
            }
            osmdroidConfigured = true
        }

        // ── 选择底图图源：天地图（国内访问稳定）优先，key 未配置或无效时回退到 ArcGIS 卫星 ──
        // （ArcGIS World Imagery 为 WGS-84 坐标系、无需 key、国内可访问；OSM MAPNIK 在无外网
        //  设备上连不上，不再作为回退目标）
        val tiandituKey = BuildConfig.TIANDITU_KEY
        val tileSource: ITileSource = when {
            tiandituKey.isEmpty() -> {
                Log.d("SbMapOsm", "TIANDITU_KEY 未配置，使用 ArcGIS 卫星底图")
                TianDiTuTileSource.createArcGisSatellite()
            }
            // 进程级缓存已判定 key 无效：直接落地回退图源，不再等一次 5s+5s 的网络校验
            tiandituKeyState == TIANDITU_INVALID -> {
                Log.d("SbMapOsm", "天地图 key 此前校验无效（进程级缓存），直接使用 ArcGIS 卫星底图")
                TianDiTuTileSource.createArcGisSatellite()
            }
            else -> {
                Log.d("SbMapOsm", "使用天地图矢量底图（vec_w），tk=${tiandituKey.take(6)}...")
                TianDiTuTileSource.createVector(tiandituKey)
            }
        }

        // ── 创建 OSM 底图 ──
        // 瓦片加载前显示主题背景色（而非全透明），让用户知道地图区域存在
        val initialBg = com.subei.ros2grindmaster.widget.manager.ThemeManager.currentColors.mapBg
        osmMapView = MapView(context).apply {
            setTileSource(tileSource)
            setMultiTouchControls(true)
            isTilesScaledToDpi = true
            setBackgroundColor(initialBg)
            layoutParams = LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT)

            controller.setZoom(18.0)
            controller.setCenter(GeoPoint(31.2304, 121.4737))
        }
        Log.d("SbMapOsm", "OSM MapView created, tileSource=${osmMapView.tileProvider.tileSource.name()}, " +
                "zoom=${osmMapView.zoomLevelDouble}, center=${osmMapView.mapCenter}, " +
                "visibility=${osmMapView.visibility}, isShown=${osmMapView.isShown}")

        // ── 天地图 key 有效性校验（进程级单次）──
        // 仅在校验结果未知时登记并触发：状态已判定为无效时上面已直接选用 ArcGIS，
        // 已判定为有效时无需再登记（登记了也不会有人清理，弱引用列表会持续增长）。
        if (tiandituKey.isNotEmpty() && tiandituKeyState == TIANDITU_UNKNOWN) {
            pendingFallbackViews.add(java.lang.ref.WeakReference(osmMapView))
            // 内部用 CAS 守卫 ⟹ 只有首个实例真正发请求，其余实例只登记等待结果
            verifyTiandituKey(tiandituKey)
        }

        // ── 创建透明 OpenGL 叠加层 ──
        glMapView = SbMapView(context, null, true).apply {
            layoutParams = LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT)
            renderer.apply {
                cameraPitch = 0f       // 始终俯视
                cameraYaw = 0f
                cameraDistance = 15f
            }
            // PRO 引擎的手势完全由下层 OSM MapView 处理（拖动/双指捏合/双击缩放）。
            // GL 叠加层（SbMapView）仅负责绘制标记/机器人/轨迹，不消费任何触摸事件，
            // 避免遮挡 OSM 的手势识别。单击命中检测由 SbMapOsmView.onInterceptTouchEvent 统一处理。
            isClickable = false
            isFocusable = false
            isFocusableInTouchMode = false
            setOnTouchListener(null)
        }

        // ── 深色皮肤遮罩（置于 OSM 瓦片之上、GL 叠加之下）──
        // OSM 瓦片为标准亮色风格，深色皮肤下用半透明黑色遮罩压暗，浅色皮肤下全透明
        darkTintView = android.view.View(context).apply {
            layoutParams = LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT)
            setBackgroundColor(Color.argb(0, 0, 0, 0))
            isClickable = false
            isFocusable = false
            isFocusableInTouchMode = false
            isEnabled = false
            setOnTouchListener(null)
        }
        updateDarkTint()

        // ── 按顺序添加：MapView（TextureView，普通 View 层级）先添加，
        // GL（SurfaceView，媒体覆盖层）后添加，GL 在 MapView 之上──
        // GL 背景透明 → MapView 瓦片可见
        // MapView 背景透明 → GL 标注/机器人也可见
        addView(osmMapView)
        addView(darkTintView)
        addView(glMapView)

        // ── GL 叠加层子视图触摸屏蔽 ──
        // PRO 引擎的手势完全委托给 osmMapView（已启用 multiTouchControls）。
        // 必须递归禁用 glMapView 及其所有子 View（glSurfaceView / overlayView）的触摸能力，
        // 否则上层 FrameLayout 会优先询问子 View，导致 GLSurfaceView/OverlayView 拦截
        // 事件，osmMapView 收不到捏合/拖动手势。
        fun disableTouchRecursive(v: android.view.View) {
            v.isClickable = false
            v.isFocusable = false
            v.isFocusableInTouchMode = false
            v.isLongClickable = false
            v.setOnTouchListener(null)
            if (v is android.view.ViewGroup) {
                for (i in 0 until v.childCount) disableTouchRecursive(v.getChildAt(i))
            }
        }
        disableTouchRecursive(glMapView)

        // ── OSM 事件监听 → 自动同步到 GL ──
        osmMapView.addMapListener(object : OsmMapAdapter() {
            override fun onScroll(event: ScrollEvent?): Boolean {
                if (syncEnabled) syncOsmToGl()
                onOsmViewChanged?.invoke()
                // 惯性滑动/动画期间继续逐帧跟进（MapListener 在动画中并不保证每帧回调）
                kickViewSync()
                return true
            }

            override fun onZoom(event: ZoomEvent?): Boolean {
                if (syncEnabled) syncOsmToGl()
                onOsmViewChanged?.invoke()
                kickViewSync()
                return true
            }
        })

        // ── 触摸事件 → 开同步窗口 ──
        // 手势会被 osmdroid 消费，这里只借事件作为「相机可能正在变化」的信号，
        // 因此固定返回 false，不影响 osmdroid 自己的手势识别。
        osmMapView.setOnTouchListener { _, event ->
            when (event.actionMasked) {
                MotionEvent.ACTION_DOWN,
                MotionEvent.ACTION_MOVE,
                MotionEvent.ACTION_POINTER_DOWN,
                MotionEvent.ACTION_POINTER_UP,
                MotionEvent.ACTION_UP -> kickViewSync()
            }
            false
        }

        // 首次同步
        syncOsmToGl()

        // 首次开窗（覆盖初始瓦片布局完成前后的取景落位）
        kickViewSync(VIEW_SYNC_ANIM_HOLD_MS)
    }

    // ═══════════════════════════════════════════
    // 回调
    // ═══════════════════════════════════════════

    /**
     * OSM 视图变化回调（缩放/拖动时触发）。
     * 可用于更新外部 zoom 标签、跟随模式逻辑等。
     */
    var onOsmViewChanged: (() -> Unit)? = null

    /**
     * 每次 GL 渲染帧完成后的回调。
     * 对于 HUD 刷新有用（如等比例尺标签），
     * 但由于 GL 处于 MediaOverlay 透明模式，Canvas 叠加不可见，
     * 此处仅作为渲染进度通知。
     */
    var onGlFrame: (() -> Unit)? = null
        set(value) {
            field = value
            glMapView.onFrame = value
        }

    /** 单击地图空白处回调（世界坐标，栅格米） */
    var onMapClicked: ((worldX: Float, worldZ: Float) -> Unit)? = null

    /** 单击标记回调 */
    var onMarkerClicked: ((marker: SbMapMarker) -> Unit)? = null

    /** 单击区域回调 */
    var onAreaClicked: ((areaName: String) -> Unit)? = null

    /** 用户手势拖动/缩放地图时回调（用于外部自动退出跟随模式） */
    var onUserDrag: (() -> Unit)? = null

    /** 视角锁定：为 true 时冻结地图手势（平移/缩放/旋转），与 GL 引擎行为一致 */
    var viewLocked: Boolean = false

    /**
     * 区域绘制模式：为 true 时单击不做标记/区域命中，直接把点击位置作为新顶点派发。
     * （绘制中的新区域可能落在已有区域内，若仍做区域命中会永远加不上顶点）
     */
    var areaDrawingMode: Boolean = false

    /** 标记点击命中半径（dp） */
    var markerHitRadiusDp: Float = 24f

    /**
     * 顶点拖动模式（区域绘制/调整）：为 true 时按下若命中顶点，则整段手势用于移动该顶点。
     * 仅在 [areaDrawingMode] 为 true 时生效；未命中顶点的手势按单击处理。
     */
    var vertexDragMode: Boolean = false

    /** 顶点命中测试回调：返回命中的顶点下标，-1 表示未命中 */
    var onVertexHit: ((worldX: Float, worldZ: Float) -> Int)? = null

    /** 顶点拖动中回调（世界坐标） */
    var onVertexMove: ((index: Int, worldX: Float, worldZ: Float) -> Unit)? = null

    /** 顶点拖动结束回调；moved=false 表示只是点击该顶点（未发生拖动） */
    var onVertexDrop: ((index: Int, moved: Boolean) -> Unit)? = null

    /** 当前正在拖动的顶点下标（-1 表示未在拖动） */
    private var draggingVertexIndex = -1
    private var draggingVertexMoved = false

    /**
     * 整体操作手柄命中回调（区域调整：整体移动/横向尺寸/纵向尺寸/旋转），返回手柄类型，-1 表示未命中。
     * 仅在顶点未命中时调用，见 [handleDrawingTouch]。
     */
    var onHandleHit: ((worldX: Float, worldZ: Float) -> Int)? = null

    /** 手柄拖动中回调（世界坐标） */
    var onHandleMove: ((handle: Int, worldX: Float, worldZ: Float) -> Unit)? = null

    /** 手柄拖动结束回调；moved=false 表示只是点击该手柄（未发生拖动） */
    var onHandleDrop: ((handle: Int, moved: Boolean) -> Unit)? = null

    /** 当前正在拖动的操作手柄类型（-1 表示未在拖动） */
    private var draggingHandle = -1
    private var draggingHandleMoved = false
    private var panLastX = 0f
    private var panLastY = 0f

    /**
     * 矩形框选模式（矩形绘制）：为 true 时若按下未命中顶点，则整段手势用于拖出一个矩形。
     * 仅在 [areaDrawingMode] 为 true 时生效。
     */
    var rectDrawMode: Boolean = false

    /** 矩形框选进行中回调（世界坐标：按下点 → 当前点），用于实时预览 */
    var onRectMove: ((x1: Float, y1: Float, x2: Float, y2: Float) -> Unit)? = null

    /** 矩形框选结束回调；moved=false 表示位移过小（视为点击，未生成矩形） */
    var onRectDone: ((x1: Float, y1: Float, x2: Float, y2: Float, moved: Boolean) -> Unit)? = null

    /**
     * 绘制模式下双指缩放结束回调。
     * 手柄与边中点的屏幕间距（如 [com.subei.ros2grindmaster.widget.sbMapCommon.ui.MapAreaEditor]
     * 的 32dp 手柄间隙）依赖当前缩放级别，缩放后需重建临时标记才能保持视觉一致。
     */
    var onDrawingZoomEnd: (() -> Unit)? = null

    /** 矩形框选状态：anchor 为按下点世界坐标（[rectActive] 为 false 时无意义） */
    private var rectActive = false
    private var rectMoved = false
    private var rectAnchorX = 0f
    private var rectAnchorY = 0f

    // ═══════════════════════════════════════════
    // 相机同步
    // ═══════════════════════════════════════════

    /**
     * 将 OSM 底图的当前视图同步到 GL 覆盖层相机。
     *
     * 过程：
     *  1. 获取 OSM 中心经纬度 → 转换为栅格地图 XY
     *  2. 获取 OSM 缩放级别 → 映射为 GL 相机距离
     *  3. 获取 OSM 旋转角度 → 映射为 GL 相机偏航角
     *  4. 更新 GL 相机参数并请求渲染
     */
    fun syncOsmToGl() {
        if (syncLock) return
        syncLock = true
        try {
            val center = osmMapView.mapCenter as? GeoPoint ?: return
            val zoom = osmMapView.zoomLevelDouble
            // latLngToGrid 返回栅格像素坐标（相对栅格原点），而 GL 世界坐标单位是米
            // （纹理摆位 originX + 像素*resolution），必须乘以 resolution 转成米，
            // 否则 OSM 中心离开原点后（如 fitToWalkableArea 定位到可行走区中心，
            // 或 GPS 锚点 origin 非零）GL 相机会盯到 res 分之一倍远处，
            // 栅格纹理整体飞出视野（表现：地图不显示）。
            val (gridXpx, gridZpx) = coordinateConverter.latLngToGrid(center.latitude, center.longitude)
            val gridX = gridXpx * coordinateConverter.resolution
            val gridZ = gridZpx * coordinateConverter.resolution
            val viewH = height.coerceAtLeast(1)
            val dist = coordinateConverter.osmZoomToGlDistance(zoom, viewH)

            // OSM 旋转角度 → GL 相机偏航
            val osmRotation = osmMapView.mapOrientation // 度，顺时针为正
            val glYaw = (-Math.toRadians(osmRotation.toDouble())).toFloat()
            lastRotation = osmRotation

            val r = glMapView.renderer
            // 相机值未变化时不请求重绘：静止时 OSM 投影在 scroll limit 下可能有
            // 亚像素级中心抖动，若每次都 requestRender，GL 透明层以 60fps 反复合成，
            // 会造成整块地图持续闪黑/跳动。
            // 阈值用当前 zoom 的半像素换算（米），与 viewSyncFrame 的 2px 过滤配合：
            // 即使同步循环误判"变化"，GL 也只在相机实际位移超半像素时才重绘。
            val density = coordinateConverter.densityScale.toDouble().coerceAtLeast(1.0)
            val halfPx = (156543.03 / Math.pow(2.0, zoom) / density * 0.5f).toFloat()
            val cameraChanged = abs(gridX.toFloat() - r.cameraTargetX) > halfPx ||
                abs(gridZ.toFloat() - r.cameraTargetZ) > halfPx ||
                abs(glYaw - r.cameraYaw) > 1e-4f ||
                abs(dist - r.cameraDistance) > 1e-3f

            r.apply {
                cameraTargetX = gridX.toFloat()
                cameraTargetZ = gridZ.toFloat()
                cameraPitch = 0f         // 始终俯视
                cameraYaw = glYaw        // 跟随 OSM 旋转
                cameraDistance = dist
            }
            if (cameraChanged) {
                glMapView.requestMapRender()
                // 段号标签是屏幕空间 Canvas 叠加层，投影依赖相机 → 相机变化时同步重绘
                glMapView.invalidateSegmentLabels()
            }
        } finally {
            syncLock = false
        }
    }

    /**
     * 将 GL 覆盖层的当前相机同步到 OSM 底图。
     * 当以编程方式调用 [setGlCameraTarget] 或移动 GL 相机时使用。
     */
    fun syncGlToOsm() {
        if (syncLock) return
        syncLock = true
        try {
            // GL 相机坐标是米，gridToLatLng 需要栅格像素，需除以 resolution
            val wx = glMapView.renderer.cameraTargetX.toDouble() / coordinateConverter.resolution
            val wz = glMapView.renderer.cameraTargetZ.toDouble() / coordinateConverter.resolution
            val dist = glMapView.renderer.cameraDistance
            val (lat, lng) = coordinateConverter.gridToLatLng(wx, wz)
            val zoom = coordinateConverter.glDistanceToOsmZoom(dist, height.coerceAtLeast(1))

            osmMapView.controller.animateTo(GeoPoint(lat, lng), zoom, 300L)
            // 动画期间需逐帧同步 GL，否则标注层会滞后于瓦片
            kickViewSync(VIEW_SYNC_ANIM_HOLD_MS)
        } finally {
            syncLock = false
        }
    }

    /**
     * 将地图视图中心移动到栅格世界坐标（米）。
     *
     * OSM 是手势层的相机权威来源。只改 GL 相机会让两层在用户第一次拖动时重新同步，
     * 表现为地图瞬移；因此程序化定位必须同步更新 OSM 中心，再反写 GL。
     */
    fun moveViewCenter(gridX: Float, gridZ: Float) {
        val renderer = glMapView.renderer
        renderer.cameraTargetX = gridX
        renderer.cameraTargetZ = gridZ
        glMapView.requestMapRender()

        val resolution = coordinateConverter.resolution
        if (resolution <= 0.0 || !osmMapView.isLayoutOccurred) return

        // 程序化定位应即时生效，不能被尚未结束的自动适应动画继续拖走。
        osmMapView.controller.stopAnimation(true)
        val (lat, lng) = coordinateConverter.gridToLatLng(
            gridX.toDouble() / resolution,
            gridZ.toDouble() / resolution,
        )
        osmMapView.controller.setCenter(GeoPoint(lat, lng))
        syncOsmToGl()
    }

    /** 工具栏放大一级；返回是否实际改变缩放。 */
    fun zoomInStep(): Boolean {
        val before = osmMapView.zoomLevelDouble
        val target = (before + 1.0).coerceAtMost(osmMapView.maxZoomLevel)
        if (target <= before + 0.01) return false
        osmMapView.controller.stopAnimation(true)
        osmMapView.controller.setZoom(target)
        syncOsmToGl()
        return true
    }

    /** 工具栏缩小一级；返回是否实际改变缩放。 */
    fun zoomOutStep(): Boolean {
        val before = osmMapView.zoomLevelDouble
        val target = (before - 1.0).coerceAtLeast(osmMapView.minZoomLevel)
        if (target >= before - 0.01) return false
        osmMapView.controller.stopAnimation(true)
        osmMapView.controller.setZoom(target)
        syncOsmToGl()
        return true
    }

    /**
     * 复位地图为正北（旋转角 0°），并同步到 GL 覆盖层。
     * 由工具栏“正北”按钮触发。
     */
    fun resetOrientationNorth() {
        val current = osmMapView.mapOrientation
        if (kotlin.math.abs(current) < 0.5f) {
            syncOsmToGl()
            return
        }
        osmMapView.mapOrientation = 0f
        syncOsmToGl()
        onOsmViewChanged?.invoke()
    }

    // ═══════════════════════════════════════════
    // 视图状态（懒加载销毁/重建后恢复相机与缩放）
    // ═══════════════════════════════════════════

    /** 待恢复的视图状态：容器在状态重放时暂存，下一次 [setMapData] 的适应视图时应用 */
    private var pendingViewState: SbMapViewState? = null

    /** 视图状态应用后是否立即重新跟随机器人（由容器按跟随状态设置） */
    private var pendingViewFollow = false

    /** 抓取当前 OSM 视图状态（中心/缩放/旋转/锁定） */
    fun captureViewState(): SbMapViewState {
        val (lat, lng) = mapCenter
        return SbMapViewState(
            centerLat = lat,
            centerLng = lng,
            zoom = osmZoom,
            minZoom = osmMinZoom,
            maxZoom = osmMaxZoom,
            orientation = osmMapView.mapOrientation,
            viewLocked = viewLocked,
        )
    }

    /**
     * 暂存待恢复的视图状态。
     * 实际应用发生在下一次 [setMapData] 的异步适应视图时（替换自动适应），
     * 避免状态重放期间与数据驱动的取景逻辑互相覆盖。
     *
     * @param followAfterRestore 应用后是否重新居中到机器人（跟随模式恢复用）
     */
    fun restoreViewState(s: SbMapViewState, followAfterRestore: Boolean = false) {
        pendingViewState = s
        pendingViewFollow = followAfterRestore
        // 不能只等下一次 setMapData：作业中地图由 map_diff 驱动（applyFullDiff/增量），
        // 可能长期不再调用 setMapData，pending 会一直悬空，切回后停在默认视角。
        // 已布局则立即应用；未布局由 onSizeChanged 兜底（引擎重建时新 view 宽高为 0）。
        if (width > 0 && height > 0) post { applyPendingViewStateIfReady() }
    }

    /** 消费 [pendingViewState]：视图已布局才应用，避免拿 0 宽高算同步 */
    private fun applyPendingViewStateIfReady() {
        val s = pendingViewState ?: return
        if (osmMapView.width <= 0 || osmMapView.height <= 0) return
        pendingViewState = null
        applyViewState(s)
    }

    override fun onSizeChanged(w: Int, h: Int, oldw: Int, oldh: Int) {
        super.onSizeChanged(w, h, oldw, oldh)
        // 引擎重建时 replay 早于首次布局，暂存的视角在这里补应用
        if (pendingViewState != null) post { applyPendingViewStateIfReady() }
    }

    /** 应用保存的视图状态：缩放范围 → 缩放级别 → 中心 → 旋转 → 锁定 → 同步 GL */
    private fun applyViewState(s: SbMapViewState) {
        osmMapView.minZoomLevel = s.minZoom
        osmMapView.maxZoomLevel = s.maxZoom
        osmMapView.controller.setZoom(s.zoom)
        osmMapView.controller.setCenter(GeoPoint(s.centerLat, s.centerLng))
        osmMapView.mapOrientation = s.orientation
        viewLocked = s.viewLocked
        // 标记为"已取景"：否则 hasFitZoom 仍为 false，下次隐藏 captureViewState()
        // 返回 null → savedView 被清空 → 再切回又走自动适应（表现为第二次切回才重置）
        viewRestored = true
        syncOsmToGl()
        onOsmViewChanged?.invoke()
        if (pendingViewFollow) {
            pendingViewFollow = false
            followRobot(animate = false)
        }
    }

    // ═══════════════════════════════════════════
    // 视图同步（Choreographer 逐帧同步 GL → OSM，不隐藏 GL 避免闪烁）
    // ═══════════════════════════════════════════

    /**
     * 开一段逐帧同步窗口（[holdMs] 毫秒）。
     *
     * 由所有可能改变 OSM 相机的入口调用：手势触摸、MapListener 回调、程序化动画。
     * 窗口内每帧检测相机变化并同步 GL；窗口结束且无变化后循环自动停止，
     * 不再像原实现那样无条件 60fps 常驻（隐藏/静止页会持续抢主线程导致点击超时）。
     */
    private fun kickViewSync(holdMs: Long = VIEW_SYNC_HOLD_MS) {
        if (paused) return
        syncPollUntil = maxOf(syncPollUntil, SystemClock.uptimeMillis() + holdMs)
        startViewSyncFrame()
    }

    private fun startViewSyncFrame() {
        if (viewSyncFrame != null) return
        if (paused) return
        viewSyncFrame = object : Choreographer.FrameCallback {
            override fun doFrame(frameTimeNanos: Long) {
                if (viewSyncFrame == null) return
                try {
                    if (syncEnabled) {
                        val currentRotation = osmMapView.mapOrientation
                        val currentZoom = osmMapView.zoomLevelDouble
                        val center = osmMapView.mapCenter as? GeoPoint
                        val currentLat = center?.latitude ?: 0.0
                        val currentLng = center?.longitude ?: 0.0

                        val rotationChanged = abs(currentRotation - lastRotation) > 0.5f
                        val zoomChanged = abs(currentZoom - lastZoom) > 0.01
                        // 中心变化阈值按当前 zoom 的像素换算（度）。
                        // 历史教训：
                        //  1e-8 绝对阈值 → osmdroid 在 scroll limit 下投影亚像素抖动，每帧误判"变化"，
                        //     GL 透明层 60fps 重绘，整块地图持续闪黑/跳动；
                        //  0.5px 阈值 → 抖动幅度超 0.5px 时仍每帧误判，地图层持续闪（本次复现）；
                        //  2px 阈值 → 覆盖 osmdroid 典型投影抖动幅度，静止时不再触发 GL 重绘。
                        val density = coordinateConverter.densityScale.toDouble().coerceAtLeast(1.0)
                        val mpp = 156543.03 / Math.pow(2.0, currentZoom) / density
                        val latThreshold = mpp * 2.0 / 111_320.0
                        val lngThreshold = mpp * 2.0 /
                            (111_320.0 * cos(Math.toRadians(currentLat)).coerceAtLeast(0.1))
                        val latChanged = abs(currentLat - lastCenterLat) > latThreshold
                        val lngChanged = abs(currentLng - lastCenterLng) > lngThreshold
                        val anyChanged = rotationChanged || zoomChanged || latChanged || lngChanged

                        if (anyChanged) {
                            lastRotation = currentRotation
                            lastZoom = currentZoom
                            lastCenterLat = currentLat
                            lastCenterLng = currentLng

                            // 实时同步 GL → OSM（不隐藏 GL，避免 visibility 切换闪烁）
                            syncOsmToGl()
                            onOsmViewChanged?.invoke()
                        }
                    }
                } catch (_: Exception) { }
                // 窗口结束且本帧无变化 → 停投（保持 viewSyncFrame = null，
                // 下一次 kickViewSync 会重新起链）
                if (SystemClock.uptimeMillis() < syncPollUntil) {
                    Choreographer.getInstance().postFrameCallback(this)
                } else {
                    viewSyncFrame = null
                }
            }
        }
        val center = osmMapView.mapCenter as? GeoPoint
        lastRotation = osmMapView.mapOrientation
        lastZoom = osmMapView.zoomLevelDouble
        lastCenterLat = center?.latitude ?: 0.0
        lastCenterLng = center?.longitude ?: 0.0
        Choreographer.getInstance().postFrameCallback(viewSyncFrame)
    }

    private fun stopViewSyncFrame() {
        // 同时作废未到期的同步窗口，避免恢复后凭旧窗口立刻起链
        syncPollUntil = 0L
        viewSyncFrame?.let {
            Choreographer.getInstance().removeFrameCallback(it)
            viewSyncFrame = null
        }
    }

    // ═══════════════════════════════════════════
    // 栅格地图数据
    // ═══════════════════════════════════════════

    /**
     * 设置栅格地图纹理数据。
     *
     * @param data 字节数组（像素 raw data）
     * @param width 纹理宽度
     * @param height 纹理高度
     * @param originX 数据原点在栅格坐标系中的 X（米）
     * @param originY 数据原点在栅格坐标系中的 Z（米）
     * @param resolution 每像素代表的实际距离（米）
     *
     * 注意：[coordinateConverter.originLat/originLng] 需在外部根据
     * 栅格地图 (0,0) 的 GPS 位置单独设置。
     */
    fun setMapData(data: ByteArray, width: Int, height: Int,
                   originX: Float = 0f, originY: Float = 0f, resolution: Float = 0.05f) {
        // 同一份地图数据重复设置（如 WS 每 0.5s 重推相同 gridmap）时，
        // 不再重跑 applyScrollLimit/fit：否则相机每 0.5s 被拉回适应视图造成抖动/跳动。
        // 指纹含 GPS 锚点：同尺寸但锚点不同的新地图仍会重新适应
        val sig = "$width|$height|$originX|$originY|$resolution|${data.size}|" +
                "${coordinateConverter.originLat}|${coordinateConverter.originLng}"
        val dataChanged = sig != lastMapDataSig
        lastMapDataSig = sig

        // 几何指纹只含尺寸/原点/分辨率/锚点，不含像素大小：
        // 同一张图内容刷新（WS 重推栅格）时几何不变，不应重新适应用户当前视角。
        // 按毫米/1e-7 度量化成整数再比较，避免不同数据源（HTTP 全量 vs WS 栅格）
        // 序列化出的浮点尾差被误判成"换了地图"而反复重新取景。
        val geometrySig = "$width|$height|" +
                "${Math.round(originX * 1000f)}|${Math.round(originY * 1000f)}|" +
                "${Math.round(resolution * 100000f)}|" +
                "${Math.round(coordinateConverter.originLat * 1e7)}|" +
                "${Math.round(coordinateConverter.originLng * 1e7)}"
        val previousGeometrySig = lastMapGeometrySig
        val geometryChanged = geometrySig != previousGeometrySig
        lastMapGeometrySig = geometrySig

        coordinateConverter.resolution = resolution.toDouble()
        // OSM 底图始终可见，栅格地图作为半透明叠加层
        // （无 GPS 锚点时使用 coordinateConverter 的默认坐标，栅格地图与 OSM 不对齐但底图可见）
        if (osmMapView.visibility != View.VISIBLE) osmMapView.visibility = View.VISIBLE
        syncEnabled = true
        // ⚠️ 不在此处重置 transparentTextureAlpha，由 SbMapOsmContainer 统一控制
        // （此处重置会覆盖 Container 设置的 0.35f，导致 OSM 底图被栅格纹理遮挡）
        glMapView.renderer.showTextureInTransparentMode = showGridTexture
        glMapView.setMapData(data, width, height, originX, originY, resolution)
        // 数据上传到 GL 后请求渲染
        glMapView.requestMapRender()

        if (!dataChanged) return

        // 地图数据加载完成后，延迟执行适应可行走区视图（OSM 缩放动画需要在布局完成后）。
        // 若存在待恢复的视图状态（引擎销毁重建后切回本页），则应用保存的相机/缩放/旋转
        // 而非自动适应，避免每次切 Tab 视角重置为默认。
        //
        // 可行走区统计是 O(w*h) 全图扫描（整图 2000×2000 = 400 万格），放到扫描线程执行，
        // 扫完回主线程再做相机换算与拖动限制 —— 原先整段都在主线程，且布局未完成时
        // 每次重试还会把全图重扫一遍。
        val generation = ++boundsScanGeneration
        boundsScanExecutor.execute {
            val bounds = scanKnownPixelBounds(data, width, height)
            post {
                // 期间又来了新的地图数据：丢弃过期结果，避免旧数据的取景覆盖新相机
                if (generation != boundsScanGeneration) return@post
                // 先 fit/restore 设置 OSM 中心与缩放，再用当前 OSM 中心计算 BoundingBox，
                // 保证 BoundingBox 中心 == OSM 中心，不会被 osmdroid 反复 clamp 回边缘
                // （可行走区域中心可能偏离栅格地图中心，先 fit 后 applyScrollLimit 才能对齐）
                val pending = pendingViewState
                if (pending != null) {
                    pendingViewState = null
                    applyViewState(pending)
                } else if (!hasFitZoom || (geometryChanged && previousGeometrySig != null)) {
                    // 只有首次显示（尚未取景）、同引擎上地图几何变化（切换地图/扩界）才重新取景。
                    // 同一张图的内容刷新（WS 定时重推栅格）保持用户当前中心与缩放不变 ——
                    // 否则作业中每帧数据更新都会把视角拉回全图，表现为"地图一直跳"。
                    // previousGeometrySig == null 表示新引擎的第一次 setMapData：
                    // 若已恢复保存的视角（hasFitZoom=true），说明底图就是那张图，
                    // 不能因为"没有旧指纹可比"就误判成换图而重新适应。
                    fitToWalkableArea(bounds, width, height, originX, originY, resolution)
                }
                applyScrollLimit(width, height, originX, originY, resolution)
            }
        }
    }

    /**
     * 限制单指拖动范围 = 整张栅格地图的经纬度边界（可外扩 buffer）。
     * osmdroid 6.1.x 的 setScrollableAreaLimitDouble 会 clamp 地图中心，
     * 使拖动到边界即停，栅格地图不会滑出视野消失。
     *
     * - 已设置 GPS 锚点（[gpsAnchorSet] = true）：BoundingBox = 栅格地图边界，
     *   精确限制到地图范围。
     * - 未设置 GPS 锚点（如纯预览的 MAP_MANAGEMENT 模式）：BoundingBox 扩大到
     *   栅格地图的 2 倍见方，给单指拖动留合理空间（视口约 1.18 倍地图，中心可移动
     *   约 41% 地图宽度），又不至于滑出太远导致「移动又大了」。
     *
     * 注意：[coordinateConverter.gridToLatLng] 的参数单位是栅格像素（其内部乘以 resolution
     * 换算成米），而 [originX]/[originY] 是米，必须先除以 resolution 转换成像素。
     * 之前直接传米导致 bbox 被缩小 resolution 倍（20m 地图算出 1m bbox），视口比 bbox 大，
     * 中心无法移动（表现为「移不动」）。
     */
    private fun applyScrollLimit(w: Int, h: Int, originX: Float, originY: Float, resolution: Float) {
        val res = resolution.toDouble()
        if (res <= 0) {
            osmMapView.setScrollableAreaLimitDouble(null)
            return
        }
        // originX/originY 单位是米，gridToLatLng 参数单位是像素，需转换
        val originXpx = originX.toDouble() / res
        val originYpx = originY.toDouble() / res
        val (southLat, westLng) = coordinateConverter.gridToLatLng(originXpx, originYpx)
        val (northLat, eastLng) = coordinateConverter.gridToLatLng(originXpx + w, originYpx + h)
        val latSpan = Math.abs(northLat - southLat)
        val lngSpan = Math.abs(eastLng - westLng)
        // 跨度 < 1e-6 度（约 0.1m）视为退化，不限制拖动
        if (latSpan < 1e-6 || lngSpan < 1e-6) {
            osmMapView.setScrollableAreaLimitDouble(null)
            return
        }
        val centerLat = (northLat + southLat) / 2.0
        val centerLng = (eastLng + westLng) / 2.0
        // 基准半跨度：有 GPS 锚点时限制到地图边界；否则扩大到 2 倍见方，给单指拖动留合理空间
        // （视口约 1.18 倍地图（FIT_MARGIN=0.85），2 倍见方时中心可移动约 41% 地图宽度）
        var halfLat = if (gpsAnchorSet) latSpan / 2.0 else latSpan
        var halfLng = if (gpsAnchorSet) lngSpan / 2.0 else lngSpan

        // osmdroid 的 getScrollableOffset：限制区域在某个方向小于屏幕时，会把地图中心锁定在该方向
        // （区域居中固定、无法拖动），表现为"标原点界面不能左右/上下移动"。
        // 因此限制区域在两个方向上都至少要覆盖视口（外加余量），保证始终能拖动。
        val vw = osmMapView.width.toDouble().coerceAtLeast(1.0)
        val vh = osmMapView.height.toDouble().coerceAtLeast(1.0)
        val zoom = osmMapView.zoomLevelDouble.coerceAtLeast(1.0)
        val density = coordinateConverter.densityScale.toDouble().coerceAtLeast(1.0)
        val cosLat = cos(Math.toRadians(centerLat)).coerceAtLeast(0.1)
        // 实际显示 mpp（米/像素，isTilesScaledToDpi=true 时 = 理论 mpp / density）
        val mpp = 156543.03 * cosLat / Math.pow(2.0, zoom) / density
        // 视口半宽/半高换算成经纬度（与 gridToLatLng 的本地平面近似一致）
        val viewportHalfLatDeg = (vh / 2.0) * mpp / SbMapOsmCoordinateConverter.METERS_PER_DEG
        val viewportHalfLngDeg = (vw / 2.0) * mpp / (SbMapOsmCoordinateConverter.METERS_PER_DEG * cosLat)
        halfLat = maxOf(halfLat, viewportHalfLatDeg * SCROLL_LIMIT_VIEWPORT_MARGIN)
        halfLng = maxOf(halfLng, viewportHalfLngDeg * SCROLL_LIMIT_VIEWPORT_MARGIN)

        osmMapView.setScrollableAreaLimitDouble(
            org.osmdroid.util.BoundingBox(
                centerLat + halfLat,   // north
                centerLng + halfLng,   // east
                centerLat - halfLat,   // south
                centerLng - halfLng    // west
            )
        )
    }

    /**
     * 设置栅格地图原点对应的 GPS 经纬度（OSM 底图对齐锚点），并立即重新同步相机。
     * 应在设置地图数据后、且已知栅格地图 (0,0) 的 GPS 位置时调用。
     */
    fun setMapGpsOrigin(lat: Double, lng: Double) {
        gpsAnchorSet = true
        coordinateConverter.originLat = lat
        coordinateConverter.originLng = lng
        // 恢复 OSM 底图与双向同步
        if (osmMapView.visibility != View.VISIBLE) osmMapView.visibility = View.VISIBLE
        syncEnabled = true
        kickViewSync(VIEW_SYNC_ANIM_HOLD_MS)
        glMapView.renderer.showTextureInTransparentMode = showGridTexture
        // ⚠️ 不重置 transparentTextureAlpha，由 SbMapOsmContainer 统一控制
        syncOsmToGl()
    }

    /** 全量差分更新 */
    fun applyFullDiff(data: ByteArray, width: Int, height: Int) {
        glMapView.applyFullDiff(data, width, height)
        glMapView.syncRenderSource()
        glMapView.requestMapRender()
    }

    /** 增量差分更新 */
    fun applyMapDiff(diff: SbMapDiff) {
        glMapView.applyMapDiff(diff)
        glMapView.syncRenderSource()
        glMapView.requestMapRender()
    }

    /** 清除地图纹理 */
    fun clearMap() {
        glMapView.clearMap()
        // 清除拖动范围限制与适应级别，避免切换地图后旧限制残留
        osmMapView.setScrollableAreaLimitDouble(null)
        fitZoomLevel = 0.0
        viewRestored = false
        pendingViewState = null
        pendingViewFollow = false
        lastMapDataSig = null
        lastMapGeometrySig = null
    }

    // ═══════════════════════════════════════════
    // 标记 (Markers)
    // ═══════════════════════════════════════════

    fun addMarker(marker: SbMapMarker) {
        glMapView.addMarker(marker)
        syncAndRender()
    }

    fun removeMarker(id: String) {
        glMapView.removeMarker(id)
        syncAndRender()
    }

    fun clearMarkers() {
        glMapView.clearMarkers()
        syncAndRender()
    }

    /** 批量设置标记（清除旧标记后添加新列表） */
    fun setMarkers(markers: List<SbMapMarker>) {
        glMapView.clearMarkers()
        markers.forEach { glMapView.addMarker(it) }
        syncAndRender()
    }

    // ═══════════════════════════════════════════
    // 区域 (Areas)
    // ═══════════════════════════════════════════

    fun addArea(area: SbMapArea) {
        glMapView.addArea(area)
        syncAndRender()
    }

    fun removeArea(name: String) {
        glMapView.removeArea(name)
        syncAndRender()
    }

    fun clearAreas() {
        glMapView.clearAreas()
        syncAndRender()
    }

    /** 批量设置区域 */
    fun setAreas(areas: List<SbMapArea>) {
        glMapView.clearAreas()
        areas.forEach { glMapView.addArea(it) }
        syncAndRender()
    }

    // ═══════════════════════════════════════════
    // 机器人位置与轨迹
    // ═══════════════════════════════════════════

    /**
     * 更新机器人位置并自动渲染。
     * 如需跟随模式，请在外部调用 [followRobot]。
     * 位置/朝向未变化（静止时的重复推送）时跳过重绘。
     */
    fun updateRobot(x: Double, y: Double, angle: Double) {
        val moved = abs(x - glMapView.robotX) > 1e-6 ||
            abs(y - glMapView.robotY) > 1e-6 ||
            abs(angle - glMapView.robotAngle) > 1e-6
        glMapView.robotX = x
        glMapView.robotY = y
        glMapView.robotAngle = angle
        if (moved) {
            glMapView.syncRenderSource()
            glMapView.requestMapRender()
        }
    }

    /** 添加轨迹点（重复点不重绘，避免机器人静止时每 0.5s 触发 GL 重渲染） */
    fun addTrailPoint(x: Double, y: Double) {
        if (glMapView.addTrailPoint(x, y)) {
            glMapView.requestMapRender()
        }
    }

    /** 清除全部轨迹 */
    fun clearTrail() {
        glMapView.clearTrail()
        glMapView.syncRenderSource()
        glMapView.requestMapRender()
    }

    // ═══════════════════════════════════════════
    // 导航
    // ═══════════════════════════════════════════

    /** 设置导航目标点 */
    fun setNavGoal(x: Double, y: Double) {
        glMapView.navGoalX = x
        glMapView.navGoalY = y
        glMapView.showNavGoal = true
        syncAndRender()
    }

    /** 设置导航路径 */
    fun setNavPath(path: List<Pair<Double, Double>>) {
        glMapView.setNavPath(path)
        syncAndRender()
    }

    /** 设置本次作业的路径着色区间（区间内分完成/待执行两色、区间外灰色；null = 整条强调色） */
    fun setNavSegExec(range: SbNavExecRange?) {
        glMapView.setNavSegExec(range)
        syncAndRender()
    }

    /** 设置段号标签（每段中点绘制段号）；空列表清除 */
    fun setSegmentLabels(labels: List<SbSegmentLabel>) {
        glMapView.setSegmentLabels(labels)
    }

    /** 清除导航信息（目标点 + 路径） */
    fun clearNav() {
        glMapView.clearNavPath()
        glMapView.navGoalX = null
        glMapView.navGoalY = null
        glMapView.showNavGoal = false
        syncAndRender()
    }

    // ═══════════════════════════════════════════
    // 人性化方法
    // ═══════════════════════════════════════════

    /**
     * 将机器人位置居中到地图并可选追踪。
     *
     * @param follow 如果为 true，每次 [updateRobot] 时自动保持居中（需外部配合）
     */
    /**
     * 将机器人位置居中到地图。
     *
     * @param animate 是否使用 OSM 平移动画；连续跟随（高频调用）时应传 false，
     *                直接 setCenter 避免相机追赶动画造成的抖动与延迟
     */
    fun followRobot(animate: Boolean = true) {
        // robotX/robotY 是 GL 世界坐标（米），gridToLatLng 需要栅格像素，需除以 resolution
        val rx = glMapView.robotX.toDouble() / coordinateConverter.resolution
        val ry = glMapView.robotY.toDouble() / coordinateConverter.resolution
        // OSM 底图始终可见：将机器人栅格坐标转换为经纬度后同步到 OSM，
        // GL 相机由 OSM 同步管理
        val (lat, lng) = coordinateConverter.gridToLatLng(rx, ry)
        if (animate) {
            osmMapView.controller.animateTo(GeoPoint(lat, lng))
            // 跟随时相机在动画中移动，需逐帧同步 GL
            kickViewSync(VIEW_SYNC_ANIM_HOLD_MS)
        } else {
            // 目标中心与当前中心一致时跳过 setCenter：
            // 跟随模式下每次 WS 推送都 setCenter 会 invalidate OSM 并触发 ScrollEvent，
            // 即使中心不变也引起底图重绘 + GL 重渲染，静止时表现为持续抖动/闪黑
            val cur = osmMapView.mapCenter as? GeoPoint
            val moved = cur == null ||
                abs(cur.latitude - lat) > 1e-7 ||
                abs(cur.longitude - lng) > 1e-7
            if (moved) {
                osmMapView.controller.setCenter(GeoPoint(lat, lng))
                syncOsmToGl()
            }
        }
    }

    /**
     * 统计栅格地图中「已知」像素（可行走 0 + 障碍 100，排除 unknown=-1）的包围盒，
     * 返回 `[left, right, top, bottom]`（像素坐标，四周外扩 6%、至少 3px）；
     * 无任何已知像素时返回整幅地图边界。
     *
     * 不能只统计可行走格：场地的墙体/障碍往往在可行走区之外，只按可行走格适应会把
     * 地图边缘裁掉一截（表现为「怎么缩小也看不到全部」）。
     *
     * O(w*h) 全图扫描（整图 2000×2000 = 400 万格），**只在 [boundsScanExecutor] 线程调用**。
     */
    private fun scanKnownPixelBounds(data: ByteArray, w: Int, h: Int): FloatArray {
        var minCol = w; var maxCol = -1
        var minRow = h; var maxRow = -1
        // 按行推进：内层用行基址 + 列偏移，避免逐 cell 的 `and 0xFF` 换算与越界判断；
        // unknown=-1（unsigned 255）以外的值（0=可行走、100=障碍）都算地图内容。
        // 大地图（400 万格）上这里是主要开销之一。
        val len = minOf(data.size, w * h)
        var base = 0
        var row = 0
        while (base < len) {
            val rowEnd = minOf(base + w, len)
            var rowHit = false
            var i = base
            while (i < rowEnd) {
                if (data[i].toInt() != -1) {
                    val col = i - base
                    if (col < minCol) minCol = col
                    if (col > maxCol) maxCol = col
                    rowHit = true
                }
                i++
            }
            if (rowHit) {
                if (row < minRow) minRow = row
                if (row > maxRow) maxRow = row
            }
            base = rowEnd
            row++
        }
        if (maxCol < 0 || maxRow < 0) return floatArrayOf(0f, w.toFloat(), 0f, h.toFloat())
        val padW = ((maxCol - minCol) * 0.06f).coerceAtLeast(3f)
        val padH = ((maxRow - minRow) * 0.06f).coerceAtLeast(3f)
        return floatArrayOf(
            (minCol - padW).coerceAtLeast(0f),
            (maxCol + padW).coerceAtMost(w.toFloat()),
            (minRow - padH).coerceAtLeast(0f),
            (maxRow + padH).coerceAtMost(h.toFloat())
        )
    }

    /**
     * 自适应取景：按 [bounds]（像素坐标）中的已知区边界，
     * 分别按宽（经度方向）和高（纬度方向）计算让已知区铺满屏幕的缩放级别并取较小值，
     * 居中到已知区中心，实现"地图内容最大化显示"；最小缩放放宽到整幅地图可见。
     *
     * 时序注意：引擎创建时 view 刚 addView 尚未完成布局（宽高为 0），
     * 无法按真实屏幕尺寸计算缩放，此时先延迟重试，避免"加载后没有自动适应"。
     */
    private fun fitToWalkableArea(
        bounds: FloatArray, w: Int, h: Int,
        originX: Float, originY: Float, resolution: Float
    ) {
        // 布局未完成时重试（post 在消息队列中先于 performTraversals 执行，
        // 引擎创建场景下首次进入这里宽高可能仍为 0）；
        // 限制重试次数，避免 view 始终无尺寸时无限 post 空转。
        // 包围盒已由扫描线程算好，重试只重复相机换算，不再重扫全图。
        if (osmMapView.width <= 0 || osmMapView.height <= 0) {
            if (fitRetryCount < 100) {
                fitRetryCount++
                post { fitToWalkableArea(bounds, w, h, originX, originY, resolution) }
            }
            return
        }
        fitRetryCount = 0

        val left = bounds[0]; val right = bounds[1]
        val top = bounds[2]; val bottom = bounds[3]

        // 像素坐标 → 世界坐标（米）
        val res = resolution.toDouble()
        val worldLeft = originX + left.toDouble() * res
        val worldRight = originX + right.toDouble() * res
        val worldTop = originY + (h - bottom).toDouble() * res
        val worldBottom = originY + (h - top).toDouble() * res

        // 4. 分别按宽（经度方向）和高（纬度方向）计算各自所需的缩放级别，
        //    取两者较小值（zoom 越小视野越大），保证地图长和宽同时完整显示。
        //    Web Mercator 在两个方向的地面分辨率相同：mpp = 156543.03*cos(lat)/2^z
        //    （垂直方向同样带 cos(lat)，漏掉会让 zoom 偏高、地图上下被裁掉一截）；
        //    OSM isTilesScaledToDpi=true 时实际显示 mpp = 理论 mpp / densityScale。
        //    FIT_MARGIN=0.85：目标显示尺寸取屏幕的 85%，四周各留约 7.5% 边距
        //    作为单指拖动空间。若铺满 100%，地图完全占满屏幕后轻轻一拖即出界，
        //    栅格地图滑出视野（"稍一移动地图不见了"）。
        val fitWm = (worldRight - worldLeft).coerceAtLeast(1.0)
        val fitHm = (worldBottom - worldTop).coerceAtLeast(1.0)
        val vw = osmMapView.width.toDouble().coerceAtLeast(1.0)
        val vh = osmMapView.height.toDouble().coerceAtLeast(1.0)
        val density = coordinateConverter.densityScale.toDouble().coerceAtLeast(1.0)
        val latRad = Math.toRadians(coordinateConverter.originLat)
        val mppFactor = 156543.03 * cos(latRad)
        val zoomW = ln(mppFactor / ((fitWm / (vw * FIT_MARGIN)) * density)) / ln(2.0)
        val zoomH = ln(mppFactor / ((fitHm / (vh * FIT_MARGIN)) * density)) / ln(2.0)
        // 不经过 zoomToBoundingBox：其缩放受 tileSource maxZoom 限制（天地图 maxZoom=18），
        // 可行区很小时目标 zoom 可达 20+，被钳制后地图只占屏幕几十像素。
        // 下限同样取 GL 同步能力（原为写死的 3.0）：低于它的级别 GL 已经不再跟随，
        // 取更小值只会让 OSM 瓦片继续缩小而栅格纹理停在原地，两层脱节
        val zoom = min(zoomW, zoomH).coerceIn(glSyncMinZoom(), 24.0)

        // gridToLatLng 参数单位是像素（内部乘以 resolution 转米），
        // worldLeft/Right/Top/Bottom 是米，必须除以 res 转成像素
        val centerXpx = (worldLeft + worldRight) / 2.0 / res
        val centerYpx = (worldTop + worldBottom) / 2.0 / res
        val (centerLat, centerLng) = coordinateConverter.gridToLatLng(centerXpx, centerYpx)
        osmMapView.controller.setCenter(org.osmdroid.util.GeoPoint(centerLat, centerLng))

        // 5. 先放宽缩放范围，再 setZoom。
        //    osmdroid setZoom 会 clamp 到 [minZoomLevel, maxZoomLevel]，
        //    而 maxZoomLevel 默认 = tileSource maxZoom（天地图 18）。
        //    若目标 zoom（宽地图/小地图可达 20+）超过 18，必须先提高 maxZoomLevel，
        //    否则被钳制到 18，地图无法铺满屏幕（表现为"宽地图没有适应"）。
        applyFitZoomLimits(zoom, w, h, res)
        osmMapView.controller.setZoom(zoom)
        syncOsmToGl()
    }

    /**
     * 应用自适应后的缩放范围。
     *
     * - 初始缩放 = [fitZoom]（已知区铺满 85% 屏幕）
     * - 最小缩放 = 整幅栅格地图铺满 85% 屏幕所需级别（与 [fitZoom] 取较小值）。
     *   旧实现把最小缩放锁死在 fitZoom，用户缩到最小也只能看到已知区，
     *   地图外围（墙体/障碍/未映射边缘）永远进不了视野 —— "怎么缩小也看不到全部"。
     * - 最大缩放 = fitZoom + 14（上限 29）
     */
    private fun applyFitZoomLimits(fitZoom: Double, mapW: Int, mapH: Int, res: Double) {
        val vw = osmMapView.width.toDouble().coerceAtLeast(1.0)
        val vh = osmMapView.height.toDouble().coerceAtLeast(1.0)
        val density = coordinateConverter.densityScale.toDouble().coerceAtLeast(1.0)
        val mppFactor = 156543.03 * cos(Math.toRadians(coordinateConverter.originLat))
        val fullWm = (mapW * res).coerceAtLeast(1.0)
        val fullHm = (mapH * res).coerceAtLeast(1.0)
        val zoomFullW = ln(mppFactor / ((fullWm / (vw * FIT_MARGIN)) * density)) / ln(2.0)
        val zoomFullH = ln(mppFactor / ((fullHm / (vh * FIT_MARGIN)) * density)) / ln(2.0)
        fitZoomLevel = fitZoom
        // 在「整幅地图铺满」之上再放宽 MIN_ZOOM_OUT_MARGIN 级；下限不是写死的常数，
        // 而是 GL 还能同步的最小级别（见 glSyncMinZoom），避免 OSM/GL 两层错位
        fitMinZoomLevel = (min(fitZoom, min(zoomFullW, zoomFullH)) - MIN_ZOOM_OUT_MARGIN)
            .coerceAtLeast(glSyncMinZoom())
        osmMapView.minZoomLevel = fitMinZoomLevel
        osmMapView.maxZoomLevel = (fitZoom + 14.0).coerceAtMost(29.0)
    }

    /**
     * GL 层还能跟随的最小 OSM 缩放级别。
     *
     * OSM 每缩小一级，GL 相机距离就要翻倍；距离撞上 [GL_SYNC_MAX_DIST] 后不再变大，
     * 此时再缩小 OSM，栅格纹理与区域多边形就不再跟着变小（与 OSM 瓦片脱节）。
     * 因此最小缩放不能低于这个级别，否则宁可让用户"缩不下去"，也不能让两层错位。
     */
    private fun glSyncMinZoom(): Double =
        coordinateConverter.glDistanceToOsmZoom(GL_SYNC_MAX_DIST, height.coerceAtLeast(1))

    /**
     * 适应视图：回到自适应时的初始缩放级别（已知区铺满屏幕），
     * 并把最小缩放宽回「整幅地图可见」级别（不是初始级别，否则用户无法再缩小）。
     * 未适应过时缩放到包含所有标注的范围。
     */
    fun zoomToFit() {
        // 未适应过时下面要读渲染快照（标注/区域）：先把可能还在合并中的同步落地，避免读到旧数据
        flushPendingSync()
        // 已有适应级别：直接回到初始比例
        if (fitZoomLevel > 0) {
            if (fitMinZoomLevel > 0) osmMapView.minZoomLevel = fitMinZoomLevel
            osmMapView.maxZoomLevel = (fitZoomLevel + 14.0).coerceAtMost(29.0)
            osmMapView.controller.setZoom(fitZoomLevel)
            syncOsmToGl()
            return
        }

        // 未适应过：缩放到包含所有标注的范围
        val points = mutableListOf<Pair<Double, Double>>()
        val markers = glMapView.renderer.markers
        markers.forEach { points.add(Pair(it.x, it.y)) }
        val areas = glMapView.renderer.areas
        areas.forEach { area ->
            area.points.forEach { pt -> points.add(Pair(pt.first, pt.second)) }
        }

        if (points.isEmpty()) {
            val (lat, lng) = coordinateConverter.gridToLatLng(0.0, 0.0)
            osmMapView.controller.setZoom(18.0)
            osmMapView.controller.animateTo(GeoPoint(lat, lng))
            kickViewSync(VIEW_SYNC_ANIM_HOLD_MS)
            syncOsmToGl()
            return
        }

        val geoPoints = points.map { (x, y) ->
            val (lat, lng) = coordinateConverter.gridToLatLng(x, y)
            GeoPoint(lat, lng)
        }

        if (geoPoints.size >= 2) {
            try {
                val bb = org.osmdroid.util.BoundingBox.fromGeoPoints(geoPoints)
                osmMapView.zoomToBoundingBox(bb, true, 60)
            } catch (_: Exception) {
                val first = geoPoints.first()
                osmMapView.controller.animateTo(first)
            }
        } else if (geoPoints.size == 1) {
            osmMapView.controller.animateTo(geoPoints.first())
        }
        // 以上三个分支都是动画移动相机，开窗逐帧跟进 GL
        kickViewSync(VIEW_SYNC_ANIM_HOLD_MS)
    }

    // ═══════════════════════════════════════════
    // OSM 控制
    // ═══════════════════════════════════════════

    /**
     * 设置 OSM 地图中心（经纬度），可选缩放级别。
     *
     * 注意：此方法只移动视图，不会修改 [coordinateConverter] 的 originLat/originLng。
     * 坐标系统的原点需在已知栅格地图 GPS 锚点时单独设置。
     */
    fun setMapCenter(lat: Double, lng: Double, zoom: Double? = null) {
        if (zoom != null) {
            osmMapView.controller.setZoom(zoom)
        }
        osmMapView.controller.setCenter(GeoPoint(lat, lng))
        syncOsmToGl()
    }

    /** 获取当前 OSM 地图中心经纬度 */
    val mapCenter: Pair<Double, Double>
        get() {
            val center = osmMapView.mapCenter as? GeoPoint ?: return Pair(31.2304, 121.4737)
            return Pair(center.latitude, center.longitude)
        }

    /** OSM 缩放级别（读取/设置） */
    var osmZoom: Double
        get() = osmMapView.zoomLevelDouble
        set(value) {
            osmMapView.controller.setZoom(value)
            syncOsmToGl()
        }

    /** OSM 最小缩放级别（适应可行走区后自动设置，默认 10） */
    var osmMinZoom: Double
        get() = osmMapView.minZoomLevel
        set(value) { osmMapView.minZoomLevel = value }

    /** OSM 最大缩放级别（默认 minZoom + 14，上限 29） */
    var osmMaxZoom: Double
        get() = osmMapView.maxZoomLevel
        set(value) { osmMapView.maxZoomLevel = value }

    /** OSM 瓦片图源（默认标准地图 MAPNIK） */
    var tileSource: SbOsmTileSource = SbOsmTileSource.MAPNIK
        set(value) {
            if (field == value) return
            field = value
            try {
                osmMapView.setTileSource(TileSourceFactory.getTileSource(value.osmdroidAlias))
            } catch (_: Exception) {
                // 图源未注册（如离线/裁剪构建）时保持当前图源
            }
        }

    // ═══════════════════════════════════════════
    // GL 控制
    // ═══════════════════════════════════════════

    /** 手动设置 GL 相机目标（栅格地图 XY，直接设置不触发 OSM 同步） */
    fun setGlCameraTarget(x: Float, z: Float) {
        glMapView.renderer.cameraTargetX = x
        glMapView.renderer.cameraTargetZ = z
        glMapView.requestMapRender()
    }

    /** 手动设置 GL 相机距离（2~80m，不触发 OSM 同步） */
    fun setGlCameraDistance(dist: Float) {
        glMapView.renderer.cameraDistance = dist.coerceIn(2f, 80f)
        glMapView.requestMapRender()
    }

    /** GL 相机目标位置（栅格坐标 X） */
    val glCameraX: Float get() = glMapView.renderer.cameraTargetX

    /** GL 相机目标位置（栅格坐标 Z） */
    val glCameraZ: Float get() = glMapView.renderer.cameraTargetZ

    // ═══════════════════════════════════════════
    // 渲染
    // ═══════════════════════════════════════════

    /** 请求 GL 重绘 */
    fun requestRender() { glMapView.requestMapRender() }

    /** 本轮消息里是否已排入一次「同步 + 重绘」的合并哨兵（见 [syncAndRender]） */
    private var renderSyncPosted = false

    private val renderSyncRunnable = Runnable {
        renderSyncPosted = false
        syncAndRenderNow()
    }

    /**
     * 同步 GL 渲染数据源并请求重绘。
     * 在更新标记/区域/机器人后调用以确保 GL 线程看到最新数据。
     *
     * 同一消息循环内的多次调用会合并为一次（末尾统一同步 + 重绘）。
     * 拖顶点/拖手柄时标记是「移除 + 全量重建」的，逐次同步会把空列表、半截列表
     * 这些中间状态推给 GL 线程并各自出帧（表现为拖动时标记闪烁）；合并后 GL 线程
     * 只会看到本批操作结束后的完整状态。
     */
    fun syncAndRender() {
        if (!isAttachedToWindow) {
            // 未 attach 时 post 会被推迟到 attach 之后执行，直接同步，避免停在中间态
            syncAndRenderNow()
            return
        }
        if (renderSyncPosted) return
        renderSyncPosted = true
        if (!post(renderSyncRunnable)) {
            // post 失败（无 handler）时退化为立即同步，避免丢刷新
            renderSyncPosted = false
            syncAndRenderNow()
        }
    }

    /** 立即同步 + 重绘：合并批次结束时调用；读取渲染快照的代码也用它把待同步项落地 */
    private fun syncAndRenderNow() {
        glMapView.syncRenderSource()
        glMapView.requestMapRender()
    }

    /** 若有还在合并中、尚未执行的同步，立即执行一次（保证随后读到的渲染快照是最新的） */
    private fun flushPendingSync() {
        if (!renderSyncPosted) return
        renderSyncPosted = false
        removeCallbacks(renderSyncRunnable)
        syncAndRenderNow()
    }

    // ═══════════════════════════════════════════
    // 点击交互（标记/区域/地图空白）
    // ═══════════════════════════════════════════

    private var touchDownX = 0f
    private var touchDownY = 0f
    private var touchDownTime = 0L
    private var touchMoved = false
    private var multiTouch = false
    private var pendingTapRunnable: Runnable? = null

    // ── 双指捏合状态 ──
    // osmdroid 默认以"首次触摸点"（第一根手指）为缩放锚点，且不随手指移动更新，
    // 导致缩放中心偏移；此处拦截双指手势，改为围绕双指中点缩放。
    private var pinchActive = false
    private var pinchStartZoom = 18.0
    private var pinchStartDist = 0f

    /**
     * 绘制手势的「按下初始化」（[initDrawingGesture]）是否已在本轮手势中做过。
     * 命中测试必须只做一次：命中边中点会就地插入一个新顶点，重复调用会多插一个点。
     */
    private var drawingDownInitialized = false

    /**
     * 触摸拦截。
     *
     * 默认（非绘制模式）：仅拦截"单击"事件做命中检测，拖动/双指缩放全部放行给 OSM；
     * 单击的 UP 被拦截后 OSM 仅收到 ACTION_CANCEL（不影响拖动），命中结果延迟派发以兼容双击手势。
     *
     * 区域绘制/调整模式（[areaDrawingMode]）：拦截全部触摸以冻结单指平移手势，
     * 双指捏合缩放仍保留；手势统一交给 [onTouchEvent] → [handleDrawingTouch] 处理。
     *
     * 注意：DOWN 一旦被本方法拦截，后续 MOVE/UP 不会再回调本方法（ViewGroup 语义），
     * 因此绘制模式的手势必须在 [onTouchEvent] 中继续处理。
     */
    @SuppressLint("ClickableViewAccessibility")
    override fun onInterceptTouchEvent(event: MotionEvent): Boolean {
        // 视角锁定：拦截并消费所有触摸，冻结地图手势
        if (viewLocked) return true
        // 区域绘制/调整：只有「抓住了东西」才冻结地图，空手拖动照常平移（见下方方法说明）
        if (areaDrawingMode) return interceptDrawingGesture(event)
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                touchDownX = event.x
                touchDownY = event.y
                touchDownTime = System.currentTimeMillis()
                touchMoved = false
                multiTouch = false
                // 双击抑制：第二次按下时取消第一次的单击派发
                pendingTapRunnable?.let { removeCallbacks(it) }
                pendingTapRunnable = null
            }
            MotionEvent.ACTION_POINTER_DOWN -> {
                multiTouch = true
                // 第二根手指落下：拦截双指手势交给 onTouchEvent 处理捏合缩放
                // （返回 true 后 osmMapView 收到 ACTION_CANCEL，其 MultiTouchController 会话结束，
                //   不再以首次触摸点为锚缩放；缩放改由 onTouchEvent 围绕双指中点执行）
                val st = twoFingerState(event)
                if (st != null) {
                    pinchActive = true
                    pinchStartZoom = osmMapView.zoomLevelDouble
                    pinchStartDist = st.third
                    onUserDrag?.invoke()
                    return true
                }
            }
            MotionEvent.ACTION_MOVE -> {
                val dx = event.x - touchDownX
                val dy = event.y - touchDownY
                if (!touchMoved && dx * dx + dy * dy > touchSlopSq) {
                    touchMoved = true
                    onUserDrag?.invoke()
                }
            }
            MotionEvent.ACTION_UP -> {
                val dx = event.x - touchDownX
                val dy = event.y - touchDownY
                if (!multiTouch && !touchMoved && dx * dx + dy * dy < touchSlopSq &&
                    System.currentTimeMillis() - touchDownTime < CLICK_TIME_MS
                ) {
                    val tapX = event.x
                    val tapY = event.y
                    val r = Runnable { performTapHit(tapX, tapY) }
                    pendingTapRunnable = r
                    postDelayed(r, DOUBLE_TAP_TIME_MS)
                    return true
                }
            }
        }
        return false
    }

    /**
     * 区域绘制/调整模式下的拦截决策。
     *
     * 旧行为是「绘制模式一律拦截」，代价是编辑大区域时地图完全拖不动：区域画到接近满屏、
     * 或调整一个很大的已有区域时，看边缘只能靠双指缩放，想平移就得先退出编辑。
     * 现在按「手指按下时抓住了什么」区分：
     *
     * · 命中顶点 / 边中点 / 整体操作手柄，或处于矩形框选（[rectDrawMode]）→ 拦截整段手势，
     *   交给 [handleDrawingTouch] 拖顶点 / 拖手柄 / 框选，地图保持不动（编辑时不把地图拖走）；
     * · 空手（什么都没抓住）→ 放行给 OSM，单指拖动照常平移地图；
     *   只有「按下即抬起」的点击才在 UP 时拦下来派发，仍然是加顶点 / 选中顶点。
     *
     * 双指捏合缩放不受影响：第二指落下时一律拦截（见 [handleDrawingTouch] 的 POINTER_DOWN）。
     */
    private fun interceptDrawingGesture(event: MotionEvent): Boolean {
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                initDrawingGesture(event)
                // 抓住顶点/手柄、或要框选矩形，才独占这轮手势；空手放行给 OSM 平移
                return true
            }
            MotionEvent.ACTION_POINTER_DOWN -> {
                // 第二指落下：不论空手与否都接管，交给 onTouchEvent 围绕双指中点缩放
                return true
            }
            MotionEvent.ACTION_MOVE -> {
                // 已独占的手势在 DOWN 时就拦截过，后续事件不会再回调本方法；
                // 能走到这里说明本轮是空手手势 → 放行，让 OSM 平移地图。
                // touchMoved 必须在这里更新：未拦截时 onTouchEvent 收不到 MOVE，
                // 不更新的话「拖动后抬手」会被判成点击，凭空多出一个顶点。
                val dx = event.x - touchDownX
                val dy = event.y - touchDownY
                if (!touchMoved && dx * dx + dy * dy > touchSlopSq) touchMoved = true
                return false
            }
            MotionEvent.ACTION_UP -> {
                // 空手的点击：拦下来交给 onTouchEvent 派发（加顶点 / 选中顶点）。
                // 拖过或双指过的一律放行，避免平移完抬手又加出一个点。
                val dx = event.x - touchDownX
                val dy = event.y - touchDownY
                return !multiTouch && !touchMoved &&
                        dx * dx + dy * dy < touchSlopSq &&
                        System.currentTimeMillis() - touchDownTime < CLICK_TIME_MS
            }
        }
        return false
    }

    /**
     * 绘制手势的按下初始化：记录起点、做顶点 / 手柄命中测试、必要时进入矩形框选。
     *
     * 由 [interceptDrawingGesture] 与 [handleDrawingTouch] 共用，**必须只调用一次** ——
     * 命中边中点会就地插入一个新顶点（见 SbVertexDragHandler.hitTest），
     * 重复调用会多插一个点。调用方用 [drawingDownInitialized] 去重。
     */
    private fun initDrawingGesture(event: MotionEvent) {
        touchDownX = event.x
        touchDownY = event.y
        touchDownTime = System.currentTimeMillis()
        touchMoved = false
        multiTouch = false
        pinchActive = false
        pendingTapRunnable?.let { removeCallbacks(it) }
        pendingTapRunnable = null
        draggingVertexIndex = -1
        draggingVertexMoved = false
        draggingHandle = -1
        draggingHandleMoved = false
        panLastX = touchDownX
        panLastY = touchDownY
        rectActive = false
        rectMoved = false
        if (vertexDragMode) {
            val w = glMapView.canvasToWorld(event.x, event.y)
            val hit = w?.let { onVertexHit?.invoke(it.first, it.second) } ?: -1
            if (hit >= 0) {
                draggingVertexIndex = hit
            } else {
                // 顶点未命中才判手柄，保证「拖顶点」优先级不被整体移动/旋转手柄抢走
                val handle = w?.let { onHandleHit?.invoke(it.first, it.second) } ?: -1
                if (handle >= 0) draggingHandle = handle
            }
        }
        // 未命中顶点/手柄时进入矩形框选：按下点作为矩形的一个角点
        if (rectDrawMode && draggingVertexIndex < 0 && draggingHandle < 0) {
            glMapView.canvasToWorld(event.x, event.y)?.let { w ->
                rectActive = true
                rectAnchorX = w.first
                rectAnchorY = w.second
            }
        }
        drawingDownInitialized = true
    }

    private val touchSlopSq: Float
        get() {
            val slop = ViewConfiguration.get(context).scaledTouchSlop.toFloat()
            return slop * slop
        }

    /**
     * 区域绘制/调整模式下的触摸处理：冻结单指平移地图（避免编辑时把地图拖走），
     * 但保留双指捏合缩放（绘制/调整时同样需要放大缩小观察细节）。
     *
     * 双指落下即放弃顶点拖动、手柄拖动与矩形框选，整段手势转为捏合缩放；
     * 缩放结束后经 [onDrawingZoomEnd] 通知宿主重建临时标记（手柄屏幕间隙随缩放变化）。
     *
     * 顶点拖动模式（[vertexDragMode]）下，按下命中顶点则整段手势用于拖动该顶点：
     * 拖动跟手更新（见 [onVertexMove]），抬起时经 [onVertexDrop] 上报是否真正拖动过。
     *
     * 矩形框选模式（[rectDrawMode]）下，按下未命中顶点/手柄则整段手势用于拖出矩形：
     * 拖动跟手回调 [onRectMove]（实时预览），抬起经 [onRectDone] 上报对角点。
     * 矩形模式下角点仅作显示（宿主侧 [onVertexHit] 恒返回未命中），因此手势会依次落到
     * 操作手柄、再落到框选。
     *
     * 绘制模式下无双击手势，单击立即派发（不再延迟 [DOUBLE_TAP_TIME_MS]）。
     *
     * @return 恒为 true，保证手势被本视图消费、不会传给 OSM 底图
     */
    private fun handleDrawingTouch(event: MotionEvent): Boolean {
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                // 命中测试在 onInterceptTouchEvent 里已经做过（要用它的结果决定拦不拦截），
                // 这里不能重复做：命中边中点会就地插入一个新顶点，做两次会多插一个点
                if (!drawingDownInitialized) initDrawingGesture(event)
            }
            MotionEvent.ACTION_POINTER_DOWN -> {
                // 多指落下即放弃顶点拖动与矩形框选，避免用第一根手指的坐标误移动/误框选
                multiTouch = true
                draggingVertexIndex = -1
                draggingVertexMoved = false
                draggingHandle = -1
                draggingHandleMoved = false
                if (rectActive) {
                    // 通知回调放弃本次框选（moved=false），让宿主回滚预览
                    rectActive = false
                    rectMoved = false
                    onRectDone?.invoke(rectAnchorX, rectAnchorY, rectAnchorX, rectAnchorY, false)
                }
                // 绘制/调整期间保留双指捏合缩放：第二根手指落下即进入捏合，
                // 后续 MOVE 只做缩放，不再派发顶点/手柄/矩形手势
                val st = twoFingerState(event)
                if (st != null) {
                    pinchActive = true
                    pinchStartZoom = osmMapView.zoomLevelDouble
                    pinchStartDist = st.third
                    onUserDrag?.invoke()
                }
            }
            MotionEvent.ACTION_MOVE -> {
                if (pinchActive) {
                    applyPinchZoom(event)
                    return true
                }
                val dx = event.x - touchDownX
                val dy = event.y - touchDownY
                if (draggingVertexIndex >= 0) {
                    if (!draggingVertexMoved && dx * dx + dy * dy > touchSlopSq) draggingVertexMoved = true
                    val w = glMapView.canvasToWorld(event.x, event.y)
                    if (w != null) onVertexMove?.invoke(draggingVertexIndex, w.first, w.second)
                } else if (draggingHandle >= 0) {
                    if (!draggingHandleMoved && dx * dx + dy * dy > touchSlopSq) draggingHandleMoved = true
                    glMapView.canvasToWorld(event.x, event.y)?.let { w ->
                        onHandleMove?.invoke(draggingHandle, w.first, w.second)
                    }
                } else if (rectActive) {
                    // 超过触摸阈值才开始回调，避免按下时的手抖生成退化矩形
                    if (!rectMoved && dx * dx + dy * dy > touchSlopSq) rectMoved = true
                    if (rectMoved) {
                        glMapView.canvasToWorld(event.x, event.y)?.let { w ->
                            onRectMove?.invoke(rectAnchorX, rectAnchorY, w.first, w.second)
                        }
                    }
                } else if (dx * dx + dy * dy > touchSlopSq) {
                    val ddx = event.x - panLastX
                    val ddy = event.y - panLastY
                    panLastX = event.x
                    panLastY = event.y
                    osmMapView.controller.scrollBy((-ddx).toInt(), (-ddy).toInt())
                    touchMoved = true
                }
            }
            MotionEvent.ACTION_POINTER_UP -> {
                // 捏合中抬起一根手指：结束缩放（剩余手指不再拖动顶点，避免误移动）
                endDrawingPinch()
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                endDrawingPinch()
                drawingDownInitialized = false
                if (draggingVertexIndex >= 0) {
                    val index = draggingVertexIndex
                    draggingVertexIndex = -1
                    var moved = draggingVertexMoved
                    draggingVertexMoved = false
                    // 部分设备/模拟器会把「按住 → 拖动 → 抬起」合并成极少的事件（甚至没有 MOVE），
                    // 此时按抬起点补一次移动，保证拖动仍然生效（有 MOVE 时此处为幂等的重复写入）
                    val upDx = event.x - touchDownX
                    val upDy = event.y - touchDownY
                    if (event.actionMasked == MotionEvent.ACTION_UP &&
                        upDx * upDx + upDy * upDy > touchSlopSq
                    ) {
                        glMapView.canvasToWorld(event.x, event.y)?.let { w ->
                            onVertexMove?.invoke(index, w.first, w.second)
                            moved = true
                        }
                    }
                    onVertexDrop?.invoke(index, moved)
                } else if (draggingHandle >= 0) {
                    val handle = draggingHandle
                    draggingHandle = -1
                    var moved = draggingHandleMoved
                    draggingHandleMoved = false
                    // 与顶点拖动一致：部分设备会把「按住→拖动→抬起」合并成极少事件，
                    // 抬起点再补一次变换，保证整段手势仍然生效（有 MOVE 时是幂等的重复应用）
                    val upDx = event.x - touchDownX
                    val upDy = event.y - touchDownY
                    if (event.actionMasked == MotionEvent.ACTION_UP &&
                        upDx * upDx + upDy * upDy > touchSlopSq
                    ) {
                        glMapView.canvasToWorld(event.x, event.y)?.let { w ->
                            onHandleMove?.invoke(handle, w.first, w.second)
                            moved = true
                        }
                    }
                    onHandleDrop?.invoke(handle, moved)
                } else if (rectActive) {
                    // 矩形框选消费整段手势：真正拖过则提交，否则（点击/取消）只复位不生成
                    rectActive = false
                    val moved = rectMoved && event.actionMasked == MotionEvent.ACTION_UP
                    rectMoved = false
                    val end = if (moved) glMapView.canvasToWorld(event.x, event.y) else null
                    if (end != null) {
                        onRectDone?.invoke(rectAnchorX, rectAnchorY, end.first, end.second, true)
                    } else {
                        onRectDone?.invoke(rectAnchorX, rectAnchorY, rectAnchorX, rectAnchorY, false)
                    }
                } else if (event.actionMasked == MotionEvent.ACTION_UP && !multiTouch && !touchMoved &&
                    System.currentTimeMillis() - touchDownTime < CLICK_TIME_MS
                ) {
                    performTapHit(event.x, event.y)
                }
            }
        }
        return true
    }

    /**
     * 双指捏合缩放（被 [onInterceptTouchEvent] 拦截后接管手势）。
     * 每次移动以双指中点为锚调整缩放级别，使手指之间的地理点保持在屏幕上不动。
     */
    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(event: MotionEvent): Boolean {
        // 区域绘制/调整模式：DOWN 已在 onInterceptTouchEvent 中被拦截，
        // 其后 MOVE/UP/CANCEL 不会再走 onInterceptTouchEvent，只会走到这里，
        // 因此必须在此继续处理手势（拖动顶点 / 单击派发），否则手势在按下之后就断了。
        if (areaDrawingMode) return handleDrawingTouch(event)
        // 兜底：若按下时没有任何子 View 消费手势（ViewGroup 的 mFirstTouchTarget 为空），
        // 后续事件不会经过 onInterceptTouchEvent，双指捏合也就无法在那里被接管。
        // 此时在这里直接进入捏合，保证任何情况下双指都能缩放。
        if (!pinchActive && event.pointerCount >= 2 &&
            (event.actionMasked == MotionEvent.ACTION_POINTER_DOWN ||
                event.actionMasked == MotionEvent.ACTION_MOVE)
        ) {
            val st = twoFingerState(event)
            if (st != null) {
                pinchActive = true
                pinchStartZoom = osmMapView.zoomLevelDouble
                pinchStartDist = st.third
                onUserDrag?.invoke()
            }
        }
        if (pinchActive) {
            when (event.actionMasked) {
                MotionEvent.ACTION_MOVE -> {
                    val st = twoFingerState(event)
                    if (st != null && pinchStartDist > 0f && st.third > 0f) {
                        val scale = st.third / pinchStartDist
                        val newZoom = (pinchStartZoom + ln(scale) / ln(2.0))
                            .coerceIn(osmMapView.minZoomLevel, osmMapView.maxZoomLevel)
                        zoomAroundScreenPoint(st.first, st.second, newZoom)
                    }
                    return true
                }
                MotionEvent.ACTION_POINTER_UP, MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                    pinchActive = false
                    return true
                }
            }
            return true
        }
        return super.onTouchEvent(event)
    }

    /** 双指状态：返回 (中点x, 中点y, 指间距)；少于两指时返回 null */
    private fun twoFingerState(e: MotionEvent): Triple<Float, Float, Float>? {
        if (e.pointerCount < 2) return null
        val i0 = e.findPointerIndex(e.getPointerId(0))
        val i1 = e.findPointerIndex(e.getPointerId(1))
        if (i0 < 0 || i1 < 0) return null
        val x0 = e.getX(i0); val y0 = e.getY(i0)
        val x1 = e.getX(i1); val y1 = e.getY(i1)
        val dx = x0 - x1
        val dy = y0 - y1
        return Triple((x0 + x1) / 2f, (y0 + y1) / 2f, sqrt(dx * dx + dy * dy))
    }

    /** 按双指间距变化缩放地图（围绕双指中点），供绘制模式复用 */
    private fun applyPinchZoom(event: MotionEvent) {
        val st = twoFingerState(event) ?: return
        if (pinchStartDist <= 0f || st.third <= 0f) return
        val scale = st.third / pinchStartDist
        val newZoom = (pinchStartZoom + ln(scale) / ln(2.0))
            .coerceIn(osmMapView.minZoomLevel, osmMapView.maxZoomLevel)
        zoomAroundScreenPoint(st.first, st.second, newZoom)
    }

    /** 结束绘制模式下的捏合：通知宿主重建临时标记（手柄间隙按屏幕 dp 换算，随缩放变化） */
    private fun endDrawingPinch() {
        if (!pinchActive) return
        pinchActive = false
        onDrawingZoomEnd?.invoke()
    }

    /**
     * 以屏幕点 (sx, sy) 为锚缩放到 [newZoom]：
     * 1. 先围绕当前视图中心缩放（osmdroid controller.setZoom 的行为）
     * 2. 计算缩放后锚点的屏幕位置，平移视图使锚点回到 (sx, sy)
     * 即保持锚点下的地理坐标在屏幕上不动——双指捏合的标准行为。
     *
     * 注意：双指捏合期间每个 ACTION_MOVE 都会调用本方法。
     * 必须使用无动画 API：[osmMapView.controller.setZoom] 与
     * [osmMapView.setExpectedCenter]，而非 [osmMapView.controller.zoomTo] /
     * [osmMapView.controller.animateTo]（后两者启动 ValueAnimator /
     * ScaleAnimation，动画过程中 GL 同步拿到中间值，双层叠加表现为
     * 「不松手一直在闪」）。
     *
     * 说明：osmdroid 6.1.18 中 [osmMapView.zoomLevelDouble] 在 Kotlin 里是
     * 只读 val（仅有 getZoomLevelDouble()，没有 setZoomLevelDouble()）；
     * 而 MapView 自带的 setZoomLevel(double) 是 package-private，Kotlin 不可访问。
     * [osmMapView.controller.setZoom] 是其 public 包装，内部直接调用 setZoomLevel，
     * 同样无动画。
     */
    private fun zoomAroundScreenPoint(sx: Float, sy: Float, newZoom: Double) {
        val proj = osmMapView.projection
        val anchor = proj.fromPixels(sx.toInt(), sy.toInt(), null) ?: return
        // ⚠️ 无动画：controller.setZoom 内部直接调 MapView.setZoomLevel（package-private），
        //    不启动任何 ValueAnimator / ScaleAnimation
        osmMapView.controller.setZoom(newZoom)
        val proj2 = osmMapView.projection
        val p2 = proj2.toPixels(anchor, null) ?: return
        val dx = sx - p2.x
        val dy = sy - p2.y
        val w = osmMapView.width
        val h = osmMapView.height
        val newCenter = proj2.fromPixels(w / 2 + dx.toInt(), h / 2 + dy.toInt(), null) ?: return
        // ⚠️ 无动画：setExpectedCenter 直接设置中心，不启动动画
        osmMapView.setExpectedCenter(newCenter)
    }

    /** 单击命中检测：标记（屏幕距离）→ 区域（点在多边形）→ 地图空白 */
    private fun performTapHit(x: Float, y: Float) {
        pendingTapRunnable = null

        // 0. 区域绘制模式：跳过标记/区域命中，点击位置即新顶点
        if (areaDrawingMode) {
            glMapView.canvasToWorld(x, y)?.let { w -> onMapClicked?.invoke(w.first, w.second) }
            return
        }

        // 1. 命中标记（屏幕距离判定，取最近者）
        var best: SbMapMarker? = null
        var bestD2 = Float.MAX_VALUE
        for (m in glMapView.markers) {
            val s = glMapView.worldToScreen(m.x.toFloat(), m.y.toFloat()) ?: continue
            val d2 = (s.first - x) * (s.first - x) + (s.second - y) * (s.second - y)
            if (d2 < bestD2) {
                bestD2 = d2
                best = m
            }
        }
        val hitRadiusPx = dp(markerHitRadiusDp)
        if (best != null && bestD2 <= hitRadiusPx * hitRadiusPx) {
            onMarkerClicked?.invoke(best)
            return
        }

        // 2. 命中区域（世界坐标点在多边形内）
        //    仅当外部注册了区域点击回调时才消费该次点击；否则放行到地图空白分支，
        //    保证宿主仍能收到 onMapClicked（如区域管理页「点选已有区域」）
        val world = glMapView.canvasToWorld(x, y)
        val areaClick = onAreaClicked
        if (world != null && areaClick != null) {
            for (area in glMapView.areas) {
                if (MapAreaUtils.pointInPolygon(world.first.toDouble(), world.second.toDouble(), area.points)) {
                    areaClick.invoke(area.name)
                    return
                }
            }
        }

        // 3. 地图空白
        if (world != null) onMapClicked?.invoke(world.first, world.second)
    }

    // ═══════════════════════════════════════════
    // 天地图 key 有效性验证 + 自动回退
    // ═══════════════════════════════════════════

    /**
     * 异步验证天地图 key 有效性，失败时回退到 ArcGIS 卫星底图。
     *
     * 天地图 key 无效时服务器返回 HTTP 403 或空图片，osmdroid 不会自动切换图源，
     * 导致地图全灰。此方法请求一个已知瓦片（zoom=5, x=16, y=8）验证响应码，
     * 非 200 则切换到 ArcGIS 卫星底图（WGS-84，无需 key，国内可访问）。
     *
     * **进程级单次**：结果写入 [tiandituKeyState] 供后续引擎实例直接复用（原先该状态是
     * 实例字段，切换 Tab 重建引擎后会重跑一次请求 + 最长 10s 超时）；
     * 等待期间新建的实例登记在 [pendingFallbackViews]，失败时一并回退 ——
     * 发起校验的那个实例的 MapView 并不等于全部在用实例。
     */
    private fun verifyTiandituKey(tk: String) {
        // CAS 守卫：并发创建多个引擎时只有首个真正发请求，其余直接返回（结果由进程级状态共享）
        if (!tiandituVerifyStarted.compareAndSet(false, true)) return
        // 天地图旧 DataServer 接口已停用（任何 key 都返回 403），必须用新版 WMTS 接口验证
        val testUrl = "https://t0.tianditu.gov.cn/vec_w/wmts?SERVICE=WMTS&REQUEST=GetTile&VERSION=1.0.0" +
                "&LAYER=vec&STYLE=default&TILEMATRIXSET=w&FORMAT=tiles&TILEMATRIX=5&TILEROW=8&TILECOL=16&tk=$tk"
        Thread {
            var ok = false
            try {
                val url = java.net.URL(testUrl)
                val conn = url.openConnection() as java.net.HttpURLConnection
                conn.connectTimeout = 5000
                conn.readTimeout = 5000
                conn.setRequestProperty("User-Agent", HTTP_USER_AGENT)
                conn.requestMethod = "GET"
                val code = conn.responseCode
                val contentLen = conn.contentLength
                conn.disconnect()
                Log.d("SbMapOsm", "天地图 key 验证: HTTP $code, contentLength=$contentLen")
                // 仅以响应码判断：Content-Length 在 chunked 传输下为 -1，
                // 若同时要求 contentLen>0 会把有效 key 误判为无效并回退 ArcGIS
                ok = code == 200
            } catch (e: Exception) {
                Log.w("SbMapOsm", "天地图 key 验证异常: ${e.message}")
            }
            if (ok) {
                tiandituKeyState = TIANDITU_VALID
                Log.d("SbMapOsm", "天地图 key 验证通过")
                pendingFallbackViews.clear()
            } else {
                // 先置状态再回主线程：此后新建的实例会直接选用 ArcGIS，不再登记等待
                tiandituKeyState = TIANDITU_INVALID
                Log.w("SbMapOsm", "天地图 key 无效或服务不可用，回退到 ArcGIS 卫星底图")
                val fallback = TianDiTuTileSource.createArcGisSatellite()
                mainHandler.post {
                    for (ref in pendingFallbackViews) {
                        ref.get()?.apply {
                            setTileSource(fallback)
                            invalidate()
                        }
                    }
                    pendingFallbackViews.clear()
                }
            }
        }.apply {
            name = "SbMapOsmTiandituVerify"
            isDaemon = true
        }.start()
    }

    // ═══════════════════════════════════════════
    // 生命周期
    // ═══════════════════════════════════════════

    /** 恢复（Activity/Fragment onResume 中调用） */
    fun onResume() {
        Log.d("SbMapOsm", "onResume called, osmMapView visibility=${osmMapView.visibility}, " +
                "isShown=${osmMapView.isShown}, width=${osmMapView.width}, height=${osmMapView.height}")
        paused = false
        osmMapView.onResume()
        glMapView.onResume()
        // WHEN_DIRTY 渲染模式下 GL surface 销毁/重建后不会自动重绘：
        // 若不主动请求一帧，surface 保持黑色（未执行 glClear）并遮挡下方 OSM 底图。
        glMapView.requestMapRender()
        kickViewSync(VIEW_SYNC_ANIM_HOLD_MS)
    }

    /** 暂停（Activity/Fragment onPause 中调用） */
    fun onPause() {
        paused = true
        stopViewSyncFrame()
        osmMapView.onPause()
        glMapView.onPause()
    }

    /** 销毁（Activity/Fragment onDestroy 中调用） */
    fun onDestroy() {
        stopViewSyncFrame()
        glMapView.release()
        // onDetach 仅调用一次
        if (!_detached) {
            _detached = true
            try {
                osmMapView.onDetach()
            } catch (_: Exception) { }
        }
    }

    private var _detached = false

    override fun onDetachedFromWindow() {
        super.onDetachedFromWindow()
        // 视图脱离窗口时停止同步轮询，避免 Runnable 持续空转
        stopViewSyncFrame()
        if (!_detached) {
            _detached = true
            try {
                osmMapView.onDetach()
            } catch (_: Exception) { }
        }
    }
}
