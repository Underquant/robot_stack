package com.subei.ros2grindmaster.widget.sbMapCommon.model

import android.content.Context
import com.subei.ros2grindmaster.config.Config
import kotlin.math.PI
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * 地图站点标点（路径点/操作点/充电桩等 marker）图标样式
 *
 * 在“通用设置 → 站点标点样式”中切换，全部地图界面统一生效。
 * 只影响标点的几何外观，颜色仍由标点类型决定。
 * 渲染器每帧读取 [MarkerIconStylePref.current] 内存值，切换即时生效。
 */
enum class SbMarkerIconStyle(val label: String, val attrIndex: Int) {
    /** 经典大头钉：实心水滴轮廓（尖尾指向标点坐标）+ 白描边（默认） */
    PIN_SOLID("经典大头钉", 0),
    /** 空心图钉：镂空轮廓图钉，中心留白点，可透出地图 */
    PIN_RING("空心图钉", 1),
    /** 白心定位钉：实心大头钉 + 头部白色圆芯（编号/名称写在白芯上） */
    PIN_DOT("白心定位钉", 2),
    /** 方牌挂牌钉：方形挂牌头部 + 尖尾，挂牌风格 */
    PIN_BADGE("方牌挂牌钉", 3);

    companion object {
        fun fromAttr(v: Int): SbMarkerIconStyle =
            entries.firstOrNull { it.attrIndex == v } ?: PIN_SOLID
    }
}

/** 当前生效的站点标点样式（内存缓存，避免渲染线程每帧读库） */
object MarkerIconStylePref {
    @Volatile
    var current: SbMarkerIconStyle = SbMarkerIconStyle.PIN_SOLID
        private set

    private var appContext: Context? = null

    /** 应用启动时从本地配置恢复一次（由 App.onCreate 调用） */
    fun initFromStore(context: Context) {
        appContext = context.applicationContext
        val raw = context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            .getInt(Config.KEY_MARKER_ICON_STYLE, SbMarkerIconStyle.PIN_SOLID.attrIndex)
        current = SbMarkerIconStyle.fromAttr(raw)
    }

    /** 切换样式并持久化（设置页调用） */
    fun set(style: SbMarkerIconStyle) {
        current = style
        appContext?.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            ?.edit()?.putInt(Config.KEY_MARKER_ICON_STYLE, style.attrIndex)?.apply()
    }
}

/**
 * 大头钉标点几何（纯计算，三处渲染共用：GL / legacy Canvas / 设置页预览）。
 *
 * 坐标系约定（避免各引擎各自推导导致错位）：
 * - 锚点 = 标点真实坐标 (0,0)，图钉尖尾落于锚点；
 * - x 向右、up 轴向为正 y（图钉头部朝上）；
 * - 返回坐标均已按头部半径 r 等比缩放。
 *
 * GL 引擎再按相机偏航把 up 旋转到屏幕正上方；Canvas/预览在投影后直接换算屏幕像素。
 */
object MarkerPinGeometry {

    /** 水滴头中心到锚点的 up 偏移系数（×r） */
    private const val YC = 1.35f
    /** 水滴轮廓顶部弧线采样点数 */
    private const val ARC = 12
    /** 方牌头中心到锚点的 up 偏移系数（×r） */
    private const val BADGE_YC = 1.65f
    /** 方牌半边尺寸系数（×r） */
    private const val BADGE_HALF = 0.95f

    /**
     * 轮廓边界点（顺时针，首个点为尖尾锚点 (0,0)，随后沿轮廓一周）。
     * 凸轮廓，可直接用三角扇填充；逐段连线即轮廓描边。
     */
    fun silhouettePoints(style: SbMarkerIconStyle, r: Float): List<Pair<Float, Float>> = when (style) {
        SbMarkerIconStyle.PIN_SOLID,
        SbMarkerIconStyle.PIN_RING,
        SbMarkerIconStyle.PIN_DOT -> teardropPoints(r)
        SbMarkerIconStyle.PIN_BADGE -> badgePoints(r)
    }

    /** 头部中心（文字/中心圆芯锚点），(右偏移, up 偏移) */
    fun headCenter(style: SbMarkerIconStyle, r: Float): Pair<Float, Float> = when (style) {
        SbMarkerIconStyle.PIN_BADGE -> Pair(0f, BADGE_YC * r)
        else -> Pair(0f, YC * r)
    }

    /** 轮廓最高的 up 值（用于预览/图标整体居中） */
    fun maxUp(style: SbMarkerIconStyle, r: Float): Float {
        var max = 0f
        for ((_, y) in silhouettePoints(style, r)) if (y > max) max = y
        return max
    }

    // ── 水滴（泪滴）大头钉 ──
    private fun teardropPoints(r: Float): List<Pair<Float, Float>> {
        val yc = YC * r
        // 尖尾到圆心的距离 yc≥r：从锚点引切线到圆，接触点即轮廓与直线的分界
        val sinT = sqrt(1f - (r * r) / (yc * yc))
        val halfX = r * sinT
        // 接触点相对锚点的高度：切线方向与圆相切，接触点 y = yc - r*cos(asin(r/yc))
        val cy = yc - (r * r) / yc
        val phiL = atan2(cy - yc, -halfX)
        val phiR = atan2(cy - yc, halfX)
        val points = ArrayList<Pair<Float, Float>>(ARC + 2)
        points.add(Pair(0f, 0f)) // 尖尾锚点
        // 从左侧接触点绕顶部弧线走到右侧接触点（2π-2θ 的长弧）
        val span = phiL - phiR + 2f * PI.toFloat()
        for (k in 0..ARC) {
            val phi = phiL - span * k / ARC
            points.add(Pair(r * cos(phi), yc + r * sin(phi)))
        }
        return points
    }

    // ── 方形挂牌钉 ──
    private fun badgePoints(r: Float): List<Pair<Float, Float>> {
        val yc = BADGE_YC * r
        val h = BADGE_HALF * r
        return listOf(
            Pair(0f, 0f),          // 尖尾锚点
            Pair(-h, yc - h),      // 挂牌左下
            Pair(-h, yc + h),      // 挂牌左上
            Pair(h, yc + h),       // 挂牌右上
            Pair(h, yc - h),       // 挂牌右下
        )
    }
}
