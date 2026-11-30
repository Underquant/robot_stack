package com.subei.ros2grindmaster.widget.util

import android.animation.ValueAnimator
import android.view.View
import android.view.animation.AnimationUtils
import android.view.animation.DecelerateInterpolator
import android.widget.TextView
import androidx.recyclerview.widget.RecyclerView
import com.subei.ros2grindmaster.R
import java.util.WeakHashMap
import kotlin.math.roundToInt

/**
 * 列表入场动画：调用后 RecyclerView 第一次布局时按 5%/项 错位淡入+上移。
 *
 * 设计要点：
 * - **只在第一次布局时触发**（layoutAnimation 语义）。后续 notifyXxx 不再播，
 *   避免用户主动刷新时画面"乱蹦"，符合工业控制台"稳定优先"。
 * - **不增加 ItemAnimator**，与 RecyclerView 默认行为兼容，无闪烁/无错位。
 * - **可重复调用**：第二次调用 scheduleLayoutAnimation() 会重置，便于在数据
 *   真正变化时（如首次拉取完成）再次触发。
 *
 * 用法：
 * ```
 * recyclerView.applyListEntrance()
 * ```
 */
fun RecyclerView.applyListEntrance() {
    layoutAnimation = AnimationUtils.loadLayoutAnimation(context, R.anim.layout_list_entrance)
    scheduleLayoutAnimation()
}

/**
 * 全局横幅下滑入场：从顶部 -100% 处滑入 + 淡入（220ms 缓出）。
 *
 * - **进入时使用**：先 setVisibility(VISIBLE)，再播放下滑动画
 * - **重复调用是安全的**：已可见的 banner 不会重复播放（避免抖动）
 *
 * 用法：
 * ```
 * banner.slideDown()
 * ```
 */
fun View.slideDown() {
    if (visibility != View.VISIBLE) {
        visibility = View.VISIBLE
        startAnimation(AnimationUtils.loadAnimation(context, R.anim.banner_slide_down))
    }
}

/**
 * 全局横幅上滑离场：从当前位置滑出 -100% + 淡出（180ms 缓入）。
 *
 * - **离场后自动 GONE**：动画结束时设置 visibility = GONE，释放布局空间
 * - **已 GONE 的 view 跳过**：避免无意义动画
 *
 * 用法：
 * ```
 * banner.slideUp()
 * ```
 */
fun View.slideUp() {
    if (visibility == View.VISIBLE) {
        val anim = AnimationUtils.loadAnimation(context, R.anim.banner_slide_up)
        anim.setAnimationListener(object : android.view.animation.Animation.AnimationListener {
            override fun onAnimationStart(animation: android.view.animation.Animation?) {}
            override fun onAnimationRepeat(animation: android.view.animation.Animation?) {}
            override fun onAnimationEnd(animation: android.view.animation.Animation?) {
                visibility = View.GONE
            }
        })
        startAnimation(anim)
    }
}

// ───────────────────────────────────────────────
// 数字滚动（odometer）
// ───────────────────────────────────────────────

/** 每个 TextView 持有的滚动动画（弱引用，防泄漏） */
private val rollAnimators = WeakHashMap<TextView, ValueAnimator>()

/** 匹配"前缀 + 数字(可含小数点/千分位) + 后缀"结构，如 "1303.8 m²"、"75%"、"156" */
private val numberTextRegex = Regex("^(.*?)([\\d]+(?:\\.\\d+)?)(.*)$", RegexOption.DOT_MATCHES_ALL)

/**
 * 数字滚动动画：旧值 → 新值 400ms 滚动（缓出），保留前后缀与小数位数。
 *
 * - 旧/新文本只要有一方不含数字结构 → 直接 setText（时间 "12:52:39"、时长 "8h 21min" 等）
 * - 数字相同（仅主题刷新重复调用）→ 跳过，不重播
 *
 * 用法：
 * ```
 * tvNetEff.rollTo("156")
 * tvArea.rollTo("1303.8 m²")
 * ```
 */
fun TextView.rollTo(newText: String) {
    val oldMatch = numberTextRegex.find(text?.toString() ?: "")
    val newMatch = numberTextRegex.find(newText)
    if (oldMatch == null || newMatch == null) {
        text = newText
        return
    }
    val (oldPrefix, oldNumStr, oldSuffix) = oldMatch.destructured
    val (newPrefix, newNumStr, newSuffix) = newMatch.destructured
    // 前后缀不一致说明不是同类数据（或无旧值可比），直接设置
    if (oldPrefix != newPrefix || oldSuffix != newSuffix) {
        text = newText
        return
    }
    val oldVal = oldNumStr.replace(",", "").toDoubleOrNull()
    val newVal = newNumStr.replace(",", "").toDoubleOrNull()
    if (oldVal == null || newVal == null || oldVal == newVal) {
        text = newText
        return
    }
    rollAnimators.remove(this)?.cancel()
    val decimals = if ('.' in newNumStr) newNumStr.substringAfter('.').length else 0
    val start = oldVal
    ValueAnimator.ofFloat(0f, 1f).apply {
        duration = 260
        interpolator = DecelerateInterpolator()
        addUpdateListener {
            val t = it.animatedValue as Float
            val v = start + (newVal - start) * t
            text = newPrefix + formatNumber(v, decimals) + newSuffix
        }
        rollAnimators[this@rollTo] = this
        start()
    }
}

/** 按小数位格式化；千分位仅当原文本含逗号时保留 */
private fun formatNumber(v: Double, decimals: Int): String = when {
    decimals == 0 -> v.roundToInt().toString()
    else -> String.format("%.${decimals}f", v)
}
