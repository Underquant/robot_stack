package com.subei.ros2grindmaster.widget.util

import android.app.Activity
import android.view.View
import android.view.ViewGroup
import android.view.animation.Animation
import android.view.animation.DecelerateInterpolator
import android.view.animation.TranslateAnimation
import com.subei.ros2grindmaster.R

/**
 * View 动画扩展
 */

/** 左右抖动轨迹（px） */
private val SHAKE_PATTERN = intArrayOf(0, -14, 14, -10, 10, -6, 6, -2, 2, 0)

/** 每段动画时长（ms） */
private val SHAKE_DURATIONS = intArrayOf(0, 40, 40, 35, 35, 30, 30, 25, 25, 25)

/**
 * 横向左右抖动（Sequence 拼接）
 * - 取消之前未完成的抖动，避免叠加
 * - 链式 TranslateAnimation 兼容低版本
 */
fun View.shake() {
    // 取消前一个，避免重复触发叠加
    (getTag(R.id.tag_anim_shake) as? Animation)?.cancel()
    animateShakeSequence(this, 0)
}

private fun animateShakeSequence(view: View, index: Int) {
    if (index >= SHAKE_PATTERN.size) {
        view.setTag(R.id.tag_anim_shake, null)
        return
    }
    val fromX = SHAKE_PATTERN[index].toFloat()
    val toX = if (index + 1 < SHAKE_PATTERN.size) SHAKE_PATTERN[index + 1].toFloat() else 0f
    val anim = TranslateAnimation(
        Animation.ABSOLUTE, fromX,
        Animation.ABSOLUTE, toX,
        Animation.RELATIVE_TO_SELF, 0f,
        Animation.RELATIVE_TO_SELF, 0f
    ).apply {
        duration = SHAKE_DURATIONS[index].toLong()
        interpolator = DecelerateInterpolator()
        setAnimationListener(object : Animation.AnimationListener {
            override fun onAnimationStart(a: Animation?) {
                view.setTag(R.id.tag_anim_shake, a)
            }
            override fun onAnimationEnd(a: Animation?) {
                animateShakeSequence(view, index + 1)
            }
            override fun onAnimationRepeat(a: Animation?) {}
        })
    }
    view.startAnimation(anim)
}

/**
 * 列表式交错淡入（自下而上）
 * @param intervalMs 每个 view 之间的间隔
 * @param startDelayMs 整体延迟
 * @param durationMs 单个 view 动画时长
 * @param translateY 起始 Y 偏移（px）
 */
fun List<View>.staggerFadeIn(
    intervalMs: Long = 80L,
    startDelayMs: Long = 60L,
    durationMs: Long = 380L,
    translateY: Float = 28f
) {
    forEachIndexed { i, v ->
        v.alpha = 0f
        v.translationY = translateY
        v.postDelayed({
            v.animate()
                .alpha(1f)
                .translationY(0f)
                .setDuration(durationMs)
                .setInterpolator(DecelerateInterpolator())
                .start()
        }, startDelayMs + i * intervalMs)
    }
}

/** 入场位移动画起始 Y 偏移（px） */
private const val ENTRY_TRANSLATE_Y = 30f

/** 入场动画时长（ms） */
private const val ENTRY_DURATION_MS = 400L

/**
 * Activity 入场动画：根视图淡入 + 自下而上位移
 * 根视图尚无子 View 时跳过（布局未就绪的空界面不做动画）
 */
fun Activity.playEntryAnimation() {
    val rootView = findViewById<ViewGroup>(android.R.id.content)
    if (rootView.childCount == 0) return
    val child = rootView.getChildAt(0)
    child.alpha = 0f
    child.translationY = ENTRY_TRANSLATE_Y
    child.post {
        child.animate()
            .alpha(1f)
            .translationY(0f)
            .setDuration(ENTRY_DURATION_MS)
            .setInterpolator(DecelerateInterpolator())
            .start()
    }
}
