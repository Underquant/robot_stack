package com.subei.ros2grindmaster.ui

import android.animation.Animator
import android.animation.AnimatorListenerAdapter
import android.animation.AnimatorSet
import android.animation.ObjectAnimator
import android.content.Intent
import android.os.Bundle
import android.view.View
import android.view.ViewPropertyAnimator
import android.view.animation.AccelerateDecelerateInterpolator
import android.view.animation.DecelerateInterpolator
import android.view.animation.LinearInterpolator
import android.view.animation.OvershootInterpolator
import android.widget.ImageView
import android.widget.ProgressBar
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.ui.activity.MyLoginActivity
import com.subei.ros2grindmaster.widget.manager.TokenManager
import kotlinx.coroutines.launch
import kotlinx.coroutines.suspendCancellableCoroutine
import kotlinx.coroutines.withTimeoutOrNull
import kotlin.coroutines.resume

class MySplashActivity : BaseActivity() {

    /** 底部加载环的无限旋转动画，页面销毁时必须在 onDestroy 里 cancel，否则会一直空转 */
    private var loadingAnimator: ObjectAnimator? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_splash)

        // Init in parallel with animation
        TokenManager.init(this)

        val logoImage = findViewById<ImageView>(R.id.logoImage)
        val titleText = findViewById<TextView>(R.id.titleText)
        val subtitleText = findViewById<TextView>(R.id.subtitleText)
        val bottomContainer = findViewById<View>(R.id.bottomContainer)
        val statusText = findViewById<TextView>(R.id.splashStatusText)
        val loadingIndicator = findViewById<ProgressBar>(R.id.loadingIndicator)

        // ── Initial state: all hidden ──
        logoImage.scaleX = 0.3f
        logoImage.scaleY = 0.3f
        logoImage.alpha = 0f


        bottomContainer.scaleX = 0.8f
        bottomContainer.scaleY = 0.8f
        bottomContainer.alpha = 0f

        lifecycleScope.launch {
            // 各阶段改为由「上一段动画结束」驱动，不再用固定 delay 空等（原 400/400/350/450 共 ~1.6s）。
            // 动画时长整体压缩到 ~470ms；withTimeoutOrNull 兜底，任何一段动画异常都不会拖住启动。
            withTimeoutOrNull(ANIM_BUDGET_MS) {
                // ══ Phase 1 — Logo bounce in ══
                logoImage.animate()
                    .alpha(1f)
                    .scaleX(1f)
                    .scaleY(1f)
                    .setDuration(PHASE1_MS)
                    .setInterpolator(OvershootInterpolator(1.8f))
                    .awaitEnd()

                // ══ Phase 2 — Title + Subtitle slide-up ══
                titleText.translationY = 28f
                subtitleText.translationY = 18f
                statusText.text = "加载配置中..."
                // 副标题稍晚于标题入场，两者并行；只等标题，副标题在下一阶段内自然播完
                subtitleText.animate()
                    .alpha(1f)
                    .translationY(0f)
                    .setDuration(PHASE2_MS)
                    .setInterpolator(DecelerateInterpolator())
                    .setStartDelay(50)
                    .start()
                titleText.animate()
                    .alpha(1f)
                    .translationY(0f)
                    .setDuration(PHASE2_MS)
                    .setInterpolator(DecelerateInterpolator())
                    .awaitEnd()

                // ══ Phase 3 — Bottom loading ══
                bottomContainer.animate()
                    .alpha(1f)
                    .scaleX(1f)
                    .scaleY(1f)
                    .setDuration(PHASE3_MS)
                    .setInterpolator(DecelerateInterpolator())
                    .awaitEnd()

                // Continuous smooth rotation for loading ring
                loadingAnimator = ObjectAnimator.ofFloat(loadingIndicator, "rotation", 0f, 360f).apply {
                    duration = 1000
                    repeatCount = ObjectAnimator.INFINITE
                    interpolator = LinearInterpolator()
                    start()
                }

                statusText.text = "准备就绪"

                // ══ Phase 4 — Logo gentle pulse ══
                AnimatorSet().apply {
                    playSequentially(
                        AnimatorSet().apply {
                            playTogether(
                                ObjectAnimator.ofFloat(logoImage, "scaleX", 1f, 1.06f).apply {
                                    duration = PULSE_MS; interpolator = AccelerateDecelerateInterpolator()
                                },
                                ObjectAnimator.ofFloat(logoImage, "scaleY", 1f, 1.06f).apply {
                                    duration = PULSE_MS; interpolator = AccelerateDecelerateInterpolator()
                                }
                            )
                        },
                        AnimatorSet().apply {
                            playTogether(
                                ObjectAnimator.ofFloat(logoImage, "scaleX", 1.06f, 1f).apply {
                                    duration = PULSE_MS; interpolator = AccelerateDecelerateInterpolator()
                                },
                                ObjectAnimator.ofFloat(logoImage, "scaleY", 1.06f, 1f).apply {
                                    duration = PULSE_MS; interpolator = AccelerateDecelerateInterpolator()
                                }
                            )
                        }
                    )
                }.awaitEnd()
            }

            // Navigate to Login with cross-fade
            startActivity(Intent(this@MySplashActivity, MyLoginActivity::class.java))
            overridePendingTransition(android.R.anim.fade_in, android.R.anim.fade_out)
            finish()
        }
    }

    override fun onDestroy() {
        loadingAnimator?.cancel()
        loadingAnimator = null
        super.onDestroy()
    }

    /** 挂起等待一段 ViewPropertyAnimator 播完；协程被取消（含超时）时立即取消动画，不会悬挂 */
    private suspend fun ViewPropertyAnimator.awaitEnd() = suspendCancellableCoroutine<Unit> { cont ->
        withEndAction { if (cont.isActive) cont.resume(Unit) }
        start()
        cont.invokeOnCancellation { cancel() }
    }

    /** 挂起等待一个 Animator 播完（顺带负责 start）；协程被取消时立即取消动画 */
    private suspend fun Animator.awaitEnd() = suspendCancellableCoroutine<Unit> { cont ->
        addListener(object : AnimatorListenerAdapter() {
            override fun onAnimationEnd(animation: Animator) {
                if (cont.isActive) cont.resume(Unit)
            }
        })
        start()
        cont.invokeOnCancellation { cancel() }
    }

    private companion object {
        /** 启动动画总预算：超时后无论动画是否播完都直接进登录页，避免拖慢冷启动 */
        const val ANIM_BUDGET_MS = 500L
        const val PHASE1_MS = 140L
        const val PHASE2_MS = 140L
        const val PHASE3_MS = 90L
        const val PULSE_MS = 50L
    }
}
