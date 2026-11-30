package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.util.AttributeSet
import android.view.LayoutInflater
import android.view.View
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.ProgressBar
import android.widget.TextView
import androidx.annotation.DrawableRes
import androidx.core.view.isVisible
import com.google.android.material.button.MaterialButton
import com.subei.ros2grindmaster.R

/**
 * 空 / 加载 / 错误 状态组件
 *
 * 统一全 app 列表页的"无数据""加载中""出错了"三种态。
 * - LOADING: 加载环 + 可选标题
 * - EMPTY:   图标 + 标题 + 副标题 + 可选操作
 * - ERROR:   错误图标 + 标题 + 副标题 + 可选"重试"操作
 *
 * 用法:
 * ```
 * val v: SbEmptyStateView = findViewById(R.id.empty)
 * v.setState(SbEmptyStateView.State.LOADING)
 * v.setState(SbEmptyStateView.State.EMPTY, "暂无地图", "下拉刷新试试")
 * v.setState(SbEmptyStateView.State.ERROR, "加载失败", "网络异常", "重试") {
 *     reload()
 * }
 * ```
 *
 * 状态切换自带 180ms 淡入过渡，避免突兀。
 */
class SbEmptyStateView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : LinearLayout(context, attrs, defStyleAttr) {

    enum class State { LOADING, EMPTY, ERROR, HIDDEN }

    private val iconContainer: View
    private val icon: ImageView
    private val progress: ProgressBar
    private val titleView: TextView
    private val subtitleView: TextView
    private val actionBtn: MaterialButton

    private var currentState: State = State.HIDDEN

    init {
        orientation = VERTICAL
        gravity = android.view.Gravity.CENTER
        LayoutInflater.from(context).inflate(R.layout.view_empty_state, this, true)

        iconContainer = findViewById(R.id.esIconContainer)
        icon = findViewById(R.id.esIcon)
        progress = findViewById(R.id.esProgress)
        titleView = findViewById(R.id.esTitle)
        subtitleView = findViewById(R.id.esSubtitle)
        actionBtn = findViewById(R.id.esAction)

        // 默认 padding
        val pad = (24 * resources.displayMetrics.density).toInt()
        setPadding(pad, pad, pad, pad)
    }

    /**
     * 切换状态
     * @param state LOADING / EMPTY / ERROR / HIDDEN
     * @param title 主标题（LOADING 可选；EMPTY/ERROR 必填）
     * @param subtitle 副标题（可选）
     * @param actionText 操作按钮文本（可选，显示按钮）
     * @param iconRes 图标资源（EMPTY/ERROR 用，默认空/错误图标）
     * @param onAction 操作按钮点击回调
     */
    @JvmOverloads
    fun setState(
        state: State,
        title: CharSequence? = null,
        subtitle: CharSequence? = null,
        actionText: CharSequence? = null,
        @DrawableRes iconRes: Int = when (state) {
            State.ERROR -> R.drawable.ic_error
            else -> R.drawable.ic_empty_task
        },
        onAction: (() -> Unit)? = null
    ) {
        if (state == currentState && title == titleView.text) return
        currentState = state

        // 显隐 + 内容
        when (state) {
            State.LOADING -> {
                iconContainer.isVisible = false
                progress.isVisible = true
                titleView.isVisible = !title.isNullOrEmpty()
                subtitleView.isVisible = !subtitle.isNullOrEmpty()
                actionBtn.isVisible = false
            }
            State.EMPTY, State.ERROR -> {
                progress.isVisible = false
                iconContainer.isVisible = true
                icon.setImageResource(iconRes)
                titleView.isVisible = !title.isNullOrEmpty()
                subtitleView.isVisible = !subtitle.isNullOrEmpty()
                if (!actionText.isNullOrEmpty()) {
                    actionBtn.isVisible = true
                    actionBtn.text = actionText
                    actionBtn.setOnClickListener { onAction?.invoke() }
                } else {
                    actionBtn.isVisible = false
                }
            }
            State.HIDDEN -> {
                iconContainer.isVisible = false
                progress.isVisible = false
                titleView.isVisible = false
                subtitleView.isVisible = false
                actionBtn.isVisible = false
            }
        }

        titleView.text = title ?: ""
        subtitleView.text = subtitle ?: ""

        // 淡入过渡
        if (state != State.HIDDEN) {
            alpha = 0f
            animate().cancel()
            animate().alpha(1f).setDuration(180).start()
        }
    }
}
