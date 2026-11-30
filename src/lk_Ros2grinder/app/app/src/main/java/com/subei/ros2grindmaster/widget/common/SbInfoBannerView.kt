package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.content.res.ColorStateList
import android.util.AttributeSet
import android.util.TypedValue
import android.view.LayoutInflater
import android.view.View
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView
import androidx.annotation.AttrRes
import androidx.annotation.DrawableRes
import androidx.core.view.isVisible
import com.google.android.material.button.MaterialButton
import com.subei.ros2grindmaster.R

/**
 * 信息横幅（顶部通知条）
 *
 * 4 种类型：INFO / SUCCESS / WARNING / ERROR
 * 自动切换：背景 + 图标底色 + 图标 + 图标 tint
 *
 * 用法:
 * ```
 * val banner: SbInfoBannerView = findViewById(R.id.banner)
 * banner.setType(SbInfoBannerView.Type.WARNING)
 * banner.setTitle("WiFi 已断开")
 * banner.setSubtitle("部分功能不可用")
 * banner.setAction("设置") { startActivity(...) }
 * banner.showDismissButton(true) { banner.visibility = GONE }
 * ```
 */
class SbInfoBannerView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : LinearLayout(context, attrs, defStyleAttr) {

    enum class Type(
        @DrawableRes val bgRes: Int,
        @DrawableRes val iconRes: Int,
        @AttrRes val iconBgAttr: Int,
        @AttrRes val iconTintAttr: Int
    ) {
        INFO(R.drawable.bg_banner_info, R.drawable.ic_info, R.attr.sb_info, R.attr.sb_info_on_container),
        SUCCESS(R.drawable.bg_banner_success, R.drawable.ic_check, R.attr.sb_success, R.attr.sb_success_on_container),
        WARNING(R.drawable.bg_banner_warning, R.drawable.ic_info, R.attr.sb_warning, R.attr.sb_warning_on_container),
        ERROR(R.drawable.bg_banner_error, R.drawable.ic_error, R.attr.sb_error, R.attr.sb_error_on_container)
    }

    private val iconBg: View
    private val icon: ImageView
    private val titleView: TextView
    private val subtitleView: TextView
    private val actionBtn: MaterialButton
    private val dismissBtn: ImageView

    private var onAction: (() -> Unit)? = null
    private var onDismiss: (() -> Unit)? = null

    init {
        orientation = HORIZONTAL
        gravity = android.view.Gravity.CENTER_VERTICAL
        LayoutInflater.from(context).inflate(R.layout.view_info_banner, this, true)

        iconBg = findViewById(R.id.ibIconBg)
        icon = findViewById(R.id.ibIcon)
        titleView = findViewById(R.id.ibTitle)
        subtitleView = findViewById(R.id.ibSubtitle)
        actionBtn = findViewById(R.id.ibAction)
        dismissBtn = findViewById(R.id.ibDismiss)

        actionBtn.setOnClickListener { onAction?.invoke() }
        dismissBtn.setOnClickListener { onDismiss?.invoke() }

        // 默认 INFO 样式
        setType(Type.INFO)
    }

    fun setType(type: Type) {
        setBackgroundResource(type.bgRes)
        icon.setImageResource(type.iconRes)
        iconBg.backgroundTintList = ColorStateList.valueOf(resolveAttr(type.iconBgAttr))
        icon.imageTintList = ColorStateList.valueOf(resolveAttr(type.iconTintAttr))
    }

    fun setTitle(text: CharSequence?) {
        titleView.text = text ?: ""
        titleView.isVisible = !text.isNullOrEmpty()
    }

    fun setSubtitle(text: CharSequence?) {
        subtitleView.text = text ?: ""
        subtitleView.isVisible = !text.isNullOrEmpty()
    }

    fun setAction(text: CharSequence?, onClick: (() -> Unit)? = null) {
        onAction = onClick
        actionBtn.text = text ?: ""
        actionBtn.isVisible = !text.isNullOrEmpty()
    }

    fun setOnDismissClick(onClick: () -> Unit) {
        onDismiss = onClick
        dismissBtn.isVisible = true
    }

    fun showDismissButton(show: Boolean) {
        dismissBtn.isVisible = show
    }

    fun setIconRes(@DrawableRes resId: Int) {
        icon.setImageResource(resId)
    }

    private fun resolveAttr(@AttrRes attr: Int): Int {
        val tv = TypedValue()
        context.theme.resolveAttribute(attr, tv, true)
        return tv.data
    }
}
