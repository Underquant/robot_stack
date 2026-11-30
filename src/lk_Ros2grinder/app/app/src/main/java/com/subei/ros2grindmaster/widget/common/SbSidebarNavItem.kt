package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.graphics.drawable.GradientDrawable
import android.util.AttributeSet
import android.view.LayoutInflater
import android.view.View
import android.widget.FrameLayout
import android.widget.ImageView
import android.widget.TextView
import androidx.annotation.DrawableRes
import androidx.core.content.ContextCompat
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.manager.ThemeColors

/**
 * 研磨机横屏侧边栏导航项（指示条 + 图标 + 文字）。
 *
 * 解决的问题：原先 `include_sidebar.xml` 里 6 个模块各抄一份 ~48 行的
 * FrameLayout（看板/遥控/自动/地图/状态/设置），只差 id、图标、文字，
 * 共约 300 行重复——改一个圆角要改 6 处，且子 View 的 id 只能靠
 * `getIdentifier("${itemId}_indicator")` 反射拼名去取，既慢又不可靠。
 *
 * 用法：
 * ```
 * <com.subei.ros2grindmaster.widget.common.SbSidebarNavItem
 *     android:id="@+id/nav_device"
 *     android:layout_width="match_parent"
 *     android:layout_height="@dimen/sidebar_item_height"
 *     android:layout_marginHorizontal="@dimen/spacing_sm"
 *     android:layout_marginBottom="@dimen/spacing_xs"
 *     android:background="@drawable/bg_sidebar_item_active"
 *     android:foreground="?attr/selectableItemBackgroundBorderless"
 *     app:sni_icon="@drawable/ic_nav_dashboard"
 *     app:sni_text="@string/nav_device" />
 * ```
 *
 * 选中态统一由 [applySelectedState] 下发，色值取自 [ThemeColors]，
 * 与 8 套主题（Warm/Slate/Carbon/Amber × Dark/Light）保持同步。
 */
class SbSidebarNavItem @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : FrameLayout(context, attrs, defStyleAttr) {

    private val indicator: View
    private val iconView: ImageView
    private val textView: TextView

    init {
        LayoutInflater.from(context).inflate(R.layout.view_sidebar_item, this, true)
        indicator = findViewById(R.id.nav_item_indicator)
        iconView = findViewById(R.id.nav_item_icon)
        textView = findViewById(R.id.nav_item_text)

        val ta = context.obtainStyledAttributes(attrs, R.styleable.SbSidebarNavItem)
        try {
            val iconRes = ta.getResourceId(R.styleable.SbSidebarNavItem_sni_icon, 0)
            if (iconRes != 0) setNavIcon(iconRes)
            val text = ta.getString(R.styleable.SbSidebarNavItem_sni_text)
            if (!text.isNullOrEmpty()) setNavText(text)
        } finally {
            ta.recycle()
        }
    }

    /** 设置导航文字（同时作为图标的无障碍描述） */
    fun setNavText(text: CharSequence?) {
        textView.text = text
        iconView.contentDescription = text
    }

    /** 设置导航图标 */
    fun setNavIcon(@DrawableRes resId: Int) {
        iconView.setImageResource(resId)
    }

    /**
     * 应用选中 / 未选中态。
     *
     * 选中时用 `bg_sidebar_item_active` 这个 GradientDrawable 并重新着色，
     * 保证圆角样式与 XML 定义一致（直接 setBackgroundColor 会丢圆角）。
     */
    fun applySelectedState(selected: Boolean, colors: ThemeColors) {
        if (selected) {
            val bg = ContextCompat.getDrawable(context, R.drawable.bg_sidebar_item_active)
            if (bg != null) {
                background = bg
                (bg as? GradientDrawable)?.setColor(colors.sidebarItemBgActive)
            } else {
                setBackgroundColor(colors.sidebarItemBgActive)
            }
        } else {
            setBackgroundColor(colors.sidebarItemBgInactive)
        }
        indicator.visibility = if (selected) View.VISIBLE else View.GONE
        indicator.setBackgroundColor(colors.sidebarIndicator)
        iconView.setColorFilter(
            if (selected) colors.sidebarItemIconActive else colors.sidebarItemIconInactive
        )
        textView.setTextColor(
            if (selected) colors.sidebarItemTextActive else colors.sidebarItemTextInactive
        )
    }
}
