package com.subei.ros2grindmaster.widget.dialog

import android.content.Context
import android.widget.CheckBox
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.widget.dialog.common.bindDialogHeader
import com.subei.ros2grindmaster.widget.util.dp

/**
 * 建图指引对话框 —— 进入建图页时弹出，告诉现场人员怎样遥控才能建出
 * 完整、无明显错位的地图。
 *
 * 原先建图页没有任何操作说明；现场常见问题是原地旋转/漏扫角落导致地图断墙，
 * 事后要到「地图」页才发现。指引与「开始建图」按钮解耦：进页面就先讲清楚怎么做。
 *
 * 勾选「不再提示」后写入 [Config.KEY_MAPPING_GUIDE_DISABLED]，之后不再弹出
 * （按钮、返回键、点外部关闭都按勾选状态记录）。
 */
object MappingGuideDialog : BaseDialog() {

    /** 是否还需要弹指引：勾过「不再提示」则不再打扰 */
    fun shouldShow(context: Context): Boolean =
        !prefs(context).getBoolean(Config.KEY_MAPPING_GUIDE_DISABLED, false)

    fun show(context: Context): Boolean {
        // showDialog 的 onDismiss 拿不到视图，勾选状态在这里中转
        var dontShowAgain = false
        // 带示意图，宽度比常规确认框宽一档（58% 屏宽，上限 560dp），避免文字被压成窄条
        val widthPx = minOf(
            (context.resources.displayMetrics.widthPixels * 0.58f).toInt(),
            context.dp(560)
        )
        return showDialog(
            context = context,
            layoutRes = R.layout.dialog_mapping_guide,
            cancelable = true,
            canceledOnTouchOutside = true,
            widthPx = widthPx,
            onDismiss = {
                if (dontShowAgain) {
                    prefs(context).edit()
                        .putBoolean(Config.KEY_MAPPING_GUIDE_DISABLED, true)
                        .apply()
                }
            }
        ) {
            bindDialogHeader(
                this,
                "🗺",
                "建图指引",
                "按下面几点操作，地图更完整、更少错位"
            )
            findViewById<CheckBox>(R.id.cbGuideNoMore).setOnCheckedChangeListener { _, checked ->
                dontShowAgain = checked
            }
            findViewById<TextView>(R.id.btnGuideConfirm).setOnClickListener { dismiss() }
        }
    }

    private fun prefs(context: Context) =
        context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
}
