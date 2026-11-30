package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.view.LayoutInflater
import com.subei.ros2grindmaster.databinding.DialogAutoJobSettingsBinding
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.dp

/**
 * 自动页 Step 2 的作业设置入口。
 *
 * 只汇总“作业区域”和“路径方案”两项，实际选择仍复用现有区域选择器与方案选择器，
 * 避免把已经验证过的选择、下发和回滚逻辑复制一套。
 */
object AutoJobSettingsDialog {
    private var activeBinding: DialogAutoJobSettingsBinding? = null

    fun show(
        context: Context,
        regionText: String,
        variantText: String,
        onChooseRegion: () -> Unit,
        onChooseVariant: () -> Unit,
        onConfirmed: () -> Unit = {},
    ) {
        if (CommonDialog.isShowing) CommonDialog.dismiss()

        val binding = DialogAutoJobSettingsBinding.inflate(LayoutInflater.from(context))
        activeBinding = binding
        binding.tvJobRegionValue.text = regionText
        binding.tvPathVariantValue.text = variantText
        // 目标弹框会自行替换当前 CommonDialog。若这里先 dismiss，
        // 目标入口因作业锁等条件被拒绝时，会留下“设置框已关、选择框未开”的空状态。
        binding.rowJobRegion.setOnClickListener { onChooseRegion() }
        binding.rowPathVariant.setOnClickListener { onChooseVariant() }

        val dm = context.resources.displayMetrics
        val widthPx = minOf(
            (dm.widthPixels * 0.48f).toInt(),
            dm.widthPixels - context.dp(36)
        )
        val shown = CommonDialog.show(context) {
            title = context.getString(com.subei.ros2grindmaster.R.string.auto_job_settings_title)
            subtitle = context.getString(com.subei.ros2grindmaster.R.string.auto_job_settings_subtitle)
            content = binding.root
            widthOverride = widthPx
            confirmText = context.getString(com.subei.ros2grindmaster.R.string.action_confirm)
            confirmColor = ThemeManager.currentColors.accentCyan
            onConfirm = {
                onConfirmed()
                CommonDialog.dismiss()
            }
            onDismiss = {
                if (activeBinding === binding) activeBinding = null
            }
        }
        if (!shown && activeBinding === binding) activeBinding = null
    }

    /** 子选择框关闭后父框仍保留，需要把新值原位回填到当前绑定。 */
    fun updateValues(regionText: String, variantText: String) {
        activeBinding?.apply {
            tvJobRegionValue.text = regionText
            tvPathVariantValue.text = variantText
        }
    }
}
