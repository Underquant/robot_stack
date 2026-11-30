package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.view.LayoutInflater
import android.view.View
import android.widget.FrameLayout
import android.widget.ScrollView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.databinding.DialogAutoRuntimeSettingsBinding
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.util.dp

/**
 * 自动页 Step 3 的集中运行设置。
 *
 * 此处只提供统一的编辑面板；值真正写回 AutoFragment 的状态并复用原有下发函数，
 * 因此不会形成第二套参数链路。
 */
object AutoRuntimeSettingsDialog {
    fun show(
        context: Context,
        workingWidth: Float,
        robotWidth: Float,
        pressureN: Float,
        vfdRpm: Float,
        vfdMin: Float,
        vfdMax: Float,
        linearMmS: Float,
        angularPercent: Float,
        obstacleStop: Boolean,
        geometryLocked: Boolean,
        onWidthsChanged: (Float, Float) -> Unit,
        onPressureChanged: (Float) -> Unit,
        onVfdChanged: (Float) -> Unit,
        onLinearChanged: (Float) -> Unit,
        onAngularChanged: (Float) -> Unit,
        onObstacleChanged: (Boolean) -> Unit,
    ) {
        if (CommonDialog.isShowing) CommonDialog.dismiss()

        val binding = DialogAutoRuntimeSettingsBinding.inflate(LayoutInflater.from(context))
        binding.sbDialogWorkWidth.value = workingWidth
        binding.sbDialogRobotWidth.value = robotWidth
        binding.sbDialogPressure.value = pressureN
        binding.sbDialogVfd.setRange(vfdMin, vfdMax)
        binding.sbDialogVfd.value = vfdRpm
        binding.sbDialogLinear.value = linearMmS
        binding.sbDialogAngular.value = angularPercent
        binding.switchDialogObstacle.isChecked = obstacleStop

        listOf(binding.sbDialogWorkWidth, binding.sbDialogRobotWidth).forEach {
            it.dimWhenDisabled = true
            it.isEnabled = !geometryLocked
        }

        binding.sbDialogWorkWidth.onValueChangeFinished = {
            onWidthsChanged(it, binding.sbDialogRobotWidth.value)
        }
        binding.sbDialogRobotWidth.onValueChangeFinished = {
            onWidthsChanged(binding.sbDialogWorkWidth.value, it)
        }
        binding.sbDialogPressure.onValueChangeFinished = onPressureChanged
        binding.sbDialogVfd.onValueChangeFinished = onVfdChanged
        binding.sbDialogLinear.onValueChangeFinished = onLinearChanged
        binding.sbDialogAngular.onValueChangeFinished = onAngularChanged
        binding.switchDialogObstacle.setOnCheckedChangeListener(onObstacleChanged)

        val dm = context.resources.displayMetrics
        val marginPx = context.dp(36)
        val widthPx = minOf((dm.widthPixels * 0.58f).toInt(), dm.widthPixels - marginPx)
        val horizontalPadding = context.resources.getDimensionPixelSize(R.dimen.spacing_lg) * 2
        val contentWidth = (widthPx - horizontalPadding).coerceAtLeast(context.dp(280))
        val maxHeight = (dm.heightPixels * 0.68f).toInt()

        val scroll = ScrollView(context).apply {
            isFillViewport = false
            isVerticalScrollBarEnabled = true
            addView(
                binding.root,
                FrameLayout.LayoutParams(
                    FrameLayout.LayoutParams.MATCH_PARENT,
                    FrameLayout.LayoutParams.WRAP_CONTENT
                )
            )
        }
        binding.root.measure(
            View.MeasureSpec.makeMeasureSpec(contentWidth, View.MeasureSpec.EXACTLY),
            View.MeasureSpec.makeMeasureSpec(0, View.MeasureSpec.UNSPECIFIED)
        )
        val scrollHeight = if (binding.root.measuredHeight > maxHeight) {
            maxHeight
        } else {
            FrameLayout.LayoutParams.WRAP_CONTENT
        }
        val wrapper = FrameLayout(context)
        wrapper.addView(
            scroll,
            FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, scrollHeight)
        )

        CommonDialog.show(context) {
            title = context.getString(R.string.auto_runtime_settings_title)
            subtitle = context.getString(R.string.auto_runtime_settings_subtitle)
            content = wrapper
            widthOverride = widthPx
        }
    }
}
