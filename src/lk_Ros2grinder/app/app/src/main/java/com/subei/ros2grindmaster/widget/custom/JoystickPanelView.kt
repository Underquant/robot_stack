package com.subei.ros2grindmaster.widget.custom

import android.content.Context
import android.util.AttributeSet
import android.view.LayoutInflater
import android.widget.FrameLayout
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.databinding.ViewJoystickPanelBinding

/**
 * 统一摇杆面板：摇杆 + 急停（贴底部条带右下角）。
 *
 * 遥控页与建图页共用同一个面板，避免两个界面各写一套摇杆外壳（改一处漏一处）。
 * 两页差异只通过开关表达，面板本身不关心业务：
 *  - 速度：页面通过 [setSpeeds] / [refreshSpeed] 注入（遥控页跟随滑杆、建图页固定值）
 *  - 移动/停止/急停 行为：全部由页面挂回调，通道差异留在各自页面
 *
 * 面板不含收起按钮：摇杆圆盘几乎占满内容区，✕ 放在面板内会压在圆盘上；
 * 建图页把 ✕ 放在外层卡片（SbBox）的右上角，由页面自己管理。
 *
 * 锁定开关也不在这里：遥控页把它放在「手动控制」标题行（UI 与状态由页面维护），
 * 建图页不需要锁定，面板只负责转发 [isLocked] 到内部摇杆。
 *
 * 摇杆是正方形控件：面板高度被父容器定死（match_parent / 权重）时跟随父容器，
 * 高度为 wrap_content 时按「内容区正方形 + 内边距 + 底部急停条带」撑开，避免圆盘被急停按钮压住。
 */
class JoystickPanelView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : FrameLayout(context, attrs, defStyleAttr) {

    private val binding = ViewJoystickPanelBinding.inflate(LayoutInflater.from(context), this, true)

    /** 内部摇杆（速度等细粒度配置直接操作） */
    val joystick: RobotJoystickView get() = binding.jpJoystick

    /** 摇杆速度输出回调（透传） */
    var onMove: ((linearX: Double, linearY: Double, angularZ: Double) -> Unit)?
        get() = joystick.onJoystickMove
        set(value) { joystick.onJoystickMove = value }

    /** 摇杆回中/停止回调（透传） */
    var onStop: (() -> Unit)?
        get() = joystick.onJoystickStop
        set(value) { joystick.onJoystickStop = value }

    /** 急停点击回调 */
    var onEmergencyStop: (() -> Unit)? = null

    init {
        binding.jpEmergencyStop.setOnClickListener { onEmergencyStop?.invoke() }
    }

    /** 速度注入（直行 m/s、旋转 rad/s） */
    fun setSpeeds(linearSpeed: Double, angularSpeed: Double) {
        joystick.linearSpeed = linearSpeed
        joystick.angularSpeed = angularSpeed
    }

    /** 正在拖拽时外部改了速度：立即按新速度重发一次 */
    fun refreshSpeed() = joystick.refreshCurrentSpeed()

    /** 摇杆是否可用（建图页收起面板时禁用） */
    var joystickEnabled: Boolean
        get() = joystick.isEnabled
        set(value) { joystick.isEnabled = value }

    /** 锁定状态：true 时摇杆不可推（防误触）。锁定开关 UI 在遥控页标题行，由页面维护 */
    var isLocked: Boolean
        get() = joystick.isLocked
        set(value) { joystick.isLocked = value }

    override fun onMeasure(widthMeasureSpec: Int, heightMeasureSpec: Int) {
        // 高度被父容器定死（match_parent / 权重）时原样使用；
        // 高度 wrap_content 时按「内容区正方形 + 上下内边距 + 底部急停条带」撑开：
        // 摇杆圆盘只占上方正方形区域，急停在其下方条带里，两者不重叠
        val finalHeightSpec = if (MeasureSpec.getMode(heightMeasureSpec) == MeasureSpec.EXACTLY) {
            heightMeasureSpec
        } else {
            val width = MeasureSpec.getSize(widthMeasureSpec)
            val square = width - paddingLeft - paddingRight
            val band = resources.getDimensionPixelSize(R.dimen.joystick_strip_height)
            MeasureSpec.makeMeasureSpec(square + band + paddingTop + paddingBottom, MeasureSpec.EXACTLY)
        }
        super.onMeasure(widthMeasureSpec, finalHeightSpec)
    }
}
