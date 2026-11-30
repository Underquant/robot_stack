package com.subei.ros2grindmaster.ui.fragment

import android.annotation.SuppressLint
import android.content.res.ColorStateList
import android.graphics.Color
import android.os.Bundle
import android.view.LayoutInflater
import android.view.MotionEvent
import android.view.View
import android.view.ViewGroup
import android.widget.ImageView
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseFragment
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.AuxState
import com.subei.ros2grindmaster.data.model.RealtimeData
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.ros2grindmaster.data.model.RobotStateSnapshot
import com.subei.ros2grindmaster.databinding.FragmentControlBinding
import com.subei.ros2grindmaster.network.api.ApiClient
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.manager.ControlSpeedStore
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.sbtools.common.LogUtils
import com.subei.ros2grindmaster.widget.util.collectLatestWhileStarted
import com.subei.ros2grindmaster.widget.util.collectLatestWhileVisible
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch

/**
 * 研磨机专用遥控页面（需求模块二：三段式，对照设计图 02 遥控.png）
 *
 * 结构：
 * - 段1 顶状态条：IP/连接灯 + 模式 + 速度 + 客户端数 + 模式切换
 * - 段2 主内容三列（数据/操作/参数分区）：
 *   左列：实时状态（电机 2×2 + 变频器数据 + 磨压/负载/机器人状态）
 *   中列：手动控制（200dp 摇杆 + 锁定 + 前进 + 急停）
 *   右列：手动作业（4 滑杆 + VFD 启停 + 磨盘升降 + 辅助设备卡片开关）
 *
 * 通信：
 * - 移动/停止/升降：WS action (sendMove/sendStop/sendLiftCmd) + REST 双通道
 * - 升降 cmd：1/0/2（上升/停止/下降，需求 11.x）
 * - 摇杆 / 前进：20Hz(50ms) 持续发布（需求 11.8）
 * - 辅助设备：乐观更新（点击即时切换视觉，发送失败回滚，WS 推送回显）
 */
class ControlFragment : BaseFragment() {

    private var _binding: FragmentControlBinding? = null
    private val binding get() = _binding!!

    private val robotApi: ApiClient? get() = RobotManager.apiClient

    // —— 三个速度设定（与「自动」界面共用同一份值，见 ControlSpeedStore） ——
    private var vfdTargetRpm: Float
        get() = ControlSpeedStore.vfdRpm.value
        set(value) { ControlSpeedStore.setVfdRpm(value) }

    private var linearSpeedTarget: Float  // mm/s
        get() = ControlSpeedStore.linearMmS.value
        set(value) { ControlSpeedStore.setLinearMmS(value) }

    private var angularSpeedTarget: Float  // %
        get() = ControlSpeedStore.angularPercent.value
        set(value) { ControlSpeedStore.setAngularPercent(value) }

    private var grinderPressureN: Float  // N
        get() = ControlSpeedStore.pressureN.value
        set(value) { ControlSpeedStore.setPressureN(value) }

    // —— 摇杆锁定（默认锁定，防止误触） ——
    private var joystickLocked = true

    // —— 升降按键 连续发送 ——
    private var liftJob: Job? = null

    override fun onCreateView(
        inflater: LayoutInflater,
        container: ViewGroup?,
        savedInstanceState: Bundle?
    ): View {
        _binding = FragmentControlBinding.inflate(inflater, container, false)
        return binding.root
    }

    override fun onViewCreated(view: View, savedInstanceState: Bundle?) {
        super.onViewCreated(view, savedInstanceState)
        // 视图重建后上一次的缓存失效（applyAux 状态短路用），否则新视图不会被打上样式
        lastAuxBits = -1
        initUiDefaults()
        setupJoystick()
        setupLiftButtons()
        setupVfdControls()
        setupSpeedSliders()
        subscribeSpeedStore()
        setupPressureSlider()
        setupEmergencyStop()
        setupAuxSwitches()
        subscribeRobotState()
    }

    // ───────────────────────────────────────────────
    // 初始化
    // ───────────────────────────────────────────────
    private fun initUiDefaults() {
        // 压力滑杆：从共享存储回填（与「自动」界面同源，此处不重置默认值）
        binding.incRight.sbGrinderPressure.value = grinderPressureN
        // 三个速度滑杆：从共享存储回填（与「自动」界面同源，此处不重置默认值）
        // VFD 转速上限以车机下发量程为准（Config/layout 的值只是离线兜底）
        binding.incRight.sbVfdSpeed.setRange(ControlSpeedStore.vfdMin.value, ControlSpeedStore.vfdMax.value)
        binding.incRight.sbVfdSpeed.value = vfdTargetRpm
        binding.incRight.sbLinearSpeed.value = linearSpeedTarget
        binding.incRight.sbAngularSpeed.value = angularSpeedTarget
        // 摇杆速度上限：跟随第3列滑杆，换算与「自动」界面同源（见 joystickLinearSpeed/joystickAngularSpeed）
        binding.incMiddle.joystickPanel.setSpeeds(joystickLinearSpeed(), joystickAngularSpeed())
        // 摇杆默认锁定（防误触，UI 与状态同步）
        binding.incMiddle.joystickPanel.isLocked = joystickLocked
        binding.incMiddle.ivLockIcon.setImageResource(
            if (joystickLocked) R.drawable.ic_lock else R.drawable.ic_unlock
        )
        binding.incMiddle.tvLockText.text = if (joystickLocked) "已锁定" else "未锁定"
    }

    // ───────────────────────────────────────────────
    // 摇杆速度换算：直接复用 ControlSpeedStore 中「自动」界面下发用的同一份换算，
    // 保证同一滑杆数值在手动（摇杆）与自动（path_follower）下跑出相同速度。
    // 直行：滑杆 mm/s 直通换算 m/s（30 → 0.03）；旋转：滑杆 % 映射 0.04~0.15 rad/s
    // ───────────────────────────────────────────────
    private fun joystickLinearSpeed(): Double = ControlSpeedStore.workSpeedMs().toDouble()

    private fun joystickAngularSpeed(): Double = ControlSpeedStore.workTurnSpeedRadS().toDouble()

    // ───────────────────────────────────────────────
    // 虚拟摇杆（统一面板 JoystickPanelView，锁定🔒/🔓 在标题行，WS 主通道 + REST 首次非零兜底）
    // ───────────────────────────────────────────────
    private fun setupJoystick() {
        // 记录本次拖动是否已向 REST 兜底发送过（仅首次非零速度时补发一次，避免高频 REST）
        var restMoveSent = false
        binding.incMiddle.joystickPanel.onMove = { lx, _ly, az ->
            // WS 主通道
            RobotManager.sendMove(lx, 0.0, az)
            // 首次产生非零速度时补发 REST 兜底（发送实际摇杆值，非上限），防止 WS 通道失效
            if (!restMoveSent && (lx != 0.0 || az != 0.0)) {
                restMoveSent = true
                viewLifecycleOwner.lifecycleScope.launch {
                    runCatching { robotApi?.moveRobot(linearX = lx, angularZ = az) }
                        .onFailure { LogUtils.e("Control", "[JOY] REST 发送失败: ${it.message}") }
                }
            }
        }
        binding.incMiddle.joystickPanel.onStop = {
            // 双通道停止；复位 REST 兜底标记，下次拖动重新判定
            restMoveSent = false
            RobotManager.sendStop()
            viewLifecycleOwner.lifecycleScope.launch {
                runCatching { robotApi?.stopRobot() }
            }
        }

        // 锁定切换 🔒/🔓
        binding.incMiddle.btnJoystickLock.setOnClickListener {
            joystickLocked = !joystickLocked
            binding.incMiddle.joystickPanel.isLocked = joystickLocked
            binding.incMiddle.ivLockIcon.setImageResource(
                if (joystickLocked) R.drawable.ic_lock else R.drawable.ic_unlock
            )
            binding.incMiddle.tvLockText.text = if (joystickLocked) "已锁定" else "未锁定"
        }
    }

    // ───────────────────────────────────────────────
    // 升降按钮（长按连续，抬起停止；cmd=1/0/2）
    // ───────────────────────────────────────────────
    @SuppressLint("ClickableViewAccessibility")
    private fun setupLiftButtons() {
        val up = binding.incRight.btnLiftUp
        val stop = binding.incRight.btnLiftStop
        val down = binding.incRight.btnLiftDown

        fun startLift(direction: Int) {
            liftJob?.cancel()
            liftJob = viewLifecycleOwner.lifecycleScope.launch {
                while (true) {
                    runCatching { robotApi?.sendLiftCmd(direction) }
                        .onFailure { LogUtils.e("Control", "[LIFT] 指令失败 dir=$direction: ${it.message}") }
                    delay(Config.ControlTiming.LIFT_INTERVAL_MS)
                }
            }
        }
        fun stopLift() {
            liftJob?.cancel(); liftJob = null
            viewLifecycleOwner.lifecycleScope.launch {
                runCatching { robotApi?.sendLiftCmd(Config.LiftCmd.STOP) }
            }
        }
        fun View.bindTouch(dir: Int) {
            setOnTouchListener { _, event ->
                when (event.action) {
                    MotionEvent.ACTION_DOWN -> {
                        startLift(dir)
                        isPressed = true
                    }
                    MotionEvent.ACTION_UP,
                    MotionEvent.ACTION_CANCEL -> {
                        stopLift()
                        isPressed = false
                    }
                }
                true
            }
        }
        up.bindTouch(Config.LiftCmd.UP)
        down.bindTouch(Config.LiftCmd.DOWN)
        stop.setOnClickListener { stopLift() }
    }

    private fun sendMove(x: Double, z: Double) {
        // WS 主通道（20Hz）
        RobotManager.sendMove(x, 0.0, z)
    }

    // ───────────────────────────────────────────────
    // VFD 磨盘控制（状态 + 启动/停止 + 转速滑动条）
    // ───────────────────────────────────────────────
    @SuppressLint("SetTextI18n", "DefaultLocale")
    private fun setupVfdControls() {
        // 启动（中列）
        binding.incRight.btnVfdStart.setOnClickListener {
            viewLifecycleOwner.lifecycleScope.launch {
                guardedOperation(
                    loadingMsg = "正在启动磨盘...",
                    okText = "磨盘已启动",
                    actionName = "启动磨盘",
                    onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
                ) {
                    robotApi?.setVfdSpeed(vfdTargetRpm)
                    val r = robotApi?.vfdStart()
                    if (r !is ApiResult.Success) {
                        throw OperationFailedException("启动失败", (r as? ApiResult.Error)?.message ?: "未连接")
                    }
                }
            }
        }
        // 独立停止
        binding.incRight.btnVfdStop.setOnClickListener {
            viewLifecycleOwner.lifecycleScope.launch {
                guardedOperation(
                    loadingMsg = "正在停止磨盘...",
                    okText = "磨盘已停止",
                    actionName = "停止磨盘",
                    onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
                ) {
                    val r = robotApi?.vfdStop()
                    if (r !is ApiResult.Success) {
                        throw OperationFailedException("停止失败", (r as? ApiResult.Error)?.message ?: "未连接")
                    }
                }
            }
        }
        // 转速滑动条（拖动实时更新显示，松手下发）
        binding.incRight.sbVfdSpeed.onValueChanged = { v -> vfdTargetRpm = v }
        binding.incRight.sbVfdSpeed.onValueChangeFinished = {
            viewLifecycleOwner.lifecycleScope.launch {
                robotApi?.setVfdSpeed(vfdTargetRpm)
            }
        }
    }

    // ───────────────────────────────────────────────
    // 底盘速度滑杆（直行 mm/s + 旋转 %，拖动更新目标值，松手下发作业速度）
    // ───────────────────────────────────────────────
    private fun setupSpeedSliders() {
        binding.incRight.sbLinearSpeed.onValueChanged = { v ->
            linearSpeedTarget = v
            // 实时联动摇杆直行速度（与「自动」界面同一换算），正在输出则立即按新速度重发
            binding.incMiddle.joystickPanel.setSpeeds(joystickLinearSpeed(), joystickAngularSpeed())
            binding.incMiddle.joystickPanel.refreshSpeed()
        }
        binding.incRight.sbLinearSpeed.onValueChangeFinished = {
            // 与「自动」界面同一份值：滑杆 mm/s → 作业巡航速度 m/s
            viewLifecycleOwner.lifecycleScope.launch {
                runCatching { robotApi?.setWorkingParams(workSpeed = ControlSpeedStore.workSpeedMs()) }
                    .onFailure { LogUtils.e("Control", "[WORK] 作业速度下发失败: ${it.message}") }
            }
        }
        binding.incRight.sbAngularSpeed.onValueChanged = { v ->
            angularSpeedTarget = v
            // 实时联动摇杆旋转速度（与「自动」界面同一换算），正在输出则立即按新速度重发
            binding.incMiddle.joystickPanel.setSpeeds(joystickLinearSpeed(), joystickAngularSpeed())
            binding.incMiddle.joystickPanel.refreshSpeed()
        }
        binding.incRight.sbAngularSpeed.onValueChangeFinished = {
            // 与「自动」界面同一份值：滑杆 % → 作业转向角速度 rad/s
            viewLifecycleOwner.lifecycleScope.launch {
                runCatching { robotApi?.setWorkingParams(turnSpeed = ControlSpeedStore.workTurnSpeedRadS()) }
                    .onFailure { LogUtils.e("Control", "[WORK] 转向速度下发失败: ${it.message}") }
            }
        }
    }

    // ───────────────────────────────────────────────
    // 参数值同步：订阅共享存储，「自动」界面调节后本界面同步回填
    // （程序化赋值不触发回调，故不会反向再写回存储、也不会误下发指令）
    // ───────────────────────────────────────────────
    private fun subscribeSpeedStore() {
        ControlSpeedStore.pressureN.collectLatestWhileStarted(viewLifecycleOwner) { v ->
            if (binding.incRight.sbGrinderPressure.value != v) binding.incRight.sbGrinderPressure.value = v
        }
        ControlSpeedStore.vfdRpm.collectLatestWhileStarted(viewLifecycleOwner) { v ->
            if (binding.incRight.sbVfdSpeed.value != v) binding.incRight.sbVfdSpeed.value = v
        }
        // 车机量程到达后同步滑条上限（权威值在车机，见 sbRos/utils/grinder_hw.py）
        ControlSpeedStore.vfdMax.collectLatestWhileStarted(viewLifecycleOwner) { m ->
            binding.incRight.sbVfdSpeed.setRange(ControlSpeedStore.vfdMin.value, m)
        }
        ControlSpeedStore.linearMmS.collectLatestWhileStarted(viewLifecycleOwner) { v ->
            if (binding.incRight.sbLinearSpeed.value == v) return@collectLatestWhileStarted
            binding.incRight.sbLinearSpeed.value = v
            // 实时联动摇杆直行速度，正在输出则立即按新速度重发
            binding.incMiddle.joystickPanel.setSpeeds(joystickLinearSpeed(), joystickAngularSpeed())
            binding.incMiddle.joystickPanel.refreshSpeed()
        }
        ControlSpeedStore.angularPercent.collectLatestWhileStarted(viewLifecycleOwner) { v ->
            if (binding.incRight.sbAngularSpeed.value == v) return@collectLatestWhileStarted
            binding.incRight.sbAngularSpeed.value = v
            // 实时联动摇杆旋转速度，正在输出则立即按新速度重发
            binding.incMiddle.joystickPanel.setSpeeds(joystickLinearSpeed(), joystickAngularSpeed())
            binding.incMiddle.joystickPanel.refreshSpeed()
        }
    }

    // ───────────────────────────────────────────────
    // 压力滑杆（0~300N，松手下发 grind_pressure 工艺参数）
    // ───────────────────────────────────────────────
    private fun setupPressureSlider() {
        binding.incRight.sbGrinderPressure.onValueChanged = { v -> grinderPressureN = v }
        binding.incRight.sbGrinderPressure.onValueChangeFinished = { v ->
            viewLifecycleOwner.lifecycleScope.launch {
                val r = robotApi?.setGrinderPressure(v)
                if (r !is ApiResult.Success) {
                    getLogAdapter()?.addLog("压力设置失败：${r?.message ?: "未知错误"}", "error")
                    ActionFailDialog.show(requireContext(), r?.message ?: "请重试", "压力设置失败")
                }
            }
        }
    }

    // ───────────────────────────────────────────────
    // 急停（统一摇杆面板上的按钮，与建图页共用 RobotManager.emergencyStop 口径）
    // ───────────────────────────────────────────────
    private fun setupEmergencyStop() {
        binding.incMiddle.joystickPanel.onEmergencyStop = {
            viewLifecycleOwner.lifecycleScope.launch {
                RobotManager.emergencyStop()
                toast("急停已触发")
            }
        }
    }

    // ───────────────────────────────────────────────
    // 辅助设备卡片开关（磨盘升降/洒水/灯光/风机）
    // 乐观更新：点击立即切换视觉，发送失败回滚；WS 推送覆盖回显
    // ───────────────────────────────────────────────
    private fun setupAuxSwitches() {
        bindAuxCard(binding.incRight.auxGrindLiftCard, binding.incRight.auxGrindLiftIcon, binding.incRight.auxGrindLiftText, "grind_lift")
        bindAuxCard(binding.incRight.auxWaterCard, binding.incRight.auxWaterIcon, binding.incRight.auxWaterText, "water")
        bindAuxCard(binding.incRight.auxLightCard, binding.incRight.auxLightIcon, binding.incRight.auxLightText, "light")
        bindAuxCard(binding.incRight.auxFanCard, binding.incRight.auxFanIcon, binding.incRight.auxFanText, "fan")
    }

    private fun bindAuxCard(card: View, icon: ImageView, text: TextView, device: String) {
        card.setOnClickListener {
            val next = !card.isSelected
            // 乐观更新会绕过 applyAux 的缓存，这里先让缓存失效：否则服务端回包与旧状态
            // 相同（指令未生效）时 applyAux 会被短路，卡片停在乐观状态纠正不回来
            lastAuxBits = -1
            styleAuxCard(card, icon, text, next)   // 乐观更新
            viewLifecycleOwner.lifecycleScope.launch {
                val result = robotApi?.auxControl(device, next)
                if (result !is ApiResult.Success) {
                    lastAuxBits = -1
                    styleAuxCard(card, icon, text, !next)   // 发送失败回滚
                    getLogAdapter()?.addLog("$device 控制失败：${result?.message ?: "未知错误"}", "error")
                    ActionFailDialog.show(requireContext(), result?.message ?: "请重试", "设备控制失败")
                } else {
                    applyAux(result.data)   // 服务端返回全量 4 状态，直接应用
                }
            }
        }
    }

    /** 按开关状态切换卡片视觉（背景描边 + 图标/文字强调色） */
    private fun styleAuxCard(card: View, icon: ImageView, text: TextView, on: Boolean) {
        card.isSelected = on
        val accent = themeColor(R.attr.sb_accent_cyan)
        val accentBg = themeColor(R.attr.sb_accent_cyan_alpha)
        val border = themeColor(R.attr.sb_card_border)
        val muted = themeColor(R.attr.sb_text_muted)
        val bg = roundedRectDrawable(
            if (on) accentBg else Color.TRANSPARENT,
            resources.getDimension(R.dimen.radius_sm),
            if (on) accent else border,
            resources.getDimension(R.dimen.border_normal).toInt()
        )
        card.background = bg
        icon.imageTintList = ColorStateList.valueOf(if (on) accent else muted)
        text.setTextColor(if (on) accent else muted)
    }

    /** 上次已应用的 4 路 aux 开关位（-1 = 尚未应用）。
     *  WS 每条消息都推全量 aux，状态未变化时跳过 —— 否则每消息要重建 4 个
     *  Drawable + 4 个 ColorStateList，并解析 16 次主题属性（obtainStyledAttributes）。 */
    private var lastAuxBits = -1

    // 数值变化脉冲已下沉到 SbMetricCell：组件内部缓存上次文本，
    // 变化时才播放 value_pulse，值未变化直接跳过 setText（省一次 requestLayout）。

    /** 应用 Aux 全量状态（WS 回显 / auxControl 成功返回） */
    private fun applyAux(aux: AuxState?) {
        val bits = (if (aux?.grindLift == true) 1 else 0) or
                (if (aux?.water == true) 2 else 0) or
                (if (aux?.light == true) 4 else 0) or
                (if (aux?.fan == true) 8 else 0)
        if (bits == lastAuxBits) return
        lastAuxBits = bits
        styleAuxCard(binding.incRight.auxGrindLiftCard, binding.incRight.auxGrindLiftIcon, binding.incRight.auxGrindLiftText, aux?.grindLift ?: false)
        styleAuxCard(binding.incRight.auxWaterCard, binding.incRight.auxWaterIcon, binding.incRight.auxWaterText, aux?.water ?: false)
        styleAuxCard(binding.incRight.auxLightCard, binding.incRight.auxLightIcon, binding.incRight.auxLightText, aux?.light ?: false)
        styleAuxCard(binding.incRight.auxFanCard, binding.incRight.auxFanIcon, binding.incRight.auxFanText, aux?.fan ?: false)
    }

    // ───────────────────────────────────────────────
    // 订阅机器人状态 → 更新顶栏 + 参数 + VFD/压力
    // ───────────────────────────────────────────────
    private fun subscribeRobotState() {
        // 传 this 让隐藏期间跳过刷新：本页在 MainActivity 里是 add()+hide() 常驻，
        // 隐藏时生命周期仍是 STARTED，不守卫就会按推送频率反复刷新整页控件
        RobotState.stateFlow.collectLatestWhileVisible(viewLifecycleOwner, this) { applyRobotState(it) }
    }

    override fun onHiddenChanged(hidden: Boolean) {
        super.onHiddenChanged(hidden)
        // 隐藏期间订阅被跳过，切回来先按当前缓存补一次刷新
        if (!hidden) applyRobotState(RobotState.stateFlow.value)
    }

    /** 按一份快照刷新顶栏 / 电机参数 / VFD / 底盘 / 上装（订阅与 onHiddenChanged 补刷共用） */
    private fun applyRobotState(snap: RobotStateSnapshot) {
        val data = RobotState.latestData
        updateMotorParams(data, snap.connected)
        updateVfdStatus(data, snap.connected)
        updateChassisInfo(data, snap.connected)
        applyAux(if (snap.connected) data?.aux else null)
    }

    @SuppressLint("DefaultLocale", "SetTextI18n")
    private fun updateMotorParams(data: com.subei.ros2grindmaster.data.model.RealtimeData?, connected: Boolean) {
        if (!connected || data == null) {
            binding.incLeft.cellBatteryCurrent.setValue("--")
            binding.incLeft.cellGrinderCurrent.setValue("--")
            binding.incLeft.cellGrinderPower.setValue("--")
            binding.incLeft.cellDiscRpm.setValue("--")
            // 左/右电机为双值格：setValue=电压，setValue2=电流
            binding.incLeft.cellLeftMotor.setValue("--")
            binding.incLeft.cellLeftMotor.setValue2("--")
            binding.incLeft.cellRightMotor.setValue("--")
            binding.incLeft.cellRightMotor.setValue2("--")
            return
        }

        // 电池输出电流 (从 BMS 获取)
        binding.incLeft.cellBatteryCurrent.setValue(Fmt.amp(data.chassisFb?.bmsFb?.current))

        // 研磨电机电流 (从 VFD 获取)
        val vfd = data.vfd
        val grinderCurrent = vfd?.currentA
        binding.incLeft.cellGrinderCurrent.setValue(Fmt.amp(grinderCurrent))

        // 研磨电机功率 (P = U * I)
        val powerKw = vfd?.let { ((it.busVoltageV ?: 0f) * (grinderCurrent ?: 0f)) / 1000f }
        binding.incLeft.cellGrinderPower.setValue(Fmt.kw(powerKw))

        // 研磨电机转速 (rpm)
        val actualRpm = vfd?.discRpm?.takeIf { it > 0 } ?: vfd?.runSpeedRpm
        binding.incLeft.cellDiscRpm.setValue(Fmt.rpm(actualRpm))

        // ── 左右电机电气反馈（/grinder/* 新接口）──
        binding.incLeft.cellLeftMotor.setValue(Fmt.volt(vfd?.leftVoltageV))
        binding.incLeft.cellLeftMotor.setValue2(Fmt.amp(vfd?.leftCurrentA))
        binding.incLeft.cellRightMotor.setValue(Fmt.volt(vfd?.rightVoltageV))
        binding.incLeft.cellRightMotor.setValue2(Fmt.amp(vfd?.rightCurrentA))
    }

    @SuppressLint("DefaultLocale", "SetTextI18n")
    private fun updateVfdStatus(data: com.subei.ros2grindmaster.data.model.RealtimeData?, connected: Boolean) {
        if (!connected || data == null) {
            binding.incLeft.tvVfdState.text = "--"
            binding.incLeft.cellVfdVoltage.setValue("--")
            binding.incLeft.cellVfdFreq.setValue("--")
            binding.incLeft.cellPressure.setValue("--")
            return
        }
        val vfd = data.vfd
        val cmd = vfd?.cmd ?: ""
        val stateText = when {
            cmd == Config.Grinder.VFD_CMD_FAULT -> "故障"
            cmd == Config.Grinder.VFD_CMD_FWD -> "运行中"
            cmd == Config.Grinder.VFD_CMD_REV -> "反转中"
            cmd == Config.Grinder.VFD_CMD_STOP -> "停止"
            else -> "停止"
        }
        binding.incLeft.tvVfdState.text = stateText
        binding.incLeft.cellVfdVoltage.setValue(Fmt.volt(vfd?.busVoltageV))
        binding.incLeft.cellVfdFreq.setValue(Fmt.hz(vfd?.targetFreqHz))
        // 当前磨压（单位 N 由 SbMetricCell 的 smc_unit 显示，与自动页/记录页/系统页一致）
        binding.incLeft.cellPressure.setValue(Fmt.n0(data.grinder?.currentPressure))
    }

    // ───────────────────────────────────────────────
    // 底盘信息：电池 / 速度 / 朝向
    //
    // 原先这里还有「位置 X / 位置 Y / 当前地图」，但与侧边栏「坐标X / 坐标Y」
    // 和顶栏「当前地图」是同一份数据、同屏显示两遍，已删除（见 fragment_control.xml
    // 卡片2 的注释）。如需恢复，从 data.mapPose / RobotManager.formattedMapName 取数即可。
    // ───────────────────────────────────────────────
    @SuppressLint("DefaultLocale", "SetTextI18n")
    private fun updateChassisInfo(data: com.subei.ros2grindmaster.data.model.RealtimeData?, connected: Boolean) {
        if (!connected || data == null) {
            binding.incLeft.cellBatterySoc.setValue("--")
            binding.incLeft.cellBatteryVoltage.setValue("--")
            binding.incLeft.cellLinearSpeed.setValue("--")
            binding.incLeft.cellHeading.setValue("--")
            return
        }
        // 电池（BMS）：无电池数据（本机不带 BMS 时后端上报 soc=0）→ 电量/电压均显示 "--"
        val bms = data.chassisFb?.bmsFb?.takeIf { (it.soc ?: 0) > 0 }
        binding.incLeft.cellBatterySoc.setValue(Fmt.percent0(bms?.soc))
        binding.incLeft.cellBatteryVoltage.setValue(Fmt.volt(bms?.voltage))
        // 底盘实际速度 + 朝向（odom 实测）
        val odom = data.odom
        binding.incLeft.cellLinearSpeed.setValue(Fmt.vel2(odom?.linearActual))
        binding.incLeft.cellHeading.setValue(Fmt.degree0(odom?.yawDeg))
    }

    override fun onDestroyView() {
        liftJob?.cancel(); liftJob = null
        binding.incMiddle.joystickPanel.onMove = null
        binding.incMiddle.joystickPanel.onStop = null
        super.onDestroyView()
        _binding = null
    }
}
