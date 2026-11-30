package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.widget.Button
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.ros2grindmaster.data.model.VersionInfo
import com.subei.ros2grindmaster.network.UpgradeProgressWatcher
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import kotlinx.coroutines.launch

class RobotUpgradeActivity : BaseActivity() {

    private lateinit var currentVersion: TextView
    private lateinit var remoteVersion: TextView
    private lateinit var updateStatus: TextView
    private lateinit var btnCheckUpdate: Button
    private lateinit var btnApplyUpdate: Button

    /** 是否有可用新版本（决定按钮可用性的前置条件） */
    private var updateAvailable = false
    /** 版本状态原文；非空闲/升级中会被替换成对应原因，恢复后回到原文 */
    private var statusText = ""
    /** 机器人当前模式（中文显示值）；实时数据未到时沿用 RobotState 缓存 */
    private var robotMode: String = RobotState.robotMode
    /** 本次升级已触发，等待版本信息刷新；期间按钮置灰防重复下发 */
    private var applying = false
    /** 「检查更新」进行中，状态行文案由 checkUpdate 独占 */
    private var checking = false

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_robot_upgrade)

        setupTopBar("机器人升级")

        initViews()
        observeVersionInfo()
        observeRobotMode()
    }

    override fun onResume() {
        super.onResume()
        // 版本信息已在 preloadAllData 中加载，通过 observeVersionInfo 自动更新
    }

    private fun initViews() {
        currentVersion = findViewById(R.id.currentVersion)
        remoteVersion = findViewById(R.id.remoteVersion)
        updateStatus = findViewById(R.id.updateStatus)
        btnCheckUpdate = findViewById(R.id.btnCheckUpdate)
        btnApplyUpdate = findViewById(R.id.btnApplyUpdate)

        btnCheckUpdate.setOnClickListener { checkUpdate() }
        btnApplyUpdate.setOnClickListener { applyUpdate() }
        renderUpdateState()
    }

    private fun observeVersionInfo() {
        RobotManager.versionInfo.collectWhileStarted(this) { info ->
            if (info != null) {
                updateVersionUI(info)
            }
        }
    }

    /** 订阅实时模式：作业/导航/建图/手动/充电中一律不允许升级（后端同样有门禁） */
    private fun observeRobotMode() {
        RobotManager.realtimeData.collectWhileStarted(this) { data ->
            robotMode = data?.robotMode?.let { Config.RobotMode.fromRaw(it) } ?: RobotState.robotMode
            renderUpdateState()
        }
    }

    private fun updateVersionUI(info: VersionInfo) {
        currentVersion.text = info.version
        if (info.updateAvailable) {
            remoteVersion.text = info.remoteVersion.ifEmpty { "有更新" }
            statusText = info.updateMessage.ifEmpty { "新版本: ${info.remoteVersion}" }
        } else {
            remoteVersion.text = info.remoteVersion.ifEmpty { info.version }
            statusText = info.updateMessage.ifEmpty { "已是最新版本" }
        }
        updateAvailable = info.updateAvailable
        // 版本信息刷新过即视为本轮升级已结束（成功升到新版、或失败回滚后重查），解除按钮禁用
        applying = false
        renderUpdateState()
    }

    /** 统一渲染状态行与「立即升级」按钮：可用 = 有新版本 且 机器人空闲 且 未在升级 */
    private fun renderUpdateState() {
        if (checking) {
            btnApplyUpdate.isEnabled = false
            return
        }
        when {
            applying -> {
                btnApplyUpdate.isEnabled = false
                updateStatus.text = "升级进行中..."
            }
            !updateAvailable -> {
                btnApplyUpdate.isEnabled = false
                updateStatus.text = statusText
            }
            robotMode != Config.RobotMode.IDLE -> {
                btnApplyUpdate.isEnabled = false
                updateStatus.text = "机器人当前模式：${robotMode.ifEmpty { "未知" }}，仅空闲时可升级"
            }
            else -> {
                btnApplyUpdate.isEnabled = true
                updateStatus.text = statusText
            }
        }
    }

    private fun checkUpdate() {
        if (checking) return
        lifecycleScope.launch {
            checking = true
            btnCheckUpdate.isEnabled = false
            btnCheckUpdate.text = "检查中..."
            updateStatus.text = "检查中..."
            try {
                val result = RobotManager.apiClient?.checkUpdate()
                if (result != null) {
                    when (result) {
                        is ApiResult.Success -> {
                            // 版本号按展示口径落地（去掉 `-grinder-s1` 这类构建后缀，见 Fmt.version）
                            val data = result.data.copy(
                                currentVersion = Fmt.version(result.data.currentVersion),
                                remoteVersion = Fmt.version(result.data.remoteVersion),
                            )
                            currentVersion.text = data.currentVersion.ifEmpty { currentVersion.text.toString() }
                            if (data.updateAvailable) {
                                remoteVersion.text = data.remoteVersion.ifEmpty { "有更新" }
                                statusText = if (data.changelog.isNotEmpty()) "新版本: ${data.remoteVersion} (${data.changelog})" else "新版本: ${data.remoteVersion}"
                            } else {
                                remoteVersion.text = data.currentVersion.ifEmpty { "-" }
                                statusText = "已是最新版本"
                            }
                            updateAvailable = data.updateAvailable
                        }
                        is ApiResult.Error -> {
                            statusText = result.message.ifEmpty { "检查失败" }
                        }
                    }
                } else {
                    statusText = "检查失败"
                }
            } catch (e: Exception) {
                statusText = "网络错误: ${e.message}"
            }
            checking = false
            btnCheckUpdate.isEnabled = true
            btnCheckUpdate.text = "检查更新"
            renderUpdateState()
        }
    }

    private fun applyUpdate() {
        // 双保险：按钮已按模式置灰，这里再挡一次（避免状态刷新间隙的误触）
        if (robotMode != Config.RobotMode.IDLE) {
            updateStatus.text = "机器人当前模式：${robotMode.ifEmpty { "未知" }}，仅空闲时可升级"
            return
        }
        lifecycleScope.launch {
            applying = true
            btnCheckUpdate.isEnabled = false
            updateStatus.text = "正在触发升级..."
            try {
                when (val result = RobotManager.apiClient?.applyUpdate()) {
                    is ApiResult.Success -> {
                        // 进度由全局弹窗（UpgradeProgressWatcher）在任意页面呈现；
                        // 触发成功立刻弹窗，后续各阶段由主控推（WS 的 upgrade_status 帧）
                        UpgradeProgressWatcher.onApplyTriggered()
                        btnCheckUpdate.isEnabled = true
                        renderUpdateState()
                    }
                    is ApiResult.Error -> {
                        applying = false
                        statusText = result.message.ifEmpty { "触发升级失败" }
                        btnCheckUpdate.isEnabled = true
                        renderUpdateState()
                    }
                    null -> {
                        applying = false
                        statusText = "触发升级失败"
                        btnCheckUpdate.isEnabled = true
                        renderUpdateState()
                    }
                }
            } catch (e: Exception) {
                applying = false
                statusText = "网络错误: ${e.message}"
                btnCheckUpdate.isEnabled = true
                renderUpdateState()
            }
        }
    }
}
