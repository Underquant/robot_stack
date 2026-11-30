package com.subei.ros2grindmaster.ui.fragment

import android.content.Intent
import android.os.Bundle
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.base.BaseFragment
import com.subei.ros2grindmaster.data.model.VersionInfo
import com.subei.ros2grindmaster.databinding.FragmentSystemBinding
import com.subei.ros2grindmaster.ui.activity.AdvancedSettingsActivity
import com.subei.ros2grindmaster.ui.activity.MyCenterActivity
import com.subei.ros2grindmaster.ui.activity.MyThemeSettingsActivity
import com.subei.ros2grindmaster.ui.activity.MyUserListActivity
import com.subei.ros2grindmaster.ui.activity.RobotUpgradeActivity
import com.subei.ros2grindmaster.ui.activity.SelfCheckActivity
import com.subei.ros2grindmaster.ui.activity.WifiSettingsActivity
import com.subei.ros2grindmaster.widget.manager.ManagementGate
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.collectWhileVisible
import kotlinx.coroutines.launch

/** 系统模块（设置） */
class SystemFragment : BaseFragment() {

    private var _binding: FragmentSystemBinding? = null
    private val binding get() = _binding!!

    /** 本次主动查询是否已返回；返回前状态行停在「检查中…」，不拿预加载的旧结果显示「已是最新」 */
    private var upgradeChecked = false

    override fun onCreateView(
        inflater: LayoutInflater,
        container: ViewGroup?,
        savedInstanceState: Bundle?
    ): View {
        _binding = FragmentSystemBinding.inflate(inflater, container, false)
        return binding.root
    }

    override fun onViewCreated(view: View, savedInstanceState: Bundle?) {
        super.onViewCreated(view, savedInstanceState)
        // 机器人版本号 + 升级状态：随连接、升级自动更新
        observeVersionInfo()
        // 机器人版本行即系统升级入口：点击进升级页（检查 / 立即升级）
        binding.itemRobotVersion.setOnClickListener {
            startActivity(Intent(requireContext(), RobotUpgradeActivity::class.java))
        }
        // 高级设置：参数设置 / 设备配置 / 雷达纠偏标定 / 通信报文日志集中在子页面，进子页面前输一次管理口令
        binding.itemAdvancedSettings.setOnClickListener {
            ManagementGate.ensure(requireContext(), viewLifecycleOwner.lifecycleScope) {
                AdvancedSettingsActivity.start(requireContext())
            }
        }
        binding.itemGeneral.setOnClickListener {
            startActivity(Intent(requireContext(), MyThemeSettingsActivity::class.java))
        }
        binding.itemSelfCheck.setOnClickListener {
            SelfCheckActivity.start(requireContext())
        }
        binding.itemWifi.setOnClickListener {
            WifiSettingsActivity.start(requireContext())
        }
        binding.itemAccounts.setOnClickListener {
            startActivity(Intent(requireContext(), MyUserListActivity::class.java))
        }
        // 个人中心：我的信息 / 修改密码 / 退出登录 三个入口集中在此页（横屏主入口没有「我的」页）
        binding.itemMyCenter.setOnClickListener {
            startActivity(Intent(requireContext(), MyCenterActivity::class.java))
        }
    }

    override fun onDestroyView() {
        super.onDestroyView()
        _binding = null
    }

    override fun onHiddenChanged(hidden: Boolean) {
        super.onHiddenChanged(hidden)
        // 隐藏期间订阅被跳过，切回来按当前缓存补一次刷新
        if (!hidden) {
            val info = RobotManager.versionInfo.value
            renderVersion(info?.version)
            renderUpgradeHint(info)
        }
    }

    /**
     * 订阅机器人版本号 + 系统升级状态（连接、升级完成后自动更新）。
     *
     * 版本号与升级状态取自 /api/system/version，该接口内部会向升级服务器主动查询是否有新版本，
     * 故进页面拉一次即等价于「主动请求是否有升级」，结果直接显示在机器人版本行右侧。
     */
    private fun observeVersionInfo() {
        // 必须走带 Fragment 参数的 2 参数重载：本页被侧边栏 hide() 后生命周期仍是 STARTED，
        // 单参数重载会把 this 当作 LifecycleOwner，isHidden 守卫不生效。
        RobotManager.versionInfo.collectWhileVisible(viewLifecycleOwner, this) { info ->
            renderVersion(info?.version)
            renderUpgradeHint(info)
        }
        // 本页可能在版本数据预加载完成前就被打开，故订阅 StateFlow 之外再主动拉一次，
        // 避免一直停在「检查中…」；订阅本身负责版本升级后的自动更新。
        lifecycleScope.launch {
            RobotManager.refreshVersionInfo()
            upgradeChecked = true
            renderUpgradeHint(RobotManager.versionInfo.value)
        }
    }

    private fun renderVersion(version: String?) {
        if (_binding == null) return
        binding.tvRobotVersion.text = if (version != null) "v$version" else "--"
    }

    /** 升级状态：有新版 → 提示目标版本号；无新版 → 「已是最新」；未返回 → 「检查中…」 */
    private fun renderUpgradeHint(info: VersionInfo?) {
        if (_binding == null) return
        val colors = ThemeManager.currentColors
        when {
            !upgradeChecked -> {
                binding.tvUpgradeHint.text = "检查中…"
                binding.tvUpgradeHint.setTextColor(colors.textDim)
            }
            info == null -> {
                binding.tvUpgradeHint.text = "点击检查"
                binding.tvUpgradeHint.setTextColor(colors.textDim)
            }
            info.updateAvailable -> {
                binding.tvUpgradeHint.text =
                    if (info.remoteVersion.isNotEmpty()) "有新版本 ${info.remoteVersion}" else "有新版本"
                binding.tvUpgradeHint.setTextColor(colors.accentOrange)
            }
            else -> {
                binding.tvUpgradeHint.text = "已是最新"
                binding.tvUpgradeHint.setTextColor(colors.textDim)
            }
        }
    }
}
