package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.common.MetricRowView
import android.app.Dialog
import android.content.Context
import android.content.Intent
import android.os.Bundle
import android.view.LayoutInflater
import android.view.View
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.WifiNetwork
import com.subei.ros2grindmaster.data.model.WifiStaInfo
import com.subei.ros2grindmaster.data.model.WifiStatusData
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.common.SbSwitchView
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.createLoadingDialog
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.sbtools.common.LogUtils
import kotlinx.coroutines.launch

/**
 * 网络连接 — 配置车机上行 WiFi（现场热点）。
 *
 * 车机无线是 AP + STA 并发：平板连的是车机热点（wlan0），本页配置的是车机自己去连现场
 * WiFi 的 wlan1，两者互不影响，因此在本页操作不会把平板踢下线。
 *
 * 数据与操作全部走后端 /api/v1/system/wifi/ 系列接口（nmcli 需要 root 授权，App 不直连系统）。
 */
class WifiSettingsActivity : BaseActivity() {

    private lateinit var tvUplinkValueRow: MetricRowView
    private lateinit var tvApValueRow: MetricRowView
    private lateinit var tvStaValueRow: MetricRowView
    private lateinit var llStaActions: View
    private lateinit var btnDisconnect: TextView
    private lateinit var btnForget: TextView
    private lateinit var btnPrefAuto: TextView
    private lateinit var btnPrefWifi: TextView
    private lateinit var btnPref4g: TextView
    private lateinit var btnScan: TextView
    private lateinit var tvScanHint: TextView
    private lateinit var llNetworks: LinearLayout
    private lateinit var etSsid: EditText
    private lateinit var etPassword: EditText
    private lateinit var switchHidden: SbSwitchView
    private lateinit var btnManualConnect: TextView

    /** 当前现场 WiFi 状态：断开/删除时要知道连的是哪个 SSID */
    private var sta: WifiStaInfo? = null

    /** 当前手动出网策略：auto / wifi / 4g */
    private var uplinkPref: String = "auto"

    private val inflater by lazy { LayoutInflater.from(this) }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_wifi_settings)
        setupTopBar("网络连接")
        findViewById<View>(R.id.btnRefresh).apply {
            visibility = View.VISIBLE
            setOnClickListener { refreshAll() }
        }

        tvUplinkValueRow = findViewById(R.id.tvUplinkValueRow)
        tvApValueRow = findViewById(R.id.tvApValueRow)
        tvStaValueRow = findViewById(R.id.tvStaValueRow)
        llStaActions = findViewById(R.id.llStaActions)
        btnDisconnect = findViewById(R.id.btnDisconnect)
        btnForget = findViewById(R.id.btnForget)
        btnPrefAuto = findViewById(R.id.btnPrefAuto)
        btnPrefWifi = findViewById(R.id.btnPrefWifi)
        btnPref4g = findViewById(R.id.btnPref4g)
        btnScan = findViewById(R.id.btnScan)
        tvScanHint = findViewById(R.id.tvScanHint)
        llNetworks = findViewById(R.id.llNetworks)
        etSsid = findViewById(R.id.etSsid)
        etPassword = findViewById(R.id.etPassword)
        switchHidden = findViewById(R.id.switchHidden)
        btnManualConnect = findViewById(R.id.btnManualConnect)

        btnScan.setOnClickListener { scan() }
        btnManualConnect.setOnClickListener { manualConnect() }
        btnDisconnect.setOnClickListener { confirmDisconnect(forget = false) }
        btnForget.setOnClickListener { confirmDisconnect(forget = true) }
        btnPrefAuto.setOnClickListener { setUplinkPref("auto") }
        btnPrefWifi.setOnClickListener { setUplinkPref("wifi") }
        btnPref4g.setOnClickListener { setUplinkPref("4g") }
    }

    override fun onResume() {
        super.onResume()
        loadStatus()
    }

    private fun refreshAll() {
        loadStatus()
        scan()
    }

    // ═══════════════════════════════════════════
    //  当前网络状态
    // ═══════════════════════════════════════════

    private fun loadStatus() {
        tvUplinkValueRow.text = "读取中…"
        tvApValueRow.text = ""
        tvStaValueRow.text = ""
        lifecycleScope.launch {
            val client = RobotManager.apiClient
            if (client == null) {
                showStatusUnavailable("还没有连上机器人，请返回上一页重新连接")
                return@launch
            }
            when (val result = client.fetchWifiStatus()) {
                is ApiResult.Success -> renderStatus(result.data)
                is ApiResult.Error -> {
                    LogUtils.w("WifiSettings", "读取网络状态失败: ${result.message}")
                    showStatusUnavailable("读取失败（${result.message}）")
                }
            }
        }
    }

    private fun showStatusUnavailable(message: String) {
        tvUplinkValueRow.text = message
        sta = null
        llStaActions.visibility = View.GONE
    }

    private fun renderStatus(data: WifiStatusData) {
        val colors = ThemeManager.currentColors

        val uplink = data.uplink
        tvUplinkValueRow.text = buildString {
            append(uplink.label)
            if (uplink.iface.isNotBlank()) {
                append("（").append(uplink.iface)
                if (uplink.gateway.isNotBlank()) append(" · 网关 ").append(uplink.gateway)
                append("）")
            }
        }
        tvUplinkValueRow.setValueColor(if (uplink.kind == "none") colors.accentYellow else colors.textPrimary)

        tvApValueRow.text = buildString {
            append(data.ap.ssid.ifBlank { "未启用" })
            if (data.ap.address.isNotBlank()) append(" · ").append(data.ap.address)
        }

        val staInfo = data.sta
        sta = staInfo
        tvStaValueRow.text = if (staInfo.active && staInfo.ssid.isNotBlank()) buildString {
            append(staInfo.ssid)
            if (staInfo.address.isNotBlank()) append(" · ").append(staInfo.address)
            if (staInfo.signal != 0) append(" · 信号 ").append(staInfo.signal).append(" dBm")
            if (staInfo.rate.isNotBlank()) append(" · ").append(staInfo.rate)
        } else {
            "未连接"
        }
        tvStaValueRow.setValueColor(if (staInfo.active) colors.accentGreen else colors.textDim)

        llStaActions.visibility = if (staInfo.active) View.VISIBLE else View.GONE

        uplinkPref = data.uplinkPref
        renderUplinkPref()
    }

    /** 刷新三个出网策略按钮的选中态 */
    private fun renderUplinkPref() {
        val tv = android.util.TypedValue()
        theme.resolveAttribute(R.attr.sb_text_on_primary, tv, true)
        val onPrimary = tv.data
        val colors = ThemeManager.currentColors
        listOf(
            btnPrefAuto to "auto",
            btnPrefWifi to "wifi",
            btnPref4g to "4g"
        ).forEach { (btn, mode) ->
            val selected = uplinkPref == mode
            btn.setBackgroundResource(
                if (selected) R.drawable.bg_button_primary else R.drawable.bg_button_secondary
            )
            btn.setTextColor(if (selected) onPrimary else colors.textPrimary)
        }
    }

    /** 手动切换出网策略：只改车机默认路由，不动热点，平板不会掉线 */
    private fun setUplinkPref(mode: String) {
        if (uplinkPref == mode) return
        val client = RobotManager.apiClient
        if (client == null) {
            CommonToast.show(this, "还没有连上机器人，请返回上一页重新连接")
            return
        }
        val label = when (mode) {
            "wifi" -> "现场 WiFi"
            "4g" -> "4G"
            else -> "自动"
        }
        val progress = createLoadingDialog(this, "正在切换到$label…")
        runCatching { progress.show() }
        lifecycleScope.launch {
            when (val result = client.setWifiUplink(mode)) {
                is ApiResult.Success -> {
                    dismissQuietly(progress)
                    CommonToast.show(this@WifiSettingsActivity, "已切换为$label")
                    renderStatus(result.data)
                }
                is ApiResult.Error -> {
                    dismissQuietly(progress)
                    LogUtils.w("WifiSettings", "切换出网策略失败: ${result.message}")
                    CommonToast.show(this@WifiSettingsActivity, "切换失败（${result.message}）")
                }
            }
        }
    }

    // ═══════════════════════════════════════════
    //  扫描可用网络
    // ═══════════════════════════════════════════

    private fun scan() {
        btnScan.isEnabled = false
        btnScan.text = "扫描中…"
        tvScanHint.text = "正在扫描附近的 WiFi，请稍候…"
        llNetworks.removeAllViews()

        lifecycleScope.launch {
            val client = RobotManager.apiClient
            if (client == null) {
                resetScanButton()
                tvScanHint.text = "还没有连上机器人，请返回上一页重新连接"
                return@launch
            }
            when (val result = client.scanWifi()) {
                is ApiResult.Success -> {
                    resetScanButton()
                    renderNetworks(result.data.networks, result.data.message)
                }
                is ApiResult.Error -> {
                    LogUtils.w("WifiSettings", "扫描失败: ${result.message}")
                    resetScanButton()
                    tvScanHint.text = "扫描失败（${result.message}）"
                }
            }
        }
    }

    private fun resetScanButton() {
        btnScan.isEnabled = true
        btnScan.text = "扫描"
    }

    private fun renderNetworks(networks: List<WifiNetwork>, message: String) {
        llNetworks.removeAllViews()
        if (networks.isEmpty()) {
            tvScanHint.text = message.ifBlank { "没有搜到可用的 WiFi，可靠近热点后重试，或在下方手动填写" }
            return
        }
        tvScanHint.text = "共 ${networks.size} 个网络，点一下即可连接"
        networks.forEachIndexed { index, net ->
            val row = inflater.inflate(R.layout.item_wifi_network, llNetworks, false)
            row.findViewById<TextView>(R.id.tvSsid).text = net.ssid
            row.findViewById<TextView>(R.id.tvNetworkMeta).text = buildNetworkMeta(net)
            row.findViewById<TextView>(R.id.tvNetworkAction).apply {
                text = "连接"
                visibility = if (net.inUse) View.GONE else View.VISIBLE
            }
            if (index == networks.lastIndex) {
                row.findViewById<View>(R.id.dividerBottom).visibility = View.GONE
            }
            row.findViewById<View>(R.id.rowNetwork).setOnClickListener { onNetworkClick(net) }
            llNetworks.addView(row)
        }
    }

    private fun buildNetworkMeta(net: WifiNetwork): String = buildString {
        if (net.inUse) append("已连接 · ") else if (net.saved) append("已保存 · ")
        append(if (net.secure) net.security.ifBlank { "加密" } else "开放网络")
        append(" · 信号 ").append(net.signal)
    }

    private fun onNetworkClick(net: WifiNetwork) {
        when {
            net.inUse -> CommonToast.show(this, "${net.ssid} 已连接")
            net.secure -> askPasswordAndConnect(net.ssid)
            else -> connect(net.ssid, "")
        }
    }

    /** 加密网络：先问密码再连 */
    private fun askPasswordAndConnect(ssid: String) {
        val content = inflater.inflate(R.layout.dialog_wifi_password, null)
        content.findViewById<TextView>(R.id.tvPwdTarget).text = ssid
        val etPwd = content.findViewById<EditText>(R.id.etWifiPassword)
        CommonDialog.show(this) {
            title = "连接 WiFi"
            this.content = content
            confirmText = "连接"
            onConfirm = {
                val password = etPwd.text.toString()
                CommonDialog.dismiss()
                connect(ssid, password)
            }
        }
    }

    // ═══════════════════════════════════════════
    //  连接 / 断开
    // ═══════════════════════════════════════════

    private fun manualConnect() {
        val ssid = etSsid.text.toString().trim()
        val password = etPassword.text.toString()
        when {
            ssid.isEmpty() -> {
                CommonToast.show(this, "请输入 WiFi 名称")
                return
            }
            ssid.startsWith("-") -> {
                CommonToast.show(this, "WiFi 名称不能以 '-' 开头")
                return
            }
            Config.isHotspotSsid(ssid) -> {
                CommonToast.show(this, "不能连接本机设备热点")
                return
            }
            password.isNotEmpty() && (password.length < 8 || password.length > 63) -> {
                CommonToast.show(this, "密码需为 8~63 个字符（开放网络留空）")
                return
            }
        }
        connect(ssid, password, switchHidden.isChecked)
    }

    private fun connect(ssid: String, password: String, hidden: Boolean = false) {
        val progress = createLoadingDialog(this, "正在连接 $ssid…")
        runCatching { progress.show() }

        lifecycleScope.launch {
            val client = RobotManager.apiClient
            if (client == null) {
                dismissQuietly(progress)
                CommonToast.show(this@WifiSettingsActivity, "还没有连上机器人，请返回上一页重新连接")
                return@launch
            }
            when (val result = client.connectWifi(ssid, password, hidden)) {
                is ApiResult.Success -> {
                    dismissQuietly(progress)
                    renderStatus(result.data)
                    CommonToast.show(this@WifiSettingsActivity, "已连接 $ssid")
                }
                is ApiResult.Error -> {
                    dismissQuietly(progress)
                    LogUtils.w("WifiSettings", "连接 $ssid 失败: ${result.message}")
                    CommonToast.show(this@WifiSettingsActivity, "连接失败（${result.message}）")
                }
            }
        }
    }

    private fun confirmDisconnect(forget: Boolean) {
        val ssid = sta?.ssid.orEmpty()
        if (ssid.isBlank()) {
            CommonToast.show(this, "当前没有连接的现场 WiFi")
            return
        }
        val message = if (forget) {
            "将删除「$ssid」的保存配置，下次连接需重新输入密码。"
        } else {
            "将断开「$ssid」，车机将不能通过该 WiFi 出网（设备热点不受影响）。"
        }
        val content = inflater.inflate(R.layout.dialog_wifi_disconnect, null)
        content.findViewById<TextView>(R.id.tvWifiConfirmMsg).text = message
        CommonDialog.show(this) {
            title = if (forget) "删除 WiFi 配置" else "断开连接"
            this.content = content
            confirmText = if (forget) "删除" else "断开"
            onConfirm = {
                CommonDialog.dismiss()
                doDisconnect(ssid, forget)
            }
        }
    }

    private fun doDisconnect(ssid: String, forget: Boolean) {
        lifecycleScope.launch {
            val client = RobotManager.apiClient
            if (client == null) {
                CommonToast.show(this@WifiSettingsActivity, "还没有连上机器人，请返回上一页重新连接")
                return@launch
            }
            when (val result = client.disconnectWifi(ssid, forget)) {
                is ApiResult.Success -> {
                    renderStatus(result.data)
                    CommonToast.show(this@WifiSettingsActivity, if (forget) "已删除配置" else "已断开现场 WiFi")
                }
                is ApiResult.Error -> {
                    LogUtils.w("WifiSettings", "断开失败: ${result.message}")
                    CommonToast.show(this@WifiSettingsActivity, "操作失败（${result.message}）")
                }
            }
        }
    }

    private fun dismissQuietly(dialog: Dialog) {
        runCatching { dialog.dismiss() }
    }

    companion object {
        @JvmStatic
        fun start(context: Context) {
            context.startActivity(Intent(context, WifiSettingsActivity::class.java))
        }
    }
}
