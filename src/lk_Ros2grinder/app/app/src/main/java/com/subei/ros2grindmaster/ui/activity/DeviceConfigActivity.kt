package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import android.app.AlertDialog
import android.content.Context
import android.content.Intent
import android.os.Bundle
import android.view.View
import android.widget.EditText
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.DeviceOptionsData
import com.subei.ros2grindmaster.data.model.ParamOption
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.manager.RobotManager
import kotlinx.coroutines.launch

/**
 * 设备配置页 —— 机器型号 / 雷达类型 / 雷达网口 / 控制板串口号 / 波特率 集中配置。
 *
 * 五项分两条写入链：
 *  - 机器型号（robot_type）、雷达类型（lidar_type）：走 /api/v1/robot/type、/lidar-type
 *    专用接口（此前无任何 App 入口）。二者的改动机型需重启主控才端到端生效，故保存后弹
 *    「立即重启 / 稍后」；页面另提供独立的「重启主控」按钮供稍后重启。
 *  - 雷达网口（grinder_1_5_2.lidar_net_iface）、控制板串口号与波特率（grinder_1_3_7.*）：
 *    仍是普通参数项，走既有 saveGroupParams（保存即下发并重启对应节点）。
 *
 * 现值与候选项一次从 /api/v1/robot/device-options 读全（选项与参数页同源）。
 */
class DeviceConfigActivity : BaseActivity() {

    private lateinit var tvRobotType: TextView
    private lateinit var tvLidarType: TextView
    private lateinit var tvLidarNetIface: TextView
    private lateinit var etSerialPort: EditText
    private lateinit var tvBaud: TextView
    private lateinit var tvVersion: TextView

    /** 服务端现值与候选项（保存时据此算差异） */
    private var options: DeviceOptionsData? = null

    // 用户当前选择（未保存前只在本地）
    private var selRobotType = ""
    private var selLidarType = ""
    private var selLidarNetIface = "auto"
    private var selBaud = 19200

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_device_config)
        setupTopBar("设备配置")

        tvRobotType = findViewById(R.id.tvRobotType)
        tvLidarType = findViewById(R.id.tvLidarType)
        tvLidarNetIface = findViewById(R.id.tvLidarNetIface)
        etSerialPort = findViewById(R.id.etSerialPort)
        tvBaud = findViewById(R.id.tvBaud)
        tvVersion = findViewById(R.id.tvDeviceConfigVersion)

        findViewById<View>(R.id.rowRobotType).setOnClickListener { pickModel() }
        findViewById<View>(R.id.rowLidarType).setOnClickListener { pickLidar() }
        findViewById<View>(R.id.rowLidarNetIface).setOnClickListener { pickIface() }
        findViewById<View>(R.id.rowSerialPort).setOnClickListener { pickSerial() }
        findViewById<View>(R.id.rowBaud).setOnClickListener { pickBaud() }
        findViewById<View>(R.id.btnSave).setOnClickListener { save() }
        findViewById<View>(R.id.btnRestart).setOnClickListener { confirmRestart() }

        loadOptions()
    }

    // ═══════════════════════════════════════════
    //  读取
    // ═══════════════════════════════════════════

    private fun loadOptions() {
        val client = RobotManager.apiClient
        if (client == null) {
            CommonToast.show(this, "还没有连上机器人，请返回上一页重新连接")
            return
        }
        lifecycleScope.launch {
            when (val r = client.fetchDeviceOptions()) {
                is ApiResult.Success -> applyOptions(r.data)
                is ApiResult.Error ->
                    ActionFailDialog.show(this@DeviceConfigActivity, r.message, title = "读取失败")
            }
        }
    }

    private fun applyOptions(d: DeviceOptionsData) {
        options = d
        selRobotType = d.robotType
        selLidarType = d.lidarType
        selLidarNetIface = d.lidarNetIface
        selBaud = d.chassisSerialBaud

        tvRobotType.text = labelOf(d.models, d.robotType)
        tvLidarType.text = labelOf(d.lidars, d.lidarType)
        tvLidarNetIface.text = labelOf(d.lidarNetIfaceOptions, d.lidarNetIface)
        etSerialPort.setText(d.chassisSerialPort)
        tvBaud.text = baudLabel(d.baudOptions, d.chassisSerialBaud)
        tvVersion.text = "主控版本 ${d.version}"
    }

    // ═══════════════════════════════════════════
    //  选择对话框
    // ═══════════════════════════════════════════

    private fun pickModel() {
        val d = options ?: return
        val labels = d.models.map { it.label }.toTypedArray()
        val checked = d.models.indexOfFirst { it.value?.toString() == selRobotType }
        showSingleChoice("机器型号", labels, checked) { i ->
            selRobotType = d.models[i].value?.toString() ?: selRobotType
            tvRobotType.text = d.models[i].label
        }
    }

    private fun pickLidar() {
        val d = options ?: return
        val labels = d.lidars.map { it.label }.toTypedArray()
        val checked = d.lidars.indexOfFirst { it.value?.toString() == selLidarType }
        showSingleChoice("雷达类型", labels, checked) { i ->
            selLidarType = d.lidars[i].value?.toString() ?: selLidarType
            tvLidarType.text = d.lidars[i].label
        }
    }

    private fun pickIface() {
        val d = options ?: return
        val labels = d.lidarNetIfaceOptions.map { it.label }.toTypedArray()
        val checked = d.lidarNetIfaceOptions.indexOfFirst { it.value?.toString() == selLidarNetIface }
        showSingleChoice("雷达网口", labels, checked) { i ->
            selLidarNetIface = d.lidarNetIfaceOptions[i].value?.toString() ?: selLidarNetIface
            tvLidarNetIface.text = d.lidarNetIfaceOptions[i].label
        }
    }

    private fun pickBaud() {
        val d = options ?: return
        val labels = d.baudOptions.map { it.label }.toTypedArray()
        val checked = d.baudOptions.indexOfFirst { (it.value as? Number)?.toInt() == selBaud }
        showSingleChoice("波特率", labels, checked) { i ->
            selBaud = (d.baudOptions[i].value as? Number)?.toInt() ?: selBaud
            tvBaud.text = d.baudOptions[i].label
        }
    }

    /** 控制板串口号：从后端检测到的串口里选（输入框仍可手填） */
    private fun pickSerial() {
        val d = options ?: return
        val cur = etSerialPort.text.toString().trim()
        // 候选项 = 后端检测到的串口；当前值若不在其中，一并带上（保证现有值可被选中）
        val values = d.chassisSerialPortOptions.mapNotNull { it.value?.toString() }.toMutableList()
        if (cur.isNotEmpty() && cur !in values) values.add(0, cur)
        if (values.isEmpty()) {
            CommonToast.show(this, "未检测到串口设备，可直接手动输入")
            return
        }
        showSingleChoice("控制板串口号", values.toTypedArray(), values.indexOf(cur)) { i ->
            etSerialPort.setText(values[i])
        }
    }

    private fun showSingleChoice(title: String, labels: Array<String>, checked: Int, onPick: (Int) -> Unit) {
        AlertDialog.Builder(this)
            .setTitle(title)
            .setSingleChoiceItems(labels, checked) { dialog, which ->
                onPick(which)
                dialog.dismiss()
            }
            .setNegativeButton("取消", null)
            .show()
    }

    // ═══════════════════════════════════════════
    //  保存
    // ═══════════════════════════════════════════

    private fun save() {
        val o = options
        if (o == null) {
            CommonToast.show(this, "还没读取到设备配置，请稍候重试")
            return
        }
        val portText = etSerialPort.text.toString().trim()

        // 雷达网口 → grinder_1_5_2；串口 / 波特率 → grinder_1_3_7
        val grpLidarHw = mutableMapOf<String, Any>()
        if (selLidarNetIface != o.lidarNetIface) {
            grpLidarHw["lidar_net_iface"] = selLidarNetIface
        }
        val grpRemote = mutableMapOf<String, Any>()
        if (portText != o.chassisSerialPort) {
            if (portText.isEmpty()) {
                CommonToast.show(this, "控制板串口号不能为空")
                return
            }
            grpRemote["chassis_serial_port"] = portText
        }
        if (selBaud != o.chassisSerialBaud) {
            grpRemote["chassis_serial_baud"] = selBaud
        }
        val typeChanged = selRobotType != o.robotType
        val lidarChanged = selLidarType != o.lidarType

        if (grpLidarHw.isEmpty() && grpRemote.isEmpty() && !typeChanged && !lidarChanged) {
            CommonToast.show(this, "没有需要保存的改动")
            return
        }

        val client = RobotManager.apiClient
        if (client == null) {
            CommonToast.show(this, "还没有连上机器人，请返回上一页重新连接")
            return
        }
        setBusy(true)
        lifecycleScope.launch {
            var restartRequired = false
            try {
                // ① 先下发参数项（网口 / 串口 / 波特率，保存即生效）
                if (grpLidarHw.isNotEmpty()) {
                    val r = client.saveGroupParams(GROUP_LIDAR_HW, grpLidarHw)
                    if (r is ApiResult.Error) {
                        ActionFailDialog.show(this@DeviceConfigActivity, r.message, title = "保存失败")
                        return@launch
                    }
                }
                if (grpRemote.isNotEmpty()) {
                    val r = client.saveGroupParams(GROUP_REMOTE, grpRemote)
                    if (r is ApiResult.Error) {
                        ActionFailDialog.show(this@DeviceConfigActivity, r.message, title = "保存失败")
                        return@launch
                    }
                }
                // ② 再切机型 / 雷达类型（点云主题变 / 换驱动均需重启主控）
                if (typeChanged) {
                    when (val r = client.setRobotType(selRobotType)) {
                        is ApiResult.Success -> if (r.data.restartRequired) restartRequired = true
                        is ApiResult.Error -> {
                            ActionFailDialog.show(this@DeviceConfigActivity, r.message, title = "切换机型失败")
                            return@launch
                        }
                    }
                }
                if (lidarChanged) {
                    when (val r = client.setLidarType(selLidarType)) {
                        is ApiResult.Success -> if (r.data.changed) restartRequired = true
                        is ApiResult.Error -> {
                            ActionFailDialog.show(this@DeviceConfigActivity, r.message, title = "切换雷达类型失败")
                            return@launch
                        }
                    }
                }
            } finally {
                setBusy(false)
            }

            loadOptions()
            if (restartRequired) {
                promptRestart()
            } else {
                CommonToast.show(this@DeviceConfigActivity, "已保存")
            }
        }
    }

    // ═══════════════════════════════════════════
    //  重启主控
    // ═══════════════════════════════════════════

    private fun promptRestart() {
        SbConfirmDialog.show(
            context = this,
            title = "需要重启主控",
            message = "机型 / 雷达类型的改动需重启主控（约 30 秒）才能端到端生效。是否现在重启？",
            confirmText = "立即重启",
            cancelText = "稍后",
            danger = true
        ) { doRestart() }
    }

    private fun confirmRestart() {
        SbConfirmDialog.show(
            context = this,
            title = "重启主控",
            message = "将重启主控服务（约 30 秒），期间与车机的连接会短暂断开。确定继续吗？",
            confirmText = "重启",
            danger = true
        ) { doRestart() }
    }

    private fun doRestart() {
        val client = RobotManager.apiClient
        if (client == null) {
            CommonToast.show(this, "还没有连上机器人，请返回上一页重新连接")
            return
        }
        setBusy(true)
        lifecycleScope.launch {
            try {
                when (val r = client.restartController()) {
                    is ApiResult.Success ->
                        CommonToast.show(this@DeviceConfigActivity, "主控正在重启，请稍候重连")
                    is ApiResult.Error ->
                        ActionFailDialog.show(this@DeviceConfigActivity, r.message, title = "重启失败")
                }
            } finally {
                setBusy(false)
            }
        }
    }

    // ═══════════════════════════════════════════
    //  工具
    // ═══════════════════════════════════════════

    private fun setBusy(busy: Boolean) {
        findViewById<View>(R.id.btnSave).isEnabled = !busy
        findViewById<View>(R.id.btnRestart).isEnabled = !busy
        etSerialPort.isEnabled = !busy
    }

    /** 选项表里按值取标签，找不到回退原值 */
    private fun labelOf(list: List<ParamOption>, value: String): String =
        list.firstOrNull { it.value?.toString() == value }?.label ?: value

    /** 波特率选项值为数字（Gson 反序列化为 Double），按整数比较取标签 */
    private fun baudLabel(list: List<ParamOption>, baud: Int): String =
        list.firstOrNull { (it.value as? Number)?.toInt() == baud }?.label ?: baud.toString()

    companion object {
        private const val GROUP_LIDAR_HW = "grinder_1_5_2"   // 雷达硬件设置（含雷达网口）
        private const val GROUP_REMOTE = "grinder_1_3_7"     // 通讯设置（底盘串口 / 波特率）

        fun start(context: Context) {
            context.startActivity(Intent(context, DeviceConfigActivity::class.java))
        }
    }
}
