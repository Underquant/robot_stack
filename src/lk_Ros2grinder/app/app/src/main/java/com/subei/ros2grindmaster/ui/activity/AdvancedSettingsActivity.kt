package com.subei.ros2grindmaster.ui.activity

import android.content.Context
import android.content.Intent
import android.os.Bundle
import android.view.View
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.network.websocket.CommLogPref
import com.subei.ros2grindmaster.widget.common.SbSwitchView
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast

/**
 * 高级设置页 —— 需管理口令才能进入（入口在设置页，口令校验由 ManagementGate 完成，本页不再重复校验）。
 *
 * 集中四项需授权的设备维护功能：
 *  - 参数设置（GrinderParamsActivity，工艺 / 系统 / 导航 / 算法参数，保存即下发车机）
 *  - 设备配置（DeviceConfigActivity）
 *  - 雷达纠偏标定（LidarCalibActivity）
 *  - 通信报文日志开关（CommLogPref，本页内直接切换）
 */
class AdvancedSettingsActivity : BaseActivity() {

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_advanced_settings)
        setupTopBar("高级设置")

        // 参数设置：工艺 / 系统 / 导航 / 算法参数页，保存会重启对应 ROS 节点，故放进需口令的高级设置
        findViewById<View>(R.id.itemParams).setOnClickListener {
            startActivity(Intent(this, GrinderParamsActivity::class.java))
        }
        findViewById<View>(R.id.itemDeviceConfig).setOnClickListener {
            DeviceConfigActivity.start(this)
        }
        findViewById<View>(R.id.itemLidarCalib).setOnClickListener {
            LidarCalibActivity.start(this)
        }

        // 通信报文日志开关：整行可点、右侧 Switch 跟随；切换即生效并持久化
        val switch = findViewById<SbSwitchView>(R.id.switchWsPayloadLog)
        switch.isChecked = CommLogPref.verbosePayload
        // Switch 本身不接收点击（android:clickable=false），由整行统一处理，避免双触发
        findViewById<View>(R.id.itemWsPayloadLog).setOnClickListener {
            val next = !CommLogPref.verbosePayload
            CommLogPref.set(next)
            switch.isChecked = next
            CommonToast.show(this, if (next) "已开启报文日志：将打印完整收发内容" else "已关闭报文日志：只打印长度摘要")
        }
    }

    companion object {
        fun start(context: Context) {
            context.startActivity(Intent(context, AdvancedSettingsActivity::class.java))
        }
    }
}
