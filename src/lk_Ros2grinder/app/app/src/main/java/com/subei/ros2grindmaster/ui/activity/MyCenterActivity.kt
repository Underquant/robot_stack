package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import android.content.Intent
import android.os.Bundle
import android.view.View
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.ui.MySplashActivity
import com.subei.ros2grindmaster.widget.manager.ManagementGate
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.TokenManager
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import kotlinx.coroutines.launch

/**
 * 个人中心 —— 「我的信息 / 修改密码 / 退出登录」三个入口的聚合页。
 *
 * 横屏主入口（研磨机侧边栏）没有「我的」页，统一从设置页的「个人中心」进来。
 */
class MyCenterActivity : BaseActivity() {

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_center)

        setupTopBar("个人中心")

        findViewById<View>(R.id.itemMyCenterInfo).setOnClickListener {
            startActivity(Intent(this, MyInfoActivity::class.java))
        }
        findViewById<View>(R.id.itemMyCenterPwd).setOnClickListener {
            startActivity(Intent(this, MyInfoPwdActivity::class.java))
        }
        findViewById<View>(R.id.itemMyCenterLogout).setOnClickListener {
            confirmLogout()
        }

        playEntryAnimation()
    }

    /** 退出登录前二次确认，避免误触 */
    private fun confirmLogout() {
        SbConfirmDialog.show(
            context = this,
            title = "退出登录",
            message = "确定要退出当前账号吗？退出后需重新登录。",
            confirmText = "退出",
            danger = true
        ) { performLogout() }
    }

    /** 断开连接并清理会话 → 清空令牌 → 回到登录流程 */
    private fun performLogout() {
        // 先在 token 仍有效、连接未断时通知后端记一条退出日志（无状态接口，失败不阻断退出）
        lifecycleScope.launch {
            runCatching { RobotManager.apiClient?.logout() }
            RobotManager.onLogout()
            ManagementGate.reset()
            TokenManager.clear()
            startActivity(Intent(this@MyCenterActivity, MySplashActivity::class.java).apply {
                flags = Intent.FLAG_ACTIVITY_NEW_TASK or Intent.FLAG_ACTIVITY_CLEAR_TASK
            })
            finish()
        }
    }
}
