package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import com.subei.sbtools.commonUi.ToastUtils
import kotlinx.coroutines.launch

/**
 * 我的信息 — 只读展示当前账号（用户名 / 昵称 / 角色 / 创建时间）。
 *
 * 账号信息不可在本页修改；改密码请走「个人中心 → 修改密码」。
 */
class MyInfoActivity : BaseActivity() {

    private lateinit var tvUsername: TextView
    private lateinit var tvNickname: TextView
    private lateinit var tvRole: TextView
    private lateinit var tvCreatedAt: TextView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_info)

        setupTopBar("我的信息")

        tvUsername = findViewById(R.id.tvMyInfoUsername)
        tvNickname = findViewById(R.id.tvMyInfoNickname)
        tvRole = findViewById(R.id.tvMyInfoRole)
        tvCreatedAt = findViewById(R.id.tvMyInfoCreatedAt)

        loadUserInfo()
        playEntryAnimation()
    }

    private fun loadUserInfo() {
        val api = RobotManager.apiClient ?: return
        lifecycleScope.launch {
            when (val apiResult = api.fetchCurrentUser()) {
                is ApiResult.Success -> {
                    val user = apiResult.data
                    tvUsername.text = user.username
                    tvNickname.text = user.nickname
                    tvRole.text = when (user.role) {
                        1 -> "管理员" // UI 显示用硬编码中文字符串
                        2 -> "操作员" // UI 显示用硬编码中文字符串
                        3 -> "只读"   // UI 显示用硬编码中文字符串
                        else -> "未知"
                    }
                    tvCreatedAt.text = user.createdAt.ifEmpty { "-" }
                }
                is ApiResult.Error -> {
                    ToastUtils.showShort(this@MyInfoActivity, apiResult.message)
                }
            }
        }
    }
}
