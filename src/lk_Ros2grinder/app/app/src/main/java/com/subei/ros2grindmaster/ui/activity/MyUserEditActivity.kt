package com.subei.ros2grindmaster.ui.activity

import android.os.Build
import android.os.Bundle
import android.view.View
import android.widget.EditText
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.UserInfo
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.dialog.orThrow
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import com.subei.sbtools.commonUi.BottomSheetUtils
import kotlinx.coroutines.launch

class MyUserEditActivity : BaseActivity() {

    companion object {
        const val EXTRA_USER = "user"
    }

    private lateinit var etUsername: EditText
    private lateinit var etPassword: EditText
    private lateinit var etNickname: EditText
    private lateinit var tvSelectedRole: TextView
    private var selectedRole = 2
    private lateinit var user: UserInfo

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_user_edit)

        @Suppress("DEPRECATION")
        val extra: UserInfo? = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            intent.getSerializableExtra(EXTRA_USER, UserInfo::class.java)
        } else {
            intent.getSerializableExtra(EXTRA_USER) as? UserInfo
        }
        user = extra ?: run {
            CommonToast.show(this, "用户数据缺失")
            finish()
            return
        }

        setupTopBar("编辑用户")

        etUsername = findViewById(R.id.etFormUsername)
        etPassword = findViewById(R.id.etFormPassword)
        etNickname = findViewById(R.id.etFormNickname)
        tvSelectedRole = findViewById(R.id.tvSelectedRole)

        etUsername.setText(user.username)
        etUsername.isEnabled = false
        etNickname.setText(user.nickname)
        selectedRole = user.role
        tvSelectedRole.text = when (selectedRole) {
            1 -> "管理员" // UI 显示用硬编码中文字符串
            2 -> "操作员" // UI 显示用硬编码中文字符串
            else -> "只读" // UI 显示用硬编码中文字符串
        }

        val roleItems = listOf("管理员", "操作员", "只读") // UI 显示用硬编码中文字符串
        findViewById<View>(R.id.roleSelector).setOnClickListener {
            BottomSheetUtils.showList(this, "选择角色", roleItems) { _, text -> // "选择角色" UI 显示用硬编码中文字符串
                selectedRole = when (text) {
                    "管理员" -> 1
                    "操作员" -> 2
                    else -> 3
                }
                tvSelectedRole.text = text
            }
        }

        findViewById<View>(R.id.btnSave).setOnClickListener {
            val nickname = etNickname.text.toString().trim()
            val password = etPassword.text.toString().trim()

            if (password.isNotEmpty() && password.length < 6) {
                CommonToast.show(this, "密码长度至少 6 位")
                return@setOnClickListener
            }

            val data = mutableMapOf<String, Any>()
            if (nickname.isNotEmpty()) data["nickname"] = nickname
            data["role"] = selectedRole
            if (password.isNotEmpty()) data["password"] = password

            lifecycleScope.launch {
                val ok = this@MyUserEditActivity.guardedOperation(
                    loadingMsg = "保存中...",
                    okText = "用户已更新",
                    actionName = "修改用户",
                ) {
                    RobotManager.apiClient?.updateUser(user.id, data).orThrow()
                }
                if (ok) {
                    setResult(RESULT_OK)
                    finish()
                }
            }
        }
        playEntryAnimation()
    }

}
