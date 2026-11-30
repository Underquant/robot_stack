package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.view.View
import android.widget.EditText
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.dialog.orThrow
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import com.subei.sbtools.commonUi.BottomSheetUtils
import kotlinx.coroutines.launch

class MyUserAddActivity : BaseActivity() {

    private lateinit var etUsername: EditText
    private lateinit var etPassword: EditText
    private lateinit var etNickname: EditText
    private lateinit var tvSelectedRole: TextView
    private var selectedRole = 2 // 默认操作员

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_user_add)

        setupTopBar("添加用户")

        etUsername = findViewById(R.id.etFormUsername)
        etPassword = findViewById(R.id.etFormPassword)
        etNickname = findViewById(R.id.etFormNickname)
        tvSelectedRole = findViewById(R.id.tvSelectedRole)

        // 角色选择
        val roleItems = listOf("管理员", "操作员", "只读")
        findViewById<View>(R.id.roleSelector).setOnClickListener {
            BottomSheetUtils.showList(this, "选择角色", roleItems) { _, text ->
                selectedRole = when (text) {
                    "管理员" -> 1
                    "操作员" -> 2
                    else -> 3
                }
                tvSelectedRole.text = text
            }
        }

        // 保存
        findViewById<View>(R.id.btnSave).setOnClickListener {
            val username = etUsername.text.toString().trim()
            val password = etPassword.text.toString().trim()
            if (username.isEmpty() || password.isEmpty()) return@setOnClickListener
            if (password.length < 6) {
                CommonToast.show(this, "密码长度至少 6 位")
                return@setOnClickListener
            }
            val nickname = etNickname.text.toString().trim()

            lifecycleScope.launch {
                val ok = this@MyUserAddActivity.guardedOperation(
                    loadingMsg = "添加用户中...",
                    okText = "用户「$username」已添加",
                    actionName = "新增用户",
                ) {
                    RobotManager.apiClient?.createUser(username, password, nickname, selectedRole).orThrow()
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
