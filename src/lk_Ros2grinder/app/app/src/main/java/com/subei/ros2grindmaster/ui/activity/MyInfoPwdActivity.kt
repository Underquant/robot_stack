package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.widget.Button
import android.widget.EditText
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import com.subei.sbtools.commonUi.ToastUtils
import kotlinx.coroutines.launch

class MyInfoPwdActivity : BaseActivity() {

    private lateinit var etOldPwd: EditText
    private lateinit var etNewPwd: EditText
    private lateinit var etConfirmPwd: EditText
    private lateinit var btnSubmit: Button

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_info_pwd)

        setupTopBar("密码修改")

        etOldPwd = findViewById(R.id.etOldPwd)
        etNewPwd = findViewById(R.id.etNewPwd)
        etConfirmPwd = findViewById(R.id.etConfirmPwd)
        btnSubmit = findViewById(R.id.btnPwdSubmit)

        btnSubmit.setOnClickListener { changePassword() }
        playEntryAnimation()
    }

    private fun changePassword() {
        val oldPwd = etOldPwd.text.toString()
        val newPwd = etNewPwd.text.toString()
        val confirmPwd = etConfirmPwd.text.toString()

        // 校验
        if (oldPwd.isEmpty()) {
            ToastUtils.showShort(this, "请输入旧密码")
            etOldPwd.requestFocus()
            return
        }
        if (newPwd.isEmpty()) {
            ToastUtils.showShort(this, "请输入新密码")
            etNewPwd.requestFocus()
            return
        }
        if (newPwd.length < 6) {
            ToastUtils.showShort(this, "新密码长度至少 6 位")
            etNewPwd.requestFocus()
            return
        }
        if (newPwd != confirmPwd) {
            ToastUtils.showShort(this, "两次输入的新密码不一致")
            etConfirmPwd.requestFocus()
            return
        }
        if (oldPwd == newPwd) {
            ToastUtils.showShort(this, "新密码不能与旧密码相同")
            return
        }

        val api = RobotManager.apiClient ?: run {
            ToastUtils.showShort(this, "网络未连接")
            return
        }

        btnSubmit.isEnabled = false
        btnSubmit.text = "提交中..."

        lifecycleScope.launch {
            try {
                val result = api.changePassword(oldPwd, newPwd)
                if (result is ApiResult.Success) {
                    ToastUtils.showShort(this@MyInfoPwdActivity, "密码修改成功")
                    finish()
                } else {
                    ToastUtils.showShort(this@MyInfoPwdActivity, (result as? ApiResult.Error)?.message ?: "修改失败")
                }
            } catch (e: Exception) {
                ToastUtils.showShort(this@MyInfoPwdActivity, "网络错误: ${e.message}")
            } finally {
                btnSubmit.isEnabled = true
                btnSubmit.text = "确认修改"
            }
        }
    }
}
