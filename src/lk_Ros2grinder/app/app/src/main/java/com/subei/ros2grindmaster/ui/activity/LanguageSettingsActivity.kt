package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.view.View
import android.widget.RadioButton
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.sbtools.commonUi.ToastUtils
import kotlinx.coroutines.launch

/**
 * 语言设置页（需求 6.2）
 *
 * 后端无 i18n，仅做参数存取：
 * - 读取: GET /api/v1/config/params 全量中的 system_language 当前值（读取失败时默认选中"中文"）
 * - 保存: PUT /api/v1/config/params/{group_key}，body {"values": {"system_language": "zh"|"en"}}
 */
class LanguageSettingsActivity : BaseActivity() {

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_language_settings)

        setupTopBar("语言设置")

        findViewById<View>(R.id.rowZh).setOnClickListener { selectLanguage("zh") }
        findViewById<View>(R.id.rowEn).setOnClickListener { selectLanguage("en") }

        loadCurrentLanguage()
    }

    // ───────────────────────────────────────────────
    // 读取当前语言（失败静默，默认中文）
    // ───────────────────────────────────────────────

    private fun loadCurrentLanguage() {
        lifecycleScope.launch {
            try {
                val api = RobotManager.apiClient ?: return@launch
                when (val result = api.fetchParams()) {
                    is ApiResult.Success -> {
                        val value = result.data?.values?.get(LANGUAGE_GROUP_KEY)?.get(KEY_LANGUAGE)
                        selectLanguage(if (value == "en") "en" else "zh", save = false)
                    }
                    is ApiResult.Error -> { /* 读取失败保持默认中文 */ }
                }
            } catch (e: Exception) {
                // 读取失败保持默认中文
            }
        }
    }

    // ───────────────────────────────────────────────
    // 选择 / 保存
    // ───────────────────────────────────────────────

    private fun selectLanguage(lang: String, save: Boolean = true) {
        findViewById<RadioButton>(R.id.rbZh).isChecked = lang == "zh"
        findViewById<RadioButton>(R.id.rbEn).isChecked = lang == "en"
        if (save) saveLanguage(lang)
    }

    private fun saveLanguage(lang: String) {
        lifecycleScope.launch {
            try {
                val api = RobotManager.apiClient
                if (api == null) {
                    ToastUtils.showShort(this@LanguageSettingsActivity, "未连接机器人")
                    return@launch
                }
                when (val result = api.saveGroupParams(LANGUAGE_GROUP_KEY, mapOf(KEY_LANGUAGE to lang))) {
                    is ApiResult.Success -> ToastUtils.showShort(this@LanguageSettingsActivity, "语言设置已保存")
                    is ApiResult.Error -> ToastUtils.showShort(this@LanguageSettingsActivity, result.message)
                }
            } catch (e: Exception) {
                ToastUtils.showShort(this@LanguageSettingsActivity, "保存失败: ${e.message}")
            }
        }
    }

    companion object {
        /** 后端参数分组 key（研磨机 1.3.1） */
        private const val LANGUAGE_GROUP_KEY = "grinder_1_3_1"
        private const val KEY_LANGUAGE = "system_language"
    }
}
