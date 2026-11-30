package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import android.content.Context
import android.content.Intent
import android.os.Bundle
import android.view.Gravity
import android.view.View
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import androidx.lifecycle.lifecycleScope
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.RecyclerView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.SysLogErr
import com.subei.ros2grindmaster.data.model.SysLogErrItem
import com.subei.ros2grindmaster.ui.adapter.MyLogErrsAdapter
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.utils.TimeUtils
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.applyListEntrance
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import com.subei.ros2grindmaster.widget.util.visibleIf
import kotlinx.coroutines.launch

/**
 * 错误日志页面
 * 从后端 API 分页加载系统错误日志，支持按严重级别筛选和清空
 */
class MyLogErrsActivity : BaseActivity() {

    companion object {
        /** 启动错误日志页面 */
        fun start(context: Context) {
            context.startActivity(Intent(context, MyLogErrsActivity::class.java).apply {
                addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
            })
        }
    }

    private lateinit var recyclerView: RecyclerView
    private lateinit var emptyState: View
    private lateinit var errCount: TextView
    private lateinit var adapter: MyLogErrsAdapter

    /** 当前选中的筛选级别，null=全部 */
    private var currentLevel: String? = null

    /** 过滤筛选级别：null=全部 + 后端 level 值（UI 显示用硬编码中文字符串） */
    private val filterItems = listOf(
        null to "全部",
        "ERROR" to "错误",
        "WARN" to "警告",
        "INFO" to "提示"
    )

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_log_errs)

        setupTopBar("错误日志")

        adapter = MyLogErrsAdapter()
        recyclerView = findViewById(R.id.errRecyclerView)
        emptyState = findViewById(R.id.emptyState)

        // 隐藏刷新按钮（本页无需）
        findViewById<View>(R.id.btnRefresh).visibility = View.GONE

        // RecyclerView
        recyclerView.layoutManager = LinearLayoutManager(this)
        recyclerView.adapter = adapter
        recyclerView.applyListEntrance()

        // 日志数
        errCount = findViewById(R.id.errCount)

        // 清空
        findViewById<View>(R.id.clearErrsBtn).setOnClickListener {
            if (adapter.getCount() == 0) return@setOnClickListener
            SbConfirmDialog.show(
                context = this,
                title = "清空错误日志",
                message = "确定要清空服务端所有错误日志吗？",
                confirmText = "清空",
                danger = true
            ) { clearServerLogs() }
        }

        // 筛选标签
        val filterChips: LinearLayout = findViewById(R.id.filterChips)
        filterItems.forEachIndexed { index, (level, label) ->
            val chip = TextView(this).apply {
                text = label
                textSize = 12f
                setPadding(
                    resources.getDimensionPixelSize(R.dimen.spacing_md),
                    resources.getDimensionPixelSize(R.dimen.spacing_xs),
                    resources.getDimensionPixelSize(R.dimen.spacing_md),
                    resources.getDimensionPixelSize(R.dimen.spacing_sm)
                )
                gravity = Gravity.CENTER
                setTextColor(
                    if (level == null) ThemeManager.currentColors.accentCyan
                    else ThemeManager.currentColors.textDim
                )
                setBackgroundResource(R.drawable.chip_bg)
                alpha = if (level == null) 1f else 0.55f

                val chipLevel = level
                setOnClickListener {
                    filterChips.run {
                        for (i in 0 until childCount) {
                            val c = getChildAt(i) as? TextView ?: continue
                            val isActive = filterItems[i].first == chipLevel
                            c.alpha = if (isActive) 1f else 0.55f
                            c.setTextColor(
                                if (isActive) ThemeManager.currentColors.accentCyan
                                else ThemeManager.currentColors.textDim
                            )
                        }
                    }
                    currentLevel = chipLevel
                    loadLogs()
                }

                layoutParams = LinearLayout.LayoutParams(
                    LinearLayout.LayoutParams.WRAP_CONTENT,
                    resources.getDimensionPixelSize(R.dimen.icon_xl)
                ).also {
                    it.marginEnd = resources.getDimensionPixelSize(R.dimen.spacing_sm)
                }
            }
            filterChips.addView(chip)
        }

        // 加载数据
        loadLogs()
        playEntryAnimation()
    }

    /** 从后端加载错误日志 */
    private fun loadLogs() {
        val api = RobotManager.apiClient ?: return
        lifecycleScope.launch {
            val resp = api.fetchErrorLogs(page = 1, pageSize = Config.Api.PAGE_SIZE, level = currentLevel)
            val items = when (resp) {
                is ApiResult.Success -> resp.data.data?.items ?: emptyList()
                else -> emptyList()
            }
            val total = when (resp) {
                is ApiResult.Success -> resp.data.data?.total ?: 0
                else -> 0
            }
            val errLogs = items.map { it.toSysLogErr() }
            adapter.clear()
            adapter.addLogs(errLogs)
            errCount.text = "$total 条"
            updateEmptyState(total)
        }
    }

    /** 清空服务端错误日志后重新加载 */
    private fun clearServerLogs() {
        val api = RobotManager.apiClient ?: return
        lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "正在清空日志...",
                okText = "错误日志已清空",
                actionName = "清空错误日志",
            ) {
                if (!api.clearErrorLogs()) {
                    throw OperationFailedException("清空失败", "后端返回失败，请重试")
                }
                loadLogs()
            }
        }
    }

    /** 后端 level → errorCode（与 SysLogErr.severity() 逻辑匹配） */
    private fun levelToErrorCode(level: String): String = when (level.uppercase()) {
        "ERROR", "FATAL" -> "SERVER_ERROR"
        "WARN" -> "WARNING"
        "INFO", "DEBUG" -> "INFO"
        else -> "SERVER_ERROR"
    }

    /** SysLogErrItem → SysLogErr */
    private fun SysLogErrItem.toSysLogErr() = SysLogErr(
        id = id,
        timestamp = System.currentTimeMillis(),
        time = TimeUtils.timePart(createdAt),
        source = module,
        errorCode = levelToErrorCode(level),
        message = errorMessage,
        detail = stackTrace ?: ""
    )

    private fun updateEmptyState(count: Int) {
        val hasContent = count > 0
        recyclerView.visibleIf(hasContent)
        emptyState.visibleIf(!hasContent)
    }
}
