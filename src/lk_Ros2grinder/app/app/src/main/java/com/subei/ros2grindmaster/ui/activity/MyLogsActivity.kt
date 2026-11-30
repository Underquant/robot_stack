package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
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
import com.subei.ros2grindmaster.data.model.SysLog
import com.subei.ros2grindmaster.data.model.SysLogItem
import com.subei.ros2grindmaster.ui.adapter.MyLogsAdapter
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.utils.TimeUtils
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import com.subei.ros2grindmaster.widget.util.applyListEntrance
import com.subei.ros2grindmaster.widget.util.visibleIf
import kotlinx.coroutines.launch

/**
 * 操作日志页面
 * 从后端 API 分页加载系统操作日志，支持按模块筛选和清空
 */
class MyLogsActivity : BaseActivity() {

    private lateinit var recyclerView: RecyclerView
    private lateinit var emptyState: View
    private lateinit var logCount: TextView
    private lateinit var adapter: MyLogsAdapter

    /** 当前选中的筛选模块，null=全部 */
    private var currentModule: String? = null

    /** 过滤分类列表：null=全部 + 后端 module 值（与各 routes 里的 OperationLogger 一致） */
    private val filterCategories = listOf(
        null to "全部",
        "task" to "任务",
        "robot" to "手动控制",
        "navigation" to "导航",
        "map" to "地图",
        "slam" to "建图",
        "aux" to "辅助"
    )

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_my_logs)

        setupTopBar("操作日志")

        adapter = MyLogsAdapter()
        recyclerView = findViewById(R.id.logRecyclerView)
        emptyState = findViewById(R.id.emptyState)

        // 刷新
        findViewById<View>(R.id.btnRefresh).setOnClickListener { loadLogs() }

        // RecyclerView
        recyclerView.layoutManager = LinearLayoutManager(this)
        recyclerView.adapter = adapter
        recyclerView.applyListEntrance()

        // 日志数
        logCount = findViewById(R.id.logCount)

        // 清空
        findViewById<View>(R.id.clearLogsBtn).setOnClickListener {
            if (adapter.getCount() == 0) return@setOnClickListener
            SbConfirmDialog.show(
                context = this,
                title = "清空操作日志",
                message = "确定要清空服务端所有操作日志吗？",
                confirmText = "清空",
                danger = true
            ) { clearServerLogs() }
        }

        // 筛选标签
        val filterChips: LinearLayout = findViewById(R.id.filterChips)
        filterCategories.forEachIndexed { index, (module, label) ->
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
                    if (module == null) ThemeManager.currentColors.accentCyan
                    else ThemeManager.currentColors.textDim
                )
                setBackgroundResource(R.drawable.chip_bg)
                alpha = if (module == null) 1f else 0.55f

                val chipModule = module
                setOnClickListener {
                    filterChips.run {
                        for (i in 0 until childCount) {
                            val c = getChildAt(i) as? TextView ?: continue
                            val isActive = filterCategories[i].first == chipModule
                            c.alpha = if (isActive) 1f else 0.55f
                            c.setTextColor(
                                if (isActive) ThemeManager.currentColors.accentCyan
                                else ThemeManager.currentColors.textDim
                            )
                        }
                    }
                    currentModule = chipModule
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

    /** 从后端加载操作日志 */
    private fun loadLogs() {
        val api = RobotManager.apiClient ?: return
        lifecycleScope.launch {
            val resp = api.fetchOperationLogs(page = 1, pageSize = Config.Api.PAGE_SIZE, module = currentModule)
            val items = when (resp) {
                is ApiResult.Success -> resp.data.data?.items ?: emptyList()
                else -> emptyList()
            }
            val total = when (resp) {
                is ApiResult.Success -> resp.data.data?.total ?: 0
                else -> 0
            }
            val sysLogs = items.map { it.toSysLog() }
            adapter.clear()
            adapter.addLogs(sysLogs)
            logCount.text = "$total 条"
            updateEmptyState(total)
        }
    }

    /** 清空服务端操作日志后重新加载 */
    private fun clearServerLogs() {
        val api = RobotManager.apiClient ?: return
        lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "正在清空日志...",
                okText = "操作日志已清空",
                actionName = "清空操作日志",
            ) {
                if (!api.clearOperationLogs()) {
                    throw OperationFailedException("清空失败", "后端返回失败，请重试")
                }
                loadLogs()
            }
        }
    }

    /** 后端 result (0/1) → SysLog.result (success/failure) */
    private fun resultToString(r: Int): String = if (r == 0) "success" else "failure"

    /** SysLogItem → SysLog（category 直接用后端 module 名，展示端按同一词汇判定） */
    private fun SysLogItem.toSysLog() = SysLog(
        id = id,
        timestamp = System.currentTimeMillis(),
        time = TimeUtils.timePart(createdAt),
        action = actionType,
        description = description,
        category = module,
        result = resultToString(result)
    )

    private fun updateEmptyState(count: Int) {
        val hasContent = count > 0
        recyclerView.visibleIf(hasContent)
        emptyState.visibleIf(!hasContent)
    }
}
