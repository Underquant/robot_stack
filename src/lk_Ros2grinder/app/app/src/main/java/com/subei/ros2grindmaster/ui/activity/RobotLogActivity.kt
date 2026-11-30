package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import android.os.Bundle
import android.text.Editable
import android.text.TextWatcher
import android.view.Gravity
import android.view.View
import android.widget.EditText
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.RecyclerView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.ui.adapter.RobotLogAdapter
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.expandTouchTarget
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import com.subei.ros2grindmaster.widget.util.visibleIf
import com.subei.ros2grindmaster.widget.util.applyListEntrance

/**
 * 机器运行日志页面
 * 支持日志实时显示、类型筛选、关键字搜索、自动滚动
 */
class RobotLogActivity : BaseActivity() {

    companion object {
        var pendingAdapter: RobotLogAdapter? = null
    }

    private var autoScroll = true
    private lateinit var recyclerView: RecyclerView
    private lateinit var emptyState: View
    private lateinit var logCount: TextView

    /** 过滤类型列表：null=全部 + 各日志 type */
    private val filterTypes = listOf(
        null to "全部",
        "info" to "信息",
        "move" to "移动",
        "stop" to "停止",
        "connect" to "连接",
        "disconnect" to "断开",
        "error" to "错误"
    )

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_robot_log)

        setupTopBar("运行日志")

        val adapter = pendingAdapter ?: run {
            finish()
            return
        }

        recyclerView = findViewById(R.id.logRecyclerView)
        emptyState = findViewById(R.id.emptyState)

        // RecyclerView
        recyclerView.layoutManager = LinearLayoutManager(this)
        recyclerView.adapter = adapter
        recyclerView.applyListEntrance()
        updateEmptyState(adapter.getCount())

        // 日志数
        logCount = findViewById(R.id.logCount)
        logCount.text = "${adapter.getCount()} 条"

        // 自动滚动
        val btnAutoScroll: ImageView = findViewById(R.id.btnAutoScroll)
        btnAutoScroll.expandTouchTarget(startDp = 12)
        btnAutoScroll.setOnClickListener {
            autoScroll = !autoScroll
            btnAutoScroll.alpha = if (autoScroll) 1f else 0.4f
            if (autoScroll && adapter.itemCount > 0) {
                recyclerView.smoothScrollToPosition(adapter.itemCount - 1)
            }
        }

        // 清空
        findViewById<View>(R.id.clearLogsBtn).setOnClickListener {
            if (adapter.getCount() == 0) return@setOnClickListener
            SbConfirmDialog.show(
                context = this,
                title = "清空日志",
                message = "确定要清空所有日志吗？",
                confirmText = "清空",
                danger = true
            ) {
                adapter.clear()
                updateEmptyState(0)
            }
        }

        // 筛选标签
        val filterChips: LinearLayout = findViewById(R.id.filterChips)
        filterTypes.forEachIndexed { index, (type, label) ->
            val chip = TextView(this).apply {
                text = label
                setTextAppearance(R.style.TextAppearance_SB_LabelSmall)
                setPadding(
                    resources.getDimensionPixelSize(R.dimen.spacing_md), resources.getDimensionPixelSize(R.dimen.spacing_xs),
                    resources.getDimensionPixelSize(R.dimen.spacing_md), resources.getDimensionPixelSize(R.dimen.spacing_sm)
                )
                gravity = Gravity.CENTER
                setTextColor(
                    if (type == null) ThemeManager.currentColors.accentCyan
                    else ThemeManager.currentColors.textDim
                )
                setBackgroundResource(R.drawable.chip_bg)
                alpha = if (type == null) 1f else 0.55f

                val chipType = type
                setOnClickListener {
                    // 刷新所有标签样式
                    filterChips.run {
                        for (i in 0 until childCount) {
                            val c = getChildAt(i) as? TextView ?: continue
                            val isActive = filterTypes[i].first == chipType
                            c.alpha = if (isActive) 1f else 0.55f
                            c.setTextColor(
                                if (isActive) ThemeManager.currentColors.accentCyan
                                else ThemeManager.currentColors.textDim
                            )
                        }
                    }
                    adapter.setFilter(chipType)
                    logCount.text = "${adapter.getCount()} 条"
                    updateEmptyState(adapter.getCount())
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

        // 搜索
        val searchInput: EditText = findViewById(R.id.searchInput)
        searchInput.addTextChangedListener(object : TextWatcher {
            override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) {}
            override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) {}
            override fun afterTextChanged(s: Editable?) {
                adapter.setSearch(s?.toString() ?: "")
                logCount.text = "${adapter.getCount()} 条"
                updateEmptyState(adapter.getCount())
            }
        })

        playEntryAnimation()

        // 观察数据变化
        adapter.registerAdapterDataObserver(object : RecyclerView.AdapterDataObserver() {
            override fun onChanged() {
                logCount.text = "${adapter.getCount()} 条"
                updateEmptyState(adapter.getCount())
            }

            override fun onItemRangeInserted(positionStart: Int, itemCount: Int) {
                logCount.text = "${adapter.getCount()} 条"
                updateEmptyState(adapter.getCount())
                if (autoScroll && itemCount > 0) {
                    recyclerView.smoothScrollToPosition(adapter.itemCount - 1)
                }
            }

            override fun onItemRangeRemoved(positionStart: Int, itemCount: Int) {
                logCount.text = "${adapter.getCount()} 条"
                updateEmptyState(adapter.getCount())
            }
        })
    }

    private fun updateEmptyState(count: Int) {
        val hasContent = count > 0
        recyclerView.visibleIf(hasContent)
        emptyState.visibleIf(!hasContent)
    }

    override fun onDestroy() {
        super.onDestroy()
        pendingAdapter = null
    }

}
