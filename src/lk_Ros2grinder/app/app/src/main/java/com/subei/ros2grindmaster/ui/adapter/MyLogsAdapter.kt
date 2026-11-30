package com.subei.ros2grindmaster.ui.adapter

import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.TextView
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import androidx.recyclerview.widget.RecyclerView
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.data.model.SysLog
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.trimHead
import com.subei.ros2grindmaster.widget.util.withAlphaFraction

class MyLogsAdapter : RecyclerView.Adapter<MyLogsAdapter.LogViewHolder>() {

    private val logs = mutableListOf<SysLog>()

    init {
        setHasStableIds(true)
    }

    /** 分类 → 颜色值 / 中文标签（分类名即后端 module 值，与各 routes 里的 OperationLogger 一致） */
    data class CategoryInfo(val color: Int, val label: String)

    fun getCategoryInfo(category: String): CategoryInfo {
        val colors = ThemeManager.currentColors
        return when (category) {
            "task"       -> CategoryInfo(colors.accentPurple, "任务")
            "robot"      -> CategoryInfo(colors.accentOrange, "手动控制")
            "navigation" -> CategoryInfo(colors.accentCyan,   "导航")
            "map"        -> CategoryInfo(colors.accentYellow, "地图")
            "slam"       -> CategoryInfo(colors.accentOrange, "建图")
            "aux"        -> CategoryInfo(colors.accentGreen,  "辅助")
            else         -> CategoryInfo(colors.textDim,      "其它")
        }
    }

    /** 获取结果徽章颜色 */
    private fun getResultColor(result: String): Int {
        val colors = ThemeManager.currentColors
        return if (result == "success") colors.accentGreen else colors.accentRed
    }

    /** 获取结果中文标签 */
    private fun getResultLabel(result: String): String {
        return if (result == "success") "成功" else "失败"
    }

    fun addLogs(entries: List<SysLog>) {
        logs.addAll(entries)
        logs.trimHead(Config.MAX_LOG_ENTRIES)
        notifyDataSetChanged()
    }

    fun clear() {
        logs.clear()
        notifyDataSetChanged()
    }

    fun getCount(): Int = logs.size

    // ── Adapter ──

    override fun getItemId(position: Int): Long {
        return logs.getOrNull(position)?.id ?: RecyclerView.NO_ID
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): LogViewHolder {
        val view = LayoutInflater.from(parent.context)
            .inflate(R.layout.item_my_logs, parent, false)
        return LogViewHolder(view)
    }

    override fun onBindViewHolder(holder: LogViewHolder, position: Int) {
        holder.bind(logs[position])
    }

    override fun getItemCount(): Int = logs.size

    inner class LogViewHolder(itemView: View) : RecyclerView.ViewHolder(itemView) {
        private val typeBar: View = itemView.findViewById(R.id.typeBar)
        private val tvCategoryBadge: TextView = itemView.findViewById(R.id.tvCategoryBadge)
        private val tvOpTime: TextView = itemView.findViewById(R.id.tvOpTime)
        private val tvDescription: TextView = itemView.findViewById(R.id.tvDescription)
        private val tvResult: TextView = itemView.findViewById(R.id.tvResult)

        fun bind(entry: SysLog) {
            val ctx = itemView.context
            val info = getCategoryInfo(entry.category)
            val color = info.color

            // Type bar (left color stripe)
            typeBar.setBackgroundColor(color)

            // Category badge
            tvCategoryBadge.text = info.label
            tvCategoryBadge.setBackgroundColor(color.withAlphaFraction(0.25f))

            // Time
            tvOpTime.text = entry.time
            tvOpTime.setTextColor(ThemeManager.currentColors.textDim)

            // Description
            tvDescription.text = entry.description

            // Result badge
            val resultColor = getResultColor(entry.result)
            tvResult.text = getResultLabel(entry.result)
            tvResult.setTextColor(resultColor)
            tvResult.setBackgroundColor(resultColor.withAlphaFraction(0.2f))
            tvResult.visibility = View.VISIBLE

            // 点击复制
            itemView.setOnClickListener {
                val text = "[${entry.time}] [${info.label}] ${entry.description}"
                val clipboard = ctx.getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
                clipboard.setPrimaryClip(ClipData.newPlainText("op_log", text))
                CommonToast.show(ctx, "已复制操作日志")
            }
        }
    }
}
