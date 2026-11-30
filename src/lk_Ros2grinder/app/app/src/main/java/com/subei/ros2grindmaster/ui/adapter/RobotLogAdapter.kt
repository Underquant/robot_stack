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
import com.subei.ros2grindmaster.data.model.LogEntry
import com.subei.sbtools.common.DateUtils
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.withAlphaFraction

class RobotLogAdapter : RecyclerView.Adapter<RobotLogAdapter.LogViewHolder>() {

    private val logs = mutableListOf<LogEntry>()
    private var filteredLogs = mutableListOf<LogEntry>()

    init {
        setHasStableIds(true)
    }

    /** 日志类型 → 颜色资源 & 显示名 & 中文简称 */
    data class TypeInfo(val colorRes: Int, val label: String, val badge: String)

    fun getTypeInfo(type: String): TypeInfo = when (type) {
        "info"       -> TypeInfo(ThemeManager.currentColors.accentCyan,    "信息",   "信息")
        "move"       -> TypeInfo(ThemeManager.currentColors.accentPurple,  "移动",   "移动")
        "stop"       -> TypeInfo(ThemeManager.currentColors.accentRed,     "停止",   "停止")
        "connect"    -> TypeInfo(ThemeManager.currentColors.accentGreen,   "连接",   "连接")
        "disconnect" -> TypeInfo(ThemeManager.currentColors.accentYellow,  "断开",   "断开")
        "error"      -> TypeInfo(ThemeManager.currentColors.accentRed,     "错误",   "错误")
        else         -> TypeInfo(ThemeManager.currentColors.textDim,       "其他",   "其他")
    }

    fun addLog(entry: LogEntry) {
        val filterActive = filterType != null || searchQuery.isNotEmpty()

        logs.add(entry)
        val hasRemoved = if (logs.size > Config.MAX_LOG_ENTRIES) {
            logs.removeAt(0)
            true
        } else false

        if (filterActive) {
            rebuildFilter()
        } else {
            filteredLogs = logs
            if (hasRemoved) {
                notifyItemRangeRemoved(0, 1)
                notifyItemRangeInserted(filteredLogs.size - 1, 1)
            } else {
                notifyItemInserted(filteredLogs.size - 1)
            }
        }
    }

    /** 带当前时间戳追加日志（等价 addLog(LogEntry(time, message, type))） */
    fun addLog(message: String, type: String = "info") {
        addLog(LogEntry(DateUtils.format(System.currentTimeMillis(), DateUtils.PATTERN_HH_mm_ss), message, type))
    }

    fun clear() {
        logs.clear()
        filteredLogs.clear()
        notifyDataSetChanged()
    }

    fun getCount(): Int = filteredLogs.size

    // ── 过滤 ──

    /** 当前过滤类型，null=全部 */
    var filterType: String? = null

    /** 搜索关键词 */
    var searchQuery: String = ""
        private set

    fun setFilter(type: String?) {
        filterType = type
        rebuildFilter()
    }

    fun setSearch(query: String) {
        searchQuery = query
        rebuildFilter()
    }

    private fun rebuildFilter() {
        filteredLogs = logs.filter { entry ->
            val typeMatch = filterType == null || entry.type == filterType
            val searchMatch = searchQuery.isEmpty() ||
                    entry.message.contains(searchQuery, ignoreCase = true) ||
                    entry.time.contains(searchQuery, ignoreCase = true)
            typeMatch && searchMatch
        }.toMutableList()
        notifyDataSetChanged()
    }

    // ── Adapter ──

    override fun getItemId(position: Int): Long {
        return filteredLogs.getOrNull(position)?.hashCode()?.toLong() ?: RecyclerView.NO_ID
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): LogViewHolder {
        val view = LayoutInflater.from(parent.context)
            .inflate(R.layout.item_robot_log, parent, false)
        return LogViewHolder(view)
    }

    override fun onBindViewHolder(holder: LogViewHolder, position: Int) {
        holder.bind(filteredLogs[position])
    }

    override fun getItemCount(): Int = filteredLogs.size

    inner class LogViewHolder(itemView: View) : RecyclerView.ViewHolder(itemView) {
        private val typeBar: View = itemView.findViewById(R.id.typeBar)
        private val typeBadge: TextView = itemView.findViewById(R.id.typeBadge)
        private val tvTime: TextView = itemView.findViewById(R.id.tvLogTime)
        private val tvMsg: TextView = itemView.findViewById(R.id.tvLogMsg)

        fun bind(entry: LogEntry) {
            val ctx = itemView.context
            val info = getTypeInfo(entry.type)
            val color = info.colorRes  // already resolved via ThemeManager

            // Type bar (left color stripe)
            typeBar.setBackgroundColor(color)

            // Type badge — use semi-transparent background so white text is readable
            typeBadge.text = info.badge
            typeBadge.setBackgroundColor(color.withAlphaFraction(0.25f))

            // Time — use dim color for subtlety
            tvTime.text = entry.time
            tvTime.setTextColor(ThemeManager.currentColors.textDim)

            // Message — primary text
            tvMsg.text = entry.message

            // 点击复制
            itemView.setOnClickListener {
                val text = "[${entry.time}] ${entry.message}"
                val clipboard = ctx.getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
                clipboard.setPrimaryClip(ClipData.newPlainText("log", text))
                CommonToast.show(ctx, "已复制日志")
            }
        }
    }
}
