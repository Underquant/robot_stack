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
import com.subei.ros2grindmaster.data.model.SysLogErr
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.trimHead
import com.subei.ros2grindmaster.widget.util.withAlphaFraction

class MyLogErrsAdapter : RecyclerView.Adapter<MyLogErrsAdapter.ErrViewHolder>() {

    private val logs = mutableListOf<SysLogErr>()
    private var filteredLogs = mutableListOf<SysLogErr>()

    init {
        setHasStableIds(true)
    }

    /** 严重级别 → 颜色 */
    data class SeverityInfo(val color: Int, val label: String)

    private fun getSeverityInfo(entry: SysLogErr): SeverityInfo {
        val colors = ThemeManager.currentColors
        return when (entry.severity()) {
            "error"   -> SeverityInfo(colors.accentRed,    "错误")
            "warning" -> SeverityInfo(colors.accentYellow, "警告")
            "info"    -> SeverityInfo(colors.accentCyan,   "提示")
            else      -> SeverityInfo(colors.textDim,      "其他")
        }
    }

    /** 错误代码颜色（关键字判定与 SysLogErr.severity() 保持一致） */
    private fun getCodeColor(errorCode: String): Int {
        val colors = ThemeManager.currentColors
        return when {
            errorCode.contains("NETWORK") -> colors.accentYellow
            errorCode.contains("SERVER")  -> colors.accentRed
            errorCode.contains("AUTH")    -> colors.accentRed
            errorCode.contains("TIMEOUT") -> colors.accentYellow
            errorCode.contains("NOT_FOUND") -> colors.accentCyan
            errorCode.contains("WARN") -> colors.accentYellow
            errorCode.contains("INFO") -> colors.accentCyan
            else -> colors.accentRed
        }
    }

    fun addLog(entry: SysLogErr) {
        logs.add(entry)
        logs.trimHead(Config.MAX_LOG_ENTRIES)
        rebuildFilter()
    }

    fun addLogs(entries: List<SysLogErr>) {
        logs.addAll(entries)
        logs.trimHead(Config.MAX_LOG_ENTRIES)
        rebuildFilter()
    }

    fun clear() {
        logs.clear()
        filteredLogs.clear()
        notifyDataSetChanged()
    }

    fun getCount(): Int = filteredLogs.size

    // ── 过滤 ──

    var filterSeverity: String? = null
    var searchQuery: String = ""
        private set

    fun setFilter(severity: String?) {
        filterSeverity = severity
        rebuildFilter()
    }

    fun setSearch(query: String) {
        searchQuery = query
        rebuildFilter()
    }

    private fun rebuildFilter() {
        filteredLogs = logs.filter { entry ->
            val sevMatch = filterSeverity == null || entry.severity() == filterSeverity
            val searchMatch = searchQuery.isEmpty() ||
                    entry.message.contains(searchQuery, ignoreCase = true) ||
                    entry.source.contains(searchQuery, ignoreCase = true) ||
                    entry.errorCode.contains(searchQuery, ignoreCase = true)
            sevMatch && searchMatch
        }.toMutableList()
        notifyDataSetChanged()
    }

    // ── Adapter ──

    override fun getItemId(position: Int): Long {
        return filteredLogs.getOrNull(position)?.id ?: RecyclerView.NO_ID
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): ErrViewHolder {
        val view = LayoutInflater.from(parent.context)
            .inflate(R.layout.item_my_log_errs, parent, false)
        return ErrViewHolder(view)
    }

    override fun onBindViewHolder(holder: ErrViewHolder, position: Int) {
        holder.bind(filteredLogs[position])
    }

    override fun getItemCount(): Int = filteredLogs.size

    inner class ErrViewHolder(itemView: View) : RecyclerView.ViewHolder(itemView) {
        private val severityBar: View = itemView.findViewById(R.id.severityBar)
        private val tvSource: TextView = itemView.findViewById(R.id.tvSource)
        private val tvErrTime: TextView = itemView.findViewById(R.id.tvErrTime)
        private val tvErrCode: TextView = itemView.findViewById(R.id.tvErrCode)
        private val tvErrMessage: TextView = itemView.findViewById(R.id.tvErrMessage)
        private val tvErrDetail: TextView = itemView.findViewById(R.id.tvErrDetail)

        fun bind(entry: SysLogErr) {
            val ctx = itemView.context
            val sev = getSeverityInfo(entry)
            val color = sev.color

            // Left color stripe
            severityBar.setBackgroundColor(color)

            // Source badge
            tvSource.text = entry.source
            tvSource.setBackgroundColor(color.withAlphaFraction(0.25f))

            // Time
            tvErrTime.text = entry.time

            // Error code badge
            val codeColor = getCodeColor(entry.errorCode)
            tvErrCode.text = entry.errorCode
            tvErrCode.setTextColor(codeColor)
            tvErrCode.setBackgroundColor(codeColor.withAlphaFraction(0.2f))
            tvErrCode.visibility = View.VISIBLE

            // Error message
            tvErrMessage.text = entry.message

            // Error detail (toggle on click)
            if (entry.detail.isNotEmpty()) {
                tvErrDetail.text = entry.detail
            } else {
                tvErrDetail.visibility = View.GONE
            }

            // Click to toggle detail / copy
            itemView.setOnClickListener {
                if (entry.detail.isNotEmpty()) {
                    tvErrDetail.visibility =
                        if (tvErrDetail.visibility == View.VISIBLE) View.GONE else View.VISIBLE
                }
                val text = "[${entry.time}] [${entry.errorCode}] ${entry.message}"
                val clipboard = ctx.getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
                clipboard.setPrimaryClip(ClipData.newPlainText("err_log", text))
                CommonToast.show(ctx, "已复制错误日志")
            }
        }
    }
}
