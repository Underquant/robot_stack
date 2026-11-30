package com.subei.ros2grindmaster.ui.adapter

import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.TextView
import androidx.recyclerview.widget.RecyclerView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.data.model.ErrorItem
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.visibleIf

class RobotErrorItemAdapter : RecyclerView.Adapter<RobotErrorItemAdapter.ViewHolder>() {

    private var items: List<ErrorItem> = emptyList()

    /**
     * 增量刷新：RV 外层是 ScrollView + wrap_content，整表 notifyDataSetChanged 会触发全部
     * item 重新测量，所以只对真正变化的区间发通知。ErrorItem 是 data class，列表 == 即按字段比较。
     */
    fun submit(newItems: List<ErrorItem>) {
        if (items == newItems) return
        val old = items
        items = newItems
        val oldSize = old.size
        val newSize = newItems.size

        if (newSize > oldSize) {
            notifyItemRangeInserted(oldSize, newSize - oldSize)
        } else if (newSize < oldSize) {
            notifyItemRangeRemoved(newSize, oldSize - newSize)
        }

        // 增删只发生在尾部，公共前缀的下标不变，可安全做范围刷新
        val common = if (oldSize < newSize) oldSize else newSize
        var i = 0
        while (i < common) {
            if (old[i] == newItems[i]) {
                i++
                continue
            }
            var j = i
            while (j < common && old[j] != newItems[j]) j++
            notifyItemRangeChanged(i, j - i)
            i = j
        }
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): ViewHolder {
        val view = LayoutInflater.from(parent.context).inflate(R.layout.item_robot_error_item, parent, false)
        return ViewHolder(view)
    }

    override fun onBindViewHolder(holder: ViewHolder, position: Int) {
        holder.bind(items[position])
    }

    override fun getItemCount() = items.size

    class ViewHolder(itemView: View) : RecyclerView.ViewHolder(itemView) {
        private val tvErrorLevel: TextView = itemView.findViewById(R.id.tvErrorLevel)
        private val tvErrorCode: TextView = itemView.findViewById(R.id.tvErrorCode)
        private val vActive: View = itemView.findViewById(R.id.vActive)
        private val tvActiveLabel: TextView = itemView.findViewById(R.id.tvActiveLabel)
        private val tvErrorTime: TextView = itemView.findViewById(R.id.tvErrorTime)
        private val tvErrorName: TextView = itemView.findViewById(R.id.tvErrorName)
        private val tvErrorMessage: TextView = itemView.findViewById(R.id.tvErrorMessage)

        fun bind(item: ErrorItem) {
            // 等级标签
            val levelName = mapOf("warning" to "一般", "severe" to "严重", "fault" to "故障")
            tvErrorLevel.text = levelName[item.level] ?: item.level
            val levelColor = when (item.level) {
                "fault" -> ThemeManager.currentColors.accentRed
                "severe" -> ThemeManager.currentColors.accentYellow
                else -> ThemeManager.currentColors.accentGreen
            }
            tvErrorLevel.setTextColor(levelColor)

            // 错误码
            tvErrorCode.text = item.code

            // 激活状态
            if (item.active) {
                vActive.setBackgroundResource(R.drawable.indicator_dot_red)
                tvActiveLabel.text = "报警中"
            } else {
                vActive.setBackgroundResource(R.drawable.dot_green)
                tvActiveLabel.text = "正常"
            }

            // 报警时长（用 timeStr 显示）
            tvErrorTime.text = if (item.timeStr.isNotEmpty()) item.timeStr else "-"

            // 错误名称
            tvErrorName.text = item.name

            // 错误消息
            tvErrorMessage.text = if (item.message.isNotEmpty()) item.message else "-"
            tvErrorMessage.visibleIf(item.message.isNotEmpty())
        }
    }
}