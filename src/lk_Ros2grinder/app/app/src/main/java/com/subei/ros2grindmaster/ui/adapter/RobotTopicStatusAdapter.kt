package com.subei.ros2grindmaster.ui.adapter

import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.TextView
import androidx.recyclerview.widget.RecyclerView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.data.model.TopicItem

class RobotTopicStatusAdapter : RecyclerView.Adapter<RobotTopicStatusAdapter.ViewHolder>() {

    private var items: List<TopicItem> = emptyList()

    /**
     * 增量刷新：RV 外层是 ScrollView + wrap_content，整表 notifyDataSetChanged 会触发全部
     * item 重新测量，所以只对真正变化的区间发通知。TopicItem 是 data class，列表 == 即按字段比较。
     *
     * 除字段比较外还要看"N 秒前"这个派生文本的分桶：lastRx 不变时秒数仍在走，
     * 旧实现每次推送整表重绑所以文案会刷新，这里必须显式纳入比较，
     * 否则未响应话题的相对时间会停住不动。
     */
    fun submit(newItems: List<TopicItem>) {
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
            if (sameRow(old[i], newItems[i])) { i++; continue }
            var j = i
            while (j < common && !sameRow(old[j], newItems[j])) j++
            notifyItemRangeChanged(i, j - i)
            i = j
        }
    }

    /** 该行是否需要重绑：字段有变化，或"N 秒前"文案跨过一个秒桶 */
    private fun sameRow(a: TopicItem, b: TopicItem): Boolean =
        a == b && rxBucket(a.lastRx) == rxBucket(b.lastRx)

    private fun rxBucket(ts: Double): Long =
        if (ts <= 0) -1L else System.currentTimeMillis() / 1000 - ts.toLong()

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): ViewHolder {
        val view = LayoutInflater.from(parent.context).inflate(R.layout.item_robot_topic_status, parent, false)
        return ViewHolder(view)
    }

    override fun onBindViewHolder(holder: ViewHolder, position: Int) {
        holder.bind(items[position])
    }

    override fun getItemCount() = items.size

    class ViewHolder(itemView: View) : RecyclerView.ViewHolder(itemView) {
        private val tvTopicName: TextView = itemView.findViewById(R.id.tvTopicName)
        private val tvTopicPath: TextView = itemView.findViewById(R.id.tvTopicPath)
        private val tvTopicType: TextView = itemView.findViewById(R.id.tvTopicType)
        private val vSubscribed: View = itemView.findViewById(R.id.vSubscribed)
        private val tvSubscribedLabel: TextView = itemView.findViewById(R.id.tvSubscribedLabel)
        private val vResponsive: View = itemView.findViewById(R.id.vResponsive)
        private val tvLastRx: TextView = itemView.findViewById(R.id.tvLastRx)

        fun bind(item: TopicItem) {
            tvTopicName.text = item.name
            tvTopicPath.text = item.topic

            val typeLabel = when (item.type) {
                "subscribe" -> "订阅"; "publish" -> "发布"; "action" -> "动作"; "service" -> "服务"
                else -> item.type
            }
            tvTopicType.text = typeLabel

            // 使用增强型圆形可绘制对象替换 setBackgroundColor
            if (item.subscribed) {
                vSubscribed.setBackgroundResource(R.drawable.dot_green)
                tvSubscribedLabel.text = "已订阅"
            } else {
                vSubscribed.setBackgroundResource(R.drawable.indicator_dot_red)
                tvSubscribedLabel.text = "未订阅"
            }

            vResponsive.setBackgroundResource(
                if (item.responsive) R.drawable.dot_green
                else R.drawable.indicator_dot_grey
            )

            val ts = item.lastRx
            tvLastRx.text = when {
                ts <= 0 -> "-"
                else -> {
                    val diff = System.currentTimeMillis() / 1000 - ts
                    if (diff < 3) "刚刚"
                    else if (diff < 60) "${diff.toInt()}秒前"
                    else {
                        com.subei.sbtools.common.DateUtils.format((ts * 1000L).toLong(), com.subei.sbtools.common.DateUtils.PATTERN_HH_mm_ss)
                    }
                }
            }
        }
    }
}
