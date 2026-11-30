package com.subei.ros2grindmaster.ui.adapter

import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.TextView
import androidx.recyclerview.widget.RecyclerView
import com.google.android.material.card.MaterialCardView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.onColor
import com.subei.ros2grindmaster.widget.util.ovalDrawable
import com.subei.ros2grindmaster.widget.util.rippleRoundBackground
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import com.subei.ros2grindmaster.widget.util.withAlpha

class MapAreaListAdapter(
    private val onEdit: (Map<String, Any>) -> Unit,
    private val onDelete: (Map<String, Any>) -> Unit
) : RecyclerView.Adapter<MapAreaListAdapter.VH>() {

    private var items: List<Map<String, Any>> = emptyList()
    private var selectedId: String = ""

    fun submitList(list: List<Map<String, Any>>) {
        items = list
        notifyDataSetChanged()
    }

    fun setSelected(id: String) {
        if (id == selectedId) return
        val oldPos = items.indexOfFirst { (it["id"]?.toString() ?: "") == selectedId }
        val newPos = items.indexOfFirst { (it["id"]?.toString() ?: "") == id }
        selectedId = id
        // 只刷新选中态变化的两项（bind 会同时设置选中/未选中两种样式，局部刷新安全）
        if (oldPos >= 0) notifyItemChanged(oldPos)
        if (newPos >= 0) notifyItemChanged(newPos)
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): VH {
        val v = LayoutInflater.from(parent.context)
            .inflate(R.layout.item_map_area_list, parent, false)
        return VH(v)
    }

    override fun onBindViewHolder(holder: VH, position: Int) {
        holder.bind(position, items[position])
    }

    override fun getItemCount(): Int = items.size

    inner class VH(itemView: View) : RecyclerView.ViewHolder(itemView) {
        private val card: MaterialCardView = itemView.findViewById(R.id.map_cardArea)
        private val tvIndex: TextView = itemView.findViewById(R.id.map_tvAreaIndex)
        private val tvName: TextView = itemView.findViewById(R.id.map_tvAreaName)
        private val tvType: TextView = itemView.findViewById(R.id.map_tvAreaType)
        private val tvInfo: TextView = itemView.findViewById(R.id.map_tvAreaInfo)
        private val btnEdit: TextView = itemView.findViewById(R.id.map_btnAreaEdit)
        private val btnDel: TextView = itemView.findViewById(R.id.map_btnAreaDelete)

        fun bind(pos: Int, area: Map<String, Any>) {
            val colors = ThemeManager.currentColors
            val r = itemView.dp(4f)

            val areaId = area["id"]?.toString() ?: ""
            val isSelected = areaId == selectedId

            if (isSelected) {
                card.strokeColor = colors.accentCyan
                card.strokeWidth = itemView.dp(2)
                card.setCardBackgroundColor(colors.accentCyan.withAlpha(10))
            } else {
                card.strokeColor = colors.cardBorder
                card.strokeWidth = itemView.dp(1)
                card.setCardBackgroundColor(colors.cardBg)
            }

            itemView.setOnClickListener {
                setSelected(areaId)
            }

            tvIndex.text = "${pos + 1}"
            tvIndex.background = ovalDrawable(colors.accentCyan)
            tvIndex.setTextColor(colors.accentCyan.onColor())

            val areaName = area["name"]?.toString() ?: "未命名"
            tvName.text = areaName
            tvName.setTextColor(colors.textPrimary)

            val typeRaw = area["type"]
            val areaType = when (typeRaw) {
                is Number -> listOf("CUSTOM", "FORBIDDEN", "WORKING", "CHARGING", "PARKING")
                    .getOrNull(typeRaw.toInt().coerceIn(0, 4)) ?: "CUSTOM"
                is String -> typeRaw.uppercase()
                else -> "CUSTOM"
            }
            val typeLabel = mapOf(
                "FORBIDDEN" to "禁区", "WORKING" to "工作区",
                "CHARGING" to "充电区", "PARKING" to "停车区", "CUSTOM" to "自定义"
            )[areaType] ?: "自定义"
            tvType.text = typeLabel

            val typeColor = when (areaType) {
                "FORBIDDEN" -> colors.accentRed
                "WORKING" -> colors.accentCyan
                "CHARGING" -> colors.accentGreen
                "PARKING" -> colors.accentOrange
                else -> colors.accentPurple
            }
            tvType.background = roundedRectDrawable(typeColor, r)
            tvType.setTextColor(typeColor.onColor())

            val pts = (area["points"] as? List<Any?>) ?: emptyList()
            tvInfo.text = "${pts.size} 个顶点"
            tvInfo.setTextColor(colors.textSecondary)

            bindBtn(btnEdit, colors.accentGreen, r) { onEdit(area) }
            bindBtn(btnDel, colors.accentRed, r) { onDelete(area) }
        }

        private fun bindBtn(btn: TextView, bgColor: Int, r: Float, onClick: () -> Unit) {
            btn.setTextColor(bgColor.onColor())
            btn.background = rippleRoundBackground(bgColor, r)
            btn.setOnClickListener { onClick() }
        }
    }
}
