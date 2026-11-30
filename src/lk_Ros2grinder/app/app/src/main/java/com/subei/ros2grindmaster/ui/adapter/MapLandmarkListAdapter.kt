package com.subei.ros2grindmaster.ui.adapter

import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.TextView
import androidx.recyclerview.widget.RecyclerView
import com.google.android.material.card.MaterialCardView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.data.model.LandmarkItem
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.sbMapCommon.model.landmarkTypeToMarkerType
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.onColor
import com.subei.ros2grindmaster.widget.util.ovalDrawable
import com.subei.ros2grindmaster.widget.util.rippleRoundBackground
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import com.subei.ros2grindmaster.widget.util.withAlpha

class MapLandmarkListAdapter(
    private val onDelete: (LandmarkItem) -> Unit,
    private val onRename: (LandmarkItem) -> Unit
) : RecyclerView.Adapter<MapLandmarkListAdapter.VH>() {

    private var items: List<LandmarkItem> = emptyList()
    private var selectedId: Long = -1

    fun submitList(list: List<LandmarkItem>) {
        items = list
        notifyDataSetChanged()
    }

    fun setSelected(id: Long) {
        if (id == selectedId) return
        val oldPos = items.indexOfFirst { it.id == selectedId }
        val newPos = items.indexOfFirst { it.id == id }
        selectedId = id
        // 只刷新选中态变化的两项（bind 会同时设置选中/未选中两种样式，局部刷新安全）
        if (oldPos >= 0) notifyItemChanged(oldPos)
        if (newPos >= 0) notifyItemChanged(newPos)
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): VH {
        val v = LayoutInflater.from(parent.context)
            .inflate(R.layout.item_map_landmark_list, parent, false)
        return VH(v)
    }

    override fun onBindViewHolder(holder: VH, position: Int) {
        holder.bind(position, items[position])
    }

    override fun getItemCount(): Int = items.size

    inner class VH(itemView: View) : RecyclerView.ViewHolder(itemView) {
        private val card: MaterialCardView = itemView.findViewById(R.id.map_cardLandmark)
        private val tvIndex: TextView = itemView.findViewById(R.id.map_tvLandmarkIndex)
        private val tvName: TextView = itemView.findViewById(R.id.map_tvLandmarkName)
        private val tvType: TextView = itemView.findViewById(R.id.map_tvLandmarkType)
        private val tvCoords: TextView = itemView.findViewById(R.id.map_tvLandmarkCoords)
        private val btnRen: TextView = itemView.findViewById(R.id.map_btnLandmarkRename)
        private val btnDel: TextView = itemView.findViewById(R.id.map_btnLandmarkDelete)

        fun bind(pos: Int, lm: LandmarkItem) {
            val colors = ThemeManager.currentColors
            val r = itemView.dp(4f)

            val isSelected = lm.id == selectedId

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
                setSelected(lm.id)
            }

            tvIndex.text = "${pos + 1}"
            tvIndex.background = ovalDrawable(colors.accentCyan)
            tvIndex.setTextColor(colors.accentCyan.onColor())

            tvName.text = lm.name
            tvName.setTextColor(colors.textPrimary)

            val mt = landmarkTypeToMarkerType(lm.landmarkType)
            tvType.text = mt.label
            val typeColor = when (lm.landmarkType) {
                1 -> colors.accentOrange
                2 -> colors.accentGreen
                4 -> colors.accentRed
                3 -> colors.accentCyan
                6 -> colors.accentOrange  // 起点
                7 -> colors.accentRed     // 终点
                else -> colors.accentPurple
            }
            tvType.background = roundedRectDrawable(typeColor, r)
            tvType.setTextColor(typeColor.onColor())

            tvCoords.text = Fmt.point2(lm.x, lm.y)
            tvCoords.setTextColor(colors.textSecondary)

            bindBtn(btnRen, colors.accentGreen, r) { onRename(lm) }
            bindBtn(btnDel, colors.accentRed, r) { onDelete(lm) }
        }

        private fun bindBtn(btn: TextView, bgColor: Int, r: Float, onClick: () -> Unit) {
            btn.setTextColor(bgColor.onColor())
            btn.background = rippleRoundBackground(bgColor, r)
            btn.setOnClickListener { onClick() }
        }
    }
}