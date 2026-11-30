package com.subei.ros2grindmaster.ui.adapter

import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import androidx.recyclerview.widget.DiffUtil
import androidx.recyclerview.widget.ListAdapter
import androidx.recyclerview.widget.RecyclerView
import com.subei.ros2grindmaster.data.model.MapItem
import com.subei.ros2grindmaster.databinding.ItemMapListBinding
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import com.subei.ros2grindmaster.widget.util.visibleIf

class MapListAdapter(
    private val onItemClick: (MapItem) -> Unit
) : ListAdapter<MapItem, MapListAdapter.MapViewHolder>(DIFF_CALLBACK) {

    private var selectedName: String? = null
    /** 当前使用中的地图名：列表项显示"当前"徽标 */
    private var currentName: String? = null

    fun setSelectedName(name: String?) {
        if (selectedName == name) return
        val oldName = selectedName
        selectedName = name
        
        if (oldName != null) {
            val oldIndex = currentList.indexOfFirst { it.name == oldName }
            if (oldIndex != -1) notifyItemChanged(oldIndex)
        }
        if (name != null) {
            val newIndex = currentList.indexOfFirst { it.name == name }
            if (newIndex != -1) notifyItemChanged(newIndex)
        }
    }

    fun setCurrentName(name: String?) {
        if (currentName == name) return
        val oldName = currentName
        currentName = name
        if (oldName != null) {
            val oldIndex = currentList.indexOfFirst { it.name == oldName }
            if (oldIndex != -1) notifyItemChanged(oldIndex)
        }
        if (name != null) {
            val newIndex = currentList.indexOfFirst { it.name == name }
            if (newIndex != -1) notifyItemChanged(newIndex)
        }
    }

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): MapViewHolder {
        val binding = ItemMapListBinding.inflate(
            LayoutInflater.from(parent.context), parent, false
        )
        return MapViewHolder(binding)
    }

    override fun onBindViewHolder(holder: MapViewHolder, position: Int) {
        holder.bind(getItem(position))
    }

    inner class MapViewHolder(private val binding: ItemMapListBinding) : RecyclerView.ViewHolder(binding.root) {
        fun bind(map: MapItem) {
            binding.tvMapName.text = map.displayName.ifEmpty { map.name }
            binding.tvMapInfo.text = map.modifiedStr.ifEmpty {
                "${map.width}x${map.height} | ${map.areaM2}m²"
            }
            binding.tvMapMetrics.text = if (map.widthM > 0) {
                Fmt.fmt(
                    "%.1f×%.1fm | %.2f㎡ | %d点/%d区",
                    map.widthM, map.heightM, map.areaM2,
                    map.landmarkCount, map.areaCount
                )
            } else {
                Fmt.fmt("标注%d点 | %d区域", map.landmarkCount, map.areaCount)
            }
            
            val isSelected = selectedName == map.name
            binding.root.isActivated = isSelected
            // 跟随主题：选中用强调色，未选中用主文字色（修复浅色主题下硬编码近白文字不可见）
            val colors = ThemeManager.currentColors
            binding.tvMapName.setTextColor(
                if (isSelected) colors.accentColor
                else colors.textPrimary
            )

            // 当前地图徽标：强调色圆角背景
            val isCurrent = map.name == currentName
            binding.tvMapCurrentBadge.visibleIf(isCurrent)
            if (isCurrent) {
                binding.tvMapCurrentBadge.background =
                    roundedRectDrawable(colors.accentColor, binding.root.dp(4f))
            }
            
            binding.root.setOnClickListener { onItemClick(map) }
        }
    }

    companion object {
        private val DIFF_CALLBACK = object : DiffUtil.ItemCallback<MapItem>() {
            override fun areItemsTheSame(oldItem: MapItem, newItem: MapItem): Boolean {
                return oldItem.name == newItem.name
            }

            override fun areContentsTheSame(oldItem: MapItem, newItem: MapItem): Boolean {
                return oldItem == newItem
            }
        }
    }
}
