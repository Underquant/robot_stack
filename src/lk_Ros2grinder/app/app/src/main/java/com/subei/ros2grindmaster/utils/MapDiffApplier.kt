package com.subei.ros2grindmaster.utils

import com.subei.ros2grindmaster.data.model.MapDiffData
import com.subei.ros2grindmaster.data.model.dedupKey
import com.subei.ros2grindmaster.data.model.toFullByteArray

/**
 * 地图差分去重 + 下发（各页面共用）。
 *
 * 背景：`RobotData.mergeWith` 会保留上一包的 `mapDiff`，而后端内容未变时不再推
 * `map_diff` 字段 ⟹ 页面每条 WS 消息都会拿到同一包差分。不去重的话：
 * - 增量包：每 0.5s 重写同一批格子（GL 局部纹理上传）；
 * - 全量包：重复分配 w*h 字节 + 整图重建 + 整幅纹理上传。
 *
 * 指纹优先用后端 [MapDiffData.seq]（O(1)），旧后端未下发 seq 时回退内容哈希。
 * 底图整幅替换时调 [resetIncremental]；换图/WS 重连（seq 可能从头计数）时调 [reset]。
 */
class MapDiffApplier(
    /**
     * 全量下发。[onApplied] 在整图重建完成后回调
     * （建图页依赖新包围盒的取景必须放在回调里）。
     */
    private val applyFull: (
        bytes: ByteArray, w: Int, h: Int, ox: Double, oy: Double, res: Double,
        onApplied: (() -> Unit)?
    ) -> Unit,
    /** 增量下发 */
    private val applyIncremental: (changed: List<List<Int>>) -> Unit,
) {
    private var lastFullSig: Long? = null
    private var lastIncrementalSig: Long? = null

    /** @return true 表示本次确实下发了更新（被去重时返回 false） */
    fun apply(mapDiff: MapDiffData, onApplied: (() -> Unit)? = null): Boolean {
        if (mapDiff.full) {
            if (mapDiff.changed.isEmpty()) return false
            // 先判重再分配：toFullByteArray 要分配 w*h 字节
            val sig = mapDiff.dedupKey()
            if (sig == lastFullSig) return false
            val bytes = mapDiff.toFullByteArray() ?: return false
            lastFullSig = sig
            applyFull(bytes, mapDiff.w, mapDiff.h, mapDiff.ox, mapDiff.oy, mapDiff.res, onApplied)
            return true
        }
        if (mapDiff.changed.isEmpty()) return false
        val sig = mapDiff.dedupKey()
        if (sig == lastIncrementalSig) return false
        lastIncrementalSig = sig
        applyIncremental(mapDiff.changed)
        onApplied?.invoke()
        return true
    }

    /** 底图整幅替换：增量是相对旧底图的，指纹必须失效（全量指纹不受影响） */
    fun resetIncremental() {
        lastIncrementalSig = null
    }

    /** 换图 / WS 重连：后端 seq 可能从头计数，全量+增量指纹一起失效 */
    fun reset() {
        lastFullSig = null
        lastIncrementalSig = null
    }
}
