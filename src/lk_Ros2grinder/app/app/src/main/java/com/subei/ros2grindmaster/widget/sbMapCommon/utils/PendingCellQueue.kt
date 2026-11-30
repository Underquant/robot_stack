package com.subei.ros2grindmaster.widget.sbMapCommon.utils

import java.util.BitSet

/**
 * 待烘焙的增量 cell 索引队列。
 *
 * - 内部用可增长 [IntArray]，避免 `MutableList<Int>` 逐格装箱；
 * - 用 [BitSet] 去重：同一格在两次烘焙之间重复入队没有意义（烘焙读的是 rawBytes 的最新值），
 *   而去重后 [size] 反映真实待处理格数，不会因重复入队提前触发「超过上限改整图重建」。
 *
 * [clear] 会把位图一并清零（保留已分配容量，最大为 mapW*mapH 个 bit）。
 */
internal class PendingCellQueue(initialCapacity: Int = 256) {

    private var data = IntArray(initialCapacity)
    private val seen = BitSet()

    var size = 0
        private set

    fun add(idx: Int) {
        if (seen.get(idx)) return
        seen.set(idx)
        if (size == data.size) data = data.copyOf(data.size * 2)
        data[size++] = idx
    }

    operator fun get(index: Int): Int = data[index]

    fun isEmpty(): Boolean = size == 0

    fun isNotEmpty(): Boolean = size != 0

    fun clear() {
        size = 0
        seen.clear()
    }
}
