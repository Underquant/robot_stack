package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.view.View
import android.widget.TextView
import com.google.android.material.chip.ChipGroup
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.widget.common.SbSliderView
import com.subei.ros2grindmaster.widget.dialog.BaseDialog
import kotlin.math.roundToInt

/**
 * 作业开始确认对话框 — 点「开始作业」时弹，在这里把本次作业的
 * 开始段 / 结束段 / 停障 一次调好，确认后直接开始。
 *
 * 工作宽度 / 车体宽度**不在本框**：它们决定牛耕行距、选区边界内缩量与避障安全半径，
 * 属于「选路径之前」就要定下来的参数，改动后车机要按新值重算路径 —— 放在自动页
 * 左侧任务区，与「作业区域 / 路径方案」同区调节，不在这里重复。
 *
 * 段号口径：对外**一律 1-based**（从「第 1 段」起数，与下发口径的换算只在本文件内），
 * 内部与下发仍是**绝对 0-based**（车机 /segment_labels 的段标签、/segment_progress 分子、
 * 后端 seg_from/seg_to、region_server._parse_seg_range 都是 0-based）。
 * 换算只在 [show] 里一处：展示时 +1、提交时 -1。
 *
 * 结束段停在最大段号时按"到末尾"下发（后端 seg_to = -1）：车机路径是增量滚动规划出来的，
 * 弹框这一刻的段数还不是最终值，写死具体段号会让作业在规划补齐前就提前结束。
 *
 * ── 预计时长 ────────────────────────────────────────────────────────────
 * 车机/后端都没有在线 ETA 字段，这里的估算是**纯折算**（见 [perSegmentSec] /
 * [fallbackTotalSec] 两个入参）。两种依据优先级：
 *   1. 历史实测 —— 最近几次作业的 duration_sec / segment_total 均值。真实数据，天然
 *      包含转弯、加减速、绕障停顿，比任何公式都准；缺点是换区域/换方案后不再适用。
 *   2. 区域估算 —— 后端 region_stats.estimated_duration_min（= 面积/有效幅宽/作业速度），
 *      按总段数平摊。不含转弯与加减速，只作"从没跑过作业"时的兜底。
 * 两者都拿不到时整行隐藏，不显示假数字。
 */
object JobStartDialog : BaseDialog() {

    /**
     * 确认结果（弹框已自行关闭后回调）。
     *
     * @param segFrom  起始段（绝对 0-based）；null = 不限制段范围（当前拿不到路径）
     * @param segTo    结束段；-1 = 到路径末尾；null 同 [segFrom]
     * @param obstacleMode 停障模式：Config.Grinder.OBSTACLE_STOP / OBSTACLE_OFF
     */
    data class Result(
        val segFrom: Int?,
        val segTo: Int?,
        val obstacleMode: String,
    )

    /**
     * @param totalSegments  本次作业路径的总段数（= 段号最大值 + 1）；<=0 表示当前拿不到路径
     * @param defaultFrom    起始段（绝对 0-based），由调用方按上次选择/当前进度段算好传进来
     * @param defaultTo      结束段（绝对 0-based；-1 = 到末尾）
     * @param obstacleMode   停障默认值（Config.Grinder.OBSTACLE_STOP / OBSTACLE_OFF）
     * @param perSegmentSec  平均每段耗时（秒），来自历史作业实测；<=0 表示没有历史数据
     * @param fallbackTotalSec 整区域预计总耗时（秒），来自后端区域估算；<=0 表示拿不到
     * @param onConfirm      点「开始作业」的回调（弹框已自行关闭）
     * @return true=已弹出；false=已有弹框在显示等，调用方可在下一拍重试
     */
    fun show(
        context: Context,
        totalSegments: Int,
        defaultFrom: Int,
        defaultTo: Int,
        obstacleMode: String,
        perSegmentSec: Double = 0.0,
        fallbackTotalSec: Double = 0.0,
        onConfirm: (Result) -> Unit,
    ): Boolean {
        return showDialog(context, R.layout.dialog_job_start, cancelable = true,
            canceledOnTouchOutside = true) {
            val tvTotal = findViewById<TextView>(R.id.tvJobStartTotal)
            val tvDuration = findViewById<TextView>(R.id.tvJobStartDuration)
            val tvHint = findViewById<TextView>(R.id.tvJobStartHint)
            val rowDuration = findViewById<View>(R.id.jobStartDurationRow)
            val sbFrom = findViewById<SbSliderView>(R.id.sbDialogSegFrom)
            val sbTo = findViewById<SbSliderView>(R.id.sbDialogSegTo)
            val cgObstacle = findViewById<ChipGroup>(R.id.cgDialogObstacle)

            cgObstacle.check(
                if (obstacleMode == Config.Grinder.OBSTACLE_OFF) R.id.chipDialogObsOff
                else R.id.chipDialogObsStop
            )

            // 每段耗时(秒) + 依据来源: 优先历史实测, 其次后端区域估算平摊, 都没有则整行隐藏
            val perSegSec: Double
            val source: EstSource
            when {
                perSegmentSec > 0 -> {
                    perSegSec = perSegmentSec
                    source = EstSource.HISTORY
                }
                totalSegments > 0 && fallbackTotalSec > 0 -> {
                    perSegSec = fallbackTotalSec / totalSegments
                    source = EstSource.AREA
                }
                else -> {
                    perSegSec = 0.0
                    source = EstSource.NONE
                }
            }

            val submit: () -> Unit = {
                val segFrom: Int?
                val segTo: Int?
                if (totalSegments <= 0) {
                    segFrom = null
                    segTo = null
                } else {
                    val last = totalSegments - 1
                    // 控件值 = 内部段号 + 1，提交时换算回 0-based 并夹取
                    val f = (sbFrom.value.roundToInt() - 1).coerceIn(0, last)
                    val t = (sbTo.value.roundToInt() - 1).coerceIn(f, last)
                    segFrom = f
                    // 结束段停在最大段号 = "到末尾": 下发 -1, 免得写死的段号被后续
                    // 增量规划补齐的段甩在后面(见类注释)
                    segTo = if (t >= last) -1 else t
                }
                onConfirm(
                    Result(
                        segFrom = segFrom,
                        segTo = segTo,
                        obstacleMode = if (cgObstacle.checkedChipId == R.id.chipDialogObsOff)
                            Config.Grinder.OBSTACLE_OFF else Config.Grinder.OBSTACLE_STOP,
                    )
                )
            }

            findViewById<View>(R.id.btnJobStartCancel).setOnClickListener { dismiss() }
            findViewById<View>(R.id.btnJobStartConfirm).setOnClickListener {
                dismiss()
                submit()
            }

            if (totalSegments <= 0) {
                // 还没有路径（尚未框选/还在规划）：段范围两行整块隐藏，不下发段范围
                tvTotal.text = "--"
                tvHint.text = "当前还没有作业路径，开始后将执行整条路径。"
                sbFrom.visibility = View.GONE
                sbTo.visibility = View.GONE
                if (source == EstSource.NONE) rowDuration.visibility = View.GONE
                return@showDialog
            }

            val lastSeg = totalSegments - 1
            tvTotal.text = "$totalSegments 段"
            if (source == EstSource.NONE) rowDuration.visibility = View.GONE

            // 两个步进器量程 = 「第 1 段 ~ 第 N 段」；结束段拉到最大段号 = 到末尾
            val lastUi = (lastSeg + 1).toFloat()
            sbFrom.setRange(1f, lastUi)
            sbTo.setRange(1f, lastUi)
            val initFrom = (defaultFrom + 1).coerceIn(1, lastSeg + 1).toFloat()
            val initTo = ((if (defaultTo < 0) lastSeg else defaultTo) + 1)
                .coerceIn(1, lastSeg + 1).toFloat()
            sbFrom.value = initFrom
            sbTo.value = initTo.coerceAtLeast(initFrom)

            // 两端互相夹取：开始段被调到结束段之后把它顶上去，结束段被调到开始段之前拉下来。
            // 程序化赋值不触发回调，所以夹取不会递归。
            fun refreshRangeInfo() {
                val fUi = sbFrom.value.roundToInt()
                val tUi = sbTo.value.roundToInt()
                val count = (tUi - fUi + 1).coerceAtLeast(1)
                if (source != EstSource.NONE) {
                    tvDuration.text = formatEstimate(perSegSec * count)
                }
                val toEnd = tUi >= lastSeg + 1
                tvHint.text = buildString {
                    append(
                        if (toEnd) "执行第 $fUi 段 ~ 末尾 · 共 $count 段。"
                        else "执行第 $fUi ~ $tUi 段 · 共 $count 段。"
                    )
                    append("段号从 1 起。")
                    when (source) {
                        EstSource.HISTORY -> append("预计时长按最近作业实测折算，仅供参考。")
                        EstSource.AREA -> append("预计时长按区域面积与作业速度估算，不含转弯耗时，仅供参考。")
                        EstSource.NONE -> Unit
                    }
                }
            }
            sbFrom.onValueChanged = {
                if (sbTo.value < sbFrom.value) sbTo.value = sbFrom.value
                refreshRangeInfo()
            }
            sbTo.onValueChanged = {
                if (sbFrom.value > sbTo.value) sbFrom.value = sbTo.value
                refreshRangeInfo()
            }
            refreshRangeInfo()
        }
    }

    /** 预计时长的依据来源 —— 只影响提示文案，让用户知道这个数是怎么来的 */
    private enum class EstSource { HISTORY, AREA, NONE }

    /**
     * 秒 → 粗估文案。估算本身就带误差，所以刻意不显示秒（"约 43 分钟"而不是"42:37"），
     * 避免假精确。
     */
    private fun formatEstimate(sec: Double): String {
        val minutes = sec / 60.0
        return when {
            minutes < 1.0 -> "不到 1 分钟"
            minutes < 60.0 -> "约 ${minutes.roundToInt()} 分钟"
            else -> {
                val h = (minutes / 60.0).toInt()
                val m = (minutes - h * 60.0).roundToInt()
                // 分钟四舍五入可能进位到 60，归一成整小时，避免出现"约 1 小时 60 分"
                when {
                    m >= 60 -> "约 ${h + 1} 小时"
                    m == 0 -> "约 $h 小时"
                    else -> "约 $h 小时 $m 分"
                }
            }
        }
    }
}
