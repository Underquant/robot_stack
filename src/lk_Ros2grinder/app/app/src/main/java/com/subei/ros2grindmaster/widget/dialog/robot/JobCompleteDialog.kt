package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.view.View
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.BaseDialog
import com.subei.ros2grindmaster.widget.dialog.common.bindDialogHeader

/**
 * 作业完成对话框 — 作业自然跑完（段进度 100% 且 job_state 回到 idle）时弹出。
 *
 * 用弹框而非 toast：作业是长时任务，跑完时人往往不在屏幕前，
 * toast 一闪而过容易漏看；弹框需手动点「知道了」关闭，确保结论被看到。
 *
 * 明细来自后端作业记录（sweep_record）：App 侧收到完成信号时后端可能刚好处在
 * 收尾节拍前后，故先弹框（用已知数据兜底），再由调用方延时拉一次记录 [update] 回填。
 */
object JobCompleteDialog : BaseDialog() {

    /** 当前弹框根视图，用于弹框显示后由 [update] 回填明细 */
    private var rootView: View? = null

    /**
     * @param segments     本次完成的总段数（<=0 时显示 "--"）
     * @param areaText     已作业面积文案（如 "12.30 m²"），为空时显示 "--"
     * @param durationText 本次作业时长文案（如 "00:12:34"），为空时显示 "--"
     */
    fun show(context: Context, segments: Int, areaText: String?, durationText: String? = null) {
        rootView = null
        showDialog(context, R.layout.dialog_job_complete) {
            // 限定到外层 object: lambda 的接收者 View 自带 rootView(getter-only),
            // 不加限定会解析到它, 编译报 "Val cannot be reassigned"
            this@JobCompleteDialog.rootView = this
            // 图标头（成功绿圆 + ✔）
            bindDialogHeader(this, "✔", "作业完成", "本次作业已全部走完", R.attr.sb_success)
            // 弹出时的初始填充：缺的项统一显示 "--"
            findViewById<TextView>(R.id.tvJobDoneSegments).text =
                if (segments > 0) "$segments 段" else "--"
            findViewById<TextView>(R.id.tvJobDoneArea).text =
                areaText?.takeIf { it.isNotBlank() } ?: "--"
            findViewById<TextView>(R.id.tvJobDoneDuration).text =
                durationText?.takeIf { it.isNotBlank() } ?: "--"
            findViewById<View>(R.id.btnJobDoneClose).setOnClickListener { dismiss() }
        }
    }

    /**
     * 弹框显示中回填明细（后端收尾落库后拉到的作业记录）。
     *
     * 只写有值的项：后端记录若还在收尾（时长 0、作业面积未落账），拿 "--" 覆盖会把
     * 弹出时已有的选区面积抹掉。弹框已关闭时忽略，避免刷到已销毁的视图上。
     */
    fun update(segments: Int, areaText: String?, durationText: String?) {
        if (!isShowing) return
        val view = rootView ?: return
        if (segments > 0) {
            view.findViewById<TextView>(R.id.tvJobDoneSegments).text = "$segments 段"
        }
        areaText?.takeIf { it.isNotBlank() }?.let {
            view.findViewById<TextView>(R.id.tvJobDoneArea).text = it
        }
        durationText?.takeIf { it.isNotBlank() }?.let {
            view.findViewById<TextView>(R.id.tvJobDoneDuration).text = it
        }
    }

    override fun dismiss() {
        rootView = null
        super.dismiss()
    }
}
