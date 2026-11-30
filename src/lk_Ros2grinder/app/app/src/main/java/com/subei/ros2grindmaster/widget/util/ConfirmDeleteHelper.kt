package com.subei.ros2grindmaster.widget.util

import android.app.Activity
import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog

/**
 * 删除确认对话框 —— 收敛原先散在 6 个 Activity 里各写一遍的 AlertDialog.Builder。
 *
 * 统一前每处的「标题 / 正文 / 两个按钮文案」都要人眼抄一遍，且其中
 * MapEditActivity.onDeleteMap 与 MapSelectActivity.confirmDeleteMap 已经抄成了逐字
 * 相同的两份 —— 改文案必然漏改。收敛后文案只有这一处。
 *
 * 只负责「问一句」：点[确认]后做什么由 [onConfirm] 决定（通常是
 * `guardedOperation`，见 widget/dialog/OperationGuard.kt）。
 *
 * 可取消性保持默认（点弹窗外部可关闭），与统一前 6 处相同 —— 原实现都没调
 * setCancelable，这里也不加。
 *
 * @param message     正文，需自带对象描述（如 "确定删除标点「xx」吗？"）
 * @param title       标题，默认"确认删除"
 * @param confirmText 确认按钮文案，默认"删除"
 */
fun Activity.confirmDelete(
    message: CharSequence,
    title: String = "确认删除",
    confirmText: String = "删除",
    onConfirm: () -> Unit,
) {
    // 自定义 Sb 弹框（原 Material AlertDialog）：与作业/连接等弹框同一套外壳
    SbConfirmDialog.show(
        context = this,
        title = title,
        message = message,
        confirmText = confirmText,
        danger = true,
        onConfirm = onConfirm
    )
}
