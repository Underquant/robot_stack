package com.subei.ros2grindmaster.widget.dialog

import android.app.Activity
import android.app.Dialog
import android.content.Context
import androidx.fragment.app.Fragment
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import kotlinx.coroutines.CancellationException
import java.util.concurrent.atomic.AtomicBoolean

/**
 * 受保护操作失败信号：在 [guardedOperation] 的 block 中抛出即视为"操作失败"，
 * 工具类会关闭加载态并弹出【必须手动关闭】的失败对话框，同时写入操作日志。
 */
class OperationFailedException(
    val failTitle: String = "操作失败",
    override val message: String,
) : Exception(message)

/**
 * [guardedOperation] 的 block 里用：失败（含 `apiClient` 为 null 的"未连接"）即抛
 * [OperationFailedException]，成功什么都不做。
 *
 * 为什么必须有它：[guardedOperation] 的契约是"block 正常返回 = 成功"，而
 * `RobotManager.apiClient?.xxx(...)` 的返回值若是 block 的最后一条表达式就**被直接丢弃**
 * —— 后端回 Error、或 apiClient 未连接时 block 照样正常返回，工具类于是弹出
 * "✅ 操作成功"，紧接着的列表刷新又拉回旧数据，用户看到的是自相矛盾的界面。
 * 2026-09-23 在删除标点 / 启用禁用用户 / 重置密码 / 取消导航四处踩到。
 *
 * 不要写成 `val r = ...; if (r !is ApiResult.Success) throw ...` —— 那正是本函数要消掉的样板。
 */
fun ApiResult<*>?.orThrow(default: String = "未知错误") {
    if (this !is ApiResult.Success) {
        throw OperationFailedException(message = this?.message ?: default)
    }
}

/** 全局互斥：同一时刻只允许一个普通受保护操作在跑，防止并发/连点 */
private val _operationBusy = AtomicBoolean(false)

/**
 * 安全操作通道（暂停/结束）互斥：安全操作之间仍串行，但不与普通操作互斥。
 *
 * 为什么不共用 [_operationBusy]：普通操作可能耗时较长（切图、删图、标点批处理），
 * 若暂停/结束也被它挡住，急停指令根本发不出去。安全操作允许与普通操作并发，
 * 由后端裁决最终状态。
 */
private val _safetyBusy = AtomicBoolean(false)

/**
 * 是否有受保护操作正在执行（含安全操作）。
 * 供生命周期回调等非主动触发路径（如 Fragment.onResume 刷新地图列表）判断：
 * 操作指令未完成前不插入其它请求，避免与导航/标点等指令并发打到后端。
 */
fun isGuardedOperationRunning(): Boolean = _operationBusy.get() || _safetyBusy.get()

/**
 * 统一"受保护操作"执行器（Fragment 版）。
 *
 * 满足机器人操作类的统一过程保护：
 * 1. 互斥防连点：上一个受保护操作未结束前，拒绝新的操作并提示"操作进行中"；
 * 2. 操作中保护：立即弹出模态"操作中..."，阻断其它点击；
 * 3. 执行 [block]：正常返回 = 成功；抛出 [OperationFailedException] = 失败；
 * 4. 成功：loading 原地切换为"✅ [okText]"，2 秒后自动关闭；
 * 5. 失败：关闭 loading，弹出【必须手动关闭】的失败对话框展示原因；
 * 6. 日志：成功/失败均通过 [onLog] 记录一条操作日志（含失败原因）。
 *
 * @param safety 安全操作（暂停/结束）：不受普通操作互斥阻塞，但安全操作之间串行。
 *               普通操作耗时较长时，急停指令仍必须发得出去。
 *
 * 注意：需在 Fragment 主线程（viewLifecycleOwner.lifecycleScope.launch）中调用。
 *
 * @return true=成功；false=失败或被互斥拦截
 */
suspend fun Fragment.guardedOperation(
    loadingMsg: String = "操作中...",
    okText: String = "操作成功",
    actionName: String = "操作",
    safety: Boolean = false,
    onLog: ((type: String, message: String) -> Unit)? = null,
    block: suspend () -> Unit,
): Boolean {
    if (!isAdded) return false
    return runGuardedOperation(requireContext(), loadingMsg, okText, actionName, safety, onLog, block)
}

/**
 * 统一"受保护操作"执行器（Activity 版），行为与 Fragment 版一致。
 */
suspend fun Activity.guardedOperation(
    loadingMsg: String = "操作中...",
    okText: String = "操作成功",
    actionName: String = "操作",
    safety: Boolean = false,
    onLog: ((type: String, message: String) -> Unit)? = null,
    block: suspend () -> Unit,
): Boolean {
    if (isFinishing || isDestroyed) return false
    return runGuardedOperation(this, loadingMsg, okText, actionName, safety, onLog, block)
}

private suspend fun runGuardedOperation(
    context: Context,
    loadingMsg: String,
    okText: String,
    actionName: String,
    safety: Boolean,
    onLog: ((type: String, message: String) -> Unit)?,
    block: suspend () -> Unit,
): Boolean {
    // 1. 互斥防连点：安全操作只与安全操作互斥，不被普通操作挡住
    val busy = if (safety) _safetyBusy else _operationBusy
    if (!busy.compareAndSet(false, true)) {
        CommonToast.show(context, "上一操作仍在进行中，请稍候")
        return false
    }
    var dialog: Dialog? = null
    try {
        // 2. 模态"操作中"保护（不可取消、阻断其它操作）
        dialog = createLoadingDialog(context, loadingMsg)
        try {
            dialog.show()
        } catch (_: Exception) {
            return false
        }

        // 3. 执行主体：正常返回 = 成功；抛 OperationFailedException / 其它异常 = 失败
        block()

        // 4. 成功：原地切换为"✅ okText"，2 秒自动关闭
        onLog?.invoke("info", "$actionName：$okText")
        dialog.showResult("✅ $okText")
        return true
    } catch (e: CancellationException) {
        // 页面关闭导致协程取消：只收掉加载框，不再向已退出的 Activity 弹失败框。
        dismissQuietly(dialog)
        throw e
    } catch (e: OperationFailedException) {
        // 5a. 业务失败：手动关闭的失败框
        onLog?.invoke("error", "$actionName 失败：${e.message}")
        dismissQuietly(dialog)
        ActionFailDialog.show(context, e.message, e.failTitle)
        return false
    } catch (e: Exception) {
        // 5b. 未知异常
        val msg = e.message ?: e.javaClass.simpleName
        onLog?.invoke("error", "$actionName 异常：$msg")
        dismissQuietly(dialog)
        ActionFailDialog.show(context, msg)
        return false
    } finally {
        busy.set(false)
    }
}

private fun dismissQuietly(dialog: Dialog?) {
    try {
        if (dialog?.isShowing == true) dialog.dismiss()
    } catch (_: Exception) {
        // Activity 已销毁等情况忽略
    }
}
