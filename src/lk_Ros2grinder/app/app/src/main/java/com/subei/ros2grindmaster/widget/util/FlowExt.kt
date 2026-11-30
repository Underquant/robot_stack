package com.subei.ros2grindmaster.widget.util

import androidx.fragment.app.Fragment
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleOwner
import androidx.lifecycle.lifecycleScope
import androidx.lifecycle.repeatOnLifecycle
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.collectLatest
import kotlinx.coroutines.launch

/**
 * Flow 订阅扩展 — 替代手写 `lifecycleScope.launch { repeatOnLifecycle(STARTED) { flow.collect {...} } }` 样板。
 *
 * 在 [owner] 处于 STARTED 状态期间收集，离开 STARTED 自动挂起、销毁时自动取消。
 */

/** 在 [owner] STARTED 期间收集 Flow（每帧串行处理） */
fun <T> Flow<T>.collectWhileStarted(owner: LifecycleOwner, action: suspend (T) -> Unit) {
    owner.lifecycleScope.launch {
        owner.repeatOnLifecycle(Lifecycle.State.STARTED) {
            collect(action)
        }
    }
}

/** 在 [owner] STARTED 期间收集 Flow（新值到来时取消未完成的旧处理） */
fun <T> Flow<T>.collectLatestWhileStarted(owner: LifecycleOwner, action: suspend (T) -> Unit) {
    owner.lifecycleScope.launch {
        owner.repeatOnLifecycle(Lifecycle.State.STARTED) {
            collectLatest(action)
        }
    }
}

/*
 * 下面两个重载专供 Fragment 的「整页重渲染」订阅使用。
 *
 * MainActivity 用 add()+hide() 切 tab，被隐藏的 Fragment 生命周期仍停留在 STARTED，
 * repeatOnLifecycle 拦不住它们 —— 不补 `isHidden` 判断的话，所有常驻页都会按推送频率
 * （摇杆路径约 20Hz）各自整页重渲染，6 个页面同时在跑。
 * 切回可见时的首次刷新由调用方在 onHiddenChanged 里补一次。
 */

/** 在 Fragment 可见期间收集 Flow（每帧串行处理），隐藏时只消费不处理 */
fun <T> Flow<T>.collectWhileVisible(
    owner: LifecycleOwner,
    fragment: Fragment,
    action: suspend (T) -> Unit
) {
    collectWhileStarted(owner) { if (!fragment.isHidden) action(it) }
}

/** 在 Fragment 可见期间收集 Flow（新值到来时取消未完成的旧处理），隐藏时只消费不处理 */
fun <T> Flow<T>.collectLatestWhileVisible(
    owner: LifecycleOwner,
    fragment: Fragment,
    action: suspend (T) -> Unit
) {
    collectLatestWhileStarted(owner) { if (!fragment.isHidden) action(it) }
}
