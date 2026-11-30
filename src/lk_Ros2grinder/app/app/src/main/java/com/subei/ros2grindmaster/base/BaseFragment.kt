package com.subei.ros2grindmaster.base

import android.content.Context
import android.os.Bundle
import android.view.View
import androidx.fragment.app.Fragment
import com.subei.ros2grindmaster.contract.FragmentCallback
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.util.themeAttrColor

/**
 * Fragment 基类 — 提供通用功能
 */
abstract class BaseFragment : Fragment() {

    /** FragmentCallback 接口引用（由 MainActivity 实现） */
    protected var callback: FragmentCallback? = null

    override fun onAttach(context: Context) {
        super.onAttach(context)
        // 获取 FragmentCallback 接口
        if (context is FragmentCallback) {
            callback = context
        }
    }

    override fun onViewCreated(view: View, savedInstanceState: Bundle?) {
        super.onViewCreated(view, savedInstanceState)
        // 根布局消费自身范围内的空白触摸。
        // 多个 Fragment 共用同一个容器，若根布局不是 clickable，点在空白处时事件
        // 无人消费会回传给父容器，父容器继续派发给同一容器里的其它 Fragment
        // —— 表现为"点当前页面却触发另一个页面"。
        view.isClickable = true
    }

    override fun onDetach() {
        super.onDetach()
        callback = null
    }

    /** 获取 LogAdapter（如果已连接） */
    protected fun getLogAdapter() = callback?.logAdapter

    /** 从当前主题解析 ?attr/sb_* 颜色值 */
    protected fun themeColor(attr: Int): Int = requireContext().themeAttrColor(attr)

    /** 通用 Toast 提示 */
    protected fun toast(message: CharSequence) {
        CommonToast.show(requireContext(), message)
    }
}