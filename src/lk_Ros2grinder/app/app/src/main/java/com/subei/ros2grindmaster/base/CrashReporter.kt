package com.subei.ros2grindmaster.base

import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.sbtools.common.CrashUtils
import kotlinx.coroutines.runBlocking

/**
 * App 崩溃上报出口：把 [CrashUtils] 捕获的崩溃记录 POST 到车机本机后端
 * （协议 10 § 异常日志上报：App → 本机后端 → 平台 `/api/RosDeviceLog/error`）。
 *
 * App 侧**不持有平台配置 / 设备编号**，也不直连平台 —— 令牌与转发都由本机后端负责。
 * 后端未就绪（尚未 configure，apiClient 为空）时返回 false；崩溃记录已落本地文件，不丢。
 */
object CrashReporter {
    fun send(record: CrashUtils.CrashRecord): Boolean {
        val client = RobotManager.apiClient ?: return false
        return runCatching {
            runBlocking {
                client.reportCrash(
                    errType = record.errType,
                    module = record.module,
                    message = record.message,
                    stack = record.stack,
                    createdAt = record.createdAt,
                    appVersion = record.appVersion,
                    data = record.data,
                )
            }
        }.getOrDefault(false)
    }
}
