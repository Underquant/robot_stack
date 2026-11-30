package com.subei.ros2grindmaster.network.api

/**
 * 统一 API 返回结果包装
 *
 * 后端所有接口返回格式统一为 { status: "ok"/"success"/..., ... }
 * 使用此类统一判断 status 并返回结构化结果。
 */
sealed class ApiResult<out T> {

    /** 成功时不携带错误信息，失败时携带错误描述 */
    abstract val message: String?

    /** 成功，携带已校验的数据 */
    data class Success<T>(val data: T) : ApiResult<T>() {
        override val message: String? = null
    }

    /** 失败，携带错误描述 */
    data class Error(override val message: String) : ApiResult<Nothing>()

    companion object {
        /**
         * 判断 status 是否为成功
         */
        fun isSuccessStatus(status: String?): Boolean =
            status in listOf("ok", "success")
    }
}
