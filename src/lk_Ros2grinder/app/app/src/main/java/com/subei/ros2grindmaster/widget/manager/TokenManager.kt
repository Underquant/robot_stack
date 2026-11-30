package com.subei.ros2grindmaster.widget.manager

import android.content.Context
import android.content.SharedPreferences
import com.subei.ros2grindmaster.config.Config

/**
 * JWT 令牌管理器 — 存储/读取/注入请求头
 */
object TokenManager {

    private const val KEY_TOKEN = "jwt_token"
    private const val KEY_USER_ID = "user_id"
    private const val KEY_USERNAME = "username"
    private const val KEY_NICKNAME = "nickname"
    private const val KEY_USER_ROLE = "user_role"

    private var prefs: SharedPreferences? = null
    @Volatile private var _cachedToken: String? = null
    @Volatile private var _cachedRole: Int = 2  // 默认操作员

    fun init(context: Context) {
        prefs = context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
        _cachedToken = prefs?.getString(KEY_TOKEN, null)
        _cachedRole = prefs?.getInt(KEY_USER_ROLE, 2) ?: 2
    }

    /** 获取 token */
    fun getToken(): String? = _cachedToken

    /** 获取角色 */
    fun getRole(): Int = _cachedRole

    /** 是否已登录 */
    fun isLoggedIn(): Boolean = !_cachedToken.isNullOrEmpty()

    /** 保存登录信息 */
    fun saveLogin(token: String, userId: Long, username: String, nickname: String, role: Int) {
        _cachedToken = token
        _cachedRole = role
        prefs?.edit()?.apply {
            putString(KEY_TOKEN, token)
            putLong(KEY_USER_ID, userId)
            putString(KEY_USERNAME, username)
            putString(KEY_NICKNAME, nickname)
            putInt(KEY_USER_ROLE, role)
        }?.apply()
    }

    /** 清除登录信息（退出） */
    fun clear() {
        _cachedToken = null
        _cachedRole = 2
        prefs?.edit()?.apply {
            remove(KEY_TOKEN)
            remove(KEY_USER_ID)
            remove(KEY_USERNAME)
            remove(KEY_NICKNAME)
            remove(KEY_USER_ROLE)
            remove(Config.KEY_PASSWORD)
        }?.apply()
    }

    /** 构建带 Authorization 头的 Request.Builder */
    fun authHeader(): String? {
        val token = _cachedToken ?: return null
        return "Bearer $token"
    }

    /** 获取昵称 */
    fun getNickname(): String = prefs?.getString(KEY_NICKNAME, "") ?: ""

    /** 获取用户名 */
    fun getUsername(): String = prefs?.getString(KEY_USERNAME, "") ?: ""

    /** 获取用户 ID */
    fun getUserId(): Long = prefs?.getLong(KEY_USER_ID, 0L) ?: 0L

    /** 获取保存的主机地址，无则返回默认值（统一收口，避免各页面重复读 prefs） */
    fun getHost(): String = prefs?.getString(Config.KEY_HOST, Config.DEFAULT_HOST) ?: Config.DEFAULT_HOST

    /** 获取保存的端口号，无则返回默认值 */
    fun getPort(): Int = prefs?.getInt(Config.KEY_PORT, Config.DEFAULT_PORT) ?: Config.DEFAULT_PORT
}
