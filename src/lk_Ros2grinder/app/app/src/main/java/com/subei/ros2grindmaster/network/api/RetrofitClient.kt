package com.subei.ros2grindmaster.network.api

import android.content.Context
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.widget.manager.TokenManager
import okhttp3.Interceptor
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.Cache
import okhttp3.OkHttpClient
import okhttp3.Response
import retrofit2.Retrofit
import retrofit2.converter.gson.GsonConverterFactory
import java.io.File
import java.util.concurrent.TimeUnit

/**
 * Retrofit 客户端单例 — 管理 OkHttpClient 和 Retrofit 实例。
 *
 * 特性：
 * - 认证拦截器：自动从 TokenManager 读取 token 并添加到 Authorization 头
 * - 日志拦截器：记录所有 HTTP 请求/响应（与 ApiClient 原有行为一致）
 * - 超时配置：从 Config 读取
 */
object RetrofitClient {

    /** 日志记录时响应体的最大长度阈值（超过此值会被截断） */
    private const val LOG_BODY_LENGTH_THRESHOLD = 500
    /** 截断后保留的字符数 */
    private const val LOG_BODY_TRUNCATE_LENGTH = 300
    private const val LOG_BODY_SKIP_LIMIT = 64L * 1024L
    /** 响应体超过此字节数时完全不读入内存（避免大地图/图片响应导致 OOM） */
    private const val HTTP_CACHE_BYTES = 32L * 1024L * 1024L

    private var retrofit: Retrofit? = null
    private var currentHost: String = ""
    private var currentPort: Int = 0
    private var httpCache: Cache? = null

    /**
     * 启用 GET 响应磁盘缓存。地图接口使用 ETag + Cache-Control: no-cache，
     * 重启 App 后会先带 If-None-Match 校验，未变化时服务端只回 304。
     */
    @Synchronized
    fun initHttpCache(context: Context) {
        if (httpCache != null) return
        httpCache = Cache(File(context.cacheDir, "http_cache"), HTTP_CACHE_BYTES)
    }

    /** 日志拦截器，与 ApiClient 原有日志行为一致 */
    private val loggingInterceptor = Interceptor { chain ->
        val request = chain.request()
        val startTime = System.currentTimeMillis()
        android.util.Log.d("HTTP", ">>> ${request.method} ${request.url}")
        try {
            val response: Response = chain.proceed(request)
            val elapsed = System.currentTimeMillis() - startTime
            val body = response.body
            val contentLength = body?.contentLength() ?: -1L
            // 大响应体（如地图详情内嵌 base64 大图）绝不 string() 读入内存，直接透传避免 OOM
            // 未知长度（典型为透明 gzip）和大响应不读取正文，只记录状态与长度。
            if (contentLength < 0L || contentLength > LOG_BODY_SKIP_LIMIT) {
                android.util.Log.d(
                    "HTTP",
                    "<<< ${response.code} (${elapsed}ms): body ${if (contentLength < 0) "unknown" else "${contentLength}B"} skipped"
                )
                response
            } else {
                val respBody = body?.string()
                val logBody = if (respBody != null && respBody.length > LOG_BODY_LENGTH_THRESHOLD) {
                    respBody.take(LOG_BODY_TRUNCATE_LENGTH) + " ... (truncated, ${respBody.length} chars)"
                } else {
                    respBody ?: "no body"
                }
                android.util.Log.d("HTTP", "<<< ${response.code} (${elapsed}ms): $logBody")
                if (respBody != null) {
                    response.newBuilder()
                        .body(
                            okhttp3.ResponseBody.create(
                                body.contentType() ?: "application/json; charset=utf-8".toMediaType(),
                                respBody,
                            )
                        )
                        .build()
                } else {
                    response
                }
            }
        } catch (e: Exception) {
            android.util.Log.e("HTTP", "XXX ${request.method} ${request.url} failed: ${e.message}")
            throw e
        }
    }

    private val authInterceptor = Interceptor { chain ->
        val request = chain.request()
        val authHeader = TokenManager.authHeader()
        if (authHeader != null) {
            chain.proceed(request.newBuilder().header("Authorization", authHeader).build())
        } else {
            chain.proceed(request)
        }
    }

    private val client by lazy {
        OkHttpClient.Builder()
            .cache(httpCache)
            .connectTimeout(Config.HTTP_CONNECT_TIMEOUT.toLong(), TimeUnit.SECONDS)
            .readTimeout(Config.HTTP_READ_TIMEOUT.toLong(), TimeUnit.SECONDS)
            .addInterceptor(authInterceptor)
            .addInterceptor(loggingInterceptor)
            .build()
    }

    /** 长超时客户端：用于自动定位等可能耗时 1~2 分钟的接口 */
    private val longTimeoutClient by lazy {
        OkHttpClient.Builder()
            .cache(httpCache)
            .connectTimeout(Config.HTTP_CONNECT_TIMEOUT.toLong(), TimeUnit.SECONDS)
            .readTimeout(180, TimeUnit.SECONDS)
            .addInterceptor(authInterceptor)
            .addInterceptor(loggingInterceptor)
            .build()
    }

    private var longTimeoutRetrofit: Retrofit? = null
    private var longTimeoutHost: String = ""
    private var longTimeoutPort: Int = 0

    /** 二进制接口客户端：不读取正文做日志，避免 JPEG 等数据被字符串重编码损坏。 */
    private val binaryClient by lazy { createAuthClient() }
    private var binaryRetrofit: Retrofit? = null
    private var binaryHost: String = ""
    private var binaryPort: Int = 0

    /**
     * 获取 RetrofitService 实例。
     * 当 host/port 变化时自动重建 Retrofit 实例。
     */
    fun getService(host: String, port: Int): RetrofitService {
        if (retrofit == null || host != currentHost || port != currentPort) {
            currentHost = host
            currentPort = port
            retrofit = Retrofit.Builder()
                .baseUrl("http://$host:$port/")
                .client(client)
                .addConverterFactory(GsonConverterFactory.create())
                .build()
        }
        return retrofit?.create(RetrofitService::class.java) ?: throw IllegalStateException("Retrofit not initialized")
    }

    /**
     * 获取长超时 RetrofitService 实例（readTimeout=180s）。
     * 用于自动定位等可能耗时 1~2 分钟的接口，避免默认 30s read timeout 提前断开。
     */
    fun getLongTimeoutService(host: String, port: Int): RetrofitService {
        if (longTimeoutRetrofit == null || host != longTimeoutHost || port != longTimeoutPort) {
            longTimeoutHost = host
            longTimeoutPort = port
            longTimeoutRetrofit = Retrofit.Builder()
                .baseUrl("http://$host:$port/")
                .client(longTimeoutClient)
                .addConverterFactory(GsonConverterFactory.create())
                .build()
        }
        return longTimeoutRetrofit?.create(RetrofitService::class.java)
            ?: throw IllegalStateException("Long-timeout Retrofit not initialized")
    }

    /** 获取二进制接口专用 RetrofitService（无日志正文拦截器）。 */
    fun getBinaryService(host: String, port: Int): RetrofitService {
        if (binaryRetrofit == null || host != binaryHost || port != binaryPort) {
            binaryHost = host
            binaryPort = port
            binaryRetrofit = Retrofit.Builder()
                .baseUrl("http://$host:$port/")
                .client(binaryClient)
                .addConverterFactory(GsonConverterFactory.create())
                .build()
        }
        return binaryRetrofit?.create(RetrofitService::class.java)
            ?: throw IllegalStateException("Binary Retrofit not initialized")
    }

    /**
     * 创建一个带认证（Authorization）拦截器的 OkHttpClient，支持自定义超时。
     * 不含日志拦截器，避免二进制响应体（如缩略图 PNG）被 string() 转换损坏。
     */
    fun createAuthClient(
        connectTimeout: Long = Config.HTTP_CONNECT_TIMEOUT.toLong(),
        readTimeout: Long = Config.HTTP_READ_TIMEOUT.toLong(),
        timeUnit: TimeUnit = TimeUnit.SECONDS
    ): OkHttpClient = OkHttpClient.Builder()
        .cache(httpCache)
        .connectTimeout(connectTimeout, timeUnit)
        .readTimeout(readTimeout, timeUnit)
        .addInterceptor(authInterceptor)
        .build()
}
