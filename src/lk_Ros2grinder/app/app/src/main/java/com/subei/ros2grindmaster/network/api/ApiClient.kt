package com.subei.ros2grindmaster.network.api

import com.google.gson.Gson
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.*
import com.subei.sbtools.common.LogUtils
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.TimeoutCancellationException
import kotlinx.coroutines.withContext
import kotlinx.coroutines.withTimeout
import retrofit2.HttpException
import java.nio.charset.StandardCharsets
import java.security.MessageDigest

/**
 * API 客户端 — 所有 REST 接口的封装。
 *
 * 内部通过 Retrofit 实现 HTTP 调用（自动序列化/反序列化、认证拦截器、日志）。
 * retro 相关配置见 [RetrofitClient]。
 */
class ApiClient(private val host: String, private val port: Int) {
    private val service = RetrofitClient.getService(host, port)
    private val gson = Gson()

    /** 获取后台摄像头最新 JPEG 帧（二进制客户端，避免日志拦截器损坏图片）。 */
    suspend fun fetchCameraSnapshot(): ApiResult<ByteArray> =
        safeApiCall(timeoutMs = 10_000L, tag = "fetchCameraSnapshot") {
            val response = RetrofitClient.getBinaryService(host, port).fetchCameraSnapshot()
            if (!response.isSuccessful) throw HttpException(response)
            response.body()?.use { it.bytes() }
        }

    suspend fun focusCamera(): ApiResult<ApiResponse> =
        safeApiCall(timeoutMs = 10_000L, tag = "focusCamera") {
            service.focusCamera()
        }.requireApiSuccess()

    suspend fun fetchCameraRecognition(): ApiResult<CameraRecognitionData> =
        safeApiCall(timeoutMs = 8_000L, tag = "fetchCameraRecognition") {
            service.fetchCameraRecognition().data
        }

    suspend fun fetchCameraSettings(): ApiResult<CameraSettingsData> =
        safeApiCall(timeoutMs = 10_000L, tag = "fetchCameraSettings") {
            service.fetchCameraSettings().data
        }

    suspend fun updateCameraSettings(values: Map<String, Any>): ApiResult<CameraSettingsData> =
        safeApiCall(timeoutMs = 10_000L, tag = "updateCameraSettings") {
            service.updateCameraSettings(values).data
        }

    suspend fun installCameraModels(): ApiResult<ApiResponse> =
        safeApiCall(timeoutMs = 10_000L, tag = "installCameraModels") {
            service.installCameraModels()
        }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  统一请求辅助
    // ═══════════════════════════════════════════════════════════

    /**
     * 带超时的安全 API 调用。
     * 消除每个方法中重复的 withContext(IO) + try-catch + return null 模板代码。
     * Retrofit 的 HttpException 会被 catch 并返回 ApiResult.Error。
     */
    private suspend fun <T> safeApiCall(
        timeoutMs: Long = 15_000L,
        tag: String = "",
        block: suspend () -> T?
    ): ApiResult<T> = withContext(Dispatchers.IO) {
        try {
            val data = withTimeout(timeoutMs) { block() }
                ?: return@withContext ApiResult.Error("$tag: 请求返回空")
            ApiResult.Success(data)
        } catch (e: TimeoutCancellationException) {
            LogUtils.e("ApiClient", "$tag: 请求超时 ($timeoutMs ms)")
            ApiResult.Error("请求超时")
        } catch (e: HttpException) {
            // 非 2xx：后端 AppError 的原因在错误响应体的 message 里，只取 e.message
            // 的话 UI 只能显示 "HTTP 409 Conflict"，用户看不到真正原因（如"作业进行中"）。
            val msg = runCatching {
                e.response()?.errorBody()?.string()?.takeIf { it.isNotBlank() }
                    ?.let { gson.fromJson(it, ApiResponse::class.java)?.message }
            }.getOrNull()?.takeIf { it.isNotBlank() }
            LogUtils.e("ApiClient", "$tag: HTTP ${e.code()} ${msg ?: e.message}")
            ApiResult.Error(msg ?: "请求失败 (HTTP ${e.code()})")
        } catch (e: Exception) {
            LogUtils.e("ApiClient", "$tag: ${e.message}")
            ApiResult.Error(e.message ?: "未知错误")
        }
    }

    /**
     * safeApiCall 的变体：返回原始可空类型，仅处理 IO/超时/异常，不包装为 ApiResult。
     * 仅用于少数需要原始布尔值或特殊处理的场景。
     */
    private suspend fun <T> safeApiCallRaw(
        timeoutMs: Long = 15_000L,
        tag: String = "",
        block: suspend () -> T?
    ): T? = withContext(Dispatchers.IO) {
        try {
            withTimeout(timeoutMs) { block() }
        } catch (e: TimeoutCancellationException) {
            LogUtils.e("ApiClient", "$tag: 请求超时 ($timeoutMs ms)")
            ApiErrorBus.post("${tag.ifEmpty { "请求" }}超时，请检查网络")
            null
        } catch (e: Exception) {
            LogUtils.e("ApiClient", "$tag: ${e.message}")
            ApiErrorBus.post("${tag.ifEmpty { "请求" }}失败: ${e.message ?: "未知错误"}")
            null
        }
    }

    /** 对 ApiResult.Success 中的数据执行业务校验，不通过则转为 ApiResult.Error */
    private fun <T> ApiResult<T>.requireSuccess(
        isSuccess: (T) -> Boolean,
        errorMsg: (T) -> String
    ): ApiResult<T> = when (this) {
        is ApiResult.Success -> {
            if (isSuccess(data)) this
            else ApiResult.Error(errorMsg(data))
        }
        is ApiResult.Error -> this
    }

    /** 适用于标准响应体（带 status/message 字段）的快捷校验 */
    private fun ApiResult<ApiResponse>.requireApiSuccess(): ApiResult<ApiResponse> =
        requireSuccess(isSuccess = { ApiResult.isSuccessStatus(it.status) }, errorMsg = { it.message.ifEmpty { "操作失败" } })

    // ═══════════════════════════════════════════════════════════
    //  SLAM
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchSlamStatus(): ApiResult<SlamData> =
        safeApiCall(tag = "fetchSlamStatus") { service.fetchSlamStatus().data }

    suspend fun startSlam(): ApiResult<ApiResponse> =
        safeApiCall(tag = "startSlam") { service.startSlam() }
            .requireSuccess(
                isSuccess = { ApiResult.isSuccessStatus(it.status) || it.status == "running" },
                errorMsg = { it.message.ifEmpty { "启动建图失败" } }
            )

    suspend fun stopSlam(save: Boolean = true): ApiResult<ApiResponse> =
        safeApiCall(tag = "stopSlam") { service.stopSlam(save) }.requireApiSuccess()

    /** 结束建图(保存)后轮询地图后台保存状态，saved=True 表示地图已保存完成 */
    suspend fun fetchSlamSaveStatus(): ApiResult<SlamSaveStatusData> =
        safeApiCall(tag = "fetchSlamSaveStatus") { service.fetchSlamSaveStatus().data }

    // ═══════════════════════════════════════════════════════════
    //  地图
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchMap(): ApiResult<MapStatusResponse> =
        safeApiCall(tag = "fetchMap") { service.fetchMap().data }

    suspend fun fetchLocalizationScan(): ApiResult<LidarScanData> =
        safeApiCall(tag = "fetchLocalizationScan") {
            service.fetchLocalizationScan().data ?: LidarScanData()
        }

    suspend fun fetchLocalizationTfPose(): ApiResult<MapData> =
        safeApiCall(tag = "fetchLocalizationTfPose") {
            service.fetchLocalizationTfPose().data ?: MapData()
        }

    suspend fun fetchMapsList(): ApiResult<MapListResponse> =
        safeApiCall(tag = "fetchMapsList") { service.fetchMapsList() }
            .requireSuccess(isSuccess = { ApiResult.isSuccessStatus(it.status) }, errorMsg = { it.message.ifEmpty { "操作失败" } })

    suspend fun fetchLandmarks(mapName: String): ApiResult<LandmarkListResponse> =
        safeApiCall(tag = "fetchLandmarks") { service.fetchLandmarks(mapName = mapName) }
            .requireSuccess(isSuccess = { ApiResult.isSuccessStatus(it.status) }, errorMsg = { it.message.ifEmpty { "操作失败" } })

    suspend fun addLandmark(mapName: String, name: String, x: Double, y: Double, landmarkType: Int): ApiResult<ApiResponse> =
        safeApiCall(tag = "addLandmark") {
            service.addLandmark(mapName, mapOf("name" to name, "x" to x, "y" to y, "landmark_type" to landmarkType))
        }.requireApiSuccess()

    suspend fun updateLandmark(mapName: String, landmarkId: Long, name: String, x: Double, y: Double, landmarkType: Int): ApiResult<ApiResponse> =
        safeApiCall(tag = "updateLandmark") {
            service.updateLandmark(landmarkId, mapName, mapOf("name" to name, "x" to x, "y" to y, "landmark_type" to landmarkType))
        }.requireApiSuccess()

    suspend fun deleteLandmark(mapName: String, landmarkId: Long): ApiResult<ApiResponse> =
        safeApiCall(tag = "deleteLandmark") { service.deleteLandmark(landmarkId, mapName) }.requireApiSuccess()

    suspend fun deleteMap(mapName: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "deleteMap") { service.deleteMap(mapName) }.requireApiSuccess()

    suspend fun renameMap(oldName: String, newName: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "renameMap") { service.renameMap(oldName, newName) }.requireApiSuccess()

    suspend fun loadSavedMap(name: String? = null): ApiResult<MapStatusResponse> =
        safeApiCall(tag = "loadSavedMap") { service.loadSavedMap(name).data }

    /**
     * 地图擦除：后端对指定障碍/未知区域执行清除（写回 map.pgm 前自动备份），
     * 坐标单位米（世界坐标）。与后端 map_converter.erase_map_pgm 约定一致：
     *   circle:  {"type":"circle","x":中心x,"y":中心y,"radius":半径}
     *   rect:    {"type":"rect","x0":左下x,"y0":左下y,"x1":右上x,"y1":右上y}（对角即可）
     *   polygon: {"type":"polygon","points":[[x,y],...]}
     */
    suspend fun eraseMap(
        name: String,
        shapes: List<LinkedHashMap<String, Any>>,
        paintRects: List<LinkedHashMap<String, Any>> = emptyList(),
        eraseUnknown: Boolean = false
    ): ApiResult<ApiResponse> =
        safeApiCall(tag = "eraseMap") {
            service.eraseMap(LinkedHashMap<String, Any>().apply {
                put("name", name)
                put("shapes", shapes)
                if (paintRects.isNotEmpty()) put("paint_rects", paintRects)
                if (eraseUnknown) put("erase_unknown", true)
            })
        }.requireApiSuccess()

    suspend fun autoGenMapPoints(name: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "autoGenMapPoints") { service.autoGenMapPoints(name) }.requireApiSuccess()

    suspend fun generateAllThumbnails(): ApiResult<ApiResponse> =
        safeApiCall(tag = "generateAllThumbnails") { service.generateAllThumbnails() }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  导航
    // ═══════════════════════════════════════════════════════════

    suspend fun sendNavGoal(x: Double, y: Double): ApiResult<ApiResponse> =
        // 导航是长任务，不能同步等它走完。后端 /nav/goal 只做"下发并确认已接受"的快速 ack
        //（约 1s 内返回），App 收到即进入"导航中"，进度/到达/失败由 WS nav 状态驱动。
        safeApiCall(tag = "sendNavGoal") { service.sendNavGoal(mapOf("x" to x, "y" to y)) }.requireApiSuccess()

    suspend fun cancelNav(): ApiResult<ApiResponse> =
        safeApiCall(tag = "cancelNav") { service.cancelNav() }.requireApiSuccess()

    /**
     * 开始区域作业（region_server 0x1503, 含置信度门槛校验）
     *
     * @param segFrom 起始段（绝对 0-based，与地图上的段标签同口径）；null = 不限制段范围
     * @param segTo   结束段；-1 = 到路径末尾。两者都为 null 时不下发段范围（整条路径从头跑）
     */
    suspend fun regionStart(segFrom: Int? = null, segTo: Int? = null): ApiResult<ApiResponse> =
        safeApiCall(tag = "regionStart") {
            val body = HashMap<String, Int>()
            if (segFrom != null) {
                body["seg_from"] = segFrom
                body["seg_to"] = segTo ?: -1
            }
            service.regionStart(body)
        }.requireApiSuccess()

    /** 停止区域作业（region_server 0x1504, 暂停可续） */
    suspend fun regionStop(): ApiResult<ApiResponse> =
        safeApiCall(tag = "regionStop") { service.regionStop() }.requireApiSuccess()

    /** 结束区域作业（region_server 0x1509, 作废现场+清选区, 需重新框选） */
    suspend fun regionAbort(): ApiResult<ApiResponse> =
        safeApiCall(tag = "regionAbort") { service.regionAbort() }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  机器人控制
    // ═══════════════════════════════════════════════════════════

    suspend fun sendLiftCmd(cmd: Int): ApiResult<ApiResponse> =
        safeApiCall(tag = "sendLiftCmd") { service.sendLiftCmd(mapOf("cmd" to cmd)) }.requireApiSuccess()

    suspend fun fetchStatus(): ApiResult<RealtimeData> =
        safeApiCall(tag = "fetchStatus") { service.fetchStatus().data }

    suspend fun setMode(mode: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "setMode") { service.setMode(mapOf("mode" to mode)) }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  系统版本
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchVersion(): ApiResult<VersionInfo> =
        safeApiCall(tag = "fetchVersion") { service.fetchVersion().data }

    // 后端把结果包在 data 里（ok_result），故拆包后再交 UI；失败时带上后端给的 message
    // （如「无法连接平台升级服务器」），否则 UI 只能显示「检查失败」，现场看不出原因。
    suspend fun checkUpdate(): ApiResult<UpdateCheckData> =
        safeApiCall(tag = "checkUpdate") { service.checkUpdate() }.let { result ->
            when (result) {
                is ApiResult.Success -> result.data.data
                    ?.let { ApiResult.Success(it) }
                    ?: ApiResult.Error(result.data.message.ifEmpty { "检查失败" })
                is ApiResult.Error -> result
            }
        }

    suspend fun applyUpdate(): ApiResult<UpdateApplyResponse> =
        safeApiCall(tag = "applyUpdate") { service.applyUpdate() }
            .requireSuccess(isSuccess = { ApiResult.isSuccessStatus(it.status) }, errorMsg = { it.message.ifEmpty { "触发升级失败" } })

    suspend fun fetchUpdateStatus(): ApiResult<UpdateStatusResponse> =
        safeApiCall(tag = "fetchUpdateStatus") { service.fetchUpdateStatus() }
            .requireSuccess(isSuccess = { ApiResult.isSuccessStatus(it.status) }, errorMsg = { it.message.ifEmpty { "获取状态失败" } })

    // ═══════════════════════════════════════════════════════════
    //  地图详情（导航用）
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchMapDetail(name: String): ApiResult<MapDetailResponse> = safeApiCall(tag = "fetchMapDetail") {
        val wrapper = service.loadSavedMap(name)
        wrapper.data?.let {
            MapDetailResponse(
                available = it.available, width = it.width, height = it.height,
                resolution = it.resolution, originX = it.originX, originY = it.originY, data = it.data
            )
        }
    }

    // ═══════════════════════════════════════════════════════════
    //  认证
    // ═══════════════════════════════════════════════════════════

    suspend fun login(username: String, password: String): LoginResponse? = withContext(Dispatchers.IO) {
        try {
            val response = withTimeout(15_000L) {
                service.login(mapOf("username" to username, "password" to md5(password)))
            }
            if (response.isSuccessful) {
                response.body()
            } else {
                // 尝试解析错误响应体中的 message
                response.errorBody()?.let { error ->
                    val errorStr = error.string()
                    try {
                        gson.fromJson(errorStr, LoginResponse::class.java)
                    } catch (_: Exception) {
                        LoginResponse(status = "error", message = "连接失败 请检查机器人")
                    }
                } ?: LoginResponse(status = "error", message = "连接失败 请检查机器人")
            }
        } catch (e: TimeoutCancellationException) {
            LogUtils.e("ApiClient", "login: 请求超时")
            LoginResponse(status = "error", message = "连接超时 请检查网络")
        } catch (e: Exception) {
            LogUtils.e("ApiClient", "login: ${e.message}")
            LoginResponse(status = "error", message = "连接失败 请检查机器人")
        }
    }

    /**
     * 退出登录 —— 通知后端记一条操作日志（必须在清 token / 断连接之前调用）。
     *
     * 后端 /auth/logout 是无状态接口（token 不失效，客户端丢弃即可），调用只为服务端
     * 审计，故超时取短值并允许失败：本地退出流程不应被网络卡住。
     */
    suspend fun logout(): ApiResult<ApiResponse> =
        safeApiCall(timeoutMs = 3_000L, tag = "logout") { service.logout() }.requireApiSuccess()

    suspend fun fetchCurrentUser(): ApiResult<UserInfo> = safeApiCall(tag = "fetchCurrentUser") {
        val data = service.fetchCurrentUser()
        val innerData = data["data"] as? Map<*, *>
        val userMap = innerData?.get("user") as? Map<*, *>
        if (userMap != null) gson.fromJson(gson.toJson(userMap), UserInfo::class.java) else null
    }

    suspend fun changePassword(oldPwd: String, newPwd: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "changePassword") {
            service.changePassword(mapOf("old_password" to md5(oldPwd), "new_password" to md5(newPwd)))
        }.requireApiSuccess()

    /**
     * 敏感操作二次确认：校验管理口令（设备配置 / 雷达纠偏 / 报文日志）。
     * App 只上送 md5(明文)，口令本体不落 App；错误由后端以 401/429 返回，原因在 message 里。
     */
    suspend fun verifySafetyPassword(password: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "verifySafetyPassword") {
            service.verifySafetyPassword(mapOf("password" to md5(password)))
        }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  用户管理（管理员）
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchUsers(): ApiResult<UserListResponse> =
        safeApiCall(tag = "fetchUsers") { service.fetchUsers() }
            .requireSuccess(isSuccess = { ApiResult.isSuccessStatus(it.status) }, errorMsg = { it.message.ifEmpty { "操作失败" } })

    suspend fun createUser(username: String, password: String, nickname: String = "", role: Int = 2): ApiResult<ApiResponse> =
        safeApiCall(tag = "createUser") {
            service.createUser(mapOf(
                "username" to username, "password" to md5(password),
                "nickname" to nickname.ifEmpty { username }, "role" to role
            ))
        }.requireApiSuccess()

    suspend fun updateUser(userId: Long, data: Map<String, Any>): ApiResult<ApiResponse> = safeApiCall(tag = "updateUser") {
        val processedData = data.toMutableMap()
        (data["password"] as? String)?.let { processedData["password"] = md5(it) }
        service.updateUser(userId, processedData)
    }.requireApiSuccess()

    suspend fun deleteUser(userId: Long): ApiResult<ApiResponse> =
        safeApiCall(tag = "deleteUser") { service.deleteUser(userId) }
            .requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  操作日志
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchOperationLogs(page: Int = 1, pageSize: Int = Config.Api.PAGE_SIZE,
                                   module: String? = null): ApiResult<SysLogResponse> =
        safeApiCall(tag = "fetchOperationLogs") {
            service.fetchOperationLogs(page = page, pageSize = pageSize, module = module)
        }.requireSuccess(isSuccess = { ApiResult.isSuccessStatus(it.status) }, errorMsg = { it.message.ifEmpty { "操作失败" } })

    suspend fun clearOperationLogs(): Boolean = safeApiCallRaw(tag = "clearOperationLogs") {
        service.clearOperationLogs().isSuccessful
    } ?: false

    // ═══════════════════════════════════════════════════════════
    //  错误日志
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchErrorLogs(page: Int = 1, pageSize: Int = Config.Api.PAGE_SIZE,
                               level: String? = null): ApiResult<SysLogErrResponse> =
        safeApiCall(tag = "fetchErrorLogs") {
            service.fetchErrorLogs(page = page, pageSize = pageSize, level = level)
        }.requireSuccess(isSuccess = { ApiResult.isSuccessStatus(it.status) }, errorMsg = { it.message.ifEmpty { "操作失败" } })

    suspend fun clearErrorLogs(): Boolean = safeApiCallRaw(tag = "clearErrorLogs") {
        service.clearErrorLogs().isSuccessful
    } ?: false

    /**
     * 上报 App 崩溃异常到本机后端（协议 10 § 异常日志上报）。
     *
     * 由 CrashUtils 在崩溃时调用。**刻意不走 safeApiCallRaw**：它会 post 到 ApiErrorBus 弹全局
     * 错误提示，而崩溃复核期间反复弹提示比崩溃本身更难看；这里只返回布尔、失败交给本地文件兜底。
     */
    suspend fun reportCrash(
        errType: String,
        module: String,
        message: String,
        stack: String,
        createdAt: String,
        appVersion: String,
        data: Map<String, Any?>,
    ): Boolean = withContext(Dispatchers.IO) {
        try {
            val resp = service.reportCrash(
                mapOf(
                    "err_type" to errType,
                    "module" to module,
                    "message" to message,
                    "stack" to stack,
                    "created_at" to createdAt,
                    "app_version" to appVersion,
                    "data" to data,
                )
            )
            ApiResult.isSuccessStatus(resp.status)
        } catch (e: Exception) {
            LogUtils.e("ApiClient", "reportCrash: ${e.message}")
            false
        }
    }

    // ═══════════════════════════════════════════════════════════
    //  地图区域 / 边界 / 详情
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchMapAreas(mapName: String): ApiResult<List<Map<String, Any>>> = safeApiCall(tag = "fetchMapAreas") {
        val json = service.fetchMapAreas(mapName)
        @Suppress("UNCHECKED_CAST")
        when (val data = json["data"]) {
            // 地图没有分区（空分区文件）也是正常结果，必须返回空列表；
            // 返回 null 会被 safeApiCall 判为"请求返回空"，UI 会误报"获取分区列表失败"并中断区域选择流程
            is List<*> -> data.filterIsInstance<Map<String, Any>>()
            is Map<*, *> -> (data["areas"] as? List<*>)?.filterIsInstance<Map<String, Any>>() ?: emptyList()
            else -> throw IllegalStateException("响应缺少分区数据(data)")
        }
    }

    suspend fun fetchMapBoundary(name: String? = null): ApiResult<MapBoundaryData> =
        safeApiCall(tag = "fetchMapBoundary") { service.fetchMapBoundary(name).data }

    suspend fun fetchMapPointCloud(name: String): ApiResult<ByteArray> =
        safeApiCall(tag = "fetchMapPointCloud", timeoutMs = 60_000L) {
            val response = service.fetchMapPointCloud(name)
            if (!response.isSuccessful) throw HttpException(response)
            response.body()?.bytes()
        }

    /** 获取地图一次性详情（边界 + 标点 + 分区） */
    suspend fun fetchMapDetailAll(name: String): ApiResult<MapDetailAllData> =
        safeApiCall(tag = "fetchMapDetailAll") { service.fetchMapDetailAll(name).data }

    /** 添加区域（多边形） */
    suspend fun addArea(
        mapName: String, name: String, type: String, points: List<List<Double>>, visible: Boolean = true
    ): ApiResult<ApiResponse> = safeApiCall(tag = "addArea") {
        service.addArea(mapName, mapOf(
            "name" to name, "type" to type, "points" to points, "visible" to visible
        ))
    }.requireApiSuccess()

    /** 删除区域 */
    suspend fun deleteArea(mapName: String, areaId: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "deleteArea") { service.deleteArea(areaId, mapName) }
            .requireApiSuccess()

    /** 更新区域（名称、类型；points 非空时同时更新顶点，用于调整区域范围） */
    suspend fun updateArea(
        mapName: String, areaId: String, name: String, type: String,
        points: List<List<Double>>? = null
    ): ApiResult<ApiResponse> = safeApiCall(tag = "updateArea") {
        val body = mutableMapOf<String, Any>("name" to name, "type" to type)
        if (points != null) body["points"] = points
        service.updateArea(areaId, mapName, body)
    }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  机器人定位原点
    // ═══════════════════════════════════════════════════════════

    suspend fun setRobotOrigin(mapName: String, x: Double, y: Double, theta: Double = 0.0,
                               odomX: Double? = null, odomY: Double? = null): ApiResult<ApiResponse> {
        val body = mutableMapOf<String, Any>("map_name" to mapName, "x" to x, "y" to y, "theta" to theta)
        odomX?.let { body["odom_x"] = it }
        odomY?.let { body["odom_y"] = it }
        // 标原点流程：后端直接把本次人工 X/Y/θ 提交给 Lightning 并等待结果。
        // 不再经过定位 Action Server，也不在人工点周围搜索。
        val longService = RetrofitClient.getLongTimeoutService(host, port)
        return safeApiCall(tag = "setRobotOrigin", timeoutMs = 90_000L) { longService.setRobotOrigin(body) }
            .requireApiSuccess()
    }

    /** 全局自动定位原点（无需手动选点，后端遍历地图自动寻找位姿） */
    suspend fun autoRobotOrigin(mapName: String): ApiResult<ApiResponse> {
        val body = mapOf<String, Any>("map_name" to mapName)
        // 全局搜索最长 ~120s，必须用长超时 OkHttp（默认 30s read timeout 会提前断开）
        val longService = RetrofitClient.getLongTimeoutService(host, port)
        return safeApiCall(tag = "autoRobotOrigin", timeoutMs = 150_000L) { longService.autoRobotOrigin(body) }
            .requireApiSuccess()
    }

    // ═══════════════════════════════════════════════════════════
    //  机器人控制：移动 / 停止
    // ═══════════════════════════════════════════════════════════

    suspend fun moveRobot(linearX: Double, linearY: Double = 0.0, angularZ: Double): ApiResult<ApiResponse> =
        safeApiCall(tag = "moveRobot") {
            service.moveRobot(mapOf(
                "linear_x" to linearX,
                "linear_y" to linearY,
                "angular_z" to angularZ
            ))
        }.requireApiSuccess()

    suspend fun stopRobot(emergency: Boolean = false): ApiResult<ApiResponse> =
        safeApiCall(tag = "stopRobot${if (emergency) "_EMG" else ""}") {
            service.stopRobot(mapOf("emergency" to emergency))
        }.requireApiSuccess()

    suspend fun getMode(): ApiResult<ApiResponse> =
        safeApiCall(tag = "getMode") { service.getMode() }.requireApiSuccess()

    // 后端把结果包在 data 里（ok_result），故拆包后再交 UI
    suspend fun fetchRobotInfo(): ApiResult<RobotInfo> =
        safeApiCall(tag = "fetchRobotInfo") { service.fetchRobotInfo().data }

    // ═══════════════════════════════════════════════════════════
    //  设备配置页（机器型号 / 雷达类型 / 重启主控）
    //  雷达网口 / 底盘串口 / 波特率走参数分组接口（saveGroupParams）
    // ═══════════════════════════════════════════════════════════

    /** 设备配置页现值与候选项 */
    suspend fun fetchDeviceOptions(): ApiResult<DeviceOptionsData> =
        safeApiCall(tag = "fetchDeviceOptions") { service.fetchDeviceOptions().data }

    /** 切换机器型号（非空闲会被后端拒；点云主题变了需重启主控才端到端生效） */
    suspend fun setRobotType(robotType: String): ApiResult<DeviceSwitchData> =
        safeApiCall(tag = "setRobotType") {
            service.setRobotType(mapOf("robot_type" to robotType)).data
        }

    /** 切换雷达类型（恒需重启主控生效） */
    suspend fun setLidarType(lidarType: String): ApiResult<DeviceSwitchData> =
        safeApiCall(tag = "setLidarType") {
            service.setLidarType(mapOf("lidar_type" to lidarType)).data
        }

    /** 一键重启主控服务（机型 / 雷达类型改动后使其生效） */
    suspend fun restartController(): ApiResult<RestartData> =
        safeApiCall(tag = "restartController") { service.restartController().data }

    suspend fun fetchLiftStatus(): ApiResult<ApiResponse> =
        safeApiCall(tag = "fetchLiftStatus") { service.fetchLiftStatus() }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  雷达纠偏标定（两步向导）
    // ═══════════════════════════════════════════════════════════

    /**
     * 发起标定：成功后立刻返回当前状态，进度需轮询 [fetchLidarOffsetCalibStatus]。
     *
     * @param step "spin" = 第一步原地自转标 lidar_x/y；"straight" = 第二步开环直行标斜走角与漂移
     */
    suspend fun startLidarOffsetCalib(step: String = "spin"): ApiResult<LidarCalibStatusData> =
        safeApiCall(tag = "startLidarOffsetCalib") {
            service.startLidarOffsetCalib(mapOf("step" to step)).data
        }

    /** 标定进度与结果（含 phase/progress/result） */
    suspend fun fetchLidarOffsetCalibStatus(): ApiResult<LidarCalibStatusData> =
        safeApiCall(tag = "fetchLidarOffsetCalibStatus") { service.fetchLidarOffsetCalibStatus().data }

    /** 中止标定：立即停转，本次结果作废 */
    suspend fun abortLidarOffsetCalib(): ApiResult<LidarCalibStatusData> =
        safeApiCall(tag = "abortLidarOffsetCalib") { service.abortLidarOffsetCalib().data }

    // ═══════════════════════════════════════════════════════════
    //  重定位
    // ═══════════════════════════════════════════════════════════

    suspend fun requestRelocalize(): ApiResult<ApiResponse> =
        safeApiCall(tag = "requestRelocalize") { service.requestRelocalize() }.requireApiSuccess()

    suspend fun fetchRelocalizeStatus(): ApiResult<ApiResponse> =
        safeApiCall(tag = "fetchRelocalizeStatus") { service.fetchRelocalizeStatus() }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  VFD 磨片电机
    // ═══════════════════════════════════════════════════════════

    suspend fun sendVfdCmd(cmd: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "sendVfdCmd_$cmd") { service.sendVfdCmd(mapOf("cmd" to cmd)) }.requireApiSuccess()

    suspend fun vfdStart(): ApiResult<ApiResponse> = sendVfdCmd(Config.Grinder.VFD_CMD_FWD)

    suspend fun vfdStop(): ApiResult<ApiResponse> = sendVfdCmd(Config.Grinder.VFD_CMD_STOP)

    suspend fun setVfdSpeed(speedRpm: Float): ApiResult<ApiResponse> =
        safeApiCall(tag = "setVfdSpeed") {
            service.setVfdSpeed(mapOf("speed" to speedRpm))
        }.requireApiSuccess()

    suspend fun setVfdFreq(freqHz: Float): ApiResult<ApiResponse> =
        safeApiCall(tag = "setVfdFreq") {
            service.setVfdFreq(mapOf("freq" to freqHz))
        }.requireApiSuccess()

    suspend fun fetchVfdStatus(): ApiResult<VfdWsData> =
        safeApiCall(tag = "fetchVfdStatus") { service.fetchVfdStatus().data }

    // ═══════════════════════════════════════════════════════════
    //  路径方案 & 作业参数
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchPathVariants(): ApiResult<PathVariantsData> =
        safeApiCall(tag = "fetchPathVariants") { service.fetchPathVariants().data }

    suspend fun fetchPathVariantInfo(variant: Int = 1): ApiResult<PathVariantInfo> =
        safeApiCall(tag = "fetchPathVariantInfo") { service.fetchPathVariantInfo(variant).data }

    suspend fun setPathVariant(variant: Int, edgeSweep: Boolean? = null): ApiResult<ApiResponse> =
        safeApiCall(tag = "setPathVariant") {
            val body = mutableMapOf<String, Any>("variant" to variant)
            edgeSweep?.let { body["edge_sweep"] = it }
            service.setPathVariant(body)
        }.requireApiSuccess()

    suspend fun nextPathVariant(current: Int = 0): ApiResult<ApiResponse> =
        safeApiCall(tag = "nextPathVariant") {
            service.nextPathVariant(mapOf("current" to current))
        }.requireApiSuccess()

    /**
     * 作业参数下发（部分更新，只传要改的字段）
     *
     * @param workSpeed 作业直行速度 m/s（执行端 path_follower 的 vx）
     * @param turnSpeed 作业转向角速度 rad/s（执行端 path_follower 的 rotate_angular）
     */
    suspend fun setWorkingParams(
        workingWidth: Float? = null,
        robotWidth: Float? = null,
        workSpeed: Float? = null,
        turnSpeed: Float? = null,
    ): ApiResult<ApiResponse> {
        val body = mutableMapOf<String, Any>()
        workingWidth?.let { body["working_width"] = it }
        robotWidth?.let { body["robot_width"] = it }
        workSpeed?.let { body["work_speed"] = it }
        turnSpeed?.let { body["turn_speed"] = it }
        if (body.isEmpty()) return ApiResult.Error("至少指定一个作业参数")
        return safeApiCall(tag = "setWorkingParams") { service.setWorkingParams(body) }.requireApiSuccess()
    }

    /** 磨盘研磨压力调节（0~300 N，写入工艺参数 grinder_1_3_2.grind_pressure） */
    suspend fun setGrinderPressure(pressure: Float): ApiResult<ApiResponse> =
        safeApiCall(tag = "setGrinderPressure") {
            service.saveGroupParams(
                "grinder_1_3_2",
                mapOf("values" to mapOf("grind_pressure" to pressure.coerceIn(0f, 300f)))
            )
        }.requireApiSuccess()

    suspend fun calcRegionStats(points: List<List<Double>>, variant: Int, workingWidth: Float, robotWidth: Float): ApiResult<RegionStatsData> =
        safeApiCall(tag = "calcRegionStats") {
            service.calcRegionStats(mapOf(
                "points" to points,
                "variant" to variant,
                "working_width" to workingWidth,
                "robot_width" to robotWidth
            )).data
        }

    // ═══════════════════════════════════════════════════════════
    //  框选作业区域 & 障碍/舵机模式
    // ═══════════════════════════════════════════════════════════

    suspend fun postSelectedRegion(points: List<List<Double>>, frameId: String = "map"): ApiResult<RegionStatsData> =
        safeApiCall(tag = "postSelectedRegion") {
            val data = service.postSelectedRegion(mapOf("frame_id" to frameId, "points" to points))
            // 响应中 data 同时包含了区域统计
            @Suppress("UNCHECKED_CAST")
            val dataMap = data.data as? Map<String, Any>
            if (dataMap != null) {
                val gson = com.google.gson.Gson()
                gson.fromJson(gson.toJsonTree(dataMap), RegionStatsData::class.java)
            } else null
        }

    suspend fun fetchCurrentRegion(): ApiResult<CurrentRegionData> =
        safeApiCall(tag = "fetchCurrentRegion") { service.fetchCurrentRegion().data }

    /** 清除框选区域 → 后端切换为全图覆盖模式（不框选即整图） */
    suspend fun clearSelectedRegion(): ApiResult<ApiResponse> =
        safeApiCall(tag = "clearSelectedRegion") { service.clearSelectedRegion() }

    suspend fun setObstacleMode(mode: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "setObstacleMode_$mode") {
            service.setObstacleMode(mapOf("mode" to mode))
        }.requireApiSuccess()

    suspend fun setServoMode(mode: String): ApiResult<ApiResponse> =
        safeApiCall(tag = "setServoMode_$mode") {
            service.setServoMode(mapOf("mode" to mode))
        }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  续打 / 断点续扫
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchResumeStatus(): ApiResult<ResumeStatusData> =
        safeApiCall(tag = "fetchResumeStatus") { service.fetchResumeStatus().data }

    suspend fun startResume(): ApiResult<ApiResponse> =
        safeApiCall(tag = "startResume") { service.startResume() }.requireApiSuccess()

    suspend fun saveResume(poses: List<Any>, currentIndex: Int = 0, total: Int = 0): ApiResult<ApiResponse> =
        safeApiCall(tag = "saveResume") {
            service.saveResume(mapOf(
                "poses" to poses,
                "current_index" to currentIndex,
                "total" to total
            ))
        }.requireApiSuccess()

    suspend fun clearResume(): ApiResult<ApiResponse> =
        safeApiCall(tag = "clearResume") { service.clearResume() }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  ROS 健康
    // ═══════════════════════════════════════════════════════════

    suspend fun fetchRosStatus(): ApiResult<ApiResponse> =
        safeApiCall(tag = "fetchRosStatus") { service.fetchRosStatus() }.requireApiSuccess()

    suspend fun restartRos(): ApiResult<ApiResponse> =
        safeApiCall(tag = "restartRos") { service.restartRos() }.requireApiSuccess()

    // ═══════════════════════════════════════════════════════════
    //  环境自检
    // ═══════════════════════════════════════════════════════════

    /**
     * 环境自检：一次取回通讯链路 / 传感器与底盘 / ROS 服务 / 站点数据与系统资源。
     * 后端需现场探测进程、磁盘与日志，耗时高于普通接口，单独放宽超时。
     */
    suspend fun fetchSelfCheck(): ApiResult<SelfCheckData> =
        safeApiCall(timeoutMs = 25_000L, tag = "fetchSelfCheck") { service.fetchSelfCheck().data }

    /**
     * 一键修复：后端会重新自检 → 拉起缺失节点 / 重启 ROS → 再复检，全套流程耗时较长
     * （最坏情况 start.sh --ensure-nodes 自身就有 300s 上限），故超时放到 5 分钟。
     * 若修复方案含重启主控，后端先回包再延迟重启，此时 serviceRestart=true 且 selfcheck 为空。
     */
    suspend fun repairSelfCheck(): ApiResult<SelfCheckRepairData> {
        val longService = RetrofitClient.getLongTimeoutService(host, port)
        return safeApiCall(timeoutMs = 300_000L, tag = "repairSelfCheck") { longService.repairSelfCheck().data }
    }

    // ═══════════════════════════════════════════════════════════
    //  车机上行 WiFi（现场热点）配置
    // ═══════════════════════════════════════════════════════════

    /** 当前设备热点 / 现场 WiFi / 出网路径 / 已保存网络（只读） */
    suspend fun fetchWifiStatus(): ApiResult<WifiStatusData> =
        safeApiCall(tag = "fetchWifiStatus") { service.fetchWifiStatus().data }

    /** 扫描现场可用 WiFi：车机侧 rescan 需等驱动回结果（后端上限 40s） */
    suspend fun scanWifi(rescan: Boolean = true): ApiResult<WifiScanData> {
        val longService = RetrofitClient.getLongTimeoutService(host, port)
        return safeApiCall(timeoutMs = 45_000L, tag = "scanWifi") { longService.scanWifi(rescan).data }
    }

    /**
     * 连接现场 WiFi（车机上行），成功后返回最新状态。
     * 激活要等 DHCP，慢热点可到十几秒（后端上限 90s），超时单独放宽。
     */
    suspend fun connectWifi(ssid: String, password: String = "", hidden: Boolean = false): ApiResult<WifiStatusData> {
        val longService = RetrofitClient.getLongTimeoutService(host, port)
        return safeApiCall(timeoutMs = 95_000L, tag = "connectWifi") {
            longService.connectWifi(mapOf("ssid" to ssid, "password" to password, "hidden" to hidden)).data
        }
    }

    /** 断开现场 WiFi（ssid 留空表示断开当前连接）；forget=true 连保存的配置一起删除 */
    suspend fun disconnectWifi(ssid: String = "", forget: Boolean = false): ApiResult<WifiStatusData> =
        safeApiCall(timeoutMs = 30_000L, tag = "disconnectWifi") {
            service.disconnectWifi(mapOf("ssid" to ssid, "forget" to forget)).data
        }

    /** 切换出网策略：auto=按质量自动选，wifi=固定现场 WiFi，4g=固定 4G */
    suspend fun setWifiUplink(mode: String): ApiResult<WifiStatusData> =
        safeApiCall(timeoutMs = 160_000L, tag = "setWifiUplink") {
            service.setWifiUplink(mapOf("mode" to mode)).data
        }

    // ═══════════════════════════════════════════════════════════
    //  参数设置（需求 6.1）
    // ═══════════════════════════════════════════════════════════

    /** 全量参数：sections(元信息) + values + defaults */
    suspend fun fetchParams(): ApiResult<ParamsAllData> =
        safeApiCall(tag = "fetchParams") { service.fetchAllParams().data }

    /** 单组参数元信息 + 值 */
    suspend fun fetchGroupParams(groupKey: String): ApiResult<ParamsGroupData> =
        safeApiCall(tag = "fetchGroupParams") { service.fetchGroupParams(groupKey).data }

    /** 保存一组参数（body: {"values": {...}}） */
    suspend fun saveGroupParams(groupKey: String, values: Map<String, Any>): ApiResult<ApiResponse> =
        safeApiCall(tag = "saveGroupParams", timeoutMs = paramSaveTimeout(groupKey)) {
            service.saveGroupParams(groupKey, mapOf("values" to values))
        }.requireApiSuccess()

    /** 恢复默认（groupKey 为空时恢复全部） */
    suspend fun resetParams(groupKey: String? = null): ApiResult<ApiResponse> =
        safeApiCall(tag = "resetParams", timeoutMs = paramSaveTimeout(groupKey.orEmpty())) {
            service.resetParams(if (groupKey.isNullOrEmpty()) emptyMap() else mapOf("group_key" to groupKey))
        }.requireApiSuccess()

    /**
     * 参数下发超时：这些分组保存后后端会下发到车机并重启对应节点，恢复要十几秒，
     * 默认 15s 会先报"请求超时"——
     *   雷达参数（grinder_1_5_*）→ app/services/lidar_apply.py 写 launch/config
     *                              + 重启 Livox 驱动、倾斜矫正
     *   算法参数（grinder_1_6_*）→ app/services/robot_param_apply.py 写 params yaml
     *                              + 重启 path_follower / segment_planner / 倾斜矫正
     */
    private fun paramSaveTimeout(groupKey: String): Long =
        if (groupKey in RESTART_PARAM_GROUPS) 60_000L else 15_000L

    private companion object {
        val RESTART_PARAM_GROUPS = setOf(
            "grinder_1_5_1", "grinder_1_5_2",
            "grinder_1_6_1", "grinder_1_6_2", "grinder_1_6_3",
            // 通讯设置 / 底盘运动参数：写 params/grinder_remote.yaml 并重启底盘节点，
            // 两组是同一个节点，同样要长超时
            "grinder_1_3_7", "grinder_1_3_8"
        )
    }

    // ═══════════════════════════════════════════════════════════
    //  Aux 辅助开关 & IO 状态
    // ═══════════════════════════════════════════════════════════

    /** 看板统计（对照设计图 01 看板：开机时间/净工效/时长/面积/占比） */
    suspend fun fetchDashboardStats(): ApiResult<DashboardStatsData> =
        safeApiCall(tag = "fetchDashboardStats") { service.fetchDashboardStats().data }

    /** 最近清扫记录（每次清扫：开始/结束时间、时长、面积） */
    suspend fun fetchSweepRecords(limit: Int = 20): ApiResult<SweepRecordsData> =
        safeApiCall(tag = "fetchSweepRecords") { service.fetchSweepRecords(limit).data }

    /** 控制单个 Aux 辅助开关，返回控制后全量 aux 4 状态 */
    suspend fun auxControl(device: String, on: Boolean): ApiResult<AuxState?> =
        safeApiCall(tag = "auxControl_$device") {
            service.auxControl(AuxControlRequest(device = device, on = on)).data?.aux
        }

    /** 磨盘升降开关 */
    suspend fun auxGrindLift(on: Boolean): ApiResult<AuxState?> = auxControl("grind_lift", on)

    /** 洒水开关 */
    suspend fun auxWater(on: Boolean): ApiResult<AuxState?> = auxControl("water", on)

    /** 风机/吸尘开关 */
    suspend fun auxFan(on: Boolean): ApiResult<AuxState?> = auxControl("fan", on)

    /** 灯光开关 */
    suspend fun auxLight(on: Boolean): ApiResult<AuxState?> = auxControl("light", on)

    /** 获取 IO 状态（DO 输出 / DI 输入） */
    suspend fun fetchIoStatus(): ApiResult<IoState?> =
        safeApiCall(tag = "fetchIoStatus") { service.fetchIoStatus().data }

    // ═══════════════════════════════════════════════════════════
    //  通用工具
    // ═══════════════════════════════════════════════════════════

    private fun md5(input: String): String {
        val md = MessageDigest.getInstance("MD5")
        val bytes = md.digest(input.toByteArray(StandardCharsets.UTF_8))
        return bytes.joinToString("") { String.format("%02x", it) }
    }
}
