package com.subei.ros2grindmaster.network.api

import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.*
import okhttp3.ResponseBody
import retrofit2.Response
import retrofit2.http.*

/**
 * Retrofit 接口定义 — 所有 REST API 端点。
 *
 * 路径统一以 "/api/" 开头，baseUrl 在 RetrofitClient 中拼接。
 * 返回类型使用已有的 model 类，Retrofit 自动通过 Gson 反序列化。
 * 认证头通过 OkHttp Interceptor 自动添加（见 RetrofitClient）。
 */
interface RetrofitService {

    // ═══════════════════════════════════════════════════════════
    //  SLAM
    // ═══════════════════════════════════════════════════════════

    @POST(Config.Api.SLAM_START)
    suspend fun startSlam(): ApiResponse

    @POST(Config.Api.SLAM_STOP)
    suspend fun stopSlam(@Query("save") save: Boolean = true): ApiResponse

    @GET(Config.Api.SLAM_STATUS)
    suspend fun fetchSlamStatus(): SlamStatusResponse

    @GET(Config.Api.SLAM_SAVE_STATUS)
    suspend fun fetchSlamSaveStatus(): SlamSaveStatusResponse

    @GET(Config.Api.LOCALIZATION_SCAN)
    suspend fun fetchLocalizationScan(): LidarScanResponse

    @GET(Config.Api.LOCALIZATION_TF_POSE)
    suspend fun fetchLocalizationTfPose(): TfPoseResponse

    // ═══════════════════════════════════════════════════════════
    //  地图
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.MAP)
    suspend fun fetchMap(): MapStatusApiResponse

    @GET(Config.Api.MAPS_LIST)
    suspend fun fetchMapsList(): MapListResponse

    @GET(Config.Api.LANDMARKS)
    suspend fun fetchLandmarks(@Query("map_name") mapName: String, @Query("page") page: Int = 1, @Query("page_size") pageSize: Int = Config.Api.PAGE_SIZE): LandmarkListResponse

    @POST(Config.Api.LANDMARKS)
    suspend fun addLandmark(@Query("map_name") mapName: String, @Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @PUT(Config.Api.LANDMARKS + "/{id}")
    suspend fun updateLandmark(@Path("id") landmarkId: Long, @Query("map_name") mapName: String, @Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @DELETE(Config.Api.LANDMARKS + "/{id}")
    suspend fun deleteLandmark(@Path("id") landmarkId: Long, @Query("map_name") mapName: String): ApiResponse

    @DELETE(Config.Api.MAP)
    suspend fun deleteMap(@Query("name") mapName: String): ApiResponse

    @PUT(Config.Api.MAP_RENAME)
    suspend fun renameMap(@Query("old_name") oldName: String, @Query("new_name") newName: String): ApiResponse

    @POST(Config.Api.MAP_ERASE)
    suspend fun eraseMap(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @GET(Config.Api.MAP_NAV)
    suspend fun loadSavedMap(@Query("name") name: String? = null): MapNavApiResponse

    @POST(Config.Api.MAP_AUTO_GEN)
    suspend fun autoGenMapPoints(@Query("name") name: String, @Query("num_loc_points") numLocPoints: Int = 3): ApiResponse

    @POST(Config.Api.MAP_GENERATE_THUMBNAILS)
    suspend fun generateAllThumbnails(): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  导航
    // ═══════════════════════════════════════════════════════════

    @POST(Config.Api.NAV_GOAL)
    suspend fun sendNavGoal(@Body body: Map<String, Double>): ApiResponse

    @POST(Config.Api.NAV_CANCEL)
    suspend fun cancelNav(): ApiResponse

    // 段范围来自「确定开始」对话框: {"seg_from":起始段,"seg_to":结束段}(绝对 0-based,
    // seg_to=-1 表示到末尾)。传空对象 = 不限制段范围(整条路径), 与旧行为一致。
    @POST(Config.Api.REGION_START)
    suspend fun regionStart(@Body body: Map<String, Int>): ApiResponse

    @POST(Config.Api.REGION_STOP)
    suspend fun regionStop(): ApiResponse

    @POST(Config.Api.REGION_ABORT)
    suspend fun regionAbort(): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  机器人控制
    // ═══════════════════════════════════════════════════════════

    @POST(Config.Api.LIFT_CONTROL)
    suspend fun sendLiftCmd(@Body body: Map<String, Int>): ApiResponse

    @GET(Config.Api.LIFT_STATUS)
    suspend fun fetchLiftStatus(): ApiResponse

    @GET(Config.Api.STATUS)
    suspend fun fetchStatus(): StatusResponse

    @GET(Config.Api.MODE)
    suspend fun getMode(): ApiResponse

    @POST(Config.Api.MODE)
    suspend fun setMode(@Body body: Map<String, String>): ApiResponse

    @POST(Config.Api.MOVE)
    suspend fun moveRobot(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @POST(Config.Api.STOP)
    suspend fun stopRobot(@Body body: Map<String, @JvmSuppressWildcards Any> = mapOf()): ApiResponse

    @GET(Config.Api.ROBOT_INFO)
    suspend fun fetchRobotInfo(): RobotInfoResponse

    // ═══════════════════════════════════════════════════════════
    //  设备配置页（机器型号 / 雷达类型 / 重启主控）
    //  雷达网口 / 底盘串口 / 波特率走既有参数分组接口（saveGroupParams）
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.ROBOT_DEVICE_OPTIONS)
    suspend fun fetchDeviceOptions(): DeviceOptionsResponse

    @PUT(Config.Api.ROBOT_TYPE)
    suspend fun setRobotType(@Body body: Map<String, String>): DeviceSwitchResponse

    @PUT(Config.Api.ROBOT_LIDAR_TYPE)
    suspend fun setLidarType(@Body body: Map<String, String>): DeviceSwitchResponse

    @POST(Config.Api.ROBOT_RESTART)
    suspend fun restartController(): RestartResponse

    // ═══════════════════════════════════════════════════════════
    //  雷达纠偏标定（两步向导：① 原地自转标 lidar_x/y ② 开环直行标斜走角与轮比漂移）
    // ═══════════════════════════════════════════════════════════

    /** body: {"step": "spin"|"straight"}；step 缺省时后端按 spin 处理（兼容旧客户端） */
    @POST(Config.Api.LIDAR_OFFSET_CALIB_START)
    suspend fun startLidarOffsetCalib(@Body body: Map<String, String>): LidarCalibStatusResponse

    @GET(Config.Api.LIDAR_OFFSET_CALIB_STATUS)
    suspend fun fetchLidarOffsetCalibStatus(): LidarCalibStatusResponse

    @POST(Config.Api.LIDAR_OFFSET_CALIB_ABORT)
    suspend fun abortLidarOffsetCalib(): LidarCalibStatusResponse

    // ═══════════════════════════════════════════════════════════
    //  系统版本
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.SYSTEM_VERSION)
    suspend fun fetchVersion(): VersionApiResponse

    @POST(Config.Api.UPDATE_CHECK)
    suspend fun checkUpdate(): UpdateCheckResponse

    @POST(Config.Api.UPDATE_APPLY)
    suspend fun applyUpdate(): UpdateApplyResponse

    @GET(Config.Api.UPDATE_STATUS)
    suspend fun fetchUpdateStatus(): UpdateStatusResponse

    @GET(Config.Api.SYSTEM_SELFCHECK)
    suspend fun fetchSelfCheck(): SelfCheckResponse

    @POST(Config.Api.SYSTEM_SELFCHECK_REPAIR)
    suspend fun repairSelfCheck(): SelfCheckRepairResponse

    // ═══════════════════════════════════════════════════════════
    //  车机上行 WiFi（现场热点）配置
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.WIFI_STATUS)
    suspend fun fetchWifiStatus(): WifiStatusResponse

    @GET(Config.Api.WIFI_SCAN)
    suspend fun scanWifi(@Query("rescan") rescan: Boolean = true): WifiScanResponse

    @POST(Config.Api.WIFI_CONNECT)
    suspend fun connectWifi(@Body body: Map<String, @JvmSuppressWildcards Any>): WifiStatusResponse

    @POST(Config.Api.WIFI_DISCONNECT)
    suspend fun disconnectWifi(@Body body: Map<String, @JvmSuppressWildcards Any>): WifiStatusResponse

    @POST(Config.Api.WIFI_UPLINK)
    suspend fun setWifiUplink(@Body body: Map<String, @JvmSuppressWildcards Any>): WifiStatusResponse

    // ═══════════════════════════════════════════════════════════
    //  认证
    // ═══════════════════════════════════════════════════════════

    @POST(Config.Api.AUTH_LOGIN)
    suspend fun login(@Body body: Map<String, String>): retrofit2.Response<LoginResponse>

    // 退出登录：后端无状态（token 不随之失效），调用只为在服务端记一条操作日志
    @POST(Config.Api.AUTH_LOGOUT)
    suspend fun logout(): ApiResponse

    @GET(Config.Api.AUTH_ME)
    suspend fun fetchCurrentUser(): Map<String, @JvmSuppressWildcards Any>

    @PUT(Config.Api.AUTH_PASSWORD)
    suspend fun changePassword(@Body body: Map<String, String>): ApiResponse

    // 敏感操作二次确认：body {"password": md5(明文)}，错误抛 401/429
    @POST(Config.Api.AUTH_VERIFY_SAFETY)
    suspend fun verifySafetyPassword(@Body body: Map<String, String>): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  用户管理（管理员）
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.AUTH_USERS)
    suspend fun fetchUsers(): UserListResponse

    @POST(Config.Api.AUTH_USERS)
    suspend fun createUser(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @PUT(Config.Api.AUTH_USERS + "/{id}")
    suspend fun updateUser(@Path("id") userId: Long, @Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @DELETE(Config.Api.AUTH_USERS + "/{id}")
    suspend fun deleteUser(@Path("id") userId: Long): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  操作日志
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.LOG_OPERATION)
    suspend fun fetchOperationLogs(@Query("page") page: Int = 1, @Query("page_size") pageSize: Int = Config.Api.PAGE_SIZE,
                                    @Query("module") module: String? = null): SysLogResponse

    @DELETE(Config.Api.LOG_CLEAR)
    suspend fun clearOperationLogs(@Query("log_type") logType: String = "operation"): Response<Unit>

    // ═══════════════════════════════════════════════════════════
    //  错误日志
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.LOG_ERROR)
    suspend fun fetchErrorLogs(@Query("page") page: Int = 1, @Query("page_size") pageSize: Int = Config.Api.PAGE_SIZE,
                                @Query("level") level: String? = null): SysLogErrResponse

    @DELETE(Config.Api.LOG_CLEAR)
    suspend fun clearErrorLogs(@Query("log_type") logType: String = "error"): Response<Unit>

    /** App 崩溃异常上报本机后端（协议 10 § 异常日志上报） */
    @POST(Config.Api.LOG_CRASH_REPORT)
    suspend fun reportCrash(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  地图区域 / 边界 / 详情
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.MAP_DETAIL)
    suspend fun fetchMapDetailAll(@Query("name") name: String): MapDetailAllResponse

    @GET(Config.Api.MAP_BOUNDARY)
    suspend fun fetchMapBoundary(@Query("name") name: String? = null): MapBoundaryResponse

    @Streaming
    @GET(Config.Api.MAP_POINTCLOUD)
    suspend fun fetchMapPointCloud(@Query("name") name: String): Response<ResponseBody>

    /** 后台摄像头最新 JPEG 帧。 */
    @Streaming
    @GET(Config.Api.CAMERA_SNAPSHOT)
    suspend fun fetchCameraSnapshot(): Response<ResponseBody>

    @POST(Config.Api.CAMERA_FOCUS)
    suspend fun focusCamera(): ApiResponse

    @GET(Config.Api.CAMERA_RECOGNITION)
    suspend fun fetchCameraRecognition(): CameraRecognitionResponse

    @GET(Config.Api.CAMERA_SETTINGS)
    suspend fun fetchCameraSettings(): CameraSettingsResponse

    @POST(Config.Api.CAMERA_SETTINGS)
    suspend fun updateCameraSettings(
        @Body body: Map<String, @JvmSuppressWildcards Any>
    ): CameraSettingsResponse

    @POST(Config.Api.CAMERA_MODELS_INSTALL)
    suspend fun installCameraModels(): ApiResponse

    @GET(Config.Api.MAP_AREAS)
    suspend fun fetchMapAreas(@Query("map_name") mapName: String): Map<String, @JvmSuppressWildcards Any>

    @POST(Config.Api.MAP_AREAS)
    suspend fun addArea(@Query("map_name") mapName: String, @Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @DELETE(Config.Api.MAP_AREAS + "/{id}")
    suspend fun deleteArea(@Path("id") areaId: String, @Query("map_name") mapName: String): ApiResponse

    @PUT(Config.Api.MAP_AREAS + "/{id}")
    suspend fun updateArea(
        @Path("id") areaId: String,
        @Query("map_name") mapName: String,
        @Body body: Map<String, @JvmSuppressWildcards Any>
    ): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  机器人定位原点
    // ═══════════════════════════════════════════════════════════

    @POST(Config.Api.ROBOT_ORIGIN)
    suspend fun setRobotOrigin(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @POST(Config.Api.ROBOT_ORIGIN_AUTO)
    suspend fun autoRobotOrigin(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  重定位
    // ═══════════════════════════════════════════════════════════

    @POST(Config.Api.RELOCALIZE)
    suspend fun requestRelocalize(@Body body: Map<String, @JvmSuppressWildcards Any> = mapOf()): ApiResponse

    @GET(Config.Api.RELOCALIZE_STATUS)
    suspend fun fetchRelocalizeStatus(): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  VFD 磨片电机
    // ═══════════════════════════════════════════════════════════

    @POST(Config.Api.VFD_CMD)
    suspend fun sendVfdCmd(@Body body: Map<String, String>): ApiResponse

    @POST(Config.Api.VFD_SPEED)
    suspend fun setVfdSpeed(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @POST(Config.Api.VFD_FREQ)
    suspend fun setVfdFreq(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @GET(Config.Api.VFD_STATUS)
    suspend fun fetchVfdStatus(): VfdStatusResponse

    // ═══════════════════════════════════════════════════════════
    //  路径方案 & 作业参数
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.PATH_VARIANTS)
    suspend fun fetchPathVariants(): PathVariantsResponse

    @GET(Config.Api.PATH_VARIANT_INFO)
    suspend fun fetchPathVariantInfo(@Query("variant") variant: Int = 1): PathVariantInfoResponse

    @POST(Config.Api.PATH_SET_VARIANT)
    suspend fun setPathVariant(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @POST(Config.Api.PATH_NEXT_VARIANT)
    suspend fun nextPathVariant(@Body body: Map<String, @JvmSuppressWildcards Any> = mapOf()): ApiResponse

    @POST(Config.Api.WORKING_PARAMS)
    suspend fun setWorkingParams(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @POST(Config.Api.REGION_STATS)
    suspend fun calcRegionStats(@Body body: Map<String, @JvmSuppressWildcards Any>): RegionStatsResponse

    // ═══════════════════════════════════════════════════════════
    //  框选作业区域
    // ═══════════════════════════════════════════════════════════

    @POST(Config.Api.REGION_SELECTED)
    suspend fun postSelectedRegion(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @DELETE(Config.Api.REGION_SELECTED)
    suspend fun clearSelectedRegion(): ApiResponse

    @GET(Config.Api.REGION_CURRENT)
    suspend fun fetchCurrentRegion(): CurrentRegionResponse

    @POST(Config.Api.REGION_OBSTACLE_MODE)
    suspend fun setObstacleMode(@Body body: Map<String, String>): ApiResponse

    @POST(Config.Api.REGION_SERVO_MODE)
    suspend fun setServoMode(@Body body: Map<String, String>): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  续打 / 断点续扫
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.RESUME_STATUS)
    suspend fun fetchResumeStatus(): ResumeStatusResponse

    @POST(Config.Api.RESUME_START)
    suspend fun startResume(): ApiResponse

    @POST(Config.Api.RESUME_SAVE)
    suspend fun saveResume(@Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @POST(Config.Api.RESUME_CLEAR)
    suspend fun clearResume(): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  ROS 健康
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.ROS_STATUS)
    suspend fun fetchRosStatus(): ApiResponse

    @POST(Config.Api.ROS_RESTART)
    suspend fun restartRos(): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  参数设置（需求 6.1）
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.CONFIG_PARAMS)
    suspend fun fetchAllParams(): ParamsAllResponse

    @GET(Config.Api.CONFIG_PARAMS_GROUP)
    suspend fun fetchGroupParams(@Path("group_key") groupKey: String): ParamsGroupResponse

    @PUT(Config.Api.CONFIG_PARAMS_GROUP)
    suspend fun saveGroupParams(@Path("group_key") groupKey: String, @Body body: Map<String, @JvmSuppressWildcards Any>): ApiResponse

    @POST(Config.Api.CONFIG_PARAMS_RESET)
    suspend fun resetParams(@Body body: Map<String, String>): ApiResponse

    // ═══════════════════════════════════════════════════════════
    //  看板统计
    // ═══════════════════════════════════════════════════════════

    @GET(Config.Api.DASHBOARD_STATS)
    suspend fun fetchDashboardStats(): DashboardStatsResponse

    @GET(Config.Api.SWEEP_RECORDS)
    suspend fun fetchSweepRecords(@Query("limit") limit: Int = 20): SweepRecordsResponse

    // ═══════════════════════════════════════════════════════════
    //  Aux 辅助开关 & IO 状态
    // ═══════════════════════════════════════════════════════════

    @POST(Config.Api.AUX_CONTROL)
    suspend fun auxControl(@Body body: AuxControlRequest): AuxControlResponse

    @GET(Config.Api.IO_STATUS)
    suspend fun fetchIoStatus(): IoStatusResponse
}
