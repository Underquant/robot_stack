package com.subei.ros2grindmaster.config

/** 应用全局常量 */
object Config {

    // ── 网络 ──
    // 不内置任何机器地址：登录页地址只来自用户输入 / SharedPreferences 里上次登录的值，
    // 首次安装为空（MyLoginActivity.attemptLogin 会拦截空地址并提示）
    const val DEFAULT_HOST = ""
    const val DEFAULT_PORT = 8000
    const val WS_PATH = "/ws"
    /** WebSocket 重连退避：2s 起步，指数增长到 15s；加少量抖动避免多端同步重试。 */
    const val RECONNECT_BASE_DELAY_MS = 2000L
    const val RECONNECT_MAX_DELAY_MS = 15000L
    /** 连接稳定超过该时长后才重置退避；防止"连上即断"把重连周期压在 2s。 */
    const val RECONNECT_STABLE_MS = 10000L
    const val HTTP_CONNECT_TIMEOUT = 10   // seconds
    const val HTTP_READ_TIMEOUT = 30     // seconds

    // ── 设备热点 ──
    /** 设备热点 SSID 前缀（完整形式：hl_ + 数字设备编号，如 hl_123456789012345） */
    const val HOTSPOT_SSID_PREFIX = "hl_"

    /** 设备热点 SSID 中设备编号的位数 */
    const val HOTSPOT_SSID_MAX_LENGTH = 32

    /** 设备热点下的机器人固定 IP */
    const val HOTSPOT_HOST = "192.168.90.1"

    /** 设备热点固定密码：留空表示开放热点（无密码） */
    const val HOTSPOT_PASSWORD = "12345678"

    /** 设备热点扫描等待超时（毫秒） */
    const val HOTSPOT_SCAN_TIMEOUT_MS = 8000L

    /** 是否为设备热点 SSID：hl_ + 1..32 位数字设备编号 */
    fun isHotspotSsid(ssid: String?): Boolean {
        if (ssid.isNullOrEmpty() || !ssid.startsWith(HOTSPOT_SSID_PREFIX, ignoreCase = true)) return false
        val number = ssid.substring(HOTSPOT_SSID_PREFIX.length)
        return number.isNotEmpty() &&
            number.length <= HOTSPOT_SSID_MAX_LENGTH &&
            number.all { it.isDigit() }
    }

    // ── SharedPreferences ──
    const val PREFS_NAME = "ros2_prefs"
    const val KEY_HOST = "host"
    const val KEY_PORT = "port"
    const val KEY_USERNAME = "robot_username"
    const val KEY_PASSWORD = "robot_password"
    // ── 应用模式 ──
    // 恒为 true：竖屏 4-tab 形态（activity_main.xml / RobotControlFragment /
    // RobotNavigationFragment / RobotManagementFragment / RobotSystemActivity）
    // 已随平板分支一并删除，保留常量仅为让厂商 ODM 开关仍有落点。
    const val APP_MODE_GRINDER_LANDSCAPE: Boolean = true
    const val KEY_CURRENT_GRINDER_TAB = "current_grinder_tab"
    const val KEY_ROBOT_ICON_STYLE = "robot_icon_style"
    /** 主界面左侧边栏是否显示：默认 true；隐藏后可由顶栏菜单恢复 */
    const val KEY_SIDEBAR_VISIBLE = "sidebar_visible"
    /** 自动界面左侧任务/参数面板是否显示：默认 true；隐藏后地图占满内容区 */
    const val KEY_AUTO_LEFT_PANEL_VISIBLE = "auto_left_panel_visible"
    /** 站点标点样式：值 = SbMarkerIconStyle.attrIndex，默认 0（经典大头钉） */
    const val KEY_MARKER_ICON_STYLE = "marker_icon_style"
    /** 作业路径线宽像素（1~3，默认 2） */
    const val KEY_PATH_WIDTH_PX = "path_width_px"
    /** 参数调节方式：true=加减号调节，false=拖动滑条调节（默认） */
    const val KEY_SLIDER_STEPPER = "slider_stepper"
    /** 通信报文日志：true=WS 收发明文全量打印（排障用），false=只打长度摘要（默认） */
    const val KEY_WS_VERBOSE_PAYLOAD = "ws_verbose_payload"
    /** 参数页是否显示「未启用参数」（车机无消费者、仅本地存档的占位项）：默认 false 隐藏 */
    const val KEY_SHOW_USELESS_PARAMS = "show_useless_params"
    /** 开始建图成功后是否不再弹「建图指引」：true=已勾选不再提示（默认 false） */
    const val KEY_MAPPING_GUIDE_DISABLED = "mapping_guide_disabled"

    // ── 作业区域选择记忆（自动页「选择作业区域」上次选择）──
    /** 上次区域来源："whole"=全部地图 / "area"=已框选（已有分区或手绘） */
    const val KEY_LAST_REGION_MODE = "last_region_mode"
    /** 上次选区显示名（已框选时回填文案：分区名或"已绘制区域"） */
    const val KEY_LAST_REGION_NAME = "last_region_name"
    /** 上次选区多边形 JSON（[[x,y],...]；全图模式为空串） */
    const val KEY_LAST_REGION_POINTS = "last_region_points"

    // ── 摇杆速度区间（全局定义，前后/左右统一 0.05~0.5）──
    object SpeedRange {
        /** 前进/后退：线速度区间 (m/s) */
        val FORWARD_BACKWARD: ClosedFloatingPointRange<Double> = 0.05..0.5

        /** 左转/右转（含原地旋转）：角速度区间 (rad/s) */
        val LEFT_RIGHT: ClosedFloatingPointRange<Double> = 0.05..0.5
    }

    // ── 速度（统一引用 SpeedRange 全局区间）──
    object ControlSpeed {
        const val DEFAULT_LINEAR = 0.2   // m/s 默认前进/后退
        const val DEFAULT_ANGULAR = 0.35 // rad/s 默认转向

        // 前进/后退 线速度 (m/s)
        val LINEAR_MIN: Double = SpeedRange.FORWARD_BACKWARD.start
        val MAX_LINEAR: Double = SpeedRange.FORWARD_BACKWARD.endInclusive

        // 左转/右转 角速度 (rad/s)
        val ANGULAR_MIN: Double = SpeedRange.LEFT_RIGHT.start
        val MAX_ANGULAR: Double = SpeedRange.LEFT_RIGHT.endInclusive
    }

    // ── 控制指令 / 心跳间隔 ──
    object ControlTiming {
        /** 升降按键长按连续发送间隔 */
        const val LIFT_INTERVAL_MS = 200L
    }

    // ── 升降平台指令（与 lift_cmd POST body 中 cmd 值对齐：1/0/2）──
    object LiftCmd {
        const val UP = 1
        const val STOP = 0
        const val DOWN = 2
    }

    object SlamSpeed {
        const val LINEAR = 0.2
        const val ANGULAR = 0.5
    }

    // ── 限制 ──
    const val MAX_LOG_ENTRIES = 200

    // ── 电池 ──
    const val LOW_BATTERY_THRESHOLD = 20  // %

    // ── 动画 ──
    const val GAUGE_ANIM_MS = 400L

    // ── API 路径（Ros2 统一前缀 /api/v1）──
    object Api {
        /** 分页默认行数 */
        const val PAGE_SIZE = 20

        const val SLAM_STATUS = "/api/v1/slam/status"
        const val SLAM_SAVE_STATUS = "/api/v1/slam/save/status"
        const val SLAM_START = "/api/v1/slam/start"
        const val SLAM_STOP = "/api/v1/slam/stop"
        const val MAP = "/api/v1/slam/map"
        const val MAPS_LIST = "/api/v1/slam/maps"
        const val MAP_RENAME = "/api/v1/slam/map/rename"
        const val MAP_ERASE = "/api/v1/slam/map/erase"
        const val MAP_NAV = "/api/v1/slam/map/nav"
        const val MAP_BOUNDARY = "/api/v1/slam/map/boundary"
        const val MAP_POINTCLOUD = "/api/v1/slam/map/pointcloud"
        const val LOCALIZATION_SCAN = "/api/v1/slam/scan"
        const val LOCALIZATION_TF_POSE = "/api/v1/slam/tf_pose"
        const val CAMERA_SNAPSHOT = "/api/v1/camera/snapshot"
        const val CAMERA_FOCUS = "/api/v1/camera/focus"
        const val CAMERA_RECOGNITION = "/api/v1/camera/recognition"
        const val CAMERA_SETTINGS = "/api/v1/camera/settings"
        const val CAMERA_MODELS_INSTALL = "/api/v1/camera/models/install"
        const val MAP_DETAIL = "/api/v1/slam/map/detail"
        const val MAP_AREAS = "/api/v1/map/areas"
        const val MAP_AUTO_GEN = "/api/v1/slam/map/auto-gen"
        const val MAP_GENERATE_THUMBNAILS = "/api/v1/slam/map/generate-all-thumbnails"
        const val ROBOT_ORIGIN = "/api/v1/slam/origin"
        const val ROBOT_ORIGIN_AUTO = "/api/v1/slam/origin/auto"
        const val NAV_GOAL = "/api/v1/nav/goal"
        const val NAV_CANCEL = "/api/v1/nav/cancel"
        // 遗留 /api/v1/nav/start|stop 已删除（真实机器人 0 次调用）；
        // 自动作业启停走 REGION_START/REGION_STOP（见下方"区域作业"分组）
        const val LIFT_CONTROL = "/api/v1/lift/control"
        const val LIFT_STATUS = "/api/v1/lift/status"
        const val STATUS = "/api/v1/status"
        const val SYSTEM_VERSION = "/api/v1/system/version"
        const val SYSTEM_SELFCHECK = "/api/v1/system/selfcheck"
        const val SYSTEM_SELFCHECK_REPAIR = "/api/v1/system/selfcheck/repair"

        // ── 车机上行 WiFi（现场热点）配置 ──
        const val WIFI_STATUS = "/api/v1/system/wifi/status"
        const val WIFI_SCAN = "/api/v1/system/wifi/scan"
        const val WIFI_CONNECT = "/api/v1/system/wifi/connect"
        const val WIFI_DISCONNECT = "/api/v1/system/wifi/disconnect"
        const val WIFI_UPLINK = "/api/v1/system/wifi/uplink"
        const val UPDATE_CHECK = "/api/v1/system/update/check"
        const val UPDATE_APPLY = "/api/v1/system/update/apply"
        const val UPDATE_STATUS = "/api/v1/system/update/status"
        const val MOVE = "/api/v1/move"
        const val STOP = "/api/v1/stop"
        const val LANDMARKS = "/api/v1/map/landmarks"
        const val ROBOT_INFO = "/api/v1/robot/info"

        // ── 设备配置页（机器型号 / 雷达类型 / 重启主控）──
        // 雷达网口 / 底盘串口 / 波特率仍走既有 CONFIG_PARAMS_GROUP（保存即下发重启）
        const val ROBOT_DEVICE_OPTIONS = "/api/v1/robot/device-options"
        const val ROBOT_TYPE = "/api/v1/robot/type"
        const val ROBOT_LIDAR_TYPE = "/api/v1/robot/lidar-type"
        const val ROBOT_RESTART = "/api/v1/robot/restart"

        // ── 雷达纠偏标定（两步向导：① 原地自转标 lidar_x/y ② 开环直行标斜走角 / 轮比漂移）──
        const val LIDAR_OFFSET_CALIB_START = "/api/v1/robot/lidar-offset-calib/start"
        const val LIDAR_OFFSET_CALIB_STATUS = "/api/v1/robot/lidar-offset-calib/status"
        const val LIDAR_OFFSET_CALIB_ABORT = "/api/v1/robot/lidar-offset-calib/abort"

        // ── 认证 ──
        const val AUTH_LOGIN = "/api/v1/auth/login"
        const val AUTH_LOGOUT = "/api/v1/auth/logout"
        const val AUTH_ME = "/api/v1/auth/me"
        const val AUTH_USERS = "/api/v1/auth/users"
        const val AUTH_PASSWORD = "/api/v1/auth/password"
        // 敏感操作二次确认：校验管理口令（设备配置 / 雷达纠偏 / 报文日志）
        const val AUTH_VERIFY_SAFETY = "/api/v1/auth/verify-safety"

        // ── 日志 ──
        const val LOG_OPERATION = "/api/v1/log/operation"
        const val LOG_ERROR = "/api/v1/log/error"
        const val LOG_CLEAR = "/api/v1/log/clear"
        /** App 崩溃异常上报本机后端（协议 10 § 异常日志上报，由后端带令牌转发平台） */
        const val LOG_CRASH_REPORT = "/api/v1/log/crash/report"

        // ── 模式 ──
        const val MODE = "/api/v1/mode"

        // ── 重定位 ──
        const val RELOCALIZE = "/api/v1/relocalize"
        const val RELOCALIZE_STATUS = "/api/v1/relocalize/status"

        // ── VFD 磨片电机 ──
        const val VFD_CMD = "/api/v1/vfd/cmd"
        const val VFD_SPEED = "/api/v1/vfd/speed"
        const val VFD_FREQ = "/api/v1/vfd/freq"
        const val VFD_STATUS = "/api/v1/vfd/status"

        // ── 路径方案 ──
        const val PATH_VARIANTS = "/api/v1/path/variants"
        const val PATH_VARIANT_INFO = "/api/v1/path/variant-info"
        const val PATH_SET_VARIANT = "/api/v1/path/set-variant"
        const val PATH_NEXT_VARIANT = "/api/v1/path/next-variant"
        const val WORKING_PARAMS = "/api/v1/working/params"
        const val REGION_STATS = "/api/v1/region/stats"

        // ── 框选作业区域 ──
        const val REGION_SELECTED = "/api/v1/region/selected"
        const val REGION_CURRENT = "/api/v1/region/current"
        const val REGION_OBSTACLE_MODE = "/api/v1/region/obstacle-mode"
        const val REGION_SERVO_MODE = "/api/v1/region/servo-mode"
        const val REGION_START = "/api/v1/region/start"
        const val REGION_STOP = "/api/v1/region/stop"
        // 结束作业（region_server 0x1509）：作废车机现场 + 清后端选区，需重新框选
        const val REGION_ABORT = "/api/v1/region/abort"

        // ── 续打/断点续扫 ──
        const val RESUME_STATUS = "/api/v1/resume/status"
        const val RESUME_START = "/api/v1/resume/start"
        const val RESUME_SAVE = "/api/v1/resume/save"
        const val RESUME_CLEAR = "/api/v1/resume/clear"

        // ── ROS 健康 ──
        const val ROS_STATUS = "/api/v1/ros/status"
        const val ROS_RESTART = "/api/v1/ros/restart"

        // ── 参数设置（需求 6.1）──
        const val CONFIG_PARAMS = "/api/v1/config/params"
        const val CONFIG_PARAMS_GROUP = "/api/v1/config/params/{group_key}"
        const val CONFIG_PARAMS_RESET = "/api/v1/config/params/reset"

        // ── Aux 辅助开关 & IO 状态 ──
        const val AUX_CONTROL = "/api/v1/aux/control"
        const val IO_STATUS = "/api/v1/io/status"

        // ── 看板统计 ──
        const val DASHBOARD_STATS = "/api/v1/statistics/dashboard"

        // ── 清扫作业记录 ──
        const val SWEEP_RECORDS = "/api/v1/sweep/records"
    }

    // ── 研磨机专用常量 ──
    object Grinder {
        // VFD 转速范围 —— 离线兜底值：权威量程在车机 sbRos/utils/grinder_hw.py，
        // 车机连上后经 /status、/ws 的 vfd 对象下发并覆盖（见 ControlSpeedStore.applyVfdLimits）
        const val VFD_SPEED_MIN = 0f
        const val VFD_SPEED_MAX = 1800f
        const val VFD_SPEED_DEFAULT = 800f

        // NDT 置信度阈值（与后端 grinder_utils 对齐）
        // 注意：真正生效的门槛是后端下发的 ndt_confidence.start_navigation_allowed，
        // 后端可经参数页「导航参数/建图和定位设置 → NDT置信度阈值」调整（默认 80%），
        // App 侧这两个常量只在后端字段缺失时兜底，改后端门槛后无需同步改这里。
        const val NDT_RAW_START_NAV = 1.6f        // 原始分阈值(展示映射用)
        const val NDT_PERCENT_START_NAV = 80f     // 百分比阈值(后端默认门槛)

        // 作业运行中的置信度保护门槛：与「开始作业」的 80% 分开。
        // 空旷场地（车四周 10 m 内无柱、只有远处墙体/柱子）NDT 分数天然偏低，
        // 用 80% 一刀切会在作业带中间反复误停；这里只对真正发散的分数停车。
        const val NDT_PERCENT_JOB_GUARD = 60f     // 作业中低于该百分比才准备停车
        const val NDT_LOW_HOLD_MS = 5000L         // 需连续低于保护门槛这么久才真正停车

        // 路径方案展示顺序（前端方案编号 1~24，对应后端 variant 0~23）：
        //   弓字横纵分行：第1行横向、第2行纵向，均按起点角（右下→右上→左上→左下）：
        //     横向：方案1右下,2右上,3左上,8左下 / 纵向：方案5右下,6右上,7左上,4左下
        //   螺旋外圈→内圈（9~12）：左下/右下/右上/左上 起点
        //   螺旋内圈→外圈（13~16）：左下/右下/右上/左上 终点
        //   错位交错光栅（17~24，前端 N → 后端 N-1）：17~20 横(左下→右下→右上→左上 起点)
        //     21~24 纵(左下→右下→右上→左上 起点)，行间偏移半磨盘宽、50% 重叠
        val PATH_VARIANT_ORDER = intArrayOf(
            1, 2, 3, 8,
            5, 6, 7, 4,
            9, 10, 11, 12,
            13, 14, 15, 16,
            17, 18, 19, 20, 21, 22, 23, 24
        )

        // 停障开关（避障行）：2026-09-28 起由「避障策略」改为开/关二值 —— 绕障 detour 已停用。
        // 「开」才判障停车，「关」完全不判障、车照走。下发链路：后端 /obstacle-mode
        // → region_server 0x1508 → 执行端 path_follower._obstacle_mode_cb；
        // 每次作业收尾车机自动复位回「开」（region_server._reset_obstacle_mode）
        const val OBSTACLE_STOP = "stop"      // 停障开（默认）
        const val OBSTACLE_OFF = "off"        // 停障关

        // 舵机模式
        const val SERVO_MANUAL = "manual"     // 手动
        const val SERVO_AUTO = "auto"         // 自动

        // VFD 指令
        const val VFD_CMD_FWD = "fwd"         // 启动（正转）
        const val VFD_CMD_REV = "rev"         // 启动（反转）
        const val VFD_CMD_STOP = "stop"       // 停止
        const val VFD_CMD_FAULT = "fault"     // 故障状态（仅展示）
    }

    // ── 机器人模式 ──
    object RobotMode {
        const val IDLE = "空闲"
        const val MANUAL = "手动"
        const val MAPPING = "建图"
        const val NAVIGATION = "导航"
        const val JOB = "路径中"
        const val CHARGING = "充电中"

        private val rawMap = mapOf(
            "idle" to IDLE,
            "manual" to MANUAL,
            "mapping" to MAPPING,
            "navigation" to NAVIGATION,
            "job" to JOB,
            "charging" to CHARGING
        )

        /** 后端原始值 → 中文显示 */
        fun fromRaw(raw: String): String = rawMap[raw] ?: raw
    }

    // ── 机器人运行状态 ──
    object RobotStatus {
        const val ONLINE = "在线"
        const val OFFLINE = "离线"
        const val ERROR = "异常"

        private val rawMap = mapOf(
            "online" to ONLINE,
            "offline" to OFFLINE,
            "error" to ERROR,
            "abnormal" to ERROR
        )

        /** 后端原始值 → 中文显示 */
        fun fromRaw(raw: String): String = rawMap[raw] ?: raw
    }

    // ── 升降平台状态 ──
    object LiftState {
        const val STOPPED = "停止"
        const val RISING = "升起中"
        const val LOWERING = "下降中"
    }
}
