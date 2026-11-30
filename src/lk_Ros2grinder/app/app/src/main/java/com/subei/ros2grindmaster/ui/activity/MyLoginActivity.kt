package com.subei.ros2grindmaster.ui.activity

import android.Manifest
import android.app.AlertDialog
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.location.LocationManager
import android.net.ConnectivityManager
import android.net.NetworkCapabilities
import android.net.wifi.WifiInfo
import android.net.wifi.WifiManager
import android.net.wifi.WifiNetworkSuggestion
import android.view.inputmethod.InputMethodManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.provider.Settings
import android.text.TextUtils
import android.view.View
import android.view.animation.DecelerateInterpolator
import android.view.inputmethod.EditorInfo
import android.widget.Button
import android.widget.FrameLayout
import android.widget.ImageView
import android.widget.ProgressBar
import android.widget.ScrollView
import android.widget.TextView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.core.content.ContextCompat
import androidx.lifecycle.lifecycleScope
import androidx.security.crypto.EncryptedSharedPreferences
import androidx.security.crypto.MasterKeys
import com.google.android.material.card.MaterialCardView
import com.google.android.material.color.MaterialColors
import com.google.android.material.textfield.TextInputLayout
import com.subei.ros2grindmaster.BuildConfig
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.TokenManager
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.util.shake
import com.subei.ros2grindmaster.widget.util.staggerFadeIn
import com.subei.sbtools.commonSys.NetworkUtils
import kotlinx.coroutines.launch

/**
 * 登录页
 * - 毛玻璃卡片 + 渐变光晕装饰
 * - 主题色 ?attr/ 自适应，浅色 / 深色模式都能正确显示
 * - 入场动画 + 错误抖动
 */
class MyLoginActivity : BaseActivity() {

    private lateinit var etHost: TextView
    private lateinit var etUsername: TextView
    private lateinit var etPassword: TextView
    private lateinit var tilHost: TextInputLayout
    private lateinit var tilUsername: TextInputLayout
    private lateinit var tilPassword: TextInputLayout
    private lateinit var btnLogin: Button
    private lateinit var loginError: TextView
    private lateinit var loginErrorContainer: FrameLayout
    private lateinit var loginErrorClose: ImageView
    private lateinit var loginMessageCard: MaterialCardView
    private lateinit var loginMessageIcon: ImageView
    private lateinit var loadingIndicator: ProgressBar
    private lateinit var scrollView: ScrollView
    private lateinit var btnLoginContainer: FrameLayout

    /** 已连接设备热点（SSID 前缀 hl_）：IP 自动锁定为 192.168.90.1，不可修改 */
    private var hostLockedByHotspot = false

    /** 定位权限只主动申请一次，被拒后不再反复弹窗 */
    private var wifiPermissionAsked = false

    /** 用户点了「搜索设备热点」，权限通过后紧接着执行搜索 */
    private var scanAfterPermission = false

    /** 正在等待扫描结果 */
    private var hotspotScanning = false

    /** 本次扫描是进页面自动发起的：失败只静默收场，不弹提示、不抢焦点、不覆盖已填 IP */
    private var silentScan = false

    /** 本轮 startScan 被系统节流（未真正发起扫描） */
    private var scanThrottled = false

    private val mainHandler = Handler(Looper.getMainLooper())

    private val wifiManager by lazy {
        applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
    }

    private val scanTimeoutRunnable = Runnable {
        finishHotspotScan(
            getString(
                if (scanThrottled) R.string.login_search_hotspot_throttled
                else R.string.login_search_hotspot_timeout
            )
        )
    }

    /** 系统扫完一轮 WiFi 后回调 */
    private val scanResultReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context?, intent: Intent?) {
            if (intent?.action != WifiManager.SCAN_RESULTS_AVAILABLE_ACTION) return
            // Android 10+ 里其它应用/平台的扫描完成也会发这个广播：
            // 只有本轮确实产出了新结果（EXTRA_RESULTS_UPDATED）才算本轮结束，否则继续等，
            // 避免拿上一轮的旧结果误报「未搜索到」
            val resultsUpdated = intent.getBooleanExtra(WifiManager.EXTRA_RESULTS_UPDATED, false)
            finishHotspotScan(
                getString(R.string.login_search_hotspot_empty),
                resultsUpdated = resultsUpdated
            )
        }
    }

    /** 定位/附近设备权限申请：结果回来后重判当前 WiFi；若是为了搜索而申请，通过则继续搜索 */
    private val wifiPermissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions()
    ) { _ ->
        syncHostWithHotspot()
        if (scanAfterPermission) {
            scanAfterPermission = false
            // 各系统实际给的是哪一组权限不一样，统一按当前真实授权状态再判一次
            if (hasWifiScanPermission()) {
                onSearchHotspotClick(userInitiated = !silentScan)
            } else if (!silentScan) {
                showMessage(getString(R.string.login_search_hotspot_permission))
            }
        }
    }

    // 加密存储密码
    private val securePrefs by lazy {
        val masterKeyAlias = MasterKeys.getOrCreate(MasterKeys.AES256_GCM_SPEC)
        EncryptedSharedPreferences.create(
            Config.PREFS_NAME + "_secure",
            masterKeyAlias,
            applicationContext,
            EncryptedSharedPreferences.PrefKeyEncryptionScheme.AES256_SIV,
            EncryptedSharedPreferences.PrefValueEncryptionScheme.AES256_GCM
        )
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        TokenManager.init(this)
        setContentView(R.layout.activity_my_login)
        val prefs = getSharedPreferences(Config.PREFS_NAME, MODE_PRIVATE)
        val host = TokenManager.getHost()
        val username = prefs.getString(Config.KEY_USERNAME, "") ?: ""
        val password = securePrefs.getString(Config.KEY_PASSWORD, "") ?: ""

        initViews(host, username, password)
        setupListeners()

        // 品牌区版本号（取 BuildConfig.VERSION_NAME）
        findViewById<TextView>(R.id.tvBrandVersion)?.text = "v" + BuildConfig.VERSION_NAME

        // 默认账号提示只有 debug 构建有文案（release 为空），为空时直接隐藏
        findViewById<TextView>(R.id.tvDefaultAccount)?.let {
            if (it.text.isNullOrBlank()) it.visibility = View.GONE
        }

        playEntryAnimation()

        // 扫描结果广播：EXPORTED 才能稳定收到系统广播，且该 action 为系统保护广播，第三方无法伪造
        ContextCompat.registerReceiver(
            this,
            scanResultReceiver,
            IntentFilter(WifiManager.SCAN_RESULTS_AVAILABLE_ACTION),
            ContextCompat.RECEIVER_EXPORTED
        )

        // 广播注册完成后再发起自动搜索，避免扫描结果过快返回时漏收广播。
        // 进页面这一次是自动发起的：搜不到不打扰用户（不弹提示、不抢焦点、不覆盖已填 IP）
        onSearchHotspotClick(userInitiated = false)
    }

    override fun onResume() {
        super.onResume()
        // 每次回到登录页都按当前 WiFi 重新判定 IP 是否锁定
        syncHostWithHotspot()
    }

    override fun onDestroy() {
        mainHandler.removeCallbacks(scanTimeoutRunnable)
        try {
            unregisterReceiver(scanResultReceiver)
        } catch (e: IllegalArgumentException) {
            // 未注册成功时忽略
        }
        super.onDestroy()
    }

    /**
     * 检测当前 WiFi 是否为设备热点（SSID = hl_ + 数字设备编号）：
     * 是 → IP 自动填 192.168.90.1 并置灰不可编辑；否 → 恢复可编辑并回填上次保存的地址
     */
    private fun syncHostWithHotspot() {
        if (!NetworkUtils.isWifiConnected(this)) {
            applyHostLock(false)
            return
        }
        if (!hasWifiScanPermission()) {
            // 读 SSID 需要定位 / 附近设备权限：首次主动申请一次，被拒则保持可编辑
            if (!wifiPermissionAsked) {
                wifiPermissionAsked = true
                wifiPermissionLauncher.launch(WIFI_SCAN_PERMISSIONS)
            } else {
                applyHostLock(false)
            }
            return
        }
        val ssid = currentWifiSsid()
        applyHostLock(Config.isHotspotSsid(ssid), ssid)
    }

    /**
     * 是否具备读 WiFi 扫描结果 / SSID 的权限：
     * Android 13+ 用 NEARBY_WIFI_DEVICES（manifest 里声明了 neverForLocation），更低版本用定位权限；
     * 两者有其一即可，避免某一组被拒就整个搜索不可用。
     */
    private fun hasWifiScanPermission(): Boolean {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU &&
            ContextCompat.checkSelfPermission(this, Manifest.permission.NEARBY_WIFI_DEVICES) ==
            PackageManager.PERMISSION_GRANTED
        ) {
            return true
        }
        return ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION) ==
            PackageManager.PERMISSION_GRANTED
    }

    /** 系统定位开关：Android 10+ 关闭时读不到 SSID、也扫不到 WiFi，需要提示用户打开 */
    @Suppress("DEPRECATION")
    private fun isLocationServiceEnabled(): Boolean {
        val lm = getSystemService(Context.LOCATION_SERVICE) as? LocationManager ?: return true
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.P) {
            lm.isLocationEnabled
        } else {
            lm.isProviderEnabled(LocationManager.GPS_PROVIDER) ||
                lm.isProviderEnabled(LocationManager.NETWORK_PROVIDER)
        }
    }

    /** 当前连接的 WiFi 名称；未连 WiFi / 无权限 / 系统未开定位时返回 null */
    @Suppress("DEPRECATION")
    private fun currentWifiSsid(): String? {
        val raw = try {
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
                val cm = getSystemService(Context.CONNECTIVITY_SERVICE) as? ConnectivityManager
                val caps = cm?.let { it.getNetworkCapabilities(it.activeNetwork ?: return null) }
                if (caps?.hasTransport(NetworkCapabilities.TRANSPORT_WIFI) != true) return null
                (caps.transportInfo as? WifiInfo)?.ssid
            } else {
                (getSystemService(Context.WIFI_SERVICE) as? WifiManager)?.connectionInfo?.ssid
            }
        } catch (e: SecurityException) {
            null
        }
        return raw?.trim('"')?.takeIf { it.isNotEmpty() && it != UNKNOWN_SSID }
    }

    /** 应用热点锁定状态：锁定时填固定 IP 且不可编辑，解锁时回填上次保存的地址 */
    /** @param displayName 锁定时输入框展示的设备名称（热点 SSID，去掉 hl_ 前缀）；为空回退当前 WiFi SSID 或固定 IP */
    private fun applyHostLock(locked: Boolean, displayName: String? = null) {
        if (locked != hostLockedByHotspot) {
            hostLockedByHotspot = locked
            if (locked) {
                // 显示设备名称（去掉 hl_ 前缀）而非实际连接 IP；连接仍使用 Config.HOTSPOT_HOST
                val shown = (displayName ?: currentWifiSsid() ?: Config.HOTSPOT_HOST).removePrefix("hl_")
                etHost.text = shown
                tilHost.isEnabled = false
                etHost.isEnabled = false
            } else {
                etHost.text = TokenManager.getHost()
                tilHost.isEnabled = true
                etHost.isEnabled = true
            }
        }
        updateHostHelperText()
    }

    /** IP 框下方提示：热点锁定时说明原因，其余情况提示搜索入口 */
    /** 热点锁定态：标题与提示都指向设备编号；否则提示可手动输入 IP 地址 */
    private fun updateHostHelperText() {
        if (hostLockedByHotspot) {
            tilHost.hint = getString(R.string.login_hint_host_device)
            tilHost.helperText = getString(R.string.login_host_locked_hint)
        } else {
            tilHost.hint = getString(R.string.login_hint_host)
            tilHost.helperText = getString(R.string.login_search_hotspot_hint)
        }
    }

    // ────────────── 设备热点搜索 ──────────────

    /**
     * 点 IP 框尾部搜索图标：无权限先申请，定位开关未开先提示，然后发起扫描
     * @param userInitiated 用户主动点的（true）还是进页面自动发起的（false，失败静默）
     */
    private fun onSearchHotspotClick(userInitiated: Boolean = true) {
        silentScan = !userInitiated
        if (!hasWifiScanPermission()) {
            scanAfterPermission = true
            wifiPermissionAsked = true
            wifiPermissionLauncher.launch(WIFI_SCAN_PERMISSIONS)
            return
        }
        if (!isLocationServiceEnabled()) {
            if (userInitiated) showMessage(getString(R.string.login_search_hotspot_location_off))
            return
        }
        startHotspotScan()
    }

    @Suppress("DEPRECATION")
    private fun startHotspotScan() {
        if (hotspotScanning) return
        hotspotScanning = true
        scanThrottled = false
        // 过程提示统一走「连接」按钮上方的提示条；自动搜索不打扰用户
        if (!silentScan) showMessage(getString(R.string.login_search_hotspot_scanning), isError = false)
        try {
            val started = wifiManager.startScan()
            if (!started) {
                // 系统节流：本轮不会再有广播。缓存里已经能匹配到设备就直接结算；
                // 否则继续等被动广播（Android 10+ 平台/其它应用的扫描完成也会广播）或超时，
                // 不能立刻判「没搜到」——那正是「明明搜得到却报没搜到」的来源
                scanThrottled = true
                mainHandler.post {
                    finishHotspotScan(
                        getString(R.string.login_search_hotspot_throttled),
                        resultsUpdated = false
                    )
                }
            }
        } catch (e: SecurityException) {
            // 权限被系统/ROM 拒绝：交给超时分支给出兜底提示
        }
        mainHandler.postDelayed(scanTimeoutRunnable, Config.HOTSPOT_SCAN_TIMEOUT_MS)
    }

    /**
     * 扫描结束（收到广播或超时）：按数量分流处理
     * @param resultsUpdated false = 这次回调不代表本轮扫描产出了新结果（被节流 / 其它应用的广播），
     *                       此时缓存里也没有设备就继续等，别急着报「未搜索到」
     */
    private fun finishHotspotScan(emptyMsg: String, resultsUpdated: Boolean = true) {
        if (!hotspotScanning) return

        val hotspots = scanHotspots()
        if (hotspots == null) {
            // 读扫描结果被系统拒了（缺权限）：给明确原因，不要谎报「没搜到」
            hotspotScanning = false
            mainHandler.removeCallbacks(scanTimeoutRunnable)
            if (!silentScan) showMessage(getString(R.string.login_search_hotspot_permission))
            silentScan = false
            return
        }
        if (hotspots.isEmpty() && !resultsUpdated) return

        hotspotScanning = false
        mainHandler.removeCallbacks(scanTimeoutRunnable)
        when {
            // 自动搜索没结果：静默收场，不动用户已填的地址，也不解除热点锁定
            hotspots.isEmpty() -> if (!silentScan) showHotspotScanEmpty(emptyMsg)
            // 只有一个：直接提交连接，不用再让用户点一次
            hotspots.size == 1 -> connectHotspot(hotspots.first().first)
            else -> {
                // 交给选择弹窗，先收起「搜索中」
                hideMessage()
                showHotspotPicker(hotspots)
            }
        }
        silentScan = false
    }

    private fun showHotspotScanEmpty(emptyMsg: String) {
        // 只提示，不回填 TokenManager 里的历史地址：避免覆盖用户已输入的内容
        showMessage(emptyMsg)
        if (hostLockedByHotspot) return
        tilHost.isEnabled = true
        etHost.isEnabled = true
        etHost.requestFocus()
        etHost.post {
            val imm = applicationContext.getSystemService(Context.INPUT_METHOD_SERVICE) as? InputMethodManager
            imm?.showSoftInput(etHost, InputMethodManager.SHOW_IMPLICIT)
        }
    }

    /**
     * 过滤出 hl_ + 数字编号的热点：同名去重保留信号最强的，按信号由强到弱排序
     * @return null = 系统拒绝读取扫描结果（缺权限），与「确实一个都没有」区分开
     */
    private fun scanHotspots(): List<Pair<String, Int>>? {
        val results = try {
            wifiManager.scanResults
        } catch (e: SecurityException) {
            return null
        }
        val candidates = results
            .mapNotNull { r ->
                normalizeSsid(r.SSID)?.takeIf { Config.isHotspotSsid(it) }?.let { it to r.level }
            }
            .toMutableList()
        // Some emulator/ROM scan results omit the currently connected network.
        normalizeSsid(currentWifiSsid())?.takeIf { Config.isHotspotSsid(it) }?.let {
            candidates += it to Int.MIN_VALUE
        }
        return candidates
            .groupBy({ it.first }, { it.second })
            .map { (ssid, levels) -> ssid to (levels.maxOrNull() ?: Int.MIN_VALUE) }
            .sortedByDescending { it.second }
    }

    private fun normalizeSsid(raw: String?): String? =
        raw?.trim()?.trim('"')?.trim()?.takeIf { it.isNotEmpty() }

    /** 多个热点：弹列表让用户选，选中的那个 IP 同样是 192.168.90.1 */
    private fun showHotspotPicker(hotspots: List<Pair<String, Int>>) {
        val names = hotspots.map { it.first.removePrefix("hl_") }.toTypedArray()
        val ssids = hotspots.map { it.first }.toTypedArray()
        AlertDialog.Builder(this)
            .setTitle(R.string.login_hotspot_pick_title)
            .setItems(names) { _, which -> connectHotspot(ssids[which]) }
            .setNegativeButton(R.string.action_cancel, null)
            .show()
    }

    /**
     * 提交热点连接：Android 10+ 走系统「网络建议」，由系统弹窗确认；
     * Android 10 以下普通应用无法程序化连接，引导到系统 WiFi 设置手动连。
     */
    private fun connectHotspot(ssid: String) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) {
            showMessage(getString(R.string.login_hotspot_connect_failed))
            openWifiSettings()
            return
        }
        val submitted = try {
            val builder = WifiNetworkSuggestion.Builder().setSsid(ssid)
            if (Config.HOTSPOT_PASSWORD.isNotEmpty()) {
                builder.setWpa2Passphrase(Config.HOTSPOT_PASSWORD)
            }
            val status = wifiManager.addNetworkSuggestions(listOf(builder.build()))
            // Android 11 起重复添加会直接返回成功，重复错误码只在 Android 10 出现
            status == WifiManager.STATUS_NETWORK_SUGGESTIONS_SUCCESS ||
                status == WifiManager.STATUS_NETWORK_SUGGESTIONS_ERROR_ADD_DUPLICATE
        } catch (e: Exception) {
            false
        }
        if (submitted) {
            // 用户已选定设备热点：直接锁定 IP，不必等系统连接完成（下次 onResume 会再校准）
            applyHostLock(true, ssid)
            showMessage(getString(R.string.login_hotspot_connect_submitted), isError = false)
        } else {
            showMessage(getString(R.string.login_hotspot_connect_failed))
            openWifiSettings()
        }
    }

    private fun openWifiSettings() {
        try {
            startActivity(Intent(Settings.ACTION_WIFI_SETTINGS))
        } catch (e: Exception) {
            // 个别定制系统无此设置页，忽略
        }
    }

    private fun initViews(host: String, username: String, password: String = "") {
        tilHost = findViewById(R.id.tilHost)
        tilUsername = findViewById(R.id.tilUsername)
        tilPassword = findViewById(R.id.tilPassword)
        etHost = findViewById(R.id.etHost)
        etUsername = findViewById(R.id.etUsername)
        etPassword = findViewById(R.id.etPassword)
        btnLogin = findViewById(R.id.btnLogin)
        loginError = findViewById(R.id.loginError)
        loginErrorContainer = findViewById(R.id.loginErrorContainer)
        loginErrorClose = findViewById(R.id.loginErrorClose)
        loginMessageCard = findViewById(R.id.loginMessageCard)
        loginMessageIcon = findViewById(R.id.loginMessageIcon)
        loadingIndicator = findViewById(R.id.loadingIndicator)
        scrollView = findViewById(R.id.scrollLogin)
        btnLoginContainer = findViewById(R.id.btnLoginContainer)

        etHost.text = host
        etUsername.text = username.ifEmpty { "admin" }
        etPassword.text = password

        btnLogin.setOnClickListener { attemptLogin() }
        // IP 框尾部搜索图标：点击即自动搜索设备热点
        tilHost.setEndIconOnClickListener { onSearchHotspotClick() }
        loginErrorClose.setOnClickListener { hideMessage() }

        etHost.setOnEditorActionListener { _, id, _ ->
            if (id == EditorInfo.IME_ACTION_NEXT) {
                etUsername.requestFocus(); true
            } else false
        }
        etUsername.setOnEditorActionListener { _, id, _ ->
            if (id == EditorInfo.IME_ACTION_NEXT) {
                etPassword.requestFocus(); true
            } else false
        }
        etPassword.setOnEditorActionListener { _, id, _ ->
            if (id == EditorInfo.IME_ACTION_DONE || id == EditorInfo.IME_ACTION_GO) {
                attemptLogin(); true
            } else false
        }

        val clearer = object : android.text.TextWatcher {
            override fun beforeTextChanged(s: CharSequence?, s2: Int, s3: Int, s4: Int) {}
            override fun onTextChanged(s: CharSequence?, s2: Int, s3: Int, s4: Int) {
                loginErrorContainer.visibility = View.INVISIBLE
            }

            override fun afterTextChanged(s: android.text.Editable?) {}
        }
        etHost.addTextChangedListener(clearer)
        etUsername.addTextChangedListener(clearer)
        etPassword.addTextChangedListener(clearer)
    }

    private fun setupListeners() {
        // 焦点变化时滚动到对应输入框，避免被键盘遮挡
        listOf(tilHost, tilUsername, tilPassword).forEach { til ->
            til.editText?.setOnFocusChangeListener { _, hasFocus ->
                if (hasFocus) {
                    scrollView.postDelayed({
                        scrollView.smoothScrollTo(0, til.top)
                    }, 200)
                }
            }
        }
    }

    /**
     * 入场动画：自上而下交错出现
     */
    private fun playEntryAnimation() {
        val defaultAccount = findViewById<TextView>(R.id.tvDefaultAccount)
        val items = listOfNotNull(
            findViewById<View>(R.id.tvLoginTitle),
            findViewById<View>(R.id.tvLoginSubtitle),
            findViewById<View>(R.id.loginCard),
            btnLoginContainer,
            defaultAccount.takeIf { it.visibility == View.VISIBLE }
        )
        items.staggerFadeIn(intervalMs = 90L, startDelayMs = 100L)
    }

    private fun attemptLogin() {
        // 热点锁定态下输入框显示设备名称，连接仍用固定 IP
        val host = if (hostLockedByHotspot) Config.HOTSPOT_HOST
                   else etHost.text?.toString()?.trim() ?: ""
        val user = etUsername.text?.toString()?.trim() ?: ""
        val pass = etPassword.text?.toString()?.trim() ?: ""

        loginErrorContainer.visibility = View.INVISIBLE

        if (TextUtils.isEmpty(host)) {
            showMessage("请输入机器人 IP 地址")
            tilHost.requestFocus()
            return
        }
        if (TextUtils.isEmpty(user)) {
            showMessage("请输入用户名")
            tilUsername.requestFocus()
            return
        }
        if (TextUtils.isEmpty(pass)) {
            showMessage("请输入密码")
            tilPassword.requestFocus()
            return
        }

        setLoadingState(true)

        // 热点下自动填的固定 IP 不写回偏好，避免覆盖用户之前保存的地址
        if (!hostLockedByHotspot) {
            getSharedPreferences(Config.PREFS_NAME, MODE_PRIVATE)
                .edit()
                .putString(Config.KEY_HOST, host)
                .apply()
        }

        RobotManager.configure(host, Config.DEFAULT_PORT)

        lifecycleScope.launch {
            try {
                val result = RobotManager.apiClient?.login(user, pass)

                if (ApiResult.isSuccessStatus(result?.status)) {
                    getSharedPreferences(Config.PREFS_NAME, MODE_PRIVATE)
                        .edit()
                        .putString(Config.KEY_USERNAME, user)
                        .apply()
                    securePrefs.edit()
                        .putString(Config.KEY_PASSWORD, pass)
                        .apply()

                    val data = result!!.data
                    val u = data?.user ?: run {
                        showMessage("登录成功但用户信息为空")
                        setLoadingState(false)
                        return@launch
                    }
                    TokenManager.saveLogin(
                        token = data.token,
                        userId = u.id,
                        username = u.username,
                        nickname = u.nickname,
                        role = u.role
                    )

                    setLoadingState(false)
                    // 登录成功后立即发起 WebSocket 连接（不等待握手）并马上跳转主页，
                    // 连接进度由主页的连接状态处理，避免登录页阻塞在连接上拖慢跳转
                    RobotManager.connect()
                    startMain()
                } else {
                    // 登录失败：确保无残留连接
                    RobotManager.disconnect()
                    showMessage((result?.message ?: "").ifEmpty { "连接失败 请检查机器人" })
                    setLoadingState(false)
                }
            } catch (e: kotlin.coroutines.cancellation.CancellationException) {
                // 页面销毁/协程取消：不再处理 UI，原样抛出
                throw e
            } catch (e: Exception) {
                // 登录异常：确保无残留连接
                RobotManager.disconnect()
                setLoadingState(false)
                showMessage("连接失败 请检查机器人")
            }
        }
    }

    /**
     * 统一提示条（位于「连接」按钮上方）：默认报错红色；
     * isError=false 用中性信息色，用于「搜索中」这类过程提示
     */
    private fun showMessage(msg: String, isError: Boolean = true) {
        loginError.text = msg
        loginMessageCard.setCardBackgroundColor(MaterialColors.getColor(loginMessageCard, if (isError) R.attr.sb_error_container else R.attr.sb_bg_secondary))
        loginMessageCard.strokeColor = MaterialColors.getColor(loginMessageCard, if (isError) R.attr.sb_error else R.attr.sb_outline)
        loginError.setTextColor(MaterialColors.getColor(loginError, if (isError) R.attr.sb_error_on_container else R.attr.sb_text_secondary))
        loginMessageIcon.setImageResource(if (isError) R.drawable.ic_error else R.drawable.ic_info)

        if (loginErrorContainer.visibility != View.VISIBLE) {
            loginErrorContainer.visibility = View.VISIBLE
            // 入场动画
            loginErrorContainer.alpha = 0f
            loginErrorContainer.translationY = -8f
            loginErrorContainer.animate()
                .alpha(1f)
                .translationY(0f)
                .setDuration(220)
                .setInterpolator(DecelerateInterpolator())
                .start()
        }
        // 报错才抖动
        if (isError) loginErrorContainer.shake()
    }

    /** 收起提示条 */
    private fun hideMessage() {
        loginErrorContainer.visibility = View.INVISIBLE
    }

    private fun setLoadingState(loading: Boolean) {
        // 已连接设备热点时 IP 输入框保持不可编辑
        val hostEnabled = !loading && !hostLockedByHotspot
        tilHost.isEnabled = hostEnabled
        etHost.isEnabled = hostEnabled
        tilUsername.isEnabled = !loading
        tilPassword.isEnabled = !loading
        btnLogin.isEnabled = !loading

        if (loading) {
            btnLogin.text = getString(R.string.login_connecting)
            btnLogin.scaleX = 0.96f
            btnLogin.scaleY = 0.96f
            loadingIndicator.visibility = View.VISIBLE
            loadingIndicator.alpha = 0f
            loadingIndicator.animate().alpha(1f).setDuration(200).start()
        } else {
            btnLogin.scaleX = 1f
            btnLogin.scaleY = 1f
            loadingIndicator.animate().alpha(0f).setDuration(150).withEndAction {
                loadingIndicator.visibility = View.GONE
            }.start()
            btnLogin.text = getString(R.string.login_action_connect)
        }
    }

    private fun startMain() {
        startActivity(Intent(this, MainActivity::class.java).apply {
            putExtra("logged_in", true)
        })
        overridePendingTransition(android.R.anim.fade_in, android.R.anim.fade_out)
        finish()
    }

    private companion object {
        /** 无权限 / 系统未开定位时系统返回的 SSID 占位值 */
        const val UNKNOWN_SSID = "<unknown ssid>"

        /**
         * 扫描 WiFi 需要的运行时权限：
         * - Android 13+ 用 NEARBY_WIFI_DEVICES（targetSdk 33+ 不申请会 SecurityException）
         * - 低版本 / 部分 ROM 仍按定位权限；两组一起申请，有其一即可
         */
        val WIFI_SCAN_PERMISSIONS: Array<String> = buildList {
            add(Manifest.permission.ACCESS_FINE_LOCATION)
            add(Manifest.permission.ACCESS_COARSE_LOCATION)
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                add(Manifest.permission.NEARBY_WIFI_DEVICES)
            }
        }.toTypedArray()
    }
}
