package com.subei.ros2grindmaster.base

import android.content.Intent
import android.graphics.Color
import android.os.Bundle
import android.view.View
import android.widget.TextView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.core.view.ViewCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.ui.activity.MainActivity
import com.subei.ros2grindmaster.ui.activity.MapManageSlamActivity
import com.subei.ros2grindmaster.ui.activity.MapPickActivity
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.manager.PermissionManager
import com.subei.ros2grindmaster.widget.manager.Permissions
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.TopBarGlobalInfo
import com.subei.ros2grindmaster.widget.util.isDarkColor
import com.subei.ros2grindmaster.widget.util.themeAttrColor
import com.subei.sbtools.commonUi.ToastUtils
import kotlinx.coroutines.launch

/**
 * Activity 基类 — 在 setContentView 前应用已保存的主题
 */
abstract class BaseActivity : AppCompatActivity() {

    /** 记录创建时的主题 generation，用于 onResume 检测外部主题切换 */
    private var themeGenerationAtCreate = 0L

    /** 顶栏「待定位」→ 标原点重定位：十字准星选点返回后设置原点 */
    private val originPickLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode != RESULT_OK) return@registerForActivityResult
        // 新流程由 MapPickActivity 在页内完成定位并验证成功；这里不能再发一次设置请求。
        if (result.data?.getBooleanExtra(MapPickActivity.EXTRA_ORIGIN_SET_IN_PAGE, false) == true) {
            return@registerForActivityResult
        }
        val wx = result.data?.getDoubleExtra(MapPickActivity.EXTRA_WORLD_X, 0.0) ?: 0.0
        val wy = result.data?.getDoubleExtra(MapPickActivity.EXTRA_WORLD_Y, 0.0) ?: 0.0
        val wTheta = result.data?.getDoubleExtra(MapPickActivity.EXTRA_WORLD_ANGLE, 0.0) ?: 0.0
        lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "定位中...",
                okText = "标点成功",
                actionName = "标点定位",
            ) {
                val originResult = RobotManager.setRobotOrigin(wx, wy, wTheta)
                if (originResult == null || originResult["success"] != true) {
                    throw OperationFailedException(
                        "定位未完成",
                        originResult?.get("message") as? String
                            ?: "网络异常或后端未响应，请确认机器人在线后重试"
                    )
                }
            }
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        // ★ 在 super.onCreate 之前应用已保存的 Android 主题
        ThemeManager.init(this)
        setTheme(ThemeManager.currentStyleRes)
        super.onCreate(savedInstanceState)

        themeGenerationAtCreate = ThemeManager.getThemeGeneration()

        // 状态栏跟随主题
        setupStatusBar()
    }

    override fun onResume() {
        super.onResume()
        // 检测主题是否在其他 Activity 中被切换
        if (themeGenerationAtCreate != ThemeManager.getThemeGeneration()) {
            recreate()
        }
        // 顶栏全局机器人信息（连接/IP/电量/设备状态），无顶栏界面自动解绑
        TopBarGlobalInfo.bind(
            this,
            onRelocalize = { launchRelocalize() },
            onStatusClick = { target -> openStatusTarget(target) }
        )
    }

    /**
     * 窗口每次重新获得焦点时补一次沉浸式。
     *
     * [setupStatusBar] 只在 onCreate 执行一次，而以下场景系统会重新显示状态栏/导航栏
     * 并且不会自动收回：方向切换（多数页面在清单里声明了 configChanges，
     * Activity 不重建）、从系统权限弹窗或其它页面返回、边缘滑动唤出。
     * 建图页锁横屏，在竖屏设备上必然经历一次转屏，最容易踩到。
     */
    override fun onWindowFocusChanged(hasFocus: Boolean) {
        super.onWindowFocusChanged(hasFocus)
        if (hasFocus) setupStatusBar()
    }

    /**
     * 顶栏工作状态徽章点击 → 快速打开对应界面（仅非空闲态可点）。
     * 建图 → 实时建图页；导航 → 地图页（导航进度浮层上可「取消导航」）；
     * 路径中 / 自动 → 自动（作业）页；手动 → 遥控页。
     */
    private fun openStatusTarget(target: TopBarGlobalInfo.StatusTarget) {
        when (target) {
            TopBarGlobalInfo.StatusTarget.SLAM -> {
                if (this is MapManageSlamActivity) return
                startActivity(Intent(this, MapManageSlamActivity::class.java))
            }
            TopBarGlobalInfo.StatusTarget.MAP -> openMainTab(R.id.navigation_grinder_map)
            TopBarGlobalInfo.StatusTarget.AUTO -> openMainTab(R.id.navigation_grinder_task)
            TopBarGlobalInfo.StatusTarget.MANUAL -> openMainTab(R.id.navigation_grinder_control)
        }
    }

    /** 已在主界面则直接切 Tab，否则带目标 Tab 拉起主界面（jump_grinder_nav 由主界面消费） */
    private fun openMainTab(navId: Int) {
        if (this is MainActivity) {
            switchToModule(navId)
            return
        }
        startActivity(Intent(this, MainActivity::class.java).apply {
            putExtra("jump_grinder_nav", navId)
            addFlags(Intent.FLAG_ACTIVITY_SINGLE_TOP or Intent.FLAG_ACTIVITY_CLEAR_TOP)
        })
    }

    /** 顶栏定位徽章（显示「待定位」时）点击：进入地图十字准星标注原点，完成重定位 */
    private fun launchRelocalize() {
        // 标原点属操作员及以上（Permissions.MAP_ORIGIN）：只读用户不该进入标点流程
        if (!PermissionManager.hasPermission(Permissions.MAP_ORIGIN)) {
            ToastUtils.showShort(this, "当前账户无标原点权限")
            return
        }
        originPickLauncher.launch(Intent(this, MapPickActivity::class.java).apply {
            putExtra(MapPickActivity.EXTRA_TITLE, "标原点")
            putExtra(MapPickActivity.EXTRA_SHOW_RESET, true)
            putExtra(MapPickActivity.EXTRA_CENTER_ON_ROBOT, true)
        })
    }

    /** 设置沉浸式全屏（隐藏状态栏与底部导航栏）+ 头部贴合状态栏背景，子类可覆盖实现特殊场景 */
    protected open fun setupStatusBar() {
        // 状态栏透明：头部（fitsSystemWindows 标题栏）背景向上延伸，实现真贴合
        window.statusBarColor = Color.TRANSPARENT
        window.navigationBarColor = Color.TRANSPARENT

        // 沉浸式：隐藏状态栏与底部导航栏（边缘滑动可临时唤出再自动隐藏）
        WindowCompat.getInsetsController(window, window.decorView).apply {
            systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
            hide(WindowInsetsCompat.Type.systemBars())
            // 状态栏图标颜色根据标题栏背景明暗自动调整（临时唤出状态栏时保证图标可见）
            val titleBarBg = themeAttrColor(R.attr.sb_title_bar_bg, 0xFF151528.toInt())
            isAppearanceLightStatusBars = !titleBarBg.isDarkColor()
        }

        // 兜底：状态栏一旦"真的显示出来"就立刻再藏一次。
        // hide() 只在调用那一刻生效，而以下场景系统会把状态栏放回来且不自动收回：转屏
        // （页面声明了 configChanges，Activity 不重建）、系统权限/选择器弹窗、从后台回前台。
        // 用 insets 监听兜住：还能测到状态栏占位（top > 0）就再藏。hide 生效后 insets 归零，
        // 不会自我触发。导航栏不进这个兜底 —— 软键盘弹出时系统必须显示它，强行隐藏会抖动。
        ViewCompat.setOnApplyWindowInsetsListener(window.decorView) { v, insets ->
            if (insets.getInsets(WindowInsetsCompat.Type.statusBars()).top > 0) {
                WindowCompat.getInsetsController(window, v).hide(WindowInsetsCompat.Type.systemBars())
            }
            insets
        }
    }

    /**
     * 二级页面顶栏统一样板：设置标题 + 绑定返回按钮。
     *
     * 收敛 27 个页面里逐字重复的两行 findViewById 绑定。[onBack] 留给需要二次确认的
     * 页面（如参数设置页传 confirmExit()），默认直接 finish()。
     */
    protected fun setupTopBar(title: String, onBack: (() -> Unit)? = null) {
        findViewById<TextView>(R.id.tvTopBarTitle).text = title
        findViewById<View>(R.id.btnBack).setOnClickListener {
            if (onBack != null) onBack() else finish()
        }
    }

    /**
     * 显示统一的错误对话框
     *
     * @param onPositive 点「确定」时回调
     * @param onDismiss  弹框关闭（确定/返回键/点外部）时回调，用于复位"弹框已显示"之类的标志
     */
    protected fun showErrorDialog(
        title: String,
        message: String,
        positiveText: String = "确定",
        onPositive: (() -> Unit)? = null,
        onDismiss: (() -> Unit)? = null
    ) {
        SbConfirmDialog.show(
            context = this,
            title = title,
            message = message,
            confirmText = positiveText,
            hideCancel = true,
            onDismiss = onDismiss,
            onConfirm = { onPositive?.invoke() }
        )
    }
}
