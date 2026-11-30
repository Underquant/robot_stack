package com.subei.ros2grindmaster.base

import android.app.Activity
import android.app.Application
import android.content.Intent
import android.os.Bundle
import com.subei.ros2grindmaster.network.GlobalAlertWatcher
import com.subei.ros2grindmaster.network.UpgradeProgressWatcher
import com.subei.ros2grindmaster.network.api.RetrofitClient
import com.subei.ros2grindmaster.network.websocket.CommLogPref
import com.subei.ros2grindmaster.ui.MySplashActivity
import com.subei.ros2grindmaster.widget.common.SliderStylePref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.MarkerIconStylePref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.PathWidthPref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.RobotIconStylePref
import com.subei.sbtools.common.CrashUtils
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.launch

class App : Application(), Application.ActivityLifecycleCallbacks {
    companion object {
        lateinit var instance: App
            private set
        var currentActivity: Activity? = null
            private set
    }

    /** 冷启动非关键初始化用的后台作用域（与进程同生命周期，无需取消） */
    private val startupScope = CoroutineScope(SupervisorJob() + Dispatchers.IO)

    override fun onCreate() {
        super.onCreate()
        instance = this
        RetrofitClient.initHttpCache(this)
        registerActivityLifecycleCallbacks(this)
        // 安装全局闪退保护：必须尽早且在同步路径上完成，确保其后任何异常都能被接住
        CrashUtils.init(
            this,
            sender = { record -> CrashReporter.send(record) },
            onMainThreadCrash = ::recoverToSafeScreen,
        )
        // 其余初始化不阻塞冷启动，丢到后台线程：
        //  - 四个 initFromStore 会触发 SharedPreferences 首次磁盘加载（主线程 I/O）；
        //  - UpgradeProgressWatcher.start() 会访问 RobotManager.connectionState，
        //    进而触发整个 RobotManager 的类加载（线程池 + 十余个 StateFlow）。
        // 这些内存值最早也要等用户「登录并连接」后进入地图/作业页才被读取，
        // 远晚于闪屏的 ~500ms 窗口；且它们均为 @Volatile、读取方每帧重取，
        // 即使极端情况下延后完成也会在下一帧自愈。
        startupScope.launch {
            // 恢复本地保存的机器人图标样式（渲染线程每帧读取内存值）
            RobotIconStylePref.initFromStore(this@App)
            // 恢复本地保存的站点标点样式（渲染线程每帧读取内存值）
            MarkerIconStylePref.initFromStore(this@App)
            // 恢复作业路径线宽比例（所有地图引擎统一读取）
            PathWidthPref.initFromStore(this@App)
            // 恢复本地保存的滑条样式（作业页滑条按此渲染）
            SliderStylePref.initFromStore(this@App)
            // 恢复通信报文日志开关（设置页可切换，WS 收发日志详略）
            CommLogPref.initFromStore(this@App)
            // 启动全局告警监控，在所有页面显示弹窗（连接断开、故障、机器人状态异常等）
            GlobalAlertWatcher.start(this@App)
            // 启动主控升级进度监控，升级中在所有页面显示进度弹窗
            UpgradeProgressWatcher.start()
        }
    }

    /** 主线程异常后清空已半失效的页面栈，回到启动页重新建立 UI。 */
    private fun recoverToSafeScreen() {
        startActivity(
            Intent(this, MySplashActivity::class.java).apply {
                addFlags(Intent.FLAG_ACTIVITY_NEW_TASK or Intent.FLAG_ACTIVITY_CLEAR_TASK)
            }
        )
    }

    override fun onTerminate() {
        super.onTerminate()
        GlobalAlertWatcher.stop()
        UpgradeProgressWatcher.stop()
    }

    override fun onActivityCreated(activity: Activity, savedInstanceState: Bundle?) {}

    override fun onActivityStarted(activity: Activity) {}

    override fun onActivityResumed(activity: Activity) {
        currentActivity = activity
        GlobalAlertWatcher.onActivityResumed(activity)
        UpgradeProgressWatcher.onActivityResumed()
    }

    override fun onActivityPaused(activity: Activity) {
        if (currentActivity == activity) {
            currentActivity = null
            GlobalAlertWatcher.onActivityPaused()
            UpgradeProgressWatcher.onActivityPaused()
        }
    }

    override fun onActivityStopped(activity: Activity) {}

    override fun onActivitySaveInstanceState(activity: Activity, outState: Bundle) {}

    override fun onActivityDestroyed(activity: Activity) {
        if (currentActivity == activity) {
            currentActivity = null
            GlobalAlertWatcher.onActivityPaused()
            UpgradeProgressWatcher.onActivityPaused()
        }
    }
}
