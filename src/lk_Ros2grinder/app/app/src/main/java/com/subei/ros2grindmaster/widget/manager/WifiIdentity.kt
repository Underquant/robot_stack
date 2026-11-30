package com.subei.ros2grindmaster.widget.manager

import android.content.Context
import android.net.ConnectivityManager
import android.net.NetworkCapabilities
import android.net.wifi.WifiInfo
import android.net.wifi.WifiManager
import android.os.Build
import com.subei.sbtools.common.LogUtils

/**
 * 记录「连接成功时所在的 WiFi」，用于判断机器人断开后是否因换了 WiFi 而需要重新登录。
 *
 * 判定基准在每次连接成功（WS onConnected）时刷新为当时所在 WiFi；断开时若当前 WiFi 已不是它，
 * 说明机器人已不在当前网段，自动重连没有意义，应回登录页按新网络重新连接。
 *
 * SSID 在 Android 10+ 需定位权限且系统定位需开启，读不到时一律视为「未知」；
 * 任一侧未知都不参与判定，避免无权限时把用户误踢回登录页。
 */
object WifiIdentity {

    /** 无权限 / 系统未开定位时系统返回的 SSID 占位值 */
    private const val UNKNOWN_SSID = "<unknown ssid>"

    /** 最近一次连接成功时所在 WiFi 的 SSID；null 表示当时未知 */
    @Volatile
    private var connectedSsid: String? = null

    /** 连接成功时调用，记住当时所在的 WiFi 作为判定基准 */
    fun rememberConnectedWifi(context: Context) {
        connectedSsid = currentSsid(context)
        LogUtils.d("WifiIdentity", "记住连接时的 WiFi: $connectedSsid")
    }

    /**
     * 当前 WiFi 是否已与「连接成功时记住的那个」不同。
     * 任一侧未知（无权限 / 未连 WiFi / 系统未开定位）时返回 false，不做强制回登录。
     */
    fun hasSwitchedWifi(context: Context): Boolean {
        val remembered = connectedSsid ?: return false
        val now = currentSsid(context) ?: return false
        val switched = !now.equals(remembered, ignoreCase = true)
        if (switched) {
            LogUtils.i("WifiIdentity", "WiFi 已切换: $remembered -> $now")
        }
        return switched
    }

    /** 当前连接的 WiFi 名称；未连 WiFi / 无权限 / 系统未开定位时返回 null */
    @Suppress("DEPRECATION")
    private fun currentSsid(context: Context): String? {
        val raw = try {
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
                val cm = context.getSystemService(Context.CONNECTIVITY_SERVICE) as? ConnectivityManager
                val caps = cm?.let { it.getNetworkCapabilities(it.activeNetwork ?: return null) }
                if (caps?.hasTransport(NetworkCapabilities.TRANSPORT_WIFI) != true) return null
                (caps.transportInfo as? WifiInfo)?.ssid
            } else {
                (context.getSystemService(Context.WIFI_SERVICE) as? WifiManager)?.connectionInfo?.ssid
            }
        } catch (e: SecurityException) {
            null
        }
        return raw?.trim('"')?.takeIf { it.isNotEmpty() && it != UNKNOWN_SSID }
    }
}
