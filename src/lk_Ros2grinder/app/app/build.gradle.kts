import com.android.build.gradle.internal.api.BaseVariantOutputImpl
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.Properties
import java.util.TimeZone

plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

// 打包版本：yyMMddHHmm，按打包时刻自动生成（如 2610041435），无需手工维护。
// 固定用东八区，避免不同机器时区导致版本号不连续。
val buildStamp = SimpleDateFormat("yyMMddHHmm", Locale.CHINA)
    .apply { timeZone = TimeZone.getTimeZone("Asia/Shanghai") }
    .format(Date())
// ── versionName：<大>.<中>.<小>，打包脚本自动递增「中」「小」，「大」由人工设定 ─────────
// 每次 release 打包「小」+1，小满 9 进位到「中」：1.0.7 → 1.0.8 → 1.0.9 → 1.1.0 → 1.1.1 …
// 「中」不封顶、绝不会自动改「大」；「大」只在架构/协议不兼容改造时人工改大：
// 改 Ros2/app/gradle.properties 的 appVersionName（写 2 或 2.0.0 均可，命令行可 -PappVersionName=2 覆盖），
// 改大后即以新值为起点重新计数。当前值记账在 version.properties 的 versionName。
// 读取在「配置期」、写回在 preDebugBuild / preReleaseBuild（「任务执行期」）—— 否则 Android Studio 每次 Sync 都会 +1。
val versionFile = rootProject.file("version.properties")
val versionProps = Properties().apply {
    if (versionFile.exists()) versionFile.inputStream().use { load(it) }
}
val baseVersionNameRaw = (project.findProperty("appVersionName") as String?)
    ?.trim()
    ?.takeIf { it.isNotEmpty() }
    ?: "1.0.0"
if (!baseVersionNameRaw.matches(Regex("\\d+(\\.\\d+)*"))) {
    logger.warn("[版本] appVersionName=$baseVersionNameRaw 不是「数字 + 点」结构")
}
// 补齐到至少「大.中.小」三段，保证「小」始终存在、进位不会碰到「大」。
val baseVersionName = baseVersionNameRaw.split(".")
    .let { segs -> (segs + List(maxOf(0, 3 - segs.size)) { "0" }).joinToString(".") }
fun versionParts(v: String): List<Int> = v.split(".").map { it.toIntOrNull() ?: 0 }
fun compareVersion(a: String, b: String): Int {
    val pa = versionParts(a)
    val pb = versionParts(b)
    for (i in 0 until maxOf(pa.size, pb.size)) {
        val c = pa.getOrElse(i) { 0 }.compareTo(pb.getOrElse(i) { 0 })
        if (c != 0) return c
    }
    return 0
}
// 递增「小」（末位）：+1；满 10 进位到「中」；「中」不封顶，绝不自动修改「大」（首段）。
fun bumpPatch(v: String): String {
    val parts = versionParts(v).toMutableList()
    var i = parts.lastIndex
    parts[i] = parts[i] + 1
    while (i > 1 && parts[i] > 9) {
        parts[i] = 0
        i -= 1
        parts[i] = parts[i] + 1
    }
    return parts.joinToString(".")
}
val lastVersionName = versionProps.getProperty("versionName", "").trim()
    .takeIf { it.matches(Regex("\\d+(\\.\\d+)*")) }
val buildVersionName = when {
    lastVersionName == null -> baseVersionName                                            // 首次：以 appVersionName 为起点
    compareVersion(lastVersionName, baseVersionName) >= 0 -> bumpPatch(lastVersionName)   // 常规：小 +1（满 9 进中）
    else -> baseVersionName                                                               // appVersionName 被改大：以新值为起点
}

// ── versionCode：yyMMdd + 当日序号（2 位，01~99），每次 release 打包 +1，跨天归 01 ──────
// 序号落在 version.properties（与 key.properties 同级）—— 不用 build/ 产物，clean 后也能续号。
val dayKey = buildStamp.substring(0, 6)
val lastDay = versionProps.getProperty("day", "").trim()
val lastSeq = versionProps.getProperty("seq", "0").trim().toIntOrNull() ?: 0
val todaySeq = if (lastDay == dayKey) lastSeq + 1 else 1
if (todaySeq > 99) {
    throw GradleException("[版本] $dayKey 当日序号已用到 $lastSeq，达到上限 99 —— 请次日再打包")
}
val buildVersionCode = (dayKey + "%02d".format(todaySeq)).toInt()

// 版本号写回：挂在 pre<Variant>Build 上，debug、release 打包都会烧号
// （Gradle Sync 不执行这些任务，所以只在 Sync 时不会 +1）
val writeVersionProps by tasks.registering {
    doLast {
        versionFile.writeText(
            """
            |# 由 app/build.gradle.kts 自动维护，请勿删除 —— 删了会从 01 重新开始，可能小于已发布的包。
            |# 每次打包（debug / release）：seq +1（跨天归 1，每天上限 99）、versionName 末位 +1。
            |day=$dayKey
            |seq=$todaySeq
            |versionCode=$buildVersionCode
            |versionName=$buildVersionName
            |""".trimMargin(),
            Charsets.UTF_8
        )
    }
}
// 版本号写回：挂在 preDebugBuild / preReleaseBuild 上（Gradle Sync 不执行这些任务，不会烧号）。
tasks.matching { it.name == "preDebugBuild" || it.name == "preReleaseBuild" }
    .configureEach { dependsOn(writeVersionProps) }

// ── release 签名：系统安装器只接受已签名的 APK，覆盖安装 / 应用内升级全靠这一步 ──────────
// 凭据放不入库的 key.properties（与 Ros3/app 同口径）：
//   storeFile=D:/subei.jks   绝对路径；写相对路径则按 gradle 根（Ros2/app）解析
//   storePassword / keyAlias / keyPassword
// 文件缺失或 storeFile 不存在 = 不配签名（只出 *-unsigned.apk，调试可用），仅告警不打断配置。
val keyPropsFile = rootProject.file("key.properties")
val keyProps = Properties().apply {
    if (keyPropsFile.exists()) keyPropsFile.inputStream().use { load(it) }
}
val releaseKeystore = keyProps.getProperty("storeFile")
    ?.takeIf { it.isNotBlank() }
    ?.let { rootProject.file(it) }
val hasReleaseSigning = releaseKeystore?.exists() == true
if (!hasReleaseSigning) {
    logger.warn("[签名] 未找到 $keyPropsFile（或其 storeFile 指向的密钥库），release 包将不签名")
}

android {
    namespace = "com.subei.ros2grindmaster"
    compileSdk = 34

    defaultConfig {
        applicationId = "com.subei.ros2grindmaster"
        minSdk = 26
        targetSdk = 34
        versionCode = buildVersionCode
        versionName = buildVersionName

        // 工控平板为 arm64。未收口 ABI 时 OpenCV/ONNX/Tesseract 会同时打入
        // arm64、armeabi-v7a、x86、x86_64 四套 .so，APK 接近 300 MB。
        // 其他机型可用 -PtargetAbi=armeabi-v7a 显式覆盖。
        val targetAbi = (project.findProperty("targetAbi") as String?)
            ?.trim()
            ?.takeIf { it.isNotEmpty() }
            ?: "arm64-v8a"
        ndk {
            abiFilters += targetAbi
        }

        // 天地图 API key（tk）：从 local.properties 读取 tianditu.key
        // 申请地址：https://console.tianditu.gov.cn/
        // 未配置时回退到 OSM MAPNIK 底图
        val tiandituKey = (project.findProperty("tianditu.key") as String?)
            ?: System.getenv("TIANDITU_KEY")
            ?: ""
        buildConfigField("String", "TIANDITU_KEY", "\"$tiandituKey\"")
    }

    buildFeatures {
        viewBinding = true
        buildConfig = true
    }

    // 签名：release / debug 都用 key.properties 指定的密钥库（当前为 D:/subei.jks）
    signingConfigs {
        val ks = releaseKeystore
        if (ks != null && ks.exists()) {
            create("release") {
                storeFile = ks
                storePassword = keyProps.getProperty("storePassword")
                keyAlias = keyProps.getProperty("keyAlias")
                keyPassword = keyProps.getProperty("keyPassword")
            }
        }
    }

    buildTypes {
        // debug 也套用同一把 release 密钥：否则 debug 包（~/.android/debug.keystore）与 release 包
        // 签名不同，覆盖安装会报 INSTALL_FAILED_UPDATE_INCOMPATIBLE。
        debug {
            if (hasReleaseSigning) signingConfig = signingConfigs.getByName("release")
        }
        release {
            // R8 代码裁剪/混淆 + 资源裁剪（keep 规则见 app/proguard-rules.pro）。
            // 反射相关（Gson 字段、泛型签名、枚举、Parcelable）已在该文件保活。
            isMinifyEnabled = true
            isShrinkResources = true
            proguardFiles(getDefaultProguardFile("proguard-android-optimize.txt"), "proguard-rules.pro")
            // 签名后才产出可直接安装的 release APK
            if (hasReleaseSigning) signingConfig = signingConfigs.getByName("release")
        }
    }

    // APK 产物命名：<applicationId>_<buildType>_V<versionName>.apk
    // release 例：com.subei.ros2grindmaster_release_V1.3.5.apk（versionName 每次打包末位 +1）
    applicationVariants.all {
        val variant = this
        variant.outputs.all {
            (this as BaseVariantOutputImpl).outputFileName =
                "${variant.applicationId}_${variant.buildType.name}_V$buildVersionName.apk"
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }
}

dependencies {
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.appcompat)
    implementation(libs.material)
    implementation(libs.androidx.constraintlayout)

    implementation(libs.androidx.lifecycle.runtime.ktx)
    implementation(libs.androidx.lifecycle.viewmodel.ktx)
    implementation(libs.androidx.fragment.ktx)
    implementation(libs.androidx.swiperefreshlayout)

    // OkHttp for WebSocket & HTTP
    implementation(libs.okhttp)

    // Retrofit for REST API
    implementation(libs.retrofit)
    implementation(libs.retrofit.converter.gson)

    // Coroutines
    implementation(libs.kotlinx.coroutines.android)

    // Gson for JSON
    implementation(libs.gson)

    // EncryptedSharedPreferences for secure credential storage
    implementation(libs.androidx.security.crypto)

    implementation(files("libs/sbtools-release.aar"))
    implementation(files("libs/sbmap-release.aar"))
    implementation(files("libs/librealsense-android-2.59.1.aar"))

    implementation("androidx.recyclerview:recyclerview:1.3.2")
    implementation(libs.paho.mqtt.client)
    implementation("com.microsoft.onnxruntime:onnxruntime-android:1.20.0")
    implementation("com.google.mlkit:barcode-scanning:17.3.0")
    implementation("org.opencv:opencv:4.14.0")
    implementation("com.herohan:UVCAndroid:1.0.13")
    implementation("androidx.camera:camera-core:1.3.4")
    implementation("androidx.camera:camera-camera2:1.3.4")
    implementation("androidx.camera:camera-lifecycle:1.3.4")
    implementation("androidx.camera:camera-view:1.3.4")

    // osmdroid for OSM tile basemap
    implementation("org.osmdroid:osmdroid-android:6.1.18")
}
