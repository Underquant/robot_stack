# ════════════════════════════════════════════════════════════════════
# R8 / ProGuard 规则 — ROS2 研磨机器人平板端
# 说明：本模块原先未开启混淆，本文件为开启 R8 后新增的保活规则。
#       反射相关（Gson 字段名、泛型签名、枚举、Parcelable）必须保活，
#       否则会被裁掉/改名为 a.b.c 导致运行期解析失败。
# ════════════════════════════════════════════════════════════════════

# ── 基础属性：Gson / 反射 / 泛型 依赖这些属性 ──
-keepattributes Signature
-keepattributes *Annotation*
-keepattributes AnnotationDefault
-keepattributes InnerClasses
-keepattributes EnclosingMethod
-keepattributes Exceptions
-keepattributes SourceFile,LineNumberTable

# ── Gson：数据模型走字段反射 + @SerializedName ──
# 全量保活数据模型包，避免字段被裁剪/改名造成解析为 null
-keep class com.subei.ros2grindmaster.data.model.** { *; }
-keep class com.subei.ros2grindmaster.data.** { *; }
# 通用 Gson 注解字段保活（允许改名但保留字段本身）
-keepclassmembers,allowobfuscation class * {
    @com.google.gson.annotations.SerializedName <fields>;
}
# TypeToken 匿名子类（WS 回复转 Map 时使用）
-keep class com.google.gson.reflect.TypeToken { *; }
-keep class * extends com.google.gson.reflect.TypeToken { *; }

# ── 网络层：Retrofit 接口、请求/响应体、WS 报文模型 ──
-keep class com.subei.ros2grindmaster.network.** { *; }
-keep,allowobfuscation interface com.subei.ros2grindmaster.network.** { *; }

# ── 通用工具库（子模块，内部可能含反射/JS 桥） ──
-keep class com.subei.sbtools.** { *; }

# ── Parcelable ──
-keepclassmembers class * implements android.os.Parcelable {
    public static final android.os.Parcelable$Creator *;
}

# ── 枚举：values() / valueOf() 反射 ──
-keepclassmembers enum * {
    public static **[] values();
    public static ** valueOf(java.lang.String);
}

# ── WebView JS 接口 ──
-keepclassmembers class * {
    @android.webkit.JavascriptInterface <methods>;
}

# ── 自定义 View：布局中被 XML 引用（含自定义属性构造） ──
-keep public class * extends android.view.View {
    public <init>(android.content.Context);
    public <init>(android.content.Context, android.util.AttributeSet);
    public <init>(android.content.Context, android.util.AttributeSet, int);
}

# ── osmdroid：内部存在反射/可选依赖，抑制缺类告警 ──
-dontwarn org.osmdroid.**
-keep class org.osmdroid.tileprovider.modules.** { *; }

# ── OkHttp / Okio / Retrofit：官方自带 consumer 规则，这里兜底抑制告警 ──
-dontwarn okhttp3.**
-dontwarn okio.**
-dontwarn retrofit2.**
-dontwarn javax.annotation.**

# ── Kotlin 协程 / 元数据 ──
-dontwarn kotlin.**
-keep class kotlin.Metadata { *; }
