package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.content.res.ColorStateList
import android.os.Handler
import android.os.Looper
import android.text.InputType
import android.util.AttributeSet
import android.view.LayoutInflater
import android.view.MotionEvent
import android.view.ViewGroup
import android.view.WindowManager
import android.view.inputmethod.EditorInfo
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.SeekBar
import android.widget.TextView
import androidx.appcompat.app.AlertDialog
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import java.util.Locale
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.pow
import kotlin.math.roundToInt

/** 参数调节方式（二选一，不同时出现） */
enum class SbSliderStyle {
    /** 拖动滑条调节：标题 + 右侧数值 + 拖动条（默认） */
    PLAIN,

    /** 加减号调节：标题 + 「- 数值 +」数字框（不显示拖动条） */
    STEPPER
}

/** 当前生效的滑条样式（内存缓存，避免每个滑条读库；App.onCreate 恢复一次） */
object SliderStylePref {
    @Volatile
    var current: SbSliderStyle = SbSliderStyle.PLAIN
        private set

    private var appContext: Context? = null

    /** 应用启动时从本地配置恢复一次（由 App.onCreate 调用） */
    fun initFromStore(context: Context) {
        appContext = context.applicationContext
        val stepper = context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            .getBoolean(Config.KEY_SLIDER_STEPPER, false)
        current = if (stepper) SbSliderStyle.STEPPER else SbSliderStyle.PLAIN
    }

    /** 切换样式并持久化（通用设置页调用） */
    fun set(style: SbSliderStyle) {
        current = style
        appContext?.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            ?.edit()?.putBoolean(Config.KEY_SLIDER_STEPPER, style == SbSliderStyle.STEPPER)?.apply()
    }
}

/**
 * 通用参数调节组件 — 拖动滑条 或 加减号，两种方式二选一
 *
 * 两种样式，可在「系统设置 → 通用设置 → 参数调节方式」全局切换：
 *   PLAIN   拖动滑条调节：标题 + 右侧数值 + 拖动条（默认）
 *   STEPPER 加减号调节：标题 + 「- 数值 +」（不显示拖动条，可长按连发）
 * 两种样式下标题都占剩余宽度、可换行，右侧控件固定在右边不被挤压。
 *
 * 样式来源：XML 显式写了 app:ssl_style 的滑条固定用该样式；未写的跟随全局设置
 * （[SliderStylePref]），从设置页返回本页时自动刷新。
 *
 * 布局用法:
 *   <com.subei.ros2grindmaster.widget.common.SbSliderView
 *       android:id="@+id/sbPressure"
 *       android:layout_width="match_parent"
 *       android:layout_height="wrap_content"
 *       app:ssl_title="压力调节"
 *       app:ssl_unit="N"
 *       app:ssl_max="300"
 *       app:ssl_value="80" />
 *
 * 代码用法:
 *   binding.sbPressure.onValueChanged = { v -> /* 拖动中 / 点按加减号的实时值 */ }
 *   binding.sbPressure.onValueChangeFinished = { v -> /* 松手 / 加减号结束，适合下发指令 */ }
 *   binding.sbPressure.value = 100f   // 程序化赋值（不触发回调，用于数据回填）
 *   binding.sbPressure.setValueWidthDigits(8)   // 数值区按 8 位数字宽（空间充裕的界面用）
 *
 * 约定:
 *   - 回调只在用户交互时触发；程序化 [value] / [setRange] 不会触发
 *   - 数值区只显示数字；名称与单位同行显示在左侧，单位自动带括号如「压力调节 (N)」
 *   - 数值区定宽防抖：[setValueWidthDigits] 指定固定位数（参数页给 8 位），
 *     未指定时按取值范围最宽的取值（含负号），加减号模式则按 5 位数字框
 *   - ssl_decimals 同时决定显示小数位、拖动分辨率与加减号步长（三者一致，10^-decimals 为一档）
 *   - [setStep] 可让网格步长与 decimals 解耦（如 5、0.05）
 *   - 点数值区默认弹内置输入框直输（自动吸附到网格、超范围拒绝）；调用方设置了
 *     [onValueClick] 时改用调用方的编辑器（如参数页的字段校验）
 *   - 加减号每步走 1 个最小刻度：两位小数即 0.01，整数即 1
 */
class SbSliderView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : LinearLayout(context, attrs, defStyleAttr) {

    companion object {
        private const val STYLE_PLAIN = 0
        private const val STYLE_STEPPER = 1

        /** 加减号每次走 1 个最小刻度（= 10^-decimals，与显示的小数位数一致） */
        private const val STEP_STEPS = 1

        /** 数值框按 5 位数字的宽度固定（位数变化时加减号不跳动） */
        private const val STEPPER_VALUE_DIGITS = "00000"

        /** 长按后多久开始连发（更短会误判为长按） */
        private const val REPEAT_START_DELAY_MS = 350L

        /** 连发间隔 */
        private const val REPEAT_INTERVAL_MS = 60L
    }

    /** 用户交互产生的值变化（拖动中 / 点按加减号） */
    var onValueChanged: ((Float) -> Unit)? = null

    /** 用户交互结束（松手 / 加减号点按结束），适合在此下发指令 */
    var onValueChangeFinished: ((Float) -> Unit)? = null

    /** 数值区被点击（用于弹键盘精调）；未设置时使用内置输入框。置灰时不触发 */
    var onValueClick: (() -> Unit)? = null

    /** 禁用时是否把数值与滑条换成弱化色（默认 false —— 沿用主题原色，由调用方按需开启） */
    var dimWhenDisabled: Boolean = false
        set(value) {
            field = value
            applyEnabledTint()
        }

    private val tvTitle: TextView
    private val tvValue: TextView
    private val btnMinus: TextView
    private val btnPlus: TextView
    private val seekBar: SeekBar

    private var minValue = 0f
    private var maxValue = 100f
    private var decimals = 0

    /** 网格步长（如 5、0.05）；为 null 时按 decimals 取 10^-decimals */
    private var stepValue: Float? = null

    /** 数值区固定宽度（按几位数字算）；0 表示按取值范围自适应（见 [applyValueWidth]） */
    private var valueDigits = 0

    /** 标题 / 单位原文（排布方式随调节方式变化） */
    private var titleText: CharSequence? = null
    private var unitText: CharSequence? = null

    /** 单位是否另起一行显示在名称下方（默认 false：与名称同一行「名称 (单位)」） */
    private var unitOnNewLine = false

    /** XML 显式写了 ssl_style：固定该样式，不跟随全局设置 */
    private var stylePinned = false
    private var isStepper = false

    // 长按加减号连发
    private val repeatHandler = Handler(Looper.getMainLooper())
    private var repeatRunnable: Runnable? = null
    private var repeatActive = false
    private var repeatMoved = false
    private var repeatStepped = false

    /**
     * 用户正在拖动滑条 / 长按加减号。
     * 供回填方判断：此时程序化回填会把手指下的值顶走 ——
     * 表现就是"按到最小值后不是停住，而是自己跳回大值"（见 [isUserInteracting]）。
     */
    private var userInteracting = false

    init {
        orientation = VERTICAL
        val root = LayoutInflater.from(context).inflate(R.layout.view_sb_slider, this, true)
        tvTitle = root.findViewById(R.id.sslTitle)
        tvValue = root.findViewById(R.id.sslValue)
        btnMinus = root.findViewById(R.id.sslMinus)
        btnPlus = root.findViewById(R.id.sslPlus)
        seekBar = root.findViewById(R.id.sslSeekBar)

        val ta = context.obtainStyledAttributes(attrs, R.styleable.SbSliderView)
        minValue = ta.getFloat(R.styleable.SbSliderView_ssl_min, 0f)
        maxValue = ta.getFloat(R.styleable.SbSliderView_ssl_max, 100f)
        decimals = ta.getInt(R.styleable.SbSliderView_ssl_decimals, 0).coerceIn(0, 4)
        val initial = ta.getFloat(R.styleable.SbSliderView_ssl_value, minValue)
        // 样式：XML 显式指定优先，否则跟随「通用设置 → 滑动条样式」
        val stepper = if (ta.hasValue(R.styleable.SbSliderView_ssl_style)) {
            stylePinned = true
            ta.getInt(R.styleable.SbSliderView_ssl_style, STYLE_PLAIN) == STYLE_STEPPER
        } else {
            SliderStylePref.current == SbSliderStyle.STEPPER
        }
        // 单位排版：默认与名称同一行，ssl_unit_newline 打开则另起一行显示在名称下方
        unitOnNewLine = ta.getBoolean(R.styleable.SbSliderView_ssl_unit_newline, false)
        tvTitle.setTextAppearance(
            ta.getResourceId(
                R.styleable.SbSliderView_ssl_title_style,
                R.style.TextAppearance_SB_BodySmall
            )
        )
        tvTitle.setTextColor(
            ta.getColor(
                R.styleable.SbSliderView_ssl_title_color,
                resolveThemeColor(context, R.attr.sb_text_primary)
            )
        )
        tvValue.setTextAppearance(
            ta.getResourceId(
                R.styleable.SbSliderView_ssl_value_style,
                R.style.TextAppearance_SB_Headline
            )
        )
        // setTextAppearance 会把 XML 里设的数值颜色覆盖成样式自带的 ?android:textColorPrimary/
        // ?android:textColorSecondary（只跟系统深浅走、不认 App 皮肤），深色皮肤下数字会变成深色看不见，
        // 这里按主题强调色再指定一次（含禁用弱化），与标题的处理方式一致
        setTitle(ta.getString(R.styleable.SbSliderView_ssl_title))
        setUnit(ta.getString(R.styleable.SbSliderView_ssl_unit))
        ta.recycle()

        // 加减号：ASCII 的 '+'/'-'（部分机型不渲染 U+2212 减号）
        wireStepButton(btnMinus, -STEP_STEPS)
        wireStepButton(btnPlus, STEP_STEPS)
        setStepper(stepper)

        // 数值区可点：默认弹内置输入框精调（拖动精度不够时直输）；
        // 调用方设置 onValueClick 时改用调用方编辑器（如参数页带字段校验）
        tvValue.setOnClickListener {
            if (!isEnabled) return@setOnClickListener
            val custom = onValueClick
            if (custom != null) custom() else showValueEditor()
        }

        seekBar.max = seekBarMax()
        seekBar.setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
            override fun onProgressChanged(sb: SeekBar?, progress: Int, fromUser: Boolean) {
                // 程序化赋值（fromUser=false）不改文案也不回调，由 setValue 自行刷新
                if (!fromUser) return
                refreshValueText()
                onValueChanged?.invoke(value)
            }

            override fun onStartTrackingTouch(sb: SeekBar?) {
                userInteracting = true
            }

            override fun onStopTrackingTouch(sb: SeekBar?) {
                userInteracting = false
                onValueChangeFinished?.invoke(value)
            }
        })

        applyValue(initial)
        applyValueWidth()
        applyEnabledTint()
    }

    // ── 公开属性 / 方法 ──

    /** 当前值（程序化赋值不触发回调，用于数据回填） */
    var value: Float
        get() = minValue + seekBar.progress * gridStep()
        set(v) = applyValue(v)

    /** 用户正在拖动 / 长按加减号；此时回填会被手指下的操作顶掉，回填方应先看这个再写 [value] */
    val isUserInteracting: Boolean
        get() = userInteracting

    /** 设置标题（名称）；传空则隐藏标题行 */
    fun setTitle(text: CharSequence?) {
        titleText = text
        applyTitleLayout()
    }

    /**
     * 设置单位（如「N」）；自动带括号。默认与名称同一行（如「压力调节 (N)」），
     * XML 打开 ssl_unit_newline 时另起一行显示在名称下方。
     */
    fun setUnit(text: CharSequence?) {
        unitText = text
        applyTitleLayout()
    }

    /**
     * 标题区排布：默认「名称 (单位)」同一行 —— 两种调节方式下都只占一行高度，
     * 行高一致（同一张卡片里所有参数行等高），不会出现有的行两行、有的行一行。
     * [unitOnNewLine] 打开时单位另起一行（名称下方），窄卡片里单位被挤没时用。
     */
    private fun applyTitleLayout() {
        val hasTitle = !titleText.isNullOrEmpty()
        val unit = unitText?.takeIf { it.isNotEmpty() }
        tvTitle.text = when {
            !hasTitle -> null
            unit == null -> titleText
            unitOnNewLine -> "$titleText\n($unit)"
            else -> "$titleText ($unit)"
        }
        tvTitle.maxLines = if (unitOnNewLine) 2 else 1
        tvTitle.visibility = if (hasTitle) VISIBLE else GONE
        val label = titleText?.toString().orEmpty()
        btnMinus.contentDescription = if (label.isEmpty()) "减少" else "$label 减少"
        btnPlus.contentDescription = if (label.isEmpty()) "增加" else "$label 增加"
        // 无标题时整个标题区让位（它带 weight=1，留着会把数值挤到最右侧）
        applyValueWidth()
    }

    /** 设置取值范围（保持当前值，超出则被夹到边界） */
    fun setRange(min: Float, max: Float) {
        minValue = min
        maxValue = if (max < min) min else max
        val keep = value
        seekBar.max = seekBarMax()
        applyValue(keep)
        applyValueWidth()
    }

    /**
     * 设置网格步长（如 5、0.05、0.0001）——拖动与加减号都以它为一格，取值必落在步长倍数上。
     * 传 <=0 则回到默认网格 10^-decimals。显示位数仍由 [setDecimals] 决定。
     */
    fun setStep(step: Float) {
        stepValue = if (step > 0f) step else null
        val keep = value
        seekBar.max = seekBarMax()
        applyValue(keep)
    }

    /** 设置显示小数位（0~4）；未单独指定步长时，同时决定拖动/加减号的网格 */
    fun setDecimals(n: Int) {
        decimals = n.coerceIn(0, 4)
        val keep = value
        seekBar.max = seekBarMax()
        applyValue(keep)
        applyValueWidth()
    }

    /**
     * 数值区固定按 [digits] 位数字的宽度；传 0 回到"按取值范围自适应"。
     * 参数页这类空间充裕的界面可给 8 位，数值怎么变、布局都不动。
     */
    fun setValueWidthDigits(digits: Int) {
        valueDigits = digits.coerceIn(0, 12)
        applyValueWidth()
    }

    override fun setEnabled(enabled: Boolean) {
        super.setEnabled(enabled)
        seekBar.isEnabled = enabled
        btnMinus.isEnabled = enabled
        btnPlus.isEnabled = enabled
        tvTitle.isEnabled = enabled
        tvValue.isEnabled = enabled
        applyEnabledTint()
    }

    override fun onAttachedToWindow() {
        super.onAttachedToWindow()
        syncGlobalStyle()
    }

    override fun onDetachedFromWindow() {
        stopRepeat()
        repeatActive = false
        userInteracting = false
        super.onDetachedFromWindow()
    }

    /** 从设置页返回（窗口重新可见）时同步全局样式 */
    override fun onWindowVisibilityChanged(visibility: Int) {
        super.onWindowVisibilityChanged(visibility)
        if (visibility == VISIBLE) syncGlobalStyle()
    }

    // ── 内部 ──

    /** 全局样式与本滑条不一致时切换（XML 固定样式的滑条不跟随） */
    private fun syncGlobalStyle() {
        if (stylePinned) return
        val stepper = SliderStylePref.current == SbSliderStyle.STEPPER
        if (stepper != isStepper) setStepper(stepper)
    }

    /**
     * 两种调节方式二选一：
     *   plain   —— 标题（可换行）+ 数值 + 拖动条
     *   stepper —— 标题（可换行）+「- 数值 +」，不显示拖动条
     * 标题占剩余宽度且允许换行，右侧控件不被挤压；数值框固定宽度避免加减号跳动
     */
    private fun setStepper(stepper: Boolean) {
        isStepper = stepper
        seekBar.visibility = if (stepper) GONE else VISIBLE
        btnMinus.visibility = if (stepper) VISIBLE else GONE
        btnPlus.visibility = if (stepper) VISIBLE else GONE
        applyTitleLayout()
        // 数值区宽度：显式位数 / 加减号固定框 / 按范围自适应，口径见 applyValueWidth
        applyValueWidth()
        requestLayout()
    }

    /**
     * 数值与滑条的强调色：禁用且 [dimWhenDisabled] 时换弱化色，否则用主题强调色。
     * 只动数值与滑条/加减号，标题色仍由主题决定（调用方自己处理置灰标题）。
     */
    private fun applyEnabledTint() {
        val dimmed = !isEnabled && dimWhenDisabled
        val accent = resolveThemeColor(context, R.attr.sb_accent_cyan)
        val dim = resolveThemeColor(context, R.attr.sb_text_dim)
        val color = if (dimmed) dim else accent
        tvValue.setTextColor(color)
        seekBar.progressTintList = ColorStateList.valueOf(color)
        seekBar.thumbTintList = ColorStateList.valueOf(color)
        seekBar.progressBackgroundTintList =
            ColorStateList.valueOf(resolveThemeColor(context, R.attr.sb_slider_track))
        val btnColor = if (dimmed) dim else resolveThemeColor(context, R.attr.sb_text_primary)
        btnMinus.setTextColor(btnColor)
        btnPlus.setTextColor(btnColor)
    }

    /**
     * 加减号交互：点按走一步（[steps] 个最小刻度），长按连续变化，手指移出按钮范围则停止。
     */
    private fun wireStepButton(anchor: TextView, steps: Int) {
        anchor.setOnTouchListener { v, event ->
            when (event.actionMasked) {
                MotionEvent.ACTION_DOWN -> {
                    repeatMoved = false
                    repeatActive = true
                    userInteracting = true
                    repeatStepped = stepBy(steps)
                    // 已在量程边界：一步都走不动就不启动连发，按住也一直不动
                    if (repeatStepped) startRepeat(steps)
                    true
                }

                MotionEvent.ACTION_MOVE -> {
                    val inside = event.x >= 0f && event.x <= v.width &&
                        event.y >= 0f && event.y <= v.height
                    if (repeatActive != inside) {
                        repeatActive = inside
                        repeatMoved = true
                        if (inside) startRepeat(steps) else stopRepeat()
                    }
                    true
                }

                MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                    stopRepeat()
                    repeatActive = false
                    userInteracting = false
                    // 一次按压只在结束时回调一次「调节完成」，避免长按连发刷指令
                    if (repeatStepped) {
                        repeatStepped = false
                        onValueChangeFinished?.invoke(value)
                    }
                    if (event.actionMasked == MotionEvent.ACTION_UP && !repeatMoved) v.performClick()
                    true
                }

                else -> false
            }
        }
    }

    private fun startRepeat(steps: Int) {
        stopRepeat()
        val runnable = object : Runnable {
            override fun run() {
                if (!repeatActive) return
                // 走到量程边界（最小 / 最大）就停住：不再连发，继续按住也不动
                if (!stepBy(steps)) return
                repeatStepped = true
                repeatHandler.postDelayed(this, REPEAT_INTERVAL_MS)
            }
        }
        repeatRunnable = runnable
        // 首步已由 ACTION_DOWN 处理，按住一小会儿后才开始连发
        repeatHandler.postDelayed(runnable, REPEAT_START_DELAY_MS)
    }

    private fun stopRepeat() {
        repeatRunnable?.let { repeatHandler.removeCallbacks(it) }
        repeatRunnable = null
    }

    /** [digits] 位数字的文本宽度 */
    private fun digitsWidth(digits: Int): Int =
        ceil(tvValue.paint.measureText("0".repeat(digits))).toInt()

    /** 数值框固定宽度：按 5 位数字的宽度计算，位数变化时加减号不跳动 */
    private fun stepperValueWidth(): Int =
        digitsWidth(STEPPER_VALUE_DIGITS.length) + resources.getDimensionPixelSize(R.dimen.spacing_sm)

    /**
     * 数值区定宽，优先级：显式位数 [valueDigits] > 加减号模式的固定数字框 > 按取值范围最宽的取值。
     * 三种口径都是为了让"数字位数变化时布局不动"，范围含负数时把负号也算进最宽。
     *
     * 加减号模式且没有标题（参数页这类）时反过来：数值区吃掉剩余宽度，
     * 于是「-」贴左、「+」贴右、数值居中，上面的固定宽度退化成最小宽度。
     */
    private fun applyValueWidth() {
        val fixed = when {
            valueDigits > 0 -> digitsWidth(valueDigits)
            isStepper -> stepperValueWidth()
            else -> {
                val widest = maxOf(abs(minValue), abs(maxValue))
                val probe = if (minValue < 0f) -widest else widest
                ceil(tvValue.paint.measureText(formatValue(probe))).toInt()
            }
        }
        val lp = tvValue.layoutParams as? LinearLayout.LayoutParams
            ?: LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.WRAP_CONTENT,
                LinearLayout.LayoutParams.WRAP_CONTENT
            )
        if (isStepper && tvTitle.visibility != VISIBLE) {
            lp.width = 0
            lp.weight = 1f
            tvValue.minWidth = fixed
        } else {
            lp.width = fixed
            lp.weight = 0f
            tvValue.minWidth = 0
        }
        tvValue.layoutParams = lp
    }

    /** 程序化赋值：夹到范围内并刷新文案，不触发回调 */
    private fun applyValue(v: Float) {
        val progress = ((v.coerceIn(minValue, maxValue) - minValue) / gridStep()).roundToInt()
        seekBar.progress = progress.coerceIn(0, seekBar.max)
        refreshValueText()
    }

    /** 拖动 / 加减号的网格步长：显式指定优先，否则按 decimals 取 10^-decimals */
    private fun gridStep(): Float = stepValue ?: (1f / scale())

    /** 默认网格：10^-decimals */
    private fun scale(): Float = 10f.pow(decimals)

    private fun seekBarMax(): Int =
        ((maxValue - minValue) / gridStep()).roundToInt().coerceAtLeast(0)

    /** 按 [steps] 个最小刻度走一步；越界则不动也不回调，返回是否真的发生了变化 */
    private fun stepBy(steps: Int): Boolean {
        if (steps == 0) return false
        val target = (seekBar.progress + steps).coerceIn(0, seekBar.max)
        if (target == seekBar.progress) return false
        seekBar.progress = target
        refreshValueText()
        onValueChanged?.invoke(value)
        return true
    }

    private fun refreshValueText() {
        tvValue.text = formatValue(value)
    }

    /** 数值文本：只显示数字，单位由标题承载 */
    private fun formatValue(v: Float): String = String.format(Locale.US, "%.${decimals}f", v)

    /**
     * 内置数值编辑器：点数值区弹出，直接键入目标值。
     *
     * 提交后按网格吸附（与拖动同一口径）、超范围拒绝，并触发
     * [onValueChanged] + [onValueChangeFinished] —— 等同一次拖动结束，
     * 各页面原有的"松手下发/落库"逻辑不用改。
     */
    private fun showValueEditor() {
        val ctx = context
        val colors = ThemeManager.currentColors
        val edit = EditText(ctx).apply {
            inputType = InputType.TYPE_CLASS_NUMBER or
                (if (decimals > 0) InputType.TYPE_NUMBER_FLAG_DECIMAL else 0) or
                (if (minValue < 0f) InputType.TYPE_NUMBER_FLAG_SIGNED else 0)
            setText(formatValue(value))
            setSelection(text.length)
            setSelectAllOnFocus(true)
            maxLines = 1
            textSize = 16f
            setTextColor(colors.textPrimary)
            setPadding(dp(10), 0, dp(10), 0)
            background = roundedRectDrawable(
                fillColor = (colors.accentCyan and 0x00FFFFFF) or (0x1A shl 24),
                radiusPx = dp(6).toFloat(),
            )
            imeOptions = EditorInfo.IME_ACTION_DONE
        }
        val box = LinearLayout(ctx).apply {
            setPadding(dp(20), dp(8), dp(20), 0)
            addView(edit, ViewGroup.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(44)))
        }
        val rangeText = "范围 ${formatValue(minValue)} ~ ${formatValue(maxValue)}"
        val dialog = AlertDialog.Builder(ctx)
            .setTitle(editorTitle())
            .setMessage(rangeText)
            .setView(box)
            .setPositiveButton("确定", null)
            .setNegativeButton("取消", null)
            .create()

        fun commit() {
            val raw = edit.text?.toString()?.trim()?.replace(',', '.')?.toFloatOrNull()
            when {
                raw == null -> CommonToast.show(ctx, "请输入数字")
                raw < minValue || raw > maxValue -> CommonToast.show(ctx, rangeText)
                else -> {
                    commitEditedValue(raw)
                    dialog.dismiss()
                }
            }
        }

        dialog.setOnShowListener {
            dialog.getButton(AlertDialog.BUTTON_POSITIVE).setOnClickListener { commit() }
            // 外接键盘/模拟器敲完直接回车提交，不用抬手点确定
            edit.setOnEditorActionListener { _, actionId, _ ->
                if (actionId == EditorInfo.IME_ACTION_DONE) {
                    commit()
                    true
                } else false
            }
            edit.requestFocus()
            dialog.window?.setSoftInputMode(WindowManager.LayoutParams.SOFT_INPUT_STATE_ALWAYS_VISIBLE)
            // 与其他弹框一致：宽度随屏幕、最长 480dp
            val targetW = minOf((resources.displayMetrics.widthPixels * 0.45f).toInt(), dp(480))
            dialog.window?.setLayout(targetW, ViewGroup.LayoutParams.WRAP_CONTENT)
        }
        dialog.show()
    }

    /** 弹框标题：有标题时「名称 (单位)」，没有时用通用文案 */
    private fun editorTitle(): String {
        val title = titleText?.takeIf { it.isNotEmpty() } ?: return "输入数值"
        val unit = unitText?.takeIf { it.isNotEmpty() } ?: return title.toString()
        return "$title ($unit)"
    }

    /** 提交输入值：吸附到网格（相对 minValue），确实变化才回调一次 */
    private fun commitEditedValue(raw: Float) {
        val step = gridStep()
        val snapped = minValue + ((raw - minValue) / step).roundToInt() * step
        val target = snapped.coerceIn(minValue, maxValue)
        val before = formatValue(value)
        applyValue(target)
        if (formatValue(value) == before) return
        onValueChanged?.invoke(value)
        onValueChangeFinished?.invoke(value)
    }
}
