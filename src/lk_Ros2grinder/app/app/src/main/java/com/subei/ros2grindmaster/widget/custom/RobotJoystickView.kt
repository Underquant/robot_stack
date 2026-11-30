package com.subei.ros2grindmaster.widget.custom

import android.animation.ValueAnimator
import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.os.Handler
import android.os.Looper
import android.util.AttributeSet
import android.view.MotionEvent
import android.view.View
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.sp
import java.lang.Math.toDegrees
import java.lang.Math.toRadians
import kotlin.math.*

/**
 * 八方向摇杆控件
 *
 * 支持 8 方向吸附 + 死区防抖，拖出死区后保持速度输出不因小幅抖动回中而丢失。
 * 摇杆停在死区内的回中过程通过 ValueAnimator 平滑过渡。
 *
 * 配色跟随 ThemeManager.currentColors.accentColor 动态切换。
 */
class RobotJoystickView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr) {

    // —— 画笔对象（onDraw 中根据主题设置颜色） ——
    private val outerPaint = Paint(Paint.ANTI_ALIAS_FLAG)      // 外环描边
    private val innerPaint = Paint(Paint.ANTI_ALIAS_FLAG)      // 内区填充
    private val thumbPaint = Paint(Paint.ANTI_ALIAS_FLAG)      // 摇杆拇指
    private val gridPaint = Paint(Paint.ANTI_ALIAS_FLAG)       // 网格圆点
    private val labelPaint = Paint(Paint.ANTI_ALIAS_FLAG)      // 方向标签（F/B/L/R）
    private val crossPaint = Paint(Paint.ANTI_ALIAS_FLAG)      // 中心十字线
    private val borderPaint = Paint(Paint.ANTI_ALIAS_FLAG)     // 拇指描边
    private val highlightPaint = Paint(Paint.ANTI_ALIAS_FLAG)  // 拇指内高光

    // —— 布局尺寸 ——
    private var centerX = 0f
    private var centerY = 0f
    private var outerRadius = 0f       // 外环半径
    private var innerRadius = 0f       // 内区半径
    private var thumbRadius = 0f       // 拇指半径

    // —— 预计算的方向标签位置（避免 onDraw 每帧分配 Map） ——
    private data class LabelPos(val text: String, val x: Float, val y: Float)
    private val labelPositions = arrayOf(
        LabelPos("F", 0f, 0f), LabelPos("B", 0f, 0f),
        LabelPos("L", 0f, 0f), LabelPos("R", 0f, 0f)
    )

    // —— 拇指位置 & 触摸状态 ——
    private var thumbX = 0f
    private var thumbY = 0f
    private var isTouching = false
    private var isEnabled = true

    /** 锁定状态：true 时禁用触摸并复位（需求：摇杆锁定功能 🔒/🔓 切换） */
    var isLocked: Boolean = false
        set(value) {
            if (field != value) {
                field = value
                if (value) {
                    hasLeftDeadZone = false
                    isOutputting = false
                    stopHeartbeat()
                    resetPosition()
                    onJoystickStop?.invoke()
                }
                invalidate()
            }
        }

    // 只要拖出过死区就保持激活，防止拖拽过程中小幅抖动回中导致速度丢失
    private var hasLeftDeadZone = false

    // 上次有效速度（死区防抖保持）
    private var lastLx = 0.0   // linear_x（前后）
    private var lastLy = 0.0   // linear_y（横移）
    private var lastAz = 0.0   // angular_z（旋转）

    // 上次已发送的速度（用于去重，只有变化时才触发 onJoystickMove）
    private var sentLx = Double.NaN
    private var sentLy = Double.NaN
    private var sentAz = Double.NaN

    /** 摇杆是否正在输出非零速度（外部调速后用于立即按新速度重发） */
    var isOutputting: Boolean = false
        private set

    // ── 2 秒心跳保活 ──
    companion object {
        private const val HEARTBEAT_MS = 2000L
    }
    private val heartbeatHandler = Handler(Looper.getMainLooper())
    private lateinit var heartbeatTask: Runnable

    // —— 回调 ——
    var onJoystickMove: ((linearX: Double, linearY: Double, angularZ: Double) -> Unit)? = null
    var onJoystickStop: (() -> Unit)? = null

    // —— 速度配置 ——
    var linearSpeed: Double = Config.ControlSpeed.DEFAULT_LINEAR
        set(value) { field = value.coerceIn(0.0, Config.ControlSpeed.MAX_LINEAR) }
    var angularSpeed: Double = Config.ControlSpeed.DEFAULT_ANGULAR
        set(value) { field = value.coerceIn(0.0, Config.ControlSpeed.MAX_ANGULAR) }

    // —— 旋转速度（rad/s）：全部跟随旋转滑杆，统一映射到 [ANGULAR_MIN, MAX_ANGULAR]=[0.05,0.5] ——
    // 原地旋转想要 0.1 / 0.2：把旋转滑杆调到 10% / 30% 左右
    private fun rotZFromSlider(): Double =
        angularSpeed.coerceIn(Config.ControlSpeed.ANGULAR_MIN, Config.ControlSpeed.MAX_ANGULAR)

    /** 视角偏航角偏移（度），正值=顺时针旋转摇杆方向，使操控跟随相机视角 */
    var viewYawOffsetDegrees: Float = 0f

    private var animator: ValueAnimator? = null

    init {
        heartbeatTask = Runnable {
            // 定时重发当前速度，防止机器人因收不到指令而停止
            onJoystickMove?.invoke(lastLx, lastLy, lastAz)
            heartbeatHandler.postDelayed(heartbeatTask, HEARTBEAT_MS)
        }

        outerPaint.style = Paint.Style.STROKE
        outerPaint.strokeWidth = 3f

        innerPaint.style = Paint.Style.FILL

        thumbPaint.style = Paint.Style.FILL

        gridPaint.style = Paint.Style.FILL

        crossPaint.style = Paint.Style.STROKE
        crossPaint.strokeWidth = 2f

        borderPaint.style = Paint.Style.STROKE
        borderPaint.strokeWidth = 4f

        highlightPaint.style = Paint.Style.FILL

        labelPaint.style = Paint.Style.FILL
        labelPaint.textAlign = Paint.Align.CENTER
        // 字号须随屏幕密度缩放（视图 110dp，几何半径由 onSizeChanged 按密度推导），
        // 用裸 px 会在高密度屏上相对偏小
        labelPaint.textSize = sp(30f)

        thumbX = centerX
        thumbY = centerY
    }

    override fun onSizeChanged(w: Int, h: Int, oldw: Int, oldh: Int) {
        super.onSizeChanged(w, h, oldw, oldh)
        centerX = w / 2f
        centerY = h / 2f
        // 0.97：圆盘尽量吃满可用区（F/B/L/R 标签在环带上，不会溢出）
        outerRadius = minOf(w, h) / 2f * 0.97f
        innerRadius = outerRadius * 0.55f
        // 0.20：拇指加大，指尖触控更准（工业现场常戴手套）
        thumbRadius = outerRadius * 0.20f

        thumbX = centerX
        thumbY = centerY

        // 更新预计算方向标签位置：落在内盘与外环之间的环带上（不再压在盘面里）
        val r = (innerRadius + outerRadius) / 2f
        labelPositions[0] = LabelPos("F", centerX, centerY - r)
        labelPositions[1] = LabelPos("B", centerX, centerY + r)
        labelPositions[2] = LabelPos("L", centerX - r, centerY)
        labelPositions[3] = LabelPos("R", centerX + r, centerY)
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val ac = ThemeManager.currentColors.accentColor
        val acR = Color.red(ac); val acG = Color.green(ac); val acB = Color.blue(ac)

        // 锁定或禁用时整体压暗，一眼看出「当前推不动」
        val alpha = if (isEnabled && !isLocked) 1f else 0.35f

        // —— 背景层：外环 → 内盘 → 短十字 → 8 方向刻度点 ——
        outerPaint.color = Color.argb((170 * alpha).toInt(), acR, acG, acB)
        canvas.drawCircle(centerX, centerY, outerRadius, outerPaint)

        innerPaint.color = Color.argb((70 * alpha).toInt(), acR, acG, acB)
        innerPaint.shader = null
        canvas.drawCircle(centerX, centerY, innerRadius, innerPaint)

        // 十字只画在内盘内，不再横穿外环与方向标签
        crossPaint.color = Color.argb((90 * alpha).toInt(), acR, acG, acB)
        canvas.drawLine(centerX - innerRadius, centerY, centerX + innerRadius, centerY, crossPaint)
        canvas.drawLine(centerX, centerY - innerRadius, centerX, centerY + innerRadius, crossPaint)

        gridPaint.color = Color.argb((110 * alpha).toInt(), acR, acG, acB)
        drawGridDots(canvas)

        // —— 方向标签：画在盘面之上（环带上），保证清晰不被盘面染色 ——
        labelPaint.color = Color.argb((235 * alpha).toInt(), acR, acG, acB)
        drawDirectionLabels(canvas)

        // —— 摇杆拇指（最上层） ——
        thumbPaint.color = if (isTouching)
            ac
        else
            Color.argb(200, acR, acG, acB)
        canvas.drawCircle(thumbX, thumbY, thumbRadius, thumbPaint)

        // 拇指内高光：按下时更亮，形成「按住」反馈
        highlightPaint.color = Color.argb(if (isTouching) 70 else 40, 255, 255, 255)
        canvas.drawCircle(thumbX, thumbY, thumbRadius * 0.52f, highlightPaint)

        borderPaint.color = Color.argb(190, acR, acG, acB)
        canvas.drawCircle(thumbX, thumbY, thumbRadius, borderPaint)
    }

    /**
     * 绘制四个方向标签：F（前）、B（后）、L（左）、R（右）
     * 标签位于内盘与外环之间的环带中点，基线按字体度量居中
     */
    private fun drawDirectionLabels(canvas: Canvas) {
        val fm = labelPaint.fontMetrics
        val baseline = -(fm.ascent + fm.descent) / 2f
        for (lp in labelPositions) {
            canvas.drawText(lp.text, lp.x, lp.y + baseline, labelPaint)
        }
    }

    /**
     * 8 方向刻度点：沿 8 个吸附方向各点一个实心点，贴近内盘边缘，
     * 让「摇杆按 45° 吸附」看得见（原先 3 圈 × 8 个空心点太碎，像噪点）
     */
    private fun drawGridDots(canvas: Canvas) {
        val r = innerRadius * 0.92f
        for (a in 0 until 8) {
            val angle = a * 45.0 * PI / 180.0
            val dx = centerX + (r * cos(angle)).toFloat()
            val dy = centerY + (r * sin(angle)).toFloat()
            canvas.drawCircle(dx, dy, 3.5f, gridPaint)
        }
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        if (!isEnabled || isLocked) return false

        when (event.action) {
            MotionEvent.ACTION_DOWN, MotionEvent.ACTION_MOVE -> {
                if (event.action == MotionEvent.ACTION_DOWN) {
                    hasLeftDeadZone = false
                    // 阻止父容器（ScrollView）拦截触摸事件
                    parent?.requestDisallowInterceptTouchEvent(true)
                }

                val dx = event.x - centerX
                val dy = event.y - centerY
                val dist = sqrt(dx * dx + dy * dy)
                val maxDist = outerRadius - thumbRadius

                // 将拇指移动到触摸位置（限制在外环内）
                if (dist <= maxDist) {
                    thumbX = event.x
                    thumbY = event.y
                } else {
                    val ratio = maxDist / dist
                    thumbX = centerX + dx * ratio
                    thumbY = centerY + dy * ratio
                }

                // —— 速度计算：15% 死区 + 8 方向吸附 ——
                val deadZone = maxDist * 0.15f
                val outsideDeadZone = dist >= deadZone
                if (outsideDeadZone) hasLeftDeadZone = true

                if (outsideDeadZone) {
                    // 8 方向吸附：计算角度，取整到最近 45°
                    val angle = toDegrees(atan2((-dy).toDouble(), dx.toDouble()))
                    val snapped = round(angle / 45.0) * 45.0
                    val rad = toRadians(snapped)
                    val snapX = cos(rad).toFloat()
                    val snapY = -sin(rad).toFloat()  // 取反回到 Android 屏幕 Y 轴

                    // 吸附后的摇杆位置
                    val snapLen = min(dist, maxDist)
                    thumbX = centerX + snapX * snapLen
                    thumbY = centerY + snapY * snapLen

                    // —— 8 方向映射到速度分量 ——
                    // moveX → linear_x（前后）、moveY → linear_y（横移）、rotZ → angular_z（旋转）
                    val moveX: Double
                    val moveY: Double
                    val rotZ: Double
                    when {
                        // 原地旋转（左右档）与对角档：旋转速度统一跟随滑杆（0.05~0.5 rad/s）
                        snapped == 0.0   -> { moveX = 0.0; moveY = 0.0; rotZ = -rotZFromSlider() }          // 右转
                        snapped == 45.0  -> { moveX = linearSpeed; moveY = 0.0; rotZ = -rotZFromSlider() }  // 右前
                        snapped == 90.0  -> { moveX = linearSpeed; moveY = 0.0; rotZ = 0.0 }                // 前进
                        snapped == 135.0 -> { moveX = linearSpeed; moveY = 0.0; rotZ = rotZFromSlider() }   // 左前
                        snapped == 180.0 || snapped == -180.0 -> { moveX = 0.0; moveY = 0.0; rotZ = rotZFromSlider() } // 左转
                        snapped == -135.0 -> { moveX = -linearSpeed; moveY = 0.0; rotZ = rotZFromSlider() } // 左后
                        snapped == -90.0 -> { moveX = -linearSpeed; moveY = 0.0; rotZ = 0.0 }               // 后退
                        snapped == -45.0 -> { moveX = -linearSpeed; moveY = 0.0; rotZ = -rotZFromSlider() } // 右后
                        else -> { moveX = 0.0; moveY = 0.0; rotZ = 0.0 }
                    }

                    lastLx = moveX
                    lastLy = moveY
                    lastAz = rotZ
                } else if (!hasLeftDeadZone) {
                    // 从未出过死区 → 停
                    lastLx = 0.0
                    lastLy = 0.0
                    lastAz = 0.0
                }
                // 已激活且回中：保持 lastLx/lastLy/lastAz 不变（防抖）

                if (!isTouching) {
                    isTouching = true
                }

                // 只有速度值实际变化时才触发回调，避免高频重复发送
                if (lastLx != sentLx || lastLy != sentLy || lastAz != sentAz) {
                    sentLx = lastLx
                    sentLy = lastLy
                    sentAz = lastAz
                    isOutputting = lastLx != 0.0 || lastLy != 0.0 || lastAz != 0.0
                    onJoystickMove?.invoke(lastLx, lastLy, lastAz)
                    // 非零速度 → 启动/重置心跳；零速度 → 停止心跳
                    if (lastLx != 0.0 || lastLy != 0.0 || lastAz != 0.0) {
                        startHeartbeat()
                    } else {
                        stopHeartbeat()
                    }
                }
                invalidate()
                return true
            }

            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                isTouching = false
                hasLeftDeadZone = false
                isOutputting = false
                stopHeartbeat()
                // 重置已发送记录，确保下次触摸能重新发送
                sentLx = Double.NaN
                sentLy = Double.NaN
                sentAz = Double.NaN
                animateThumbBack()
                onJoystickStop?.invoke()
                return true
            }
        }
        return super.onTouchEvent(event)
    }

    // ── 心跳保活 ──

    override fun onDetachedFromWindow() {
        super.onDetachedFromWindow()
        stopHeartbeat()
    }

    private fun startHeartbeat() {
        stopHeartbeat()
        heartbeatHandler.postDelayed(heartbeatTask, HEARTBEAT_MS)
    }

    private fun stopHeartbeat() {
        heartbeatHandler.removeCallbacks(heartbeatTask)
    }

    /**
     * 平滑回中动画
     * 手指抬起后将拇指从当前位置动画过渡到中心
     */
    fun animateThumbBack() {
        animator?.cancel()
        val startX = thumbX
        val startY = thumbY
        animator = ValueAnimator.ofFloat(0f, 1f).apply {
            duration = 200
            addUpdateListener { anim ->
                val t = anim.animatedFraction
                thumbX = startX + (centerX - startX) * t
                thumbY = startY + (centerY - startY) * t
                invalidate()
            }
            start()
        }
    }

    /** 复位摇杆到中心 */
    fun resetPosition() {
        animator?.cancel()
        thumbX = centerX
        thumbY = centerY
        isTouching = false
        invalidate()
    }

    /** 外部修改速度上限后调用：若正在输出，则按新速度立即重发一次（无需重新拖动） */
    fun refreshCurrentSpeed() {
        if (isOutputting) {
            onJoystickMove?.invoke(lastLx, lastLy, lastAz)
        }
    }

    override fun setEnabled(enabled: Boolean) {
        super.setEnabled(enabled)
        isEnabled = enabled
        if (!enabled) resetPosition()
        invalidate()
    }
}
