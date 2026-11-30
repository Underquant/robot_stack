package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import android.content.res.ColorStateList
import android.graphics.drawable.GradientDrawable
import android.os.Bundle
import android.text.InputFilter
import android.text.InputType
import android.text.TextUtils
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.view.WindowManager
import android.view.inputmethod.EditorInfo
import android.widget.EditText
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import androidx.appcompat.app.AlertDialog
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.ParamField
import com.subei.ros2grindmaster.data.model.ParamGroup
import com.subei.ros2grindmaster.data.model.ParamOption
import com.subei.ros2grindmaster.data.model.ParamsAllData
import com.subei.ros2grindmaster.data.model.ParamSection
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.common.SbSliderView
import com.subei.ros2grindmaster.widget.common.SbSwitchView
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import com.subei.sbtools.commonUi.ToastUtils
import kotlinx.coroutines.launch
import java.util.LinkedHashMap

/**
 * 参数设置页（需求 6.1）
 *
 * 左侧只列一级分区（5 项）；选中分区后，右侧把该分区下的二级分组各铺成一张圆角卡片，
 * 卡片内一条二级标题 + 该组全部字段，字段一行两个（窄屏放不下才回退单列）。
 * 顶栏右上角：恢复默认 / 保存（都作用于当前分区）；放弃修改走左上角返回键
 * （返回键与原来的「取消」同为 confirmExit，有未保存修改时二次确认）。
 *
 * 字段控件类型：number(滑动块/数字输入) / boolean(开关) / selection(点击选择) / string(文本输入)
 * 保存时只提交有改动的分组（PUT /api/v1/config/params/{group_key}）；
 * 恢复默认按后端仅有的分组级接口逐组串行提交。
 *
 * 置灰规则：不在 USEFUL_FIELD_KEYS 白名单里的参数（后端无任何消费者，只存档/占位）
 * 一律渲染成灰色且不可编辑；取值仍照原样提交，保证后端 JSON 不被默认值覆盖。
 *
 * 布局：每个二级分组一张卡片（cardBg 底 + 1dp 描边 + 12dp 圆角），卡片宽上限 940dp、
 * 整段统一；卡片内字段一行两个，标签列与控件列定宽紧邻、控件右边缘贴列右缘、取值统一左对齐；
 * 标签只留中文名，单位与取值范围合并到副标题（m/s · 范围 0.1~3.0）；
 * 数值字段统一用 SbSliderView 调节——拖动条 / 加减号跟随「通用设置 → 参数调节方式」的全局开关，
 * 网格步长取后端 step、显示位数取 precision，点数值区可弹键盘直输（大范围/高精度字段拖动不够用）；
 * 置灰（不可编辑/无用参数）的数值字段同样出 SbSliderView，只是不可拖动、配色弱化。
 * 切换分区或退出时若有未保存修改会二次确认。
 */
class GrinderParamsActivity : BaseActivity() {

    // ── UI ──
    private val treePanel: View by lazy { findViewById<View>(R.id.treePanel) }
    private val treeScroll: ScrollView by lazy { findViewById(R.id.treeScroll) }
    private val treeContainer: LinearLayout by lazy { findViewById(R.id.treeContainer) }
    private val formContainer: LinearLayout by lazy { findViewById(R.id.formContainer) }
    private val formScroll: ScrollView by lazy { findViewById(R.id.formScroll) }
    private val tvSectionTitle: TextView by lazy { findViewById(R.id.tvSectionTitle) }
    private val tvGroupHint: TextView by lazy { findViewById(R.id.tvGroupHint) }
    private val btnReset: android.widget.Button by lazy { findViewById(R.id.btnReset) }
    private val btnSave: android.widget.Button by lazy { findViewById(R.id.btnSave) }
    private val tvShowUseless: TextView by lazy { findViewById(R.id.tvShowUseless) }
    private val swShowUseless: SbSwitchView by lazy { findViewById(R.id.swShowUseless) }
    private val loadingOverlay: View by lazy { findViewById<View?>(R.id.loadingOverlay) ?: View(this) }
    private val tvLoading: TextView by lazy { findViewById(R.id.tvLoading) }

    // ── 数据状态 ──
    private var sections: LinkedHashMap<String, ParamSection> = LinkedHashMap()
    private var values: Map<String, Map<String, Any>> = emptyMap()
    private var defaults: Map<String, Map<String, Any>> = emptyMap()

    /** 当前选中分区（sections 的 partKey，二级分组不再占左树） */
    private var currentSectionKey: String? = null

    /** 左树分区行：partKey → 行视图（选中态刷新、选中项滚入视野用） */
    private val treeItems: MutableMap<String, View> = LinkedHashMap()

    /** 整组「仅存档」的分组 key（组内无任何白名单参数），渲染左树时填充 */
    private val archiveOnlyGroupKeys: MutableSet<String> = mutableSetOf()

    /** 分组 key → 分组元信息（renderTree 时按同一套下标映射填充） */
    private val groupMetaByKey: MutableMap<String, ParamGroup> = LinkedHashMap()

    /** partKey → 分区名 / 分区下的分组 key（顺序与后端定义一致） */
    private val sectionLabels: MutableMap<String, String> = LinkedHashMap()
    private val sectionGroupKeys: MutableMap<String, List<String>> = LinkedHashMap()

    /** 进入分组时的初始值快照（fieldKey → 归一化字符串），用于判断是否有未保存修改 */
    private val originalValues: MutableMap<String, String> = LinkedHashMap()

    /** 当前被校验标红的控件，下一次校验前恢复原样式 */
    private var errorKey: String? = null

    /** 最近一次见到的参数版本（WS 广播 params_rev）；其它 App 调参后 +1 → 本页自动重拉 */
    private var lastParamsRev: Int? = null

    /** 当前分组字段 → 控件（渲染时填充） */
    private val fieldViews: MutableMap<String, View> = LinkedHashMap()

    /** 字段的视觉单元：错误高亮/校验标红打在它上面（数值字段即 SbSliderView 本身） */
    private val fieldBoxes: MutableMap<String, View> = LinkedHashMap()

    /** 当前值不同于后端默认值的字段；错误态恢复时据此保住“已修改”描边 */
    private val modifiedFieldKeys: MutableSet<String> = mutableSetOf()

    /** fieldKey → “已修改”角标；点击角标即可把该字段单独恢复默认值 */
    private val modifiedBadges: MutableMap<String, TextView> = LinkedHashMap()

    /** groupKey → 分组标题右侧统计文本；单字段恢复后即时更新“已改 N 项” */
    private val groupHintViews: MutableMap<String, TextView> = LinkedHashMap()

    /** 当前分组 selection 字段选中值（保持后端原始类型） */
    private val selectionValues: MutableMap<String, Any> = LinkedHashMap()

    /** 是否展示「未启用参数」（车机无任何消费者、只存档/占位的字段）；默认隐藏，状态记忆在本地 */
    private var showUseless = false

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_grinder_params)

        setupTopBar("参数设置", onBack = { confirmExit() })

        btnReset.setOnClickListener { confirmReset() }
        btnSave.setOnClickListener { saveSection() }
        setupShowUselessSwitch()

        applyTreeWidth()
        loadParams()
        observeParamsRevision()

        playEntryAnimation()
    }

    /**
     * 右上角「显示未启用」开关：控制车机没有消费者的占位参数是否出现在列表里。
     * 默认隐藏（只看真正生效的参数），状态记在本地，下次进页面沿用。
     * 切换会重排列表，复用 [guardUnsaved]；用户选「继续编辑」时把开关拨回原位。
     */
    private fun setupShowUselessSwitch() {
        showUseless = prefs().getBoolean(Config.KEY_SHOW_USELESS_PARAMS, false)
        swShowUseless.isChecked = showUseless
        swShowUseless.setOnCheckedChangeListener { checked ->
            if (checked == showUseless) return@setOnCheckedChangeListener
            guardUnsaved(
                "切换会重排参数列表，当前分区的修改将丢失。",
                onCancel = { swShowUseless.isChecked = showUseless }
            ) {
                showUseless = checked
                prefs().edit().putBoolean(Config.KEY_SHOW_USELESS_PARAMS, checked).apply()
                // 左树计数与右表单同一口径，先按新口径重算再重绘表单
                renderTree()
                currentSectionKey?.let { renderSection(it) }
            }
        }
        tvShowUseless.setOnClickListener { swShowUseless.toggle() }
    }

    private fun prefs() = getSharedPreferences(Config.PREFS_NAME, MODE_PRIVATE)

    /**
     * 左树宽度按屏宽自适应：屏宽 22%，限制在 160~240dp。
     * 左树只剩一级分区（4 行短标题），比原来列 13 个分组时收窄，把宽度让给右侧表单。
     */
    private fun applyTreeWidth() {
        val dm = resources.displayMetrics
        val target = (dm.widthPixels / dm.density * 0.22f).coerceIn(160f, 240f)
        treePanel.layoutParams = treePanel.layoutParams.apply { width = dp(target.toInt()) }
    }

    // ───────────────────────────────────────────────
    // 数据加载
    // ───────────────────────────────────────────────

    private fun loadParams() {
        showMask("加载中...")
        lifecycleScope.launch {
            try {
                val api = RobotManager.apiClient
                if (api == null) {
                    ToastUtils.showShort(this@GrinderParamsActivity, "未连接机器人")
                    finish()
                    return@launch
                }
                when (val result = api.fetchParams()) {
                    is ApiResult.Success -> {
                        val data = result.data
                        if (data == null) {
                            ToastUtils.showShort(this@GrinderParamsActivity, "参数数据为空")
                            finish()
                            return@launch
                        }
                        applyParams(data)
                        // 默认选中第一个分区（sections 顺序即后端定义顺序）
                        data.sections.keys.firstOrNull()?.let { selectSection(it) }
                    }
                    is ApiResult.Error -> {
                        ToastUtils.showShort(this@GrinderParamsActivity, result.message)
                        finish()
                    }
                }
            } catch (e: Exception) {
                ToastUtils.showShort(this@GrinderParamsActivity, "加载失败: ${e.message}")
                finish()
            } finally {
                hideMask()
            }
        }
    }

    private fun applyParams(data: ParamsAllData) {
        sections = LinkedHashMap(data.sections)
        values = data.values
        defaults = data.defaults
        renderTree()
    }

    /**
     * 多端参数同步：任一客户端保存/恢复默认参数后，后端把 params_rev +1 并广播；
     * 本页收到变化后自动重拉参数、重渲染当前分区。
     * 若本地有未保存修改则不覆盖输入，只提示 —— 保存或退出重进后即可看到新值。
     */
    private fun observeParamsRevision() {
        lastParamsRev = RobotManager.realtimeData.value?.paramsRev
        RobotManager.realtimeData.collectWhileStarted(this) { data ->
            val rev = data?.paramsRev ?: return@collectWhileStarted
            val prev = lastParamsRev
            lastParamsRev = rev
            if (prev == null || rev == prev) return@collectWhileStarted
            if (hasUnsavedChanges()) {
                ToastUtils.showShort(this, "参数已在其它设备修改，保存或退出重进后生效")
                return@collectWhileStarted
            }
            currentSectionKey?.let { reloadSection(it) }
        }
    }

    // ───────────────────────────────────────────────
    // 左侧树渲染
    // ───────────────────────────────────────────────

    /** 左树：只列一级分区；分区下的二级分组改在右侧表单里分段展示 */
    private fun renderTree() {
        treeContainer.removeAllViews()
        treeItems.clear()
        archiveOnlyGroupKeys.clear()
        groupMetaByKey.clear()
        sectionLabels.clear()
        sectionGroupKeys.clear()

        // values 的 key 顺序与 sections 的分组顺序一致（后端同源生成）
        val groupKeys = values.keys.toList()
        var idx = 0
        for ((sectionKey, section) in sections) {
            val keys = mutableListOf<String>()
            var shownGroups = 0
            var shownFields = 0
            for (group in section.groups) {
                val gk = if (idx < groupKeys.size) groupKeys[idx] else null
                idx++
                if (gk == null) continue
                groupMetaByKey[gk] = group
                // 组内无白名单参数时挂「仅存档」角标，与右侧置灰字段呼应
                if (!group.fields.any { isUsefulField(gk, it) }) archiveOnlyGroupKeys.add(gk)
                keys.add(gk)
                // 左树计数与右表单同一口径：隐藏模式下只数生效参数（分组同理，整组无生效参数就不计）
                val usefulCount = group.fields.count { isUsefulField(gk, it) }
                if (showUseless || usefulCount > 0) {
                    shownGroups++
                    shownFields += if (showUseless) group.fields.size else usefulCount
                }
            }
            sectionLabels[sectionKey] = section.label
            sectionGroupKeys[sectionKey] = keys
            val item = buildTreeItem(sectionKey, section.label, shownGroups, shownFields)
            treeItems[sectionKey] = item
            treeContainer.addView(item)
        }
    }

    private fun buildDivider(subtle: Boolean = false): View {
        val colors = ThemeManager.currentColors
        return View(this).apply {
            layoutParams = LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(1))
            // 表单行分隔线压到 10% 透明度，长表单里不抢视线
            setBackgroundColor(if (subtle) accentAlpha(colors.outlineVariant) else colors.outlineVariant)
        }
    }

    /**
     * 分区行：[指示条] 分区名 [N 组 · M 项]
     * 指示条常驻占位（未选中透明），切换分区时文字不会左右晃动。
     */
    private fun buildTreeItem(sectionKey: String, label: String, groupCount: Int, fieldCount: Int): View {
        val colors = ThemeManager.currentColors
        val indicator = View(this).apply {
            layoutParams = LinearLayout.LayoutParams(dp(3), dp(20))
        }
        val name = TextView(this).apply {
            text = label
            textSize = 14f
            maxLines = 1
            ellipsize = TextUtils.TruncateAt.END
        }
        val count = TextView(this).apply {
            text = Fmt.fmt("%d 组 · %d 项", groupCount, fieldCount)
            textSize = 11f
            setTextColor(colors.textDim)
        }
        return LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            minimumHeight = dp(46)
            setPadding(dp(12), dp(6), dp(10), dp(6))
            addView(indicator)
            addView(name, LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f).apply { marginStart = dp(8) })
            addView(count, LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT).apply { marginStart = dp(6) })
            layoutParams = LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT)
            setOnClickListener { selectSection(sectionKey) }
        }.also { updateTreeItemStyle(it, sectionKey) }
    }

    private fun updateTreeItemStyle(item: View, sectionKey: String) {
        val colors = ThemeManager.currentColors
        val selected = sectionKey == currentSectionKey
        val row = item as? LinearLayout ?: return
        // 左侧指示条：选中时亮起，未选中保持透明（占位保证文字不位移）
        row.getChildAt(0).background = roundedRectDrawable(if (selected) colors.accentCyan else 0x00000000, dp(2f))
        (row.getChildAt(1) as? TextView)?.setTextColor(if (selected) colors.accentCyan else colors.textSecondary)
        row.background = roundedBg(if (selected) accentAlpha(colors.accentCyan) else 0x00000000)
    }

    private fun selectSection(sectionKey: String) {
        if (sectionKey == currentSectionKey) return
        // 切分区会丢弃当前编辑，先确认
        guardUnsaved("当前分区的修改尚未保存，切换后修改将丢失。") { applySectionSelection(sectionKey) }
    }

    private fun applySectionSelection(sectionKey: String) {
        currentSectionKey = sectionKey
        // 刷新左树高亮
        treeItems.forEach { (key, item) -> updateTreeItemStyle(item, key) }
        // 选中项滚入视野
        treeItems[sectionKey]?.let { scrollTreeTo(it) }
        renderSection(sectionKey)
        // 右侧表单回到顶部，否则上一分区的滚动位置会带过来
        formScroll.scrollTo(0, 0)
    }

    /** 把分区行滚到左树可视区中部 */
    private fun scrollTreeTo(item: View) {
        treeScroll.post {
            val target = (item.top - (treeScroll.height - item.height) / 2).coerceAtLeast(0)
            treeScroll.smoothScrollTo(0, target)
        }
    }

    // ───────────────────────────────────────────────
    // 右侧表单渲染
    // ───────────────────────────────────────────────

    /** 右侧：把该分区下的二级分组各渲染成一张卡片（标题 + 该组全部字段，字段一行两个） */
    private fun renderSection(sectionKey: String) {
        formContainer.removeAllViews()
        fieldViews.clear()
        fieldBoxes.clear()
        modifiedFieldKeys.clear()
        modifiedBadges.clear()
        groupHintViews.clear()
        selectionValues.clear()
        originalValues.clear()
        errorKey = null

        val groupKeys = sectionGroupKeys[sectionKey].orEmpty()
        val allGroups = groupKeys.mapNotNull { gk -> groupMetaByKey[gk]?.let { gk to it } }
        if (allGroups.isEmpty()) {
            tvSectionTitle.text = "参数分区（$sectionKey）"
            tvGroupHint.text = ""
            ToastUtils.showShort(this, "分区元信息缺失")
            return
        }
        // 默认隐藏「整组都没有可改参数」的纯存档分组；开关打开时按原样全列
        val groups = if (showUseless) {
            allGroups
        } else {
            allGroups.filter { (gk, g) -> g.fields.any { isUsefulField(gk, it) } }
        }
        tvSectionTitle.text = sectionLabels[sectionKey].orEmpty()
        if (groups.isEmpty()) {
            tvGroupHint.text = "该分区参数均未启用（可用右上角开关查看）"
            updateActionButtons(sectionKey)
            return
        }
        val totalFields = groups.sumOf { it.second.fields.size }
        val totalUseful = groups.sumOf { (gk, g) -> g.fields.count { isUsefulField(gk, it) } }
        val totalImportant = groups.sumOf { (gk, g) ->
            g.fields.count { isImportantField(gk, it) }
        }
        val totalModified = groups.sumOf { (gk, g) ->
            val groupValues = values[gk] ?: emptyMap()
            val groupDefaults = defaults[gk] ?: emptyMap()
            g.fields.count { field ->
                (showUseless || isUsefulField(gk, field)) &&
                    isFieldModified(field, groupValues, groupDefaults)
            }
        }
        val importantHint = if (totalImportant > 0) {
            resources.getQuantityString(
                R.plurals.grinder_params_important_count,
                totalImportant,
                totalImportant,
            )
        } else {
            ""
        }
        val modifiedHint = if (totalModified > 0) {
            getString(R.string.grinder_params_modified_count, totalModified)
        } else {
            ""
        }
        tvGroupHint.text = if (showUseless) {
            Fmt.fmt("%d 个分组 · 共 %d 项 · 可修改 %d 项%s%s",
                groups.size, totalFields, totalUseful, importantHint, modifiedHint)
        } else {
            Fmt.fmt("%d 个分组 · 共 %d 项%s%s",
                groups.size, totalUseful, importantHint, modifiedHint)
        }
        // 分区内没有任何可改参数时，保存/恢复默认都无意义，直接禁用
        updateActionButtons(sectionKey)

        // 每个二级分组自成一张卡片，卡片内字段一行两个（放不下才回退单列）；
        // 卡片宽度整段统一，字段行的右边缘才对得齐。
        val cols = resolveSectionColumns()
        val cardWidth = resolveCardWidth()
        groups.forEachIndexed { i, (gk, group) ->
            formContainer.addView(
                buildGroupCard(gk, group, cardWidth, cols),
                LinearLayout.LayoutParams(cardWidth, ViewGroup.LayoutParams.WRAP_CONTENT).apply {
                    if (i > 0) topMargin = dp(12)
                }
            )
        }
    }

    /**
     * 二级分组卡片：圆角矩形承载「分组标题 + 该组全部字段」。
     * 卡片底色 cardBg + 1dp 描边，与左树面板同色系，在页面底色上自成一块。
     */
    private fun buildGroupCard(groupKey: String, group: ParamGroup, cardWidth: Int, cols: Int): View {
        val colors = ThemeManager.currentColors
        val padH = cardPadH
        val content = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        renderGroupFields(groupKey, group, content, cardWidth - padH * 2, cols)
        return LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(padH, cardPadV, padH, cardPadV)
            background = roundedRectDrawable(colors.cardBg, dp(12f), colors.cardBorder, dp(1))
            addView(
                buildGroupHeader(groupKey, group),
                LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT)
            )
            addView(buildDivider(subtle = true), LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(1)))
            addView(content, LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT).apply {
                topMargin = dp(10)
            })
        }
    }

    /**
     * 二级分组标题：[强调条] 分组名 [仅存档角标] [共 N 项 · 可改 M 项]
     * 卡片内第一行，下面紧跟一条细分割线。
     */
    private fun buildGroupHeader(groupKey: String, group: ParamGroup): View {
        val colors = ThemeManager.currentColors
        val usefulCount = group.fields.count { isUsefulField(groupKey, it) }
        val groupValues = values[groupKey] ?: emptyMap()
        val groupDefaults = defaults[groupKey] ?: emptyMap()
        val modifiedCount = group.fields.count { field ->
            (showUseless || isUsefulField(groupKey, field)) &&
                isFieldModified(field, groupValues, groupDefaults)
        }
        val modifiedHint = if (modifiedCount > 0) {
            getString(R.string.grinder_params_modified_count, modifiedCount)
        } else {
            ""
        }
        val name = TextView(this).apply {
            text = group.groupLabel
            textSize = 13f
            setTextColor(colors.textPrimary)
        }
        val hint = TextView(this).apply {
            text = when {
                usefulCount == 0 -> "仅本地存档 · 不下发车机"
                showUseless -> Fmt.fmt("共 %d 项 · 可改 %d 项%s",
                    group.fields.size, usefulCount, modifiedHint)
                else -> Fmt.fmt("共 %d 项%s", usefulCount, modifiedHint)
            }
            textSize = 11f
            setTextColor(colors.textDim)
        }
        groupHintViews[groupKey] = hint
        return LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            // 卡片自身已有内边距，这里只留标题与分割线之间的间距
            setPadding(0, 0, 0, dp(10))
            addView(View(this@GrinderParamsActivity).apply {
                background = roundedRectDrawable(colors.accentCyan, dp(2f))
            }, LinearLayout.LayoutParams(dp(3), dp(14)))
            addView(name, LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT).apply { marginStart = dp(8) })
            if (groupKey in archiveOnlyGroupKeys) {
                addView(TextView(this@GrinderParamsActivity).apply {
                    text = "仅存档"
                    textSize = 10f
                    setTextColor(colors.textDim)
                    setPadding(dp(5), dp(1), dp(5), dp(1))
                    background = roundedRectDrawable(accentAlpha(colors.textDim), dp(6f))
                }, LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT).apply { marginStart = dp(6) })
            }
            addView(hint, LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT).apply { marginStart = dp(10) })
        }
    }

    /**
     * 渲染单个分组的全部字段到卡片内容区 [container]。
     * 列数由 [renderSection] 按整段统一传入（默认一行两个）。
     */
    private fun renderGroupFields(
        groupKey: String,
        group: ParamGroup,
        container: LinearLayout,
        innerWidth: Int,
        cols: Int
    ) {
        val groupValues = values[groupKey] ?: emptyMap()
        val groupDefaults = defaults[groupKey] ?: emptyMap()
        // 分组可自带列数（后端 group 的 columns，1=单列 / 2=双列）。只**收窄**不放宽：
        // 宽屏整段默认双列，个别分组（如建图和定位设置，字段说明较长）按需单列；
        // 窄屏回退单列的逻辑照旧生效，取二者较小值即可。
        val useCols = group.groupColumns.coerceIn(1, cols)
        val colGap = if (useCols > 1) dp(16) else 0
        // 标签列与控件列都定宽：标签紧邻控件、控件右边缘贴列的右边缘
        val cellWidth = (innerWidth - colGap * (useCols - 1)) / useCols
        val labelWidth = resolveLabelWidth(cellWidth)
        val controlWidth = resolveControlWidth(cellWidth, labelWidth)
        val lines = group.fields.chunked(useCols)

        lines.forEach { lineFields ->
            val line = LinearLayout(this).apply {
                orientation = LinearLayout.HORIZONTAL
                gravity = Gravity.CENTER_VERTICAL
            }
            lineFields.forEachIndexed { col, field ->
                val defaultValue = groupDefaults[field.key]
                val value = groupValues[field.key] ?: defaultValue
                val modified = isFieldModified(field, groupValues, groupDefaults)
                val row = buildFieldRow(
                    groupKey, field, value, defaultValue, labelWidth, controlWidth, modified
                )
                // 隐藏模式下未启用参数整行收起。视图仍留在 fieldViews 里 —— 保存时它们的原值
                // 会随整组一起提交（后端 save_group 是整组替换，少传的字段会被默认值盖掉）。
                if (!showUseless && !isUsefulField(groupKey, field)) row.visibility = View.GONE
                val cellLp = if (useCols > 1) {
                    LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f).apply {
                        if (col > 0) marginStart = colGap
                    }
                } else {
                    LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT)
                }
                line.addView(row, cellLp)
                originalValues[field.key] = currentValueOf(field).orEmpty()
            }
            // 双列时字段数为奇数，补占位让最后一行的左列不被拉伸
            if (useCols > 1 && lineFields.size < useCols) {
                line.addView(View(this), LinearLayout.LayoutParams(0, dp(1), 1f).apply { marginStart = colGap })
            }
            // 卡片内不再插行分隔线，靠卡片与行距分组，减少长表单的横线噪点
            container.addView(
                line,
                LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT)
            )
        }
    }

    private fun findGroupMetaByKey(groupKey: String): ParamGroup? = groupMetaByKey[groupKey]

    /**
     * 卡片内字段固定一行两个；每列可用宽 >= 300dp 才排得下，
     * 窄屏（手机竖屏）放不下时回退单列。
     */
    private fun resolveSectionColumns(): Int {
        val cellWidth = (resolveCardWidth() - cardPadH * 2 - dp(16)) / 2
        return if (cellWidth >= dp(300)) 2 else 1
    }

    /** 卡片宽度：右侧表单可用宽度内，再放宽屏上限 940dp（整段统一，右边缘才对得齐） */
    private fun resolveCardWidth(): Int =
        minOf(formWidthPx() - dp(32), dp(940))

    /** 卡片内边距：横向 14dp、纵向 12dp */
    private val cardPadH: Int get() = dp(14)
    private val cardPadV: Int get() = dp(12)

    /** 标签列宽：单元格 45%，限制 100~180dp，保证标签紧邻输入框且长标签不被压成两行 */
    private fun resolveLabelWidth(cellWidth: Int): Int =
        (cellWidth * 0.45f).toInt().coerceIn(dp(100), dp(180))

    /**
     * 控件列宽：单元格扣掉标签列 + 标签间距（12dp）。
     * 控件右边缘与列右边缘对齐——控件定宽、富余留在行尾时，
     * 两列之间会多出一个空洞（左右两列看起来东一块西一块）。
     */
    private fun resolveControlWidth(cellWidth: Int, labelWidth: Int): Int =
        (cellWidth - labelWidth - dp(12)).coerceIn(dp(100), dp(420))

    /** 右侧表单可用宽度（屏宽 − 左树宽，未扣表单左右 padding） */
    private fun formWidthPx(): Int =
        resources.displayMetrics.widthPixels - treePanel.layoutParams.width

    /** 保存/恢复默认只在当前分区内有可改参数时可用（整段都是仅存档参数时禁用） */
    private fun updateActionButtons(sectionKey: String) {
        val useful = sectionGroupKeys[sectionKey].orEmpty().any { gk ->
            groupMetaByKey[gk]?.fields?.any { isUsefulField(gk, it) } == true
        }
        btnSave.isEnabled = useful
        btnReset.isEnabled = useful
    }

    /** 该字段是否被后端真正消费（见 USEFUL_FIELD_KEYS）——没用的置灰且不可编辑 */
    private fun isUsefulField(groupKey: String, field: ParamField): Boolean =
        "$groupKey.${field.key}" in USEFUL_FIELD_KEYS

    /** 安全、底盘标度、2D/3D 同源或长通道定位的关键参数 */
    private fun isImportantField(groupKey: String, field: ParamField): Boolean =
        field.important || "$groupKey.${field.key}" in KEY_FIELD_KEYS

    private fun isFieldModified(
        field: ParamField,
        groupValues: Map<String, Any>,
        groupDefaults: Map<String, Any>,
    ): Boolean {
        if (!groupDefaults.containsKey(field.key)) return false
        val value = groupValues[field.key] ?: return false
        return !paramValuesEqual(value, groupDefaults[field.key])
    }

    /** 后端数值经 Gson 统一落成 Number；避免 0.35 与 0.3499999 的浮点尾差误标。 */
    private fun paramValuesEqual(a: Any?, b: Any?): Boolean {
        if (a is Number && b is Number) {
            return kotlin.math.abs(a.toDouble() - b.toDouble()) < 1e-9
        }
        return a == b
    }

    /**
     * 数值字段的调节控件：统一用 SbSliderView（拖动条 / 加减号，样式跟随通用设置的全局开关）。
     *
     * 页面已有标签列与副标题，控件不再带标题与单位；网格步长取后端 step、显示位数取 precision，
     * 取值必落在 step 的倍数上。大范围（0~100000）与高精度（4 位小数）字段拖动精度不够，
     * 点数值区可弹键盘直输，见 [showNumberInputDialog]。
     */
    private fun buildNumberSlider(
        field: ParamField,
        value: Any?,
        enabled: Boolean,
        modified: Boolean,
    ): SbSliderView {
        val minValue = (field.min ?: 0.0).toFloat()
        val maxValue = (field.max ?: field.min ?: 100.0).toFloat()
        val current = ((value as? Number)?.toDouble() ?: field.min ?: 0.0)
            .coerceIn(minValue.toDouble(), maxValue.toDouble())
            .toFloat()
        return SbSliderView(this).apply {
            setTitle(null)
            setUnit(null)
            setDecimals(field.precision ?: 2)
            setStep((field.step ?: 0.0).toFloat())
            setRange(minValue, maxValue)
            this.value = current
            // 这一列空间充裕：数值区统一按 8 位数字宽，位数怎么变布局都不动
            setValueWidthDigits(NUMBER_VALUE_DIGITS)
            isEnabled = enabled
            dimWhenDisabled = !enabled
            background = controlBoxBg(enabled, modified)
            setPadding(dp(6), dp(4), dp(6), dp(4))
            if (enabled) onValueClick = { showNumberInputDialog(field, this@apply) }
        }
    }

    /**
     * 点数值区弹键盘精调：滑条受网格约束、极值字段拖动精度不足，这里直接键入。
     * 超范围直接拒绝并提示；不落在格上的值会被吸附到最近的 step 倍数（与拖动同一口径）。
     */
    private fun showNumberInputDialog(field: ParamField, slider: SbSliderView) {
        val colors = ThemeManager.currentColors
        val et = EditText(this).apply {
            inputType = if (field.isIntegerNumber) {
                InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_SIGNED
            } else {
                InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED
            }
            textSize = 15f
            setTextColor(colors.textPrimary)
            setSelectAllOnFocus(true)
            setPadding(dp(10), 0, dp(10), 0)
            background = controlBoxBg(true)
            setText(formatNumber(slider.value, field.isIntegerNumber, field.precision))
            setSelection(text.length)
            // 单行 + 回车提交：外接键盘/模拟器敲完直接回车，不用抬手去点「确定」
            imeOptions = EditorInfo.IME_ACTION_DONE
        }
        val box = LinearLayout(this).apply {
            setPadding(dp(20), dp(8), dp(20), 0)
            addView(et, LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(44)))
        }
        val builder = AlertDialog.Builder(this)
            .setTitle(field.label)
            .setView(box)
            .setPositiveButton("确定", null)
            .setNegativeButton("取消", null)
        fieldMetaHint(field)?.let { builder.setMessage(it) }
        val dialog = builder.create()
        dialog.setOnShowListener {
            // 校验并落值：「确定」按钮与回车键共用同一条路径
            fun commit() {
                val num = et.text?.toString()?.trim()?.toDoubleOrNull()
                if (num == null) {
                    ToastUtils.showShort(this, "${field.label} 必须是数值")
                    return
                }
                field.min?.let { if (num < it) {
                    ToastUtils.showShort(this, "${field.label} 不能小于 ${numText(it)}")
                    return
                } }
                field.max?.let { if (num > it) {
                    ToastUtils.showShort(this, "${field.label} 不能大于 ${numText(it)}")
                    return
                } }
                slider.value = num.toFloat()
                dialog.dismiss()
            }
            dialog.getButton(AlertDialog.BUTTON_POSITIVE).setOnClickListener { commit() }
            et.setOnEditorActionListener { _, actionId, _ ->
                if (actionId == EditorInfo.IME_ACTION_DONE) {
                    commit()
                    true
                } else false
            }
            // 弹出即可直接键入：先抢焦点再拉起键盘，否则要先点一下输入框才吃键
            et.requestFocus()
            dialog.window?.setSoftInputMode(WindowManager.LayoutParams.SOFT_INPUT_STATE_ALWAYS_VISIBLE)
        }
        dialog.show()
        applyDialogWidth(dialog)
    }

    private fun buildFieldRow(
        groupKey: String,
        field: ParamField,
        value: Any?,
        defaultValue: Any?,
        labelWidth: Int,
        controlWidth: Int,
        modified: Boolean,
    ): View {
        val colors = ThemeManager.currentColors
        // 可编辑 = 后端未标只读 且 属于有用白名单；其余（纯存档/占位）一律置灰禁用
        val enabled = field.editable && isUsefulField(groupKey, field)
        val row = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(0, dp(4), 0, dp(4))
        }

        // 标签只放中文名，单位与取值约束合并成副标题（m/s · 范围 0.1~3.0）：
        // 标签保持短而整齐，长标签不会再顶着列宽换行、把行高顶起来
        val label = TextView(this).apply {
            text = field.label
            setTextColor(if (enabled) colors.textPrimary else colors.textDim)
            textSize = 13f
        }
        val labelBox = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        val labelLine = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        labelLine.addView(label, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
        ))
        if (isImportantField(groupKey, field)) {
            val badgeRadius = resources.getDimensionPixelSize(R.dimen.radius_xs)
            val badgePadH = resources.getDimensionPixelSize(R.dimen.spacing_xs)
            val badgePadV = resources.getDimensionPixelSize(R.dimen.spacing_xxs)
            val badgeGap = resources.getDimensionPixelSize(R.dimen.spacing_xs)
            labelLine.addView(TextView(this).apply {
                text = context.getString(R.string.grinder_params_6)
                setTextAppearance(R.style.TextAppearance_SB_MeterCaption)
                gravity = Gravity.CENTER
                setTextColor(if (enabled) colors.warning else colors.textDim)
                background = roundedRectDrawable(
                    accentAlpha(if (enabled) colors.warning else colors.textDim),
                    badgeRadius.toFloat(),
                )
                setPadding(badgePadH, badgePadV, badgePadH, badgePadV)
                contentDescription = context.getString(R.string.grinder_params_8)
            }, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
            ).apply { marginStart = badgeGap })
        }
        if (modified) {
            modifiedFieldKeys.add(field.key)
            val badgeRadius = resources.getDimensionPixelSize(R.dimen.radius_xs)
            val badgePadH = resources.getDimensionPixelSize(R.dimen.spacing_xs)
            val badgePadV = resources.getDimensionPixelSize(R.dimen.spacing_xxs)
            val badgeGap = resources.getDimensionPixelSize(R.dimen.spacing_xs)
            val badge = TextView(this).apply {
                text = context.getString(R.string.grinder_params_modified)
                setTextAppearance(R.style.TextAppearance_SB_MeterCaption)
                gravity = Gravity.CENTER
                setTextColor(if (enabled) colors.accentCyan else colors.textDim)
                background = roundedRectDrawable(
                    accentAlpha(if (enabled) colors.accentCyan else colors.textDim),
                    badgeRadius.toFloat(),
                )
                setPadding(badgePadH, badgePadV, badgePadH, badgePadV)
                contentDescription = context.getString(R.string.grinder_params_modified_desc)
                if (enabled) {
                    setOnClickListener { resetSingleField(field, defaultValue, this) }
                }
            }
            modifiedBadges[field.key] = badge
            labelLine.addView(badge, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
            ).apply { marginStart = badgeGap })
        }
        labelBox.addView(labelLine)
        // 副标题只留「单位 · 取值范围」这类短约束；后端下发的长说明（field.note）
        // 收进后面的 ⓘ 弹框 —— 否则说明文字会把这一行顶成两三行，整张卡片被撑得很高。
        val metaLine = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        fieldMetaHint(field, defaultValue)?.let { tip ->
            metaLine.addView(TextView(this).apply {
                text = tip
                textSize = 10f
                maxLines = 2
                setTextColor(colors.textDim)
            })
        }
        if (field.note.isNotEmpty()) {
            metaLine.addView(ImageView(this).apply {
                setImageResource(R.drawable.ic_info)
                imageTintList = ColorStateList.valueOf(if (enabled) colors.accentCyan else colors.textDim)
                contentDescription = "参数说明"
                setPadding(dp(3), dp(3), dp(3), dp(3))
                setOnClickListener { showFieldNoteDialog(field) }
            }, LinearLayout.LayoutParams(dp(20), dp(20)).apply { marginStart = dp(4) })
        }
        if (metaLine.childCount > 0) labelBox.addView(metaLine)
        // 行首不再点强调色标记：卡片已经分了组，逐行再插一条竖条只是噪点，
        // 且会把标签推离卡片内容左边缘，与卡片标题错开。
        row.addView(labelBox, LinearLayout.LayoutParams(labelWidth, ViewGroup.LayoutParams.WRAP_CONTENT))
        // 控件紧贴标签右侧，宽度一致（控件右边缘与列右边缘对齐）
        val controlLp = LinearLayout.LayoutParams(controlWidth, dp(34)).apply { marginStart = dp(12) }
        // 所有控件取值统一左对齐（数字/文本 10dp 缩进，下拉框、开关同起点）
        val valueGravity = Gravity.CENTER_VERTICAL or Gravity.START
        // 控件底色统一（见 controlBoxBg）：两列都铺成同样大小的圆角格才像一格一格的输入位；
        // 否则有的带底、有的是裸文字，灰行（存档项）甚至看不出控件在哪，整段看着东一块西一块。

        when (field.type) {
            "boolean" -> {
                // 用自绘 SbSwitchView（见其类注释）：原生 SwitchCompat 在平板上偏小，
                // 轨道/滑块与卡片里其它控件（圆角格、强调色）不成一套
                val switch = SbSwitchView(this).apply {
                    isChecked = value as? Boolean ?: false
                    isEnabled = enabled
                }
                // 开关与其它控件同一起点、同底色，双列时位置与观感都不随标签长度浮动
                val box = LinearLayout(this).apply {
                    gravity = valueGravity
                    background = controlBoxBg(enabled, modified)
                    setPadding(dp(10), 0, 0, 0)
                }
                box.addView(switch, LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT))
                row.addView(box, controlLp)
                // 点标签也能切换，不用非得点中开关本体
                if (enabled) row.setOnClickListener { switch.toggle() }
                fieldViews[field.key] = switch
            }
            "selection" -> {
                val options = field.options
                val currentValue = value
                val currentOption = options.firstOrNull { it.value == currentValue }
                val valueText = TextView(this)
                valueText.apply {
                    // 尾部箭头提示「可点开选择」
                    text = (currentOption?.label ?: currentValue?.toString() ?: "") + " ▾"
                    setTextColor(if (enabled) colors.accentCyan else colors.textDim)
                    textSize = 13f
                    gravity = valueGravity
                    setPadding(dp(10), 0, dp(10), 0)
                    background = controlBoxBg(enabled, modified)
                    tag = "selection"
                }
                if (enabled) {
                    valueText.setOnClickListener { showSelectionDialog(field, options, currentOption, valueText) }
                }
                selectionValues[field.key] = currentOption?.value ?: currentValue ?: ""
                row.addView(valueText, controlLp)
                fieldViews[field.key] = valueText
                fieldBoxes[field.key] = valueText
            }
            "string" -> {
                val et = EditText(this).apply {
                    setText(value?.toString() ?: "")
                    isEnabled = enabled
                    textSize = 13f
                    setTextColor(if (enabled) colors.textPrimary else colors.textDim)
                    maxLines = 1
                    gravity = valueGravity
                    setPadding(dp(10), 0, dp(10), 0)
                    background = controlBoxBg(enabled, modified)
                    // 聚焦即全选：否则在光标处插入，改 100 会变成 2100
                    setSelectAllOnFocus(true)
                    field.maxLength?.let { setFilters(arrayOf(InputFilter.LengthFilter(it))) }
                    tag = "text"
                }
                if (enabled) et.setOnFocusChangeListener { _, hasFocus -> styleControlFocus(et, field.key, hasFocus) }
                row.addView(et, controlLp)
                fieldViews[field.key] = et
                fieldBoxes[field.key] = et
            }
            else -> { // number —— 统一用 SbSliderView（拖动条 / 加减号跟随「通用设置 → 参数调节方式」）
                // 置灰字段（仅存档/占位）同样出 SbSliderView，只是禁用不可拖、色调弱化：
                // 同一张卡片里一半滑条一半灰输入框，看着像两种控件，改不了的参数也应该长一样。
                val slider = buildNumberSlider(field, value, enabled, modified)
                // 滑条比单行控件高（数值行 + 拖动条），这里放开 34dp 定高
                row.addView(slider, controlLp.apply { height = ViewGroup.LayoutParams.WRAP_CONTENT })
                fieldViews[field.key] = slider
                fieldBoxes[field.key] = slider
            }
        }
        // 行尾弹簧：吃掉单元格剩余宽度，使内容整体靠左成列
        row.addView(View(this), LinearLayout.LayoutParams(0, dp(1), 1f))
        return row
    }

    /** 按显示精度规整：Float 转 Double 会带 0.3499999940395355 这类尾巴，直接提交会污染后端 JSON */
    private fun roundTo(value: Double, precision: Int?): Double {
        val factor = Math.pow(10.0, (precision ?: 2).toDouble())
        return Math.round(value * factor) / factor
    }

    /** 聚焦描边：编辑中的控件用强调色描边，与左树选中态同一色阶 */
    private fun styleControlFocus(target: View, key: String, focused: Boolean) {
        // 校验标红优先，不被聚焦态冲掉
        if (errorKey == key) return
        val colors = ThemeManager.currentColors
        target.background = if (focused) {
            roundedRectDrawable(accentAlpha(colors.accentCyan), dp(8f), colors.accentCyan, dp(1))
        } else {
            controlBoxBg(true, key in modifiedFieldKeys)
        }
    }

    /**
     * 字段副标题：单位 + 取值约束，
     * 如「m/s · 范围 0.1~3.0」「最多 200 字」。
     * 单位从标签里挪出来，标签只剩中文名，短而等宽。
     * 后端的长说明（field.note）不在这里拼，改由行内 ⓘ 弹框展示（见 showFieldNoteDialog）。
     */
    private fun fieldMetaHint(field: ParamField, defaultValue: Any? = null): String? {
        val parts = mutableListOf<String>()
        if (field.unit.isNotEmpty()) parts.add(field.unit)
        if (field.type == "number" && (field.min != null || field.max != null)) {
            parts.add("范围 " + (field.min?.let { numText(it) } ?: "-") + " ~ " + (field.max?.let { numText(it) } ?: "-"))
        }
        if (field.type == "string" && field.maxLength != null) parts.add("最多 ${field.maxLength} 字")
        if (defaultValue != null) {
            parts.add("默认 " + defaultValueText(field, defaultValue))
        }
        return if (parts.isEmpty()) null else parts.joinToString(" · ")
    }

    private fun defaultValueText(field: ParamField, value: Any): String = when (field.type) {
        "boolean" -> if (value == true) "开" else "关"
        "selection" -> field.options.firstOrNull {
            paramValuesEqual(it.value, value)
        }?.label ?: value.toString()
        "number" -> {
            val d = (value as? Number)?.toDouble()
            if (d == null) value.toString()
            else formatNumber(roundTo(d, field.precision), field.isIntegerNumber, field.precision)
        }
        "string" -> if (value.toString().isEmpty()) "空" else "“$value”"
        else -> value.toString()
    }

    /** 整数不带小数尾巴：2.0 → 2 */
    private fun numText(v: Double): String =
        if (v == v.toLong().toDouble()) v.toLong().toString() else v.toString()

    private fun formatNumber(value: Any?, integer: Boolean, precision: Int?): String {
        val v = (value as? Number)?.toDouble() ?: return ""
        return if (integer) Fmt.fmt("%d", v.toLong()) else Fmt.fmt("%.${precision ?: 2}f", v)
    }

    /**
     * 校验失败：标红该控件并滚动定位（双列长表单里只弹 toast，用户找不到是哪一项）。
     */
    private fun flagFieldError(field: ParamField, message: String) {
        clearFieldError()
        val colors = ThemeManager.currentColors
        val box = fieldBoxes[field.key] ?: fieldViews[field.key]
        box?.let { target ->
            errorKey = field.key
            target.background = roundedBg(accentAlpha(colors.error))
            (fieldViews[field.key] as? TextView)?.setTextColor(colors.error)
            formScroll.post {
                formScroll.smoothScrollTo(0, (offsetInForm(target) - formScroll.height / 3).coerceAtLeast(0))
            }
        }
        ToastUtils.showShort(this, message)
    }

    /** 控件相对表单内容顶部的 y 偏移（View.top 只相对直接父容器，得逐层累加到 formContainer） */
    private fun offsetInForm(target: View): Int {
        var y = 0
        var view: View? = target
        while (view != null && view !== formContainer) {
            y += view.top
            view = view.parent as? View
        }
        return y
    }

    /** 恢复上一个标红控件的正常样式（tag 由 buildFieldRow 打上：text / selection） */
    private fun clearFieldError() {
        val key = errorKey ?: return
        val colors = ThemeManager.currentColors
        fieldBoxes[key]?.let {
            it.background = controlBoxBg(it.isEnabled, key in modifiedFieldKeys)
        }
        val control = fieldViews[key]
        if (control is TextView) {
            control.setTextColor(if (control.tag == "selection") colors.accentCyan else colors.textPrimary)
        }
        errorKey = null
    }

    private fun showSelectionDialog(
        field: ParamField,
        options: List<ParamOption>,
        currentOption: ParamOption?,
        valueText: TextView
    ) {
        val labels = options.map { it.label }.toTypedArray()
        val checkedIdx = options.indexOfFirst { it == currentOption }
        val dialog = AlertDialog.Builder(this)
            .setTitle(field.label)
            .setSingleChoiceItems(labels, if (checkedIdx >= 0) checkedIdx else 0) { d, which ->
                val selected = options[which]
                selectionValues[field.key] = selected.value
                valueText.text = "${selected.label}  ▾"
                d.dismiss()
            }
            .setNegativeButton("取消", null)
            .show()
        applyDialogWidth(dialog)
    }

    /** 横屏下对话框宽度适配：屏宽 45%（最大 480dp），避免过宽占满屏幕或过窄 */
    private fun applyDialogWidth(dialog: AlertDialog) {
        dialog.setOnShowListener {
            val maxW = dp(480)
            val targetW = (resources.displayMetrics.widthPixels * 0.45f).toInt()
            dialog.window?.setLayout(minOf(targetW, maxW), ViewGroup.LayoutParams.WRAP_CONTENT)
        }
    }

    /** 参数说明弹框：行内只留单位/取值范围，后端的长说明在这里完整展示 */
    private fun showFieldNoteDialog(field: ParamField) {
        SbConfirmDialog.show(
            context = this,
            title = field.label,
            message = field.note,
            confirmText = "知道了",
            hideCancel = true,
            onConfirm = {}
        )
    }

    // ───────────────────────────────────────────────
    // 保存 / 恢复默认
    // ───────────────────────────────────────────────

    /**
     * 保存当前分区：逐个分组提交。
     * 只提交有改动的分组——无改动的不发请求，也免得整组替换把值白写一遍。
     */
    private fun saveSection() {
        val sectionKey = currentSectionKey ?: run {
            ToastUtils.showShort(this, "请先选择参数分区")
            return
        }
        clearFieldError()

        val changed = LinkedHashMap<String, MutableMap<String, Any>>()
        for (gk in sectionGroupKeys[sectionKey].orEmpty()) {
            val group = findGroupMetaByKey(gk) ?: continue
            // 校验失败时 collectGroupPayload 已标红定位，直接中止本次保存
            val payload = collectGroupPayload(group) ?: return
            if (payload.isEmpty()) continue
            if (group.fields.any { originalValues[it.key] != currentValueOf(it) }) changed[gk] = payload
        }
        if (changed.isEmpty()) {
            ToastUtils.showShort(this, "没有需要保存的修改")
            return
        }

        showMask(
            when (sectionKey) {
                "lidar" -> "下发雷达参数并重启雷达中..."
                "algo" -> "下发算法参数并重启节点中..."
                else -> "保存中..."
            }
        )
        btnSave.isEnabled = false
        lifecycleScope.launch {
            try {
                val api = RobotManager.apiClient
                if (api == null) {
                    ToastUtils.showShort(this@GrinderParamsActivity, "未连接机器人")
                    return@launch
                }
                var error: String? = null
                for ((gk, payload) in changed) {
                    when (val result = api.saveGroupParams(gk, payload)) {
                        is ApiResult.Success -> Unit
                        is ApiResult.Error -> { error = result.message; break }
                    }
                }
                if (error == null) {
                    ToastUtils.showShort(this@GrinderParamsActivity, "「${sectionLabels[sectionKey]}」已保存")
                    reloadSection(sectionKey)
                } else {
                    ToastUtils.showShort(this@GrinderParamsActivity, error)
                }
            } catch (e: Exception) {
                ToastUtils.showShort(this@GrinderParamsActivity, "保存失败: ${e.message}")
            } finally {
                hideMask()
                // 恢复按钮态（分区内无可改参数时保持禁用）
                currentSectionKey?.let { updateActionButtons(it) }
            }
        }
    }

    /**
     * 收集单个分组的提交体；校验失败返回 null（已标红并滚动定位）。
     *
     * 只跳过后端标只读的字段。页面置灰的「无用参数」要照原值一起提交：
     * save_group 是整组替换（app/services/grinder_params.py），少传的字段会被默认值覆盖
     * —— 等于按一次保存就把它们静默恢复默认。
     */
    private fun collectGroupPayload(group: ParamGroup): MutableMap<String, Any>? {
        val payload: MutableMap<String, Any> = LinkedHashMap()
        for (field in group.fields) {
            if (!field.editable) continue
            val view = fieldViews[field.key] ?: continue
            when (field.type) {
                "boolean" -> payload[field.key] = (view as SbSwitchView).isChecked
                "selection" -> payload[field.key] = selectionValues[field.key] ?: ""
                "string" -> payload[field.key] = (view as EditText).text?.toString().orEmpty()
                else -> { // number（统一由 SbSliderView 承载，取值已被夹在 min~max 内）
                    val raw = (view as? SbSliderView)?.value?.toDouble()
                    if (raw == null) {
                        flagFieldError(field, "请填写${field.label}")
                        return null
                    }
                    payload[field.key] = roundTo(raw, field.precision)
                }
            }
        }
        return payload
    }

    /** 保存/恢复默认后重拉全量参数，并按新值重渲染当前分区 */
    private fun reloadSection(sectionKey: String) {
        lifecycleScope.launch {
            try {
                val api = RobotManager.apiClient ?: return@launch
                when (val result = api.fetchParams()) {
                    is ApiResult.Success -> {
                        applyParams(result.data)
                        renderSection(sectionKey)
                    }
                    is ApiResult.Error -> { /* 静默：保留本地值 */ }
                }
            } catch (e: Exception) {
                // 静默：保留本地值
            }
        }
    }

    private fun confirmReset() {
        val sectionKey = currentSectionKey ?: return
        val label = sectionLabels[sectionKey].orEmpty()
        val count = sectionGroupKeys[sectionKey].orEmpty().size
        SbConfirmDialog.show(
            context = this,
            title = "恢复默认",
            message = "确定将「$label」下 $count 个分组全部恢复为默认值吗？",
            danger = true
        ) { doReset(sectionKey) }
    }

    /** 逐组重置：后端只有按分组重置的接口，按分区内的分组顺序串行提交 */
    private fun doReset(sectionKey: String) {
        val groupKeys = sectionGroupKeys[sectionKey].orEmpty()
        if (groupKeys.isEmpty()) return
        showMask(
            when (sectionKey) {
                "lidar" -> "恢复默认并重启雷达中..."
                "algo" -> "恢复默认并重启节点中..."
                else -> "恢复中..."
            }
        )
        lifecycleScope.launch {
            try {
                val api = RobotManager.apiClient
                if (api == null) {
                    ToastUtils.showShort(this@GrinderParamsActivity, "未连接机器人")
                    return@launch
                }
                var error: String? = null
                for (gk in groupKeys) {
                    when (val result = api.resetParams(gk)) {
                        is ApiResult.Success -> Unit
                        is ApiResult.Error -> { error = result.message; break }
                    }
                }
                if (error == null) {
                    ToastUtils.showShort(this@GrinderParamsActivity, "已恢复默认")
                    reloadSection(sectionKey)
                } else {
                    ToastUtils.showShort(this@GrinderParamsActivity, error)
                }
            } catch (e: Exception) {
                ToastUtils.showShort(this@GrinderParamsActivity, "恢复失败: ${e.message}")
            } finally {
                hideMask()
            }
        }
    }

    // ───────────────────────────────────────────────
    // 未保存修改保护
    // ───────────────────────────────────────────────

    /** 读取控件当前值（与 originalValues 同口径），用于判断是否有未保存修改 */
    private fun currentValueOf(field: ParamField): String? {
        val view = fieldViews[field.key] ?: return null
        return when (field.type) {
            "boolean" -> (view as? SbSwitchView)?.isChecked?.toString()
            "selection" -> selectionValues[field.key]?.toString()
            "string" -> (view as? EditText)?.text?.toString()
            else -> (view as? SbSliderView)?.value?.let {
                formatNumber(roundTo(it.toDouble(), field.precision), field.isIntegerNumber, field.precision)
            }
        }
    }

    /**
     * 单字段恢复默认：只改本地控件，不立刻发请求。用户继续点“保存”后，才随整组
     * 参数保存下发；这样不会把同组其它尚未保存的编辑意外提交。
     */
    private fun resetSingleField(field: ParamField, defaultValue: Any?, badge: TextView) {
        if (defaultValue == null) return
        val view = fieldViews[field.key] ?: return
        when (field.type) {
            "boolean" -> (view as? SbSwitchView)?.isChecked = defaultValue as? Boolean ?: false
            "selection" -> {
                selectionValues[field.key] = defaultValue
                val option = field.options.firstOrNull {
                    paramValuesEqual(it.value, defaultValue)
                }
                (view as? TextView)?.text =
                    (option?.label ?: defaultValue.toString()) + " ▾"
            }
            "string" -> (view as? EditText)?.setText(defaultValue.toString())
            else -> (view as? SbSliderView)?.value =
                (defaultValue as? Number)?.toFloat() ?: return
        }
        modifiedFieldKeys.remove(field.key)
        badge.visibility = View.GONE
        fieldBoxes[field.key]?.background = controlBoxBg(true, false)
        ToastUtils.showShort(this, "已恢复默认值，点击保存后生效")
        refreshModifiedCounters()
    }

    private fun currentMatchesDefault(groupKey: String, field: ParamField): Boolean {
        val def = defaults[groupKey]?.get(field.key) ?: return false
        val cur = currentValueOf(field) ?: return false
        val defaultText = when (field.type) {
            "number" -> {
                val d = (def as? Number)?.toDouble() ?: return false
                formatNumber(roundTo(d, field.precision), field.isIntegerNumber, field.precision)
            }
            else -> def.toString()
        }
        return cur == defaultText
    }

    /** 单字段恢复后，保持分区/分组右侧的“已改 N 项”立即准确。 */
    private fun refreshModifiedCounters() {
        val sectionKey = currentSectionKey ?: return
        val allGroups = sectionGroupKeys[sectionKey].orEmpty()
            .mapNotNull { gk -> groupMetaByKey[gk]?.let { gk to it } }
        val groups = if (showUseless) {
            allGroups
        } else {
            allGroups.filter { (gk, g) -> g.fields.any { isUsefulField(gk, it) } }
        }
        if (groups.isEmpty()) return

        val totalFields = groups.sumOf { it.second.fields.size }
        val totalUseful = groups.sumOf { (gk, g) -> g.fields.count { isUsefulField(gk, it) } }
        val totalImportant = groups.sumOf { (gk, g) ->
            g.fields.count { isImportantField(gk, it) }
        }
        val totalModified = groups.sumOf { (gk, g) ->
            g.fields.count { field ->
                (showUseless || isUsefulField(gk, field)) &&
                    !currentMatchesDefault(gk, field)
            }
        }
        val importantHint = if (totalImportant > 0) {
            resources.getQuantityString(
                R.plurals.grinder_params_important_count,
                totalImportant,
                totalImportant,
            )
        } else {
            ""
        }
        val modifiedHint = if (totalModified > 0) {
            getString(R.string.grinder_params_modified_count, totalModified)
        } else {
            ""
        }
        tvGroupHint.text = if (showUseless) {
            Fmt.fmt("%d 个分组 · 共 %d 项 · 可修改 %d 项%s%s",
                groups.size, totalFields, totalUseful, importantHint, modifiedHint)
        } else {
            Fmt.fmt("%d 个分组 · 共 %d 项%s%s",
                groups.size, totalUseful, importantHint, modifiedHint)
        }

        groups.forEach { (gk, group) ->
            val usefulCount = group.fields.count { isUsefulField(gk, it) }
            val modifiedCount = group.fields.count { field ->
                (showUseless || isUsefulField(gk, field)) &&
                    !currentMatchesDefault(gk, field)
            }
            val hint = if (modifiedCount > 0) {
                getString(R.string.grinder_params_modified_count, modifiedCount)
            } else {
                ""
            }
            groupHintViews[gk]?.text = when {
                usefulCount == 0 -> "仅本地存档 · 不下发车机"
                showUseless -> Fmt.fmt("共 %d 项 · 可改 %d 项%s",
                    group.fields.size, usefulCount, hint)
                else -> Fmt.fmt("共 %d 项%s", usefulCount, hint)
            }
        }
    }

    private fun hasUnsavedChanges(): Boolean {
        val groupKeys = currentSectionKey?.let { sectionGroupKeys[it] }.orEmpty()
        return groupKeys.any { gk ->
            groupMetaByKey[gk]?.fields?.any { originalValues[it.key] != currentValueOf(it) } == true
        }
    }

    /**
     * 有未保存修改时先二次确认，确认后才执行 action。
     * [onCancel] 在用户选「继续编辑」或点外部取消时回调 —— 用于把外部控件（如开关）拨回原位。
     */
    private fun guardUnsaved(message: String, onCancel: (() -> Unit)? = null, action: () -> Unit) {
        if (!hasUnsavedChanges()) {
            action()
            return
        }
        SbConfirmDialog.show(
            context = this,
            title = "未保存的修改",
            message = message,
            confirmText = "放弃修改",
            cancelText = "继续编辑",
            danger = true,
            onCancel = { onCancel?.invoke() },
            onConfirm = { action() }
        )
    }

    private fun confirmExit() {
        guardUnsaved("当前分区的修改尚未保存，退出后修改将丢失。") { finish() }
    }

    @Suppress("DEPRECATION")
    @android.annotation.SuppressLint("MissingSuperCall")
    override fun onBackPressed() {
        confirmExit()
    }

    // ───────────────────────────────────────────────
    // 工具
    // ───────────────────────────────────────────────

    private fun showMask(text: String) {
        tvLoading.text = text
        loadingOverlay.visibility = View.VISIBLE
    }

    private fun hideMask() {
        loadingOverlay.visibility = View.GONE
    }

    private fun roundedBg(color: Int): GradientDrawable =
        roundedRectDrawable(color, dp(8f))

    /**
     * 字段控件的统一底色：可改=主色 10%，只读/存档=弱灰 10%。
     * 每个字段（含开关、滑动块、空文本）都有同尺寸的圆角格，两列才像一格一格的输入位。
     */
    private fun controlBoxBg(enabled: Boolean, modified: Boolean = false): GradientDrawable {
        val colors = ThemeManager.currentColors
        val tint = if (enabled) colors.accentCyan else colors.textDim
        return if (enabled && modified) {
            roundedRectDrawable(accentAlpha(tint), dp(8f), tint, dp(1))
        } else {
            roundedBg(accentAlpha(tint))
        }
    }

    /** 主色叠加 10% 透明度，用于选中态/输入框底 */
    private fun accentAlpha(color: Int): Int =
        (color and 0x00FFFFFF) or (0x1A shl 24)

    override fun finish() {
        super.finish()
        overridePendingTransition(android.R.anim.fade_in, android.R.anim.fade_out)
    }

    companion object {
        private const val TAG = "GrinderParams"

        /** 数值字段的数值区宽度按几位数字定（本页空间充裕，取 8 位，位数变化不挤动滑条） */
        private const val NUMBER_VALUE_DIGITS = 8

        /** 后端 important 元信息的离线兜底；老主控未升级时仍能显示风险标识 */
        private val KEY_FIELD_KEYS = setOf(
            "grinder_1_3_7.chassis_serial_port",
            "grinder_1_3_7.chassis_serial_baud",
            "grinder_1_3_8.reduction_ratio",
            "grinder_1_3_8.wheel_diameter",
            "grinder_1_3_8.wheel_separation",
            "grinder_1_3_8.drive_reverse",
            "grinder_1_3_8.use_imu_yaw",
            "grinder_1_3_8.imu_yaw_invert",
            "grinder_1_4_2.obstacle_threshold",
            "grinder_1_4_2.emergency_distance",
            "grinder_1_4_3.ndt_confidence_threshold",
            "grinder_1_4_3.map_resolution",
            "grinder_1_4_3.map_z_min",
            "grinder_1_4_3.map_z_max",
            "grinder_1_4_3.map_max_range",
            "grinder_1_5_2.lidar_ip",
            "grinder_1_5_2.extrinsic_roll",
            "grinder_1_5_2.extrinsic_pitch",
            "grinder_1_5_2.extrinsic_yaw",
            "grinder_1_5_2.extrinsic_x",
            "grinder_1_5_2.extrinsic_y",
            "grinder_1_5_2.extrinsic_z",
            "grinder_1_5_3.with_g2p5",
            "grinder_1_5_3.grid_map_resolution",
            "grinder_1_5_3.range_max",
            "grinder_1_5_3.loc_range_max",
            "grinder_1_5_3.floor_height",
            "grinder_1_5_3.min_th_floor",
            "grinder_1_5_3.max_th_floor",
            "grinder_1_5_3.force_2d",
            "grinder_1_5_3.auto_corridor_enabled",
            "grinder_1_5_3.auto_corridor_degeneracy_threshold",
            "grinder_1_5_3.auto_corridor_trigger_frames",
            "grinder_1_5_3.auto_corridor_release_frames",
            "grinder_1_5_3.auto_corridor_longitudinal_weight",
            "grinder_1_5_3.auto_corridor_lateral_weight",
            "grinder_1_5_3.min_init_confidence",
            "grinder_1_5_3.update_lidar_loc_score",
            "grinder_1_6_1.crab_deg",
            "grinder_1_6_1.curv_deg_per_m",
            "grinder_1_6_3.lidar_x",
            "grinder_1_6_3.lidar_y",
            "grinder_1_6_3.lidar_z",
        )

        /**
         * 「有用参数」白名单（"分组key.字段key"）—— 只有这些参数被后端真正消费。
         *
         * 依据：本页未列入下面的字段只落盘 {DATA_DIR}/grinder_params.json
         * (app/routes/sweep_params.py)，不下发车机；其中被读回进状态快照的只有下面 5 个
         * (sbRos/state/robot_state.py: get_grinder_snapshot)。其余字段无任何消费者
         * （纯存档 / 硬编码占位），统一置灰且不可编辑，避免现场误以为改了就生效。
         *
         * 雷达参数（grinder_1_5_*）例外：保存后由 app/services/lidar_apply.py 写进车机
         * ws_livox 的 launch/config 文件并重启雷达驱动 + 倾斜矫正，全部字段可编辑。
         *
         * 算法参数（grinder_1_6_*）同样例外：保存后由 app/services/robot_param_apply.py
         * 渲染 {ROS_WS}/params/<node>.yaml 并重启对应节点（path_follower /
         * segment_planner / lidar_tilt_correction），字段全部可编辑。
         *
         * 另有两条单字段通道（不整组下发）：
         *   - grinder_1_4_2 的 obstacle_threshold / emergency_distance：经 robot_param_apply
         *     写进 params/path_follower.yaml 并重启 path_follower（同组其余 3 项无消费者）；
         *   - grinder_1_4_3 的 ndt_confidence_threshold：后端按次直读，保存即生效、不必重启。
         *   - grinder_1_4_3 的 map_z_min / map_z_max / map_hit_threshold / map_max_range：
         *     经 robot_param_apply 落 params/simple_mapper.yaml（不重启节点），
         *     下次开始建图时由 simple_mapper 读取生效。
         */
        private val USEFUL_FIELD_KEYS = setOf(
            "grinder_1_2_2.head_pressure_gear",  // 快照 pressure_level（0/1/2/3）
            "grinder_1_3_2.grind_pressure",      // 快照 current_pressure（控制页压力滑杆写回同字段）
            "grinder_1_3_5.disc_total_hours",    // 快照 grinder_runtime_min
            "grinder_1_3_5.disc_wear_stat",      // 快照 grinder_wear_pct（后端标注只读）
            "grinder_1_3_1.system_language",     // 语言设置页复用该字段（后端无 i18n）
            // 通讯设置 → 底盘 grinder_remote（params/grinder_remote.yaml，保存即重启底盘节点）
            "grinder_1_3_7.chassis_serial_port",
            "grinder_1_3_7.chassis_serial_baud",
            // 底盘运动参数 → 同一个 grinder_remote（与上面同节点、共用同一份参数文件，
            // 保存即重启底盘节点）。三个数值都是差速解算基准，必须让现场可见可改 ——
            // 漏在白名单外会整组隐藏，参数库里就一直没记录，而后端渲染该节点参数文件是
            // **同节点两个分组合并全量覆盖**（robot_param_apply._node_values），
            // 于是只要保存一次「通讯设置」，这一组就会用默认值（125.0/0.30/0.80/方向正常）
            // 把车机上现场调好的值整份盖掉，车速标度整体偏掉而不报错。
            // drive_reverse（前进方向反转）同理：换底盘布局后"指令前进、车却后退"就靠它纠正，
            // 被置灰 = 现场只能改代码，等于这个开关不存在。
            "grinder_1_3_8.reduction_ratio",
            "grinder_1_3_8.wheel_diameter",
            "grinder_1_3_8.wheel_separation",
            "grinder_1_3_8.drive_reverse",
            "grinder_1_3_8.use_imu_yaw",
            "grinder_1_3_8.imu_yaw_invert",
            "grinder_1_3_8.imu_stale_timeout",
            // 反馈寄存器换算系数 → 同一份 grinder_remote.yaml（电压 = 原始值×系数，电流同理），
            // 换驱动器批次后现场按实测值调，不在白名单外会被置灰 = 只能改代码
            "grinder_1_3_8.volt_scale",
            "grinder_1_3_8.current_scale",
            // 停障设置 → path_follower（params/path_follower.yaml，保存即重启该节点）
            "grinder_1_4_2.obstacle_threshold",
            "grinder_1_4_2.emergency_distance",
            // 建图和定位设置 → 后端开始导航/自动作业的 NDT 置信度门槛（保存即生效）
            "grinder_1_4_3.ndt_confidence_threshold",
            // 建图参数（分辨率 / 投影高度 / 障碍确认帧数 / 射线最大长度）→ robot_param_apply 落
            // params/simple_mapper.yaml（不重启节点），下次开始建图时由 simple_mapper 读取生效
            "grinder_1_4_3.map_resolution",
            "grinder_1_4_3.map_z_min",
            "grinder_1_4_3.map_z_max",
            "grinder_1_4_3.map_hit_threshold",
            "grinder_1_4_3.map_max_range",
            // 3D 建图参数 → params/fast_lio.yaml + ws_livox base，下次建图生效
            "grinder_1_4_6.fastlio_filter_size_surf",
            "grinder_1_4_6.fastlio_filter_size_map",
            "grinder_1_4_6.fastlio_det_range",
            "grinder_1_4_6.fastlio_pcd_interval",
            // 雷达驱动设置（msg_MID360_launch.py）
            "grinder_1_5_1.xfer_format",
            "grinder_1_5_1.publish_freq",
            "grinder_1_5_1.multi_topic",
            "grinder_1_5_1.frame_id",
            // 雷达硬件设置（MID360_config.json）
            "grinder_1_5_2.lidar_type",
            "grinder_1_5_2.lidar_topic",
            "grinder_1_5_2.lidar_ip",
            "grinder_1_5_2.pcl_data_type",
            "grinder_1_5_2.pattern_mode",
            "grinder_1_5_2.extrinsic_roll",
            "grinder_1_5_2.extrinsic_pitch",
            "grinder_1_5_2.extrinsic_yaw",
            "grinder_1_5_2.extrinsic_x",
            "grinder_1_5_2.extrinsic_y",
            "grinder_1_5_2.extrinsic_z",
            // 雷达网口：仅环境自检按该网口判定（config.yaml 无此键，见 selfcheck._lidar_pinned_iface）
            "grinder_1_5_2.lidar_net_iface",
            // lightning 建图/定位整定（写 config/lightning.yaml，下次建图/重定位生效）
            "grinder_1_5_3.enable_wheel_odom",
            "grinder_1_5_3.point_filter_num",
            "grinder_1_5_3.filter_size_scan",
            "grinder_1_5_3.ivox_grid_resolution",
            "grinder_1_5_3.height_min",
            "grinder_1_5_3.range_max",
            "grinder_1_5_3.loc_range_max",
            "grinder_1_5_3.filter_intensity_min",
            "grinder_1_5_3.force_2d",
            "grinder_1_5_3.with_g2p5",
            "grinder_1_5_3.grid_map_resolution",
            "grinder_1_5_3.esti_floor",
            "grinder_1_5_3.lidar_height",
            "grinder_1_5_3.floor_height",
            "grinder_1_5_3.min_th_floor",
            "grinder_1_5_3.max_th_floor",
            "grinder_1_5_3.auto_corridor_enabled",
            "grinder_1_5_3.auto_corridor_degeneracy_threshold",
            "grinder_1_5_3.auto_corridor_trigger_frames",
            "grinder_1_5_3.auto_corridor_release_frames",
            "grinder_1_5_3.auto_corridor_longitudinal_weight",
            "grinder_1_5_3.auto_corridor_lateral_weight",
            "grinder_1_5_3.grid_search_angle_range",
            "grinder_1_5_3.grid_search_angle_step",
            "grinder_1_5_3.lidar_loc_odom_th",
            "grinder_1_5_3.min_init_confidence",
            "grinder_1_5_3.update_err_h",
            "grinder_1_5_3.update_err_v",
            "grinder_1_5_3.update_lidar_loc_score",
            "grinder_1_5_3.dr_pos_noise",
            "grinder_1_5_3.lidar_loc_ang_noise",
            "grinder_1_5_3.lidar_loc_outlier_th",
            "grinder_1_5_3.lidar_loc_pos_noise",
            // 行走控制整定（path_follower → params/path_follower.yaml）
            "grinder_1_6_1.kp_heading",
            "grinder_1_6_1.kd_heading",
            "grinder_1_6_1.ki_heading",
            "grinder_1_6_1.ki_limit",
            "grinder_1_6_1.kp_lateral",
            "grinder_1_6_1.crab_deg",
            "grinder_1_6_1.curv_deg_per_m",
            "grinder_1_6_1.deadband_deg",
            "grinder_1_6_1.cross_deadband",
            "grinder_1_6_1.d_filter_tau",
            "grinder_1_6_1.cross_filter_tau",
            "grinder_1_6_1.cross_filter_dist_m",
            "grinder_1_6_1.pose_step_max_m",
            "grinder_1_6_1.pose_hold_max_s",
            "grinder_1_6_1.turn_decel_dist_m",
            "grinder_1_6_1.turn_decel_min_scale",
            "grinder_1_6_1.correct_max_angular",
            "grinder_1_6_1.angular_slew",
            "grinder_1_6_1.go_to_start_dist_m",
            "grinder_1_6_1.realign_deg",
            "grinder_1_6_1.turn_exit_deg",
            "grinder_1_6_1.turn_adjust_angular",
            "grinder_1_6_1.turn_adjust_speed_scale",
            "grinder_1_6_1.turn_adjust_max_dist_m",
            "grinder_1_6_1.turn_adjust_exit_deg",
            // 覆盖规划参数（segment_planner → params/segment_planner.yaml）
            "grinder_1_6_2.path_point_density",
            "grinder_1_6_2.segment_reach_threshold",
            "grinder_1_6_2.approach_min_dist_m",
            "grinder_1_6_2.short_run_ratio",
            "grinder_1_6_2.region_edge_margin",
            // 雷达倾斜矫正（lidar_tilt_correction → params/lidar_tilt_correction.yaml）
            "grinder_1_6_3.pitch_alpha",
            "grinder_1_6_3.lidar_x",
            "grinder_1_6_3.lidar_y",
            "grinder_1_6_3.lidar_z",
            "grinder_1_6_4.ema_tau",
            "grinder_1_6_4.z_ema_tau",
            "grinder_1_6_4.jump_release_rate",
            "grinder_1_6_4.corr_ramp_rate",
            "grinder_1_6_3.level_pitch_deg",
            "grinder_1_6_3.tilted_pitch_deg",
            "grinder_1_6_3.pitch_threshold_deg",
            "grinder_1_6_3.hysteresis_deg"
        )
    }
}
