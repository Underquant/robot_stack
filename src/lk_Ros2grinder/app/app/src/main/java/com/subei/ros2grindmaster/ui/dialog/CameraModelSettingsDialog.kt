package com.subei.ros2grindmaster.ui.dialog

import android.app.Dialog
import android.content.Context
import android.content.res.ColorStateList
import android.graphics.Typeface
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.SeekBar
import android.widget.TextView
import android.widget.Toast
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.data.model.CameraClassInfo
import com.subei.ros2grindmaster.data.model.CameraModelProfileInfo
import com.subei.ros2grindmaster.data.model.CameraRecognitionTypeInfo
import com.subei.ros2grindmaster.data.model.CameraSettingsData
import com.subei.ros2grindmaster.network.api.ApiClient
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.dialog.common.animateDialogIn
import com.subei.ros2grindmaster.widget.dialog.common.configureDialogWindow
import com.subei.sbtools.commonUi.SbSelectableButtonGroup
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import com.subei.ros2grindmaster.widget.util.themeAttrColor
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.launch
import java.util.Locale

/**
 * 单页式视觉设置：模型、识别方式、类别与参数同屏，类别不再经二级弹窗选择。
 * 推理和模型存储仍在工控机，平板只负责编辑配置。
 */
object CameraModelSettingsDialog {

    fun show(
        context: Context,
        api: ApiClient,
        scope: CoroutineScope,
        onSaved: () -> Unit,
    ) {
        scope.launch {
            when (val result = api.fetchCameraSettings()) {
                is ApiResult.Error -> Toast.makeText(
                    context,
                    context.getString(R.string.camera_models_load_failed) +
                        ": " + result.message,
                    Toast.LENGTH_LONG,
                ).show()
                is ApiResult.Success -> showLoaded(
                    context,
                    api,
                    scope,
                    result.data,
                    onSaved,
                )
            }
        }
    }

    private fun showLoaded(
        context: Context,
        api: ApiClient,
        scope: CoroutineScope,
        initial: CameraSettingsData,
        onSaved: () -> Unit,
    ) {
        val density = context.resources.displayMetrics.density
        fun dp(value: Int) = (value * density).toInt()

        val profiles = initial.modelProfiles.ifEmpty {
            listOf(
                CameraModelProfileInfo(
                    key = "coco80",
                    label = "YOLO26n COCO-80（通用）",
                    classes = initial.availableClasses,
                ),
                CameraModelProfileInfo(
                    key = "blueberry_v1",
                    label = "YOLOv7-tiny 蓝莓成熟度（3 类）",
                    classes = listOf(
                        CameraClassInfo("Unripe", "未成熟蓝莓"),
                        CameraClassInfo("Pint", "半成熟蓝莓"),
                        CameraClassInfo("Ripe", "成熟蓝莓"),
                    ),
                ),
            )
        }
        val recognitionTypes = initial.recognitionTypes.ifEmpty {
            listOf(
                CameraRecognitionTypeInfo("detect", "仅目标检测"),
                CameraRecognitionTypeInfo("detect_distance", "目标检测 + 深度测距"),
            )
        }
        var activeProfileIndex = profiles.indexOfFirst {
            it.key == initial.recognition.modelProfile
        }.coerceAtLeast(0)
        var availableClasses = profiles[activeProfileIndex].classes
            .ifEmpty { initial.availableClasses }
        val selectedClasses = initial.recognition.objectClasses
            .filter { key -> availableClasses.any { it.key == key } }
            .toMutableSet()

        val capabilityKeys = listOf("ocr_enabled", "codes_enabled", "objects_enabled")
        val capabilityLabels = mapOf(
            "ocr_enabled" to context.getString(R.string.camera_models_switch_ocr),
            "codes_enabled" to context.getString(R.string.camera_models_switch_codes),
            "objects_enabled" to context.getString(R.string.camera_models_switch_objects),
        )
        val capabilityGroup = SbSelectableButtonGroup(context).apply {
            setOptions(
                options = capabilityKeys.map {
                    SbSelectableButtonGroup.Option(it, capabilityLabels.getValue(it))
                },
                selectedKeys = buildSet {
                    if (initial.recognition.ocrEnabled) add("ocr_enabled")
                    if (initial.recognition.codesEnabled) add("codes_enabled")
                    if (initial.recognition.objectsEnabled) add("objects_enabled")
                },
                mode = SbSelectableButtonGroup.SelectionMode.MULTIPLE,
                columnCount = 3,
                itemHeight = 48,
                textSize = 11f,
            )
        }

        val confidenceBar = SeekBar(context).apply {
            max = 75
            progress = ((initial.recognition.confidenceThreshold * 100f).toInt() - 20)
                .coerceIn(0, max)
            tintWithTheme(context)
        }
        val intervalBar = SeekBar(context).apply {
            max = 95
            progress = ((initial.recognition.recognitionIntervalSeconds * 10f).toInt() - 5)
                .coerceIn(0, max)
            tintWithTheme(context)
        }
        val ocrConfidenceBar = SeekBar(context).apply {
            max = 65
            progress = (initial.recognition.ocrConfidence.toInt() - 30).coerceIn(0, max)
            tintWithTheme(context)
        }
        val confidenceValue = valueText(context, ::dp)
        val intervalValue = valueText(context, ::dp)
        val ocrConfidenceValue = valueText(context, ::dp)
        fun updateValues() {
            confidenceValue.text = String.format(
                Locale.US,
                "%.2f",
                0.20f + confidenceBar.progress / 100f,
            )
            intervalValue.text = String.format(
                Locale.US,
                "%.1f s",
                0.5f + intervalBar.progress / 10f,
            )
            ocrConfidenceValue.text = "${30 + ocrConfidenceBar.progress}%"
        }
        confidenceBar.setOnSeekBarChangeListener(simpleSeekListener(::updateValues))
        intervalBar.setOnSeekBarChangeListener(simpleSeekListener(::updateValues))
        ocrConfidenceBar.setOnSeekBarChangeListener(simpleSeekListener(::updateValues))
        updateValues()

        val classSummary = TextView(context).apply {
            setTextColor(context.themeAttrColor(R.attr.sb_text_secondary))
            textSize = 12f
            setPadding(0, dp(2), 0, dp(6))
        }
        val classGroup = SbSelectableButtonGroup(context).apply {
            setPadding(dp(8), dp(8), dp(8), dp(8))
            setOnSelectionChanged { keys ->
                selectedClasses.clear()
                selectedClasses.addAll(keys)
                classSummary.text = context.getString(
                    R.string.camera_models_classes_selected,
                    selectedClasses.size,
                    availableClasses.size,
                )
            }
        }
        val classScroll = ScrollView(context).apply {
            setBackgroundResource(R.drawable.bg_setting_card)
            isFillViewport = false
            addView(
                classGroup,
                ViewGroup.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT,
                ),
            )
            layoutParams = LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                dp(386),
            )
        }

        fun renderClasses() {
            val columns = if (context.resources.configuration.screenWidthDp >= 720) 3 else 2
            classGroup.setOptions(
                options = availableClasses.map {
                    SbSelectableButtonGroup.Option(it.key, it.label)
                },
                selectedKeys = selectedClasses,
                mode = SbSelectableButtonGroup.SelectionMode.MULTIPLE,
                columnCount = columns,
                itemHeight = 42,
                textSize = 11f,
            )
            classSummary.text = context.getString(
                R.string.camera_models_classes_selected,
                selectedClasses.size,
                availableClasses.size,
            )
        }

        val modelSelector = selectorField(
            context = context,
            dp = ::dp,
            title = context.getString(R.string.camera_models_model_profile),
            labels = profiles.map { it.label },
            initialIndex = activeProfileIndex,
        ) { index ->
            if (index == activeProfileIndex) return@selectorField
            activeProfileIndex = index
            availableClasses = profiles[index].classes
            selectedClasses.clear()
            selectedClasses.addAll(availableClasses.map { it.key })
            renderClasses()
        }

        val activeTypeIndex = recognitionTypes.indexOfFirst {
            it.key == initial.recognition.recognitionType
        }.coerceAtLeast(0)
        val typeSelector = SbSelectableButtonGroup(context).apply {
            setOptions(
                options = recognitionTypes.map {
                    SbSelectableButtonGroup.Option(it.key, it.label)
                },
                selectedKeys = setOf(recognitionTypes[activeTypeIndex].key),
                mode = SbSelectableButtonGroup.SelectionMode.SINGLE,
                columnCount = recognitionTypes.size,
                itemHeight = 48,
                textSize = 12f,
            )
        }

        val content = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(dp(20), dp(4), dp(20), dp(4))
        }
        val leftColumn = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
        }
        val rightColumn = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(18), 0, 0, 0)
        }
        content.addView(
            leftColumn,
            LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f),
        )
        content.addView(
            rightColumn,
            LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1.06f),
        )

        leftColumn.addView(
            sectionTitle(
                context,
                ::dp,
                context.getString(R.string.camera_models_model_profile),
            )
        )
        leftColumn.addView(modelSelector.view)
        leftColumn.addView(
            sectionTitle(
                context,
                ::dp,
                context.getString(R.string.camera_models_recognition_type),
            )
        )
        leftColumn.addView(typeSelector)
        leftColumn.addView(
            sectionTitle(
                context,
                ::dp,
                context.getString(R.string.camera_models_capabilities),
            )
        )
        leftColumn.addView(capabilityGroup)
        addSliderRow(
            context, ::dp, leftColumn,
            context.getString(R.string.camera_models_confidence),
            confidenceBar,
            confidenceValue,
        )
        addSliderRow(
            context, ::dp, leftColumn,
            context.getString(R.string.camera_models_interval),
            intervalBar,
            intervalValue,
        )
        addSliderRow(
            context, ::dp, leftColumn,
            context.getString(R.string.camera_models_ocr_confidence),
            ocrConfidenceBar,
            ocrConfidenceValue,
        )

        rightColumn.addView(
            sectionTitle(
                context,
                ::dp,
                context.getString(R.string.camera_models_classes),
            )
        )
        rightColumn.addView(classSummary)
        rightColumn.addView(classScroll)
        rightColumn.addView(
            TextView(context).apply {
                setText(R.string.camera_models_auto_download)
                textSize = 12f
                setTextColor(context.themeAttrColor(R.attr.sb_text_secondary))
                setPadding(0, dp(10), 0, 0)
            }
        )

        val scroll = ScrollView(context).apply {
            addView(
                content,
                ViewGroup.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT,
                ),
            )
        }
        renderClasses()
        val dialogWidth = (context.resources.displayMetrics.widthPixels * 0.74f).toInt()
        CommonDialog.show(context) {
            title = context.getString(R.string.camera_models_title)
            subtitle = context.getString(R.string.camera_models_title_hint)
            this.content = scroll
            widthOverride = dialogWidth
            confirmText = context.getString(R.string.camera_models_save)
            confirmColor = context.themeAttrColor(R.attr.sb_accent_cyan)
            onConfirm = {
                scope.launch {
                    val values = linkedMapOf<String, Any>()
                    capabilityKeys.forEach { key ->
                        values[key] = key in capabilityGroup.selectedKeys()
                    }
                    values["model_profile"] = profiles[modelSelector.index()].key
                    values["recognition_type"] =
                        typeSelector.selectedKeys().firstOrNull()
                            ?: recognitionTypes[activeTypeIndex].key
                    values["object_classes"] = selectedClasses.toList()
                    values["confidence_threshold"] =
                        0.20f + confidenceBar.progress / 100f
                    values["recognition_interval_s"] =
                        0.5f + intervalBar.progress / 10f
                    values["ocr_confidence"] =
                        30 + ocrConfidenceBar.progress
                    when (val result = api.updateCameraSettings(values)) {
                        is ApiResult.Success -> {
                            if (result.data.downloading) {
                                Toast.makeText(
                                    context,
                                    R.string.camera_models_download_started,
                                    Toast.LENGTH_SHORT,
                                ).show()
                            }
                            onSaved()
                            CommonDialog.dismiss()
                        }
                        is ApiResult.Error -> Toast.makeText(
                            context,
                            result.message,
                            Toast.LENGTH_LONG,
                        ).show()
                    }
                }
            }
        }
    }

    private class SelectorField(
        val view: TextView,
        val index: () -> Int,
    )

    private fun selectorField(
        context: Context,
        dp: (Int) -> Int,
        title: String,
        labels: List<String>,
        initialIndex: Int,
        onSelected: (Int) -> Unit = {},
    ): SelectorField {
        var selected = initialIndex.coerceIn(0, labels.lastIndex.coerceAtLeast(0))
        val field = TextView(context).apply {
            textSize = 13f
            gravity = Gravity.CENTER_VERTICAL
            minHeight = dp(48)
            setPadding(dp(12), 0, dp(12), 0)
            setBackgroundResource(R.drawable.bg_setting_card)
            setTextColor(context.themeAttrColor(R.attr.sb_text_primary))
            setCompoundDrawablesWithIntrinsicBounds(
                0,
                0,
                R.drawable.ic_expand_more,
                0,
            )
            compoundDrawablePadding = dp(8)
            isClickable = true
            isFocusable = true
            text = labels.getOrElse(selected) { "" }
            setOnClickListener {
                showSelectorDialog(
                    context = context,
                    dp = dp,
                    title = title,
                    labels = labels,
                    selectedIndex = selected,
                ) { index ->
                    selected = index
                    text = labels[index]
                    onSelected(index)
                }
            }
        }
        return SelectorField(field) { selected }
    }

    private fun showSelectorDialog(
        context: Context,
        dp: (Int) -> Int,
        title: String,
        labels: List<String>,
        selectedIndex: Int,
        onSelected: (Int) -> Unit,
    ) {
        val dialog = Dialog(context, R.style.ThemeOverlay_App_Dialog)
        val cardColor = context.themeAttrColor(R.attr.sb_surface)
        val outlineColor = context.themeAttrColor(R.attr.sb_outline)
        val primaryColor = context.themeAttrColor(R.attr.sb_text_primary)
        val accentColor = context.themeAttrColor(R.attr.sb_accent_cyan)
        val radius = context.resources.getDimension(R.dimen.dialog_corner_radius)
        val root = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            background = roundedRectDrawable(
                cardColor,
                radius,
                outlineColor,
                dp(1),
            )
        }
        root.addView(
            TextView(context).apply {
                text = title
                textSize = 20f
                setTypeface(typeface, Typeface.BOLD)
                setTextColor(primaryColor)
                setPadding(dp(20), dp(18), dp(20), dp(12))
            }
        )
        root.addView(
            View(context).apply {
                setBackgroundColor(outlineColor)
            },
            LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(1)),
        )
        val options = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(12), dp(8), dp(12), dp(8))
        }
        labels.forEachIndexed { index, label ->
            options.addView(
                TextView(context).apply {
                    text = "${if (index == selectedIndex) "●" else "○"}  $label"
                    textSize = 14f
                    gravity = Gravity.CENTER_VERTICAL
                    minHeight = dp(50)
                    setPadding(dp(10), 0, dp(10), 0)
                    setTextColor(if (index == selectedIndex) accentColor else primaryColor)
                    setTypeface(typeface, if (index == selectedIndex) Typeface.BOLD else Typeface.NORMAL)
                    setOnClickListener {
                        if (index != selectedIndex) onSelected(index)
                        dialog.dismiss()
                    }
                },
                LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT,
                ),
            )
        }
        val optionScroll = ScrollView(context).apply {
            addView(
                options,
                ViewGroup.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT,
                ),
            )
        }
        val pickerMaxHeight = minOf(
            (context.resources.displayMetrics.heightPixels * 0.52f).toInt(),
            dp(460),
        )
        val pickerContentHeight = minOf(
            labels.size * dp(50) + dp(16),
            pickerMaxHeight,
        )
        root.addView(
            optionScroll,
            LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                pickerContentHeight,
            ),
        )
        root.addView(
            TextView(context).apply {
                text = context.getString(R.string.camera_models_close)
                textSize = 13f
                gravity = Gravity.CENTER_VERTICAL or Gravity.END
                setTextColor(accentColor)
                setPadding(dp(20), dp(10), dp(20), dp(14))
                setOnClickListener { dialog.dismiss() }
            }
        )
        dialog.setContentView(root)
        configureDialogWindow(
            dialog = dialog,
            context = context,
            dimAmount = 0.45f,
            widthPx = (context.resources.displayMetrics.widthPixels * 0.42f).toInt(),
        )
        dialog.show()
        animateDialogIn(root)
    }

}

private fun SeekBar.tintWithTheme(context: Context) {
    val accent = context.themeAttrColor(R.attr.sb_accent_cyan)
    val track = context.themeAttrColor(R.attr.sb_outline)
    progressTintList = ColorStateList.valueOf(accent)
    thumbTintList = ColorStateList.valueOf(accent)
    progressBackgroundTintList = ColorStateList.valueOf(track)
}

private fun valueText(
    context: Context,
    dp: (Int) -> Int,
): TextView = TextView(context).apply {
    textSize = 12f
    setPadding(dp(8), 0, 0, 0)
    setTextColor(context.themeAttrColor(R.attr.sb_text_secondary))
}

private fun sectionTitle(
    context: Context,
    dp: (Int) -> Int,
    value: String,
): TextView = TextView(context).apply {
    text = value
    textSize = 15f
    setTypeface(typeface, android.graphics.Typeface.BOLD)
    setPadding(0, dp(14), 0, dp(6))
    setTextColor(context.themeAttrColor(R.attr.sb_text_primary))
}

private fun addSliderRow(
    context: Context,
    dp: (Int) -> Int,
    content: LinearLayout,
    title: String,
    bar: SeekBar,
    value: TextView,
) {
    val row = LinearLayout(context).apply {
        orientation = LinearLayout.HORIZONTAL
        setPadding(0, dp(8), 0, 0)
        addView(
            TextView(context).apply {
                text = title
                textSize = 13f
                setTextColor(context.themeAttrColor(R.attr.sb_text_primary))
            },
            LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f),
        )
        addView(value)
    }
    content.addView(row)
    content.addView(bar)
}

private fun simpleSeekListener(onChange: () -> Unit) =
    object : SeekBar.OnSeekBarChangeListener {
        override fun onProgressChanged(
            seekBar: SeekBar?,
            progress: Int,
            fromUser: Boolean,
        ) {
            onChange()
        }

        override fun onStartTrackingTouch(seekBar: SeekBar?) = Unit

        override fun onStopTrackingTouch(seekBar: SeekBar?) = Unit
    }
