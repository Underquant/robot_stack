package com.subei.ros2grindmaster.widget.sbMapCommon.ui

import android.content.Context
import android.util.AttributeSet
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors

/**
 * Business theme adapter over the shared ``com.subei.sbmap`` crosshair.
 *
 * Drawing, DPI handling and color state stay in Common.  The existing package
 * name is kept because map containers and layouts already reference it.
 */
class SbMapCrosshairView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0,
) : com.subei.sbmap.SbMapCrosshairView(context, attrs, defStyleAttr) {

    fun applyTheme(theme: SbThemeColors) {
        setColors(theme.pickCrosshairLine, theme.pickCrosshairDot)
    }
}
