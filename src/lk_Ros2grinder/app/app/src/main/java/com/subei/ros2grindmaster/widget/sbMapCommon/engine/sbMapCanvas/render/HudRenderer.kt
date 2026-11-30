package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.render

/**
 * HUD 渲染 — 当前无 Canvas 绘制内容（占位）。
 *
 * 原 2D 状态指示器、比例尺、长/宽/面积已全部迁移为 XML 视图
 * （见 [com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.container.SbMapCanvas3dContainer]），
 * 锁定状态改由底部工具条按钮图标表示。保留本类仅作为渲染器主题刷新调用链的入口。
 */
internal class HudRenderer {

    /** 主题刷新入口（当前无 Canvas HUD 内容，保留空实现以维持调用链） */
    fun refreshPaintsFromTheme() {
        // 预留：后续 HUD 内容如接入主题色在此刷新
    }
}
