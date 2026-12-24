# -*- coding: utf-8 -*-
"""
Commercial Maya 2022 (PySide2) ~ Maya 2027 (PySide6) UI for 3ds Max-Style
Persistent Fluid Motion Trail.

Decoupled from FluidMotionTrailRuntime:
- Closing the panel keeps the trail permanently visible & live-updating by default.
- Reopening / hot-reloading the panel seamlessly re-attaches without clearing trails.
- Editing curves / dragging controllers / Channel Box edits update ONLY the affected
  keyframe span in-place with ZERO trail disappearance or flicker.
"""

from __future__ import annotations

from typing import Optional

import maya.cmds as cmds
import maya.OpenMayaUI as omui

try:
    from PySide6 import QtCore, QtGui, QtWidgets
    from shiboken6 import wrapInstance
except ImportError:
    from PySide2 import QtCore, QtGui, QtWidgets
    from shiboken2 import wrapInstance

from .motion_trail_core import FluidMotionTrailRuntime, get_persistent_runtime

WINDOW_OBJECT_NAME = "FluidMotionTrailProWindow"
WINDOW_TITLE = "3ds Max 风格常驻流畅轨迹 (Maya 2022-2027)"

_WINDOW_INSTANCE: Optional["FluidMotionTrailWindow"] = None


def _maya_main_window() -> Optional[QtWidgets.QWidget]:
    ptr = omui.MQtUtil.mainWindow()
    if ptr is None:
        return None
    return wrapInstance(int(ptr), QtWidgets.QWidget)


def _qt_window_flag():
    return getattr(QtCore.Qt, "Window", None) or QtCore.Qt.WindowType.Window


def _qt_wa_delete():
    return getattr(QtCore.Qt, "WA_DeleteOnClose", None) or QtCore.Qt.WidgetAttribute.WA_DeleteOnClose


class FluidMotionTrailWindow(QtWidgets.QDialog):
    def __init__(self, parent: Optional[QtWidgets.QWidget] = None):
        super().__init__(parent or _maya_main_window())
        self.setObjectName(WINDOW_OBJECT_NAME)
        self.setWindowTitle(WINDOW_TITLE)
        self.setWindowFlags(self.windowFlags() | _qt_window_flag())
        self.setAttribute(_qt_wa_delete())
        self.setMinimumWidth(400)
        self.resize(420, 515)

        self._is_replacing: bool = False
        self.runtime: FluidMotionTrailRuntime = get_persistent_runtime()
        self.engine = self.runtime.engine

        self._fade_choices = [3, 6, 12, 24, 48, 0]

        self._build_ui()
        self._apply_style()
        self._sync_ui_from_runtime()
        self._connect_signals()
        self.runtime.set_ui_listener(self._on_runtime_status)

        # Auto-start only if not already running AND user has an active selection
        if not self.runtime.enabled and self.engine.set_targets_from_selection():
            self.cb_enable.setChecked(True)

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(9)

        # Master Switch Row
        top_row = QtWidgets.QHBoxLayout()
        self.cb_enable = QtWidgets.QCheckBox("开启运动轨迹 (常驻显示)")
        self.cb_enable.setObjectName("MasterSwitch")
        self.lbl_perf = QtWidgets.QLabel("就绪")
        self.lbl_perf.setObjectName("PerfPill")
        top_row.addWidget(self.cb_enable)
        top_row.addStretch()
        top_row.addWidget(self.lbl_perf)
        root.addLayout(top_row)

        # 1. Target Selection
        obj_grp = QtWidgets.QGroupBox("1. 追踪目标（支持多控制器 / 网格 / 蒙皮 / 顶点）")
        obj_v = QtWidgets.QVBoxLayout(obj_grp)
        btn_row = QtWidgets.QHBoxLayout()
        self.btn_set_obj = QtWidgets.QPushButton("追踪当前选中")
        self.btn_auto_sel = QtWidgets.QPushButton("跟随选择 (Auto)")
        self.btn_auto_sel.setCheckable(True)
        self.btn_clear_all = QtWidgets.QPushButton("清除轨迹")
        self.btn_clear_all.setObjectName("DangerBtn")
        self.btn_clear_all.setFixedWidth(74)
        btn_row.addWidget(self.btn_set_obj)
        btn_row.addWidget(self.btn_auto_sel)
        btn_row.addWidget(self.btn_clear_all)
        obj_v.addLayout(btn_row)
        self.lbl_targets = QtWidgets.QLabel("未追踪任何对象")
        self.lbl_targets.setObjectName("MutedLabel")
        self.lbl_targets.setWordWrap(True)
        obj_v.addWidget(self.lbl_targets)
        root.addWidget(obj_grp)

        # 2. 3ds Max Visual Style Controls
        style_grp = QtWidgets.QGroupBox("2. 轨迹样式（3ds Max 风格 · VP2 GPU 绘制）")
        sg = QtWidgets.QGridLayout(style_grp)
        sg.setHorizontalSpacing(8)
        sg.setVerticalSpacing(6)

        sg.addWidget(QtWidgets.QLabel("线条粗细:"), 0, 0)
        self.spin_width = QtWidgets.QDoubleSpinBox()
        self.spin_width.setRange(1.0, 6.0)
        self.spin_width.setSingleStep(0.5)
        self.spin_width.setDecimals(1)
        self.spin_width.setSuffix(" px")
        sg.addWidget(self.spin_width, 0, 1)

        sg.addWidget(QtWidgets.QLabel("前后范围:"), 0, 2)
        self.btn_fade = QtWidgets.QPushButton("±12 帧")
        self.btn_fade.setFixedWidth(74)
        sg.addWidget(self.btn_fade, 0, 3)

        self.cb_frame_dots = QtWidgets.QCheckBox("每帧空心圆点 (Spacing)")
        self.cb_key_x = QtWidgets.QCheckBox("关键帧白色 × 标记")
        sg.addWidget(self.cb_frame_dots, 1, 0, 1, 2)
        sg.addWidget(self.cb_key_x, 1, 2, 1, 2)

        self.cb_key_labels = QtWidgets.QCheckBox("显示关键帧帧号 (真实帧号)")
        self.cb_xray = QtWidgets.QCheckBox("穿透最前 (X-Ray)")
        sg.addWidget(self.cb_key_labels, 2, 0, 1, 2)
        sg.addWidget(self.cb_xray, 2, 2, 1, 2)

        self.cb_alpha_fade = QtWidgets.QCheckBox("边缘渐隐透明")
        self.btn_pre_col = QtWidgets.QPushButton("前段色")
        self.btn_post_col = QtWidgets.QPushButton("后段色")
        self.btn_reset_col = QtWidgets.QPushButton("Max默认")
        self.btn_reset_col.setFixedWidth(64)
        col_row = QtWidgets.QHBoxLayout()
        col_row.addWidget(self.cb_alpha_fade)
        col_row.addStretch()
        col_row.addWidget(self.btn_pre_col)
        col_row.addWidget(self.btn_post_col)
        col_row.addWidget(self.btn_reset_col)
        sg.addLayout(col_row, 3, 0, 1, 4)
        root.addWidget(style_grp)

        # 3. Incremental Refresh, Persistence & Camera Space
        upd_grp = QtWidgets.QGroupBox("3. 局部增量刷新、常驻与参考空间")
        ug = QtWidgets.QGridLayout(upd_grp)
        ug.setHorizontalSpacing(8)
        ug.setVerticalSpacing(6)

        self.cb_auto_update = QtWidgets.QCheckBox("局部增量自动刷新 (无闪不消失)")
        self.btn_manual_update = QtWidgets.QPushButton("强制全刷")
        self.btn_manual_update.setFixedWidth(74)
        ug.addWidget(self.cb_auto_update, 0, 0, 1, 3)
        ug.addWidget(self.btn_manual_update, 0, 3)

        self.cb_persist = QtWidgets.QCheckBox("关闭面板后继续常驻视口（推荐）")
        ug.addWidget(self.cb_persist, 1, 0, 1, 4)

        ug.addWidget(QtWidgets.QLabel("分帧预算:"), 2, 0)
        self.combo_budget = QtWidgets.QComboBox()
        self.combo_budget.addItem("丝滑优先 (8 ms/帧)", 8.0)
        self.combo_budget.addItem("均衡流畅 (12 ms/帧)", 12.0)
        self.combo_budget.addItem("极速刷满 (28 ms/帧)", 28.0)
        ug.addWidget(self.combo_budget, 2, 1, 1, 3)

        ug.addWidget(QtWidgets.QLabel("参考空间:"), 3, 0)
        self.combo_camera = QtWidgets.QComboBox()
        self.btn_refresh_cam = QtWidgets.QPushButton("刷新")
        self.btn_refresh_cam.setFixedWidth(54)
        ug.addWidget(self.combo_camera, 3, 1, 1, 2)
        ug.addWidget(self.btn_refresh_cam, 3, 3)
        root.addWidget(upd_grp)

        self.status_bar = QtWidgets.QLabel("提示：修改曲线/拖拽/通道盒数值均原地刷新受影响片段，保存场景零残留。")
        self.status_bar.setObjectName("StatusBar")
        root.addWidget(self.status_bar)

    def _apply_style(self) -> None:
        self.setStyleSheet(
            """
            QDialog { background-color: #2b2b2b; color: #e6e6e6; font-size: 12px; }
            QCheckBox#MasterSwitch { font-size: 13px; font-weight: bold; color: #ffffff; }
            QLabel#PerfPill {
                background-color: #263238; color: #80cbc4;
                border: 1px solid #37474f; border-radius: 9px;
                padding: 2px 8px; font-size: 11px;
            }
            QLabel#MutedLabel { color: #b0bec5; font-size: 11px; }
            QLabel#StatusBar { color: #90caf9; font-size: 11px; padding-top: 2px; }
            QGroupBox {
                border: 1px solid #444444; border-radius: 6px;
                margin-top: 8px; padding: 8px; font-weight: bold; color: #cfd8dc;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
            QPushButton {
                background-color: #3c3f41; border: 1px solid #555555;
                border-radius: 4px; padding: 4px 10px; color: #f0f0f0;
            }
            QPushButton:hover { background-color: #4b4f52; }
            QPushButton:checked { background-color: #2d74da; border-color: #539bf5; color: #ffffff; }
            QPushButton#DangerBtn { background-color: #5c2b2b; border-color: #824040; }
            QPushButton#DangerBtn:hover { background-color: #743535; }
            """
        )

    def _sync_ui_from_runtime(self) -> None:
        """Populate every UI control from the persistent runtime singleton."""
        e = self.engine
        self.cb_enable.setChecked(self.runtime.enabled)
        self.btn_auto_sel.setChecked(self.runtime.auto_select)
        self.cb_auto_update.setChecked(self.runtime.auto_update)
        self.cb_persist.setChecked(self.runtime.persist_on_close)

        self.spin_width.setValue(float(e.line_width))
        self.cb_frame_dots.setChecked(bool(e.show_frame_dots))
        self.cb_key_x.setChecked(bool(e.show_key_x))
        self.cb_key_labels.setChecked(bool(e.show_key_labels))
        self.cb_xray.setChecked(bool(e.xray))
        self.cb_alpha_fade.setChecked(bool(e.alpha_fade))

        self.btn_fade.setText("全部" if e.fade_frames == 0 else f"±{e.fade_frames} 帧")
        self._update_color_swatches()

        best_idx = 1
        for i in range(self.combo_budget.count()):
            if abs(float(self.combo_budget.itemData(i)) - float(e.budget_ms)) < 1.0:
                best_idx = i
                break
        self.combo_budget.setCurrentIndex(best_idx)

        self._refresh_cameras()
        self._refresh_target_label()
        self._set_controls_enabled(self.runtime.enabled)
        self.lbl_perf.setText("常驻 · 已同步" if self.runtime.enabled else "已关闭")

    def _refresh_target_label(self) -> None:
        if not self.runtime.enabled or not self.engine.tracked_sources:
            self.lbl_targets.setText("未追踪任何对象")
            return
        short_names = [s.split("|")[-1] for s in self.engine.tracked_sources]
        self.lbl_targets.setText(
            f"常驻追踪 ({len(short_names)}): " + ", ".join(short_names[:4]) + (" ..." if len(short_names) > 4 else "")
        )

    def _update_color_swatches(self) -> None:
        pr, pg, pb = [int(c * 255) for c in self.engine.pre_color]
        qr, qg, qb = [int(c * 255) for c in self.engine.post_color]
        self.btn_pre_col.setStyleSheet(
            f"background-color: rgb({pr},{pg},{pb}); color: #111; font-weight: bold; border: 1px solid #666;"
        )
        self.btn_post_col.setStyleSheet(
            f"background-color: rgb({qr},{qg},{qb}); color: #fff; font-weight: bold; border: 1px solid #666;"
        )

    def _connect_signals(self) -> None:
        self.cb_enable.toggled.connect(self._on_toggle_enable)
        self.btn_set_obj.clicked.connect(self._on_set_objects)
        self.btn_auto_sel.toggled.connect(self._on_toggle_auto_select)
        self.btn_clear_all.clicked.connect(self._on_clear_all)

        self.cb_auto_update.toggled.connect(self._on_toggle_auto_update)
        self.cb_persist.toggled.connect(self._on_toggle_persist)
        self.btn_manual_update.clicked.connect(self._on_manual_refresh)
        self.combo_budget.currentIndexChanged.connect(self._on_budget_changed)

        self.spin_width.valueChanged.connect(self._on_style_changed)
        self.btn_fade.clicked.connect(self._on_cycle_fade)
        self.cb_frame_dots.toggled.connect(self._on_style_changed)
        self.cb_key_x.toggled.connect(self._on_style_changed)
        self.cb_key_labels.toggled.connect(self._on_style_changed)
        self.cb_xray.toggled.connect(self._on_style_changed)
        self.cb_alpha_fade.toggled.connect(self._on_style_changed)
        self.btn_pre_col.clicked.connect(self._on_pick_pre_color)
        self.btn_post_col.clicked.connect(self._on_pick_post_color)
        self.btn_reset_col.clicked.connect(self._on_reset_colors)

        self.combo_camera.currentIndexChanged.connect(self._on_camera_changed)
        self.btn_refresh_cam.clicked.connect(self._refresh_cameras)

    def _set_controls_enabled(self, enabled: bool) -> None:
        # Note: btn_set_obj stays ALWAYS enabled so the user can pick new objects & auto-start!
        self.btn_set_obj.setEnabled(True)
        for w in (
            self.btn_auto_sel,
            self.btn_clear_all,
            self.cb_auto_update,
            self.btn_manual_update,
            self.combo_budget,
            self.spin_width,
            self.btn_fade,
            self.cb_frame_dots,
            self.cb_key_x,
            self.cb_key_labels,
            self.cb_xray,
            self.cb_alpha_fade,
            self.btn_pre_col,
            self.btn_post_col,
            self.btn_reset_col,
            self.combo_camera,
            self.btn_refresh_cam,
        ):
            w.setEnabled(enabled)

    # ------------------------------------------------------------------
    # Runtime Callback & Event Handlers
    # ------------------------------------------------------------------

    def _on_runtime_status(self, pill: str, status: str) -> None:
        self.lbl_perf.setText(pill)
        if status:
            self.status_bar.setText(status)
        self._refresh_target_label()
        if not self.runtime.enabled and self.cb_enable.isChecked():
            self.cb_enable.blockSignals(True)
            self.cb_enable.setChecked(False)
            self.cb_enable.blockSignals(False)
            self._set_controls_enabled(False)

    def _on_toggle_enable(self, checked: bool) -> None:
        if checked:
            # Prefer current Maya selection when turning ON from off-state;
            # otherwise fall back to still-existing previously tracked targets.
            has_sel = bool(self.engine.set_targets_from_selection())
            if not has_sel:
                valid_prev = [o for o in self.engine.tracked_sources if cmds.objExists(o)]
                self.engine.tracked_sources = valid_prev
                if not valid_prev:
                    self.cb_enable.blockSignals(True)
                    self.cb_enable.setChecked(False)
                    self.cb_enable.blockSignals(False)
                    self.status_bar.setText("请先在场景中选中至少一个控制器、模型或顶点！")
                    self._set_controls_enabled(False)
                    return

            if self.runtime.start_or_rebuild():
                self._set_controls_enabled(True)
                self._refresh_target_label()
                self.status_bar.setText("常驻轨迹已开启：编辑曲线/动作仅局部无闪刷新，关闭面板仍保持显示。")
            else:
                self.cb_enable.blockSignals(True)
                self.cb_enable.setChecked(False)
                self.cb_enable.blockSignals(False)
                self._set_controls_enabled(False)
                self._refresh_target_label()
        else:
            self.runtime.disable_and_clear()
            self._set_controls_enabled(False)
            self._refresh_target_label()

    def _on_clear_all(self) -> None:
        self.cb_enable.setChecked(False)

    def _on_set_objects(self) -> None:
        if not self.engine.set_targets_from_selection():
            self.status_bar.setText("请先在场景中选中要追踪的对象！")
            return
        if not self.runtime.enabled:
            self.cb_enable.blockSignals(True)
            self.cb_enable.setChecked(True)
            self.cb_enable.blockSignals(False)
            self._set_controls_enabled(True)
        if self.runtime.start_or_rebuild():
            self._refresh_target_label()
            self.status_bar.setText("已切换追踪目标，常驻轨迹局部无闪同步中。")
        else:
            self.cb_enable.blockSignals(True)
            self.cb_enable.setChecked(False)
            self.cb_enable.blockSignals(False)
            self._set_controls_enabled(False)

    def _on_toggle_auto_select(self, checked: bool) -> None:
        self.runtime.auto_select = bool(checked)
        self.runtime.install_jobs()
        if checked and self.runtime.enabled:
            if self.engine.set_targets_from_selection():
                self.runtime.start_or_rebuild()
                self._refresh_target_label()

    def _on_toggle_auto_update(self, checked: bool) -> None:
        self.runtime.auto_update = bool(checked)
        self.runtime.install_jobs()

    def _on_toggle_persist(self, checked: bool) -> None:
        self.runtime.persist_on_close = bool(checked)

    def _on_manual_refresh(self) -> None:
        self.runtime.trigger_manual_refresh(full_range=(self.engine.fade_frames == 0))
        self.status_bar.setText("已触发全量就地校准刷新（无闪不消失）。")

    def _on_budget_changed(self) -> None:
        val = self.combo_budget.currentData()
        if val is not None:
            self.engine.budget_ms = float(val)

    def _on_cycle_fade(self) -> None:
        cur = self.engine.fade_frames
        try:
            idx = (self._fade_choices.index(cur) + 1) % len(self._fade_choices)
        except ValueError:
            idx = 2
        val = self._fade_choices[idx]
        self.engine.fade_frames = val
        self.btn_fade.setText("全部" if val == 0 else f"±{val} 帧")
        self.engine.apply_styles_all()
        if self.runtime.enabled:
            self.runtime.ensure_visible_frames_filled()

    def _on_style_changed(self) -> None:
        self.engine.line_width = float(self.spin_width.value())
        self.engine.show_frame_dots = self.cb_frame_dots.isChecked()
        self.engine.show_key_x = self.cb_key_x.isChecked()
        self.engine.show_key_labels = self.cb_key_labels.isChecked()
        self.engine.xray = self.cb_xray.isChecked()
        self.engine.alpha_fade = self.cb_alpha_fade.isChecked()
        self.engine.apply_styles_all()

    def _on_pick_pre_color(self) -> None:
        col = QtWidgets.QColorDialog.getColor(parent=self, title="选择前段（过去帧）颜色")
        if col.isValid():
            self.engine.pre_color = (col.redF(), col.greenF(), col.blueF())
            self._update_color_swatches()
            self.engine.apply_styles_all()

    def _on_pick_post_color(self) -> None:
        col = QtWidgets.QColorDialog.getColor(parent=self, title="选择后段（未来帧）颜色")
        if col.isValid():
            self.engine.post_color = (col.redF(), col.greenF(), col.blueF())
            self._update_color_swatches()
            self.engine.apply_styles_all()

    def _on_reset_colors(self) -> None:
        self.engine.pre_color = (0.18, 0.90, 0.25)
        self.engine.post_color = (0.95, 0.20, 0.20)
        self._update_color_swatches()
        self.engine.apply_styles_all()

    def _refresh_cameras(self) -> None:
        cur_cam = self.engine.reference_camera or "world"
        self.combo_camera.blockSignals(True)
        self.combo_camera.clear()
        self.combo_camera.addItem("世界空间 (World)", "world")
        for cam_shape in cmds.ls(type="camera") or []:
            pars = cmds.listRelatives(cam_shape, parent=True, fullPath=False) or []
            if pars:
                cam_xf = pars[0]
                self.combo_camera.addItem(f"相机: {cam_xf}", cam_xf)
        idx = self.combo_camera.findData(cur_cam)
        self.combo_camera.setCurrentIndex(idx if idx >= 0 else 0)
        self.combo_camera.blockSignals(False)

    def _on_camera_changed(self) -> None:
        cam = str(self.combo_camera.currentData() or "world")
        self.engine.set_reference_camera(cam)
        if self.runtime.enabled and cam != "world":
            # Only need to sample camera matrices when entering camera space
            self.runtime.trigger_manual_refresh()

    def closeEvent(self, event) -> None:
        # Detach UI callback cleanly; keep persistent trail running unless user closed panel with persist OFF!
        self.runtime.set_ui_listener(None)
        if not self._is_replacing and not self.runtime.persist_on_close:
            self.runtime.disable_and_clear()
        super().closeEvent(event)


def show() -> FluidMotionTrailWindow:
    global _WINDOW_INSTANCE
    for w in QtWidgets.QApplication.topLevelWidgets():
        if w.objectName() == WINDOW_OBJECT_NAME:
            # Mark as replacing so reopening/hot-reloading NEVER kills an active trail
            w._is_replacing = True
            if hasattr(w, "runtime"):
                w.runtime.set_ui_listener(None)
            w.close()
            w.deleteLater()
    win = FluidMotionTrailWindow(parent=_maya_main_window())
    win.show()
    win.raise_()
    win.activateWindow()
    _WINDOW_INSTANCE = win
    return win
