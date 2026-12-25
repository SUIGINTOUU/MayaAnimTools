# -*- coding: utf-8 -*-
"""
PySide6 / PySide2 UI for the Maya 2027 LZ_RIG IK-to-FK Keyframes-Only Baker.
"""

from __future__ import annotations

import traceback
from typing import Dict, List, Optional

import maya.cmds as cmds
import maya.OpenMayaUI as omui

try:
    from PySide6 import QtCore, QtGui, QtWidgets
    from shiboken6 import wrapInstance
except ImportError:  # Fallback for older Maya versions
    from PySide2 import QtCore, QtGui, QtWidgets
    from shiboken2 import wrapInstance

from . import generic_rig_discovery, lz_rig_adapter as adapter, rig_profiles

WINDOW_OBJECT_NAME = "LZ_IK2FK_KeyframesOnly_Window"
WINDOW_TITLE = "Maya IK ⇄ FK 关键帧烘焙与快捷切换工具 (2022–2027)"

_WINDOW_INSTANCE: Optional["LZIkToFkWindow"] = None


def _maya_main_window() -> Optional[QtWidgets.QWidget]:
    ptr = omui.MQtUtil.mainWindow()
    if ptr is None:
        return None
    return wrapInstance(int(ptr), QtWidgets.QWidget)


def _qt_window_flag():
    return getattr(QtCore.Qt, "Window", None) or QtCore.Qt.WindowType.Window


def _qt_align_right():
    return getattr(QtCore.Qt, "AlignRight", None) or QtCore.Qt.AlignmentFlag.AlignRight


def _qt_align_vcenter():
    return getattr(QtCore.Qt, "AlignVCenter", None) or QtCore.Qt.AlignmentFlag.AlignVCenter


class LZIkToFkWindow(QtWidgets.QDialog):
    def __init__(self, parent: Optional[QtWidgets.QWidget] = None):
        super().__init__(parent)
        self.setObjectName(WINDOW_OBJECT_NAME)
        self.setWindowTitle(WINDOW_TITLE)
        self.setWindowFlags(self.windowFlags() | _qt_window_flag())
        self.setMinimumWidth(520)
        self.resize(560, 760)

        self._limb_checks: Dict[str, QtWidgets.QCheckBox] = {}
        self._limb_status_labels: Dict[str, QtWidgets.QLabel] = {}
        self._limb_switch_spins: Dict[str, QtWidgets.QDoubleSpinBox] = {}
        self._limb_btn_ik: Dict[str, QtWidgets.QPushButton] = {}
        self._limb_btn_fk: Dict[str, QtWidgets.QPushButton] = {}
        self._limb_btn_sel: Dict[str, QtWidgets.QPushButton] = {}

        self._build_ui()
        self._apply_style()
        self._connect_signals()
        self.refresh_scene_state()

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(10)

        # Header + Direction Switch
        header_row = QtWidgets.QHBoxLayout()
        title_col = QtWidgets.QVBoxLayout()
        header = QtWidgets.QLabel("IK ⇄ FK 仅关键帧保真烘焙工具")
        header.setObjectName("HeaderTitle")
        subtitle = QtWidgets.QLabel("支持 LZ_RIG / AdvancedSkeleton / mGear / 通用绑定 · 单帧纯净 K 帧 · 快捷数值开关")
        subtitle.setObjectName("HeaderSub")
        title_col.addWidget(header)
        title_col.addWidget(subtitle)
        header_row.addLayout(title_col, 1)

        dir_box = QtWidgets.QWidget()
        dir_lay = QtWidgets.QHBoxLayout(dir_box)
        dir_lay.setContentsMargins(0, 0, 0, 0)
        dir_lay.setSpacing(6)
        self.rb_dir_ik2fk = QtWidgets.QRadioButton("IK → FK")
        self.rb_dir_fk2ik = QtWidgets.QRadioButton("FK → IK")
        self.rb_dir_ik2fk.setChecked(True)
        self.rb_dir_ik2fk.setToolTip("将 IK 动画（或当前驱动骨）精确转换为稀疏 FK 关键帧")
        self.rb_dir_fk2ik.setToolTip("将 FK 动画精确转换为 IK 控制器与极向量稀疏关键帧")
        dir_lay.addWidget(self.rb_dir_ik2fk)
        dir_lay.addWidget(self.rb_dir_fk2ik)
        header_row.addWidget(dir_box)
        root.addLayout(header_row)

        # 1. Character / Namespace Group
        char_grp = QtWidgets.QGroupBox("1. 目标角色 (Namespace)")
        char_lay = QtWidgets.QHBoxLayout(char_grp)
        self.ns_combo = QtWidgets.QComboBox()
        self.ns_combo.setMinimumHeight(26)
        self.ns_combo.setToolTip("选择场景中识别到的角色命名空间")
        self.lbl_rig_profile = QtWidgets.QLabel("--")
        self.lbl_rig_profile.setObjectName("ModeBadge")
        self.lbl_rig_profile.setToolTip("当前识别到的绑定规范类型")
        self.btn_ns_from_sel = QtWidgets.QPushButton("从选中获取")
        self.btn_ns_from_sel.setToolTip("从当前 Maya 选中对象读取对应角色命名空间")
        self.btn_refresh = QtWidgets.QPushButton("刷新")
        self.btn_refresh.setFixedWidth(58)
        self.btn_refresh.setToolTip("重新扫描场景角色、绑定类型与当前开关数值")
        char_lay.addWidget(self.ns_combo, 1)
        char_lay.addWidget(self.lbl_rig_profile)
        char_lay.addWidget(self.btn_ns_from_sel)
        char_lay.addWidget(self.btn_refresh)
        root.addWidget(char_grp)

        # 2. Limbs + Quick IK/FK Switch Group
        limb_grp = QtWidgets.QGroupBox("2. 转换肢体与快捷 IK/FK 开关（实时数值）")
        limb_v = QtWidgets.QVBoxLayout(limb_grp)
        limb_grid = QtWidgets.QGridLayout()
        limb_grid.setHorizontalSpacing(8)
        limb_grid.setVerticalSpacing(6)

        for row, key in enumerate(adapter.LIMB_ORDER):
            cb = QtWidgets.QCheckBox(adapter.LIMB_LABELS[key])
            cb.setChecked(True)
            cb.setToolTip(f"勾选后参与转换或单帧对齐：{adapter.LIMB_LABELS[key]}")
            st = QtWidgets.QLabel("--")
            st.setObjectName("ModeBadge")
            st.setFixedWidth(82)
            st.setAlignment(_qt_align_right() | _qt_align_vcenter())

            spin = QtWidgets.QDoubleSpinBox()
            spin.setRange(0.0, 10.0)
            spin.setSingleStep(0.1)
            spin.setDecimals(2)
            spin.setFixedWidth(68)
            spin.setToolTip("实时修改该肢体 IK/FK 开关数值（支持手动输入或滚轮微调）")

            b_ik = QtWidgets.QPushButton("IK")
            b_fk = QtWidgets.QPushButton("FK")
            b_sel = QtWidgets.QPushButton("选开关")
            b_ik.setFixedWidth(36)
            b_fk.setFixedWidth(36)
            b_sel.setFixedWidth(52)
            b_ik.setToolTip("快捷将该肢体开关切到 IK 数值")
            b_fk.setToolTip("快捷将该肢体开关切到 FK 数值")
            b_sel.setToolTip("在 Maya 中直接选中该肢体的 IK/FK 开关控制器")

            self._limb_checks[key] = cb
            self._limb_status_labels[key] = st
            self._limb_switch_spins[key] = spin
            self._limb_btn_ik[key] = b_ik
            self._limb_btn_fk[key] = b_fk
            self._limb_btn_sel[key] = b_sel

            limb_grid.addWidget(cb, row, 0)
            limb_grid.addWidget(st, row, 1)
            limb_grid.addWidget(spin, row, 2)
            limb_grid.addWidget(b_ik, row, 3)
            limb_grid.addWidget(b_fk, row, 4)
            limb_grid.addWidget(b_sel, row, 5)

        limb_v.addLayout(limb_grid)

        quick_row = QtWidgets.QHBoxLayout()
        self.btn_sel_all_limbs = QtWidgets.QPushButton("全选四肢")
        self.btn_sel_ik_limbs = QtWidgets.QPushButton("仅选当前 IK 肢体")
        self.btn_sel_from_maya = QtWidgets.QPushButton("按当前选中识别")
        self.cb_quick_key_curr = QtWidgets.QCheckBox("快捷切换仅在当前帧 K 帧")
        self.cb_quick_key_curr.setChecked(True)
        self.cb_quick_key_curr.setToolTip("勾选后点击快捷开关或修改数值时，仅在当前帧写入 1 个关键帧（不会产生前后多余帧）")
        quick_row.addWidget(self.btn_sel_all_limbs)
        quick_row.addWidget(self.btn_sel_ik_limbs)
        quick_row.addWidget(self.btn_sel_from_maya)
        limb_v.addLayout(quick_row)

        extra_row = QtWidgets.QHBoxLayout()
        self.cb_match_toe = QtWidgets.QCheckBox("腿部同步匹配脚趾")
        self.cb_match_toe.setChecked(True)
        self.cb_match_stretch = QtWidgets.QCheckBox("同步匹配拉伸 (Stretch)")
        self.cb_match_stretch.setChecked(True)
        self.cb_match_stretch.setToolTip(
            "同步匹配拉伸（有专用 stretch 属性时走属性；像 AdvancedSkeleton 无 FK 拉伸属性时自动通过 FK 位移对齐拉伸）"
        )
        extra_row.addWidget(self.cb_match_toe)
        extra_row.addWidget(self.cb_match_stretch)
        extra_row.addWidget(self.cb_quick_key_curr)
        limb_v.addLayout(extra_row)
        root.addWidget(limb_grp)

        # 3. Time Range Group
        time_grp = QtWidgets.QGroupBox("3. 时间范围")
        time_v = QtWidgets.QVBoxLayout(time_grp)

        self.rb_time_full = QtWidgets.QRadioButton("整个时间滑块")
        self.rb_time_full.setChecked(True)
        self.rb_time_highlight = QtWidgets.QRadioButton("时间滑块高亮选区 (Shift+拖选)")
        self.rb_time_custom = QtWidgets.QRadioButton("自定义起止帧")

        time_v.addWidget(self.rb_time_full)
        time_v.addWidget(self.rb_time_highlight)

        custom_row = QtWidgets.QHBoxLayout()
        custom_row.addWidget(self.rb_time_custom)
        custom_row.addWidget(QtWidgets.QLabel("起始:"))
        self.spin_start = QtWidgets.QDoubleSpinBox()
        self.spin_start.setRange(-100000.0, 100000.0)
        self.spin_start.setDecimals(1)
        self.spin_start.setValue(1.0)
        custom_row.addWidget(self.spin_start)
        custom_row.addWidget(QtWidgets.QLabel("结束:"))
        self.spin_end = QtWidgets.QDoubleSpinBox()
        self.spin_end.setRange(-100000.0, 100000.0)
        self.spin_end.setDecimals(1)
        self.spin_end.setValue(100.0)
        custom_row.addWidget(self.spin_end)
        self.btn_pull_range = QtWidgets.QPushButton("读取滑块")
        custom_row.addWidget(self.btn_pull_range)
        time_v.addLayout(custom_row)
        root.addWidget(time_grp)

        # 4. Keyframes-Only Baking Strategy Group
        bake_grp = QtWidgets.QGroupBox("4. 关键帧策略（核心：不满帧烘焙）")
        bake_v = QtWidgets.QVBoxLayout(bake_grp)

        self.rb_mode_adaptive = QtWidgets.QRadioButton(
            "智能保真关键帧（推荐：保留原关键帧，仅误差超限时补最少帧）"
        )
        self.rb_mode_adaptive.setChecked(True)
        self.rb_mode_strict = QtWidgets.QRadioButton(
            "严格仅原关键帧（零补帧，仅在原关键帧位置对齐 + 切线拟合）"
        )
        self.rb_mode_reduce = QtWidgets.QRadioButton(
            "稀疏精简重拟合（源 IK 本身是满帧动捕/烘焙数据时使用）"
        )
        bake_v.addWidget(self.rb_mode_adaptive)
        bake_v.addWidget(self.rb_mode_strict)
        bake_v.addWidget(self.rb_mode_reduce)

        # Tolerance controls
        tol_row = QtWidgets.QHBoxLayout()
        tol_row.addWidget(QtWidgets.QLabel("位置容差 (cm):"))
        self.spin_pos_tol = QtWidgets.QDoubleSpinBox()
        self.spin_pos_tol.setRange(0.01, 5.0)
        self.spin_pos_tol.setSingleStep(0.05)
        self.spin_pos_tol.setDecimals(2)
        self.spin_pos_tol.setValue(0.15)
        tol_row.addWidget(self.spin_pos_tol)

        tol_row.addWidget(QtWidgets.QLabel("旋转容差 (°):"))
        self.spin_rot_tol = QtWidgets.QDoubleSpinBox()
        self.spin_rot_tol.setRange(0.05, 10.0)
        self.spin_rot_tol.setSingleStep(0.1)
        self.spin_rot_tol.setDecimals(2)
        self.spin_rot_tol.setValue(0.50)
        tol_row.addWidget(self.spin_rot_tol)

        self.btn_preset_tight = QtWidgets.QPushButton("高精")
        self.btn_preset_std = QtWidgets.QPushButton("标准")
        self.btn_preset_sparse = QtWidgets.QPushButton("极简")
        for b in (self.btn_preset_tight, self.btn_preset_std, self.btn_preset_sparse):
            b.setFixedWidth(42)
            tol_row.addWidget(b)
        bake_v.addLayout(tol_row)

        opt_grid = QtWidgets.QGridLayout()
        self.cb_upstream_keys = QtWidgets.QCheckBox("合并上游联动关键帧 (锁骨/脊柱/骨盆/重心)")
        self.cb_upstream_keys.setChecked(True)
        self.cb_fit_tangents = QtWidgets.QCheckBox("贝塞尔切线拟合 (帧间轨迹贴合原 IK)")
        self.cb_fit_tangents.setChecked(True)
        self.cb_euler_filter = QtWidgets.QCheckBox("欧拉滤镜防翻转 (Euler Filter)")
        self.cb_euler_filter.setChecked(True)
        self.cb_switch_fk = QtWidgets.QCheckBox("完成后自动切换 ikfk_switch 到 FK")
        self.cb_switch_fk.setChecked(True)
        self.cb_clear_ik = QtWidgets.QCheckBox("清除原 IK 在范围内的关键帧 (慎选)")
        self.cb_clear_ik.setChecked(False)
        self.cb_fast_ctx = QtWidgets.QCheckBox("极速隔离模式 (冻结视口/蒙皮 + 单遍四肢合并采样)")
        self.cb_fast_ctx.setChecked(True)

        opt_grid.addWidget(self.cb_upstream_keys, 0, 0, 1, 2)
        opt_grid.addWidget(self.cb_fit_tangents, 1, 0)
        opt_grid.addWidget(self.cb_euler_filter, 1, 1)
        opt_grid.addWidget(self.cb_switch_fk, 2, 0)
        opt_grid.addWidget(self.cb_clear_ik, 2, 1)
        opt_grid.addWidget(self.cb_fast_ctx, 3, 0, 1, 2)
        bake_v.addLayout(opt_grid)
        root.addWidget(bake_grp)

        # 5. Actions
        action_row = QtWidgets.QHBoxLayout()
        self.btn_bake = QtWidgets.QPushButton("执行 IK → FK 关键帧烘焙")
        self.btn_bake.setObjectName("PrimaryButton")
        self.btn_bake.setMinimumHeight(38)
        action_row.addWidget(self.btn_bake, 2)
        root.addLayout(action_row)

        sub_action_row = QtWidgets.QHBoxLayout()
        self.btn_snap_curr = QtWidgets.QPushButton("仅当前帧对齐并 K 帧（单帧）")
        self.btn_snap_curr.setToolTip("只在当前这一帧对齐并写入 1 个关键帧，绝不在前后帧乱 K 帧（可取消下方开关仅预览姿态）")
        self.btn_verify = QtWidgets.QPushButton("检测当前范围 FK vs IK 误差")
        self.btn_verify.setToolTip("检查当前时间范围内 FK 与 IK 关节链的最大位置/旋转偏差")
        sub_action_row.addWidget(self.btn_snap_curr)
        sub_action_row.addWidget(self.btn_verify)
        root.addLayout(sub_action_row)

        # Progress bar & log report
        self.progress = QtWidgets.QProgressBar()
        self.progress.setRange(0, 100)
        self.progress.setValue(0)
        self.progress.setTextVisible(True)
        self.progress.setFixedHeight(16)
        root.addWidget(self.progress)

        self.log_box = QtWidgets.QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMinimumHeight(115)
        self.log_box.setPlaceholderText("烘焙结果、生成关键帧数量占比与最大误差报告将显示在此...")
        root.addWidget(self.log_box, 1)

    def _apply_style(self) -> None:
        self.setStyleSheet(
            """
            QDialog {
                background-color: #2b2b2b;
                color: #e6e6e6;
                font-size: 12px;
            }
            QLabel#HeaderTitle {
                font-size: 15px;
                font-weight: bold;
                color: #ffffff;
            }
            QLabel#HeaderSub {
                font-size: 11px;
                color: #9ea7b3;
                margin-bottom: 2px;
            }
            QGroupBox {
                border: 1px solid #444444;
                border-radius: 6px;
                margin-top: 8px;
                padding: 8px 8px 8px 8px;
                font-weight: bold;
                color: #cfd8dc;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 4px;
            }
            QLabel#ModeBadge {
                color: #90caf9;
                font-weight: bold;
                font-size: 11px;
            }
            QPushButton {
                background-color: #3c3f41;
                border: 1px solid #555555;
                border-radius: 4px;
                padding: 5px 10px;
                color: #f0f0f0;
            }
            QPushButton:hover {
                background-color: #4b4f52;
            }
            QPushButton#PrimaryButton {
                background-color: #2d74da;
                border: 1px solid #4a8ef0;
                font-size: 13px;
                font-weight: bold;
                color: #ffffff;
            }
            QPushButton#PrimaryButton:hover {
                background-color: #3b82e8;
            }
            QPushButton#PrimaryButton:pressed {
                background-color: #225fb8;
            }
            QPlainTextEdit {
                background-color: #1f1f1f;
                border: 1px solid #444444;
                border-radius: 4px;
                color: #dcdcdc;
                font-family: Consolas, "Microsoft YaHei UI", monospace;
                font-size: 11px;
            }
            QProgressBar {
                border: 1px solid #444444;
                border-radius: 3px;
                background-color: #1f1f1f;
                text-align: center;
                font-size: 10px;
            }
            QProgressBar::chunk {
                background-color: #2d74da;
            }
            """
        )

    def _connect_signals(self) -> None:
        self.btn_refresh.clicked.connect(self.refresh_scene_state)
        self.btn_ns_from_sel.clicked.connect(self._on_namespace_from_selection)
        self.ns_combo.currentIndexChanged.connect(self._update_limb_badges)

        self.btn_sel_all_limbs.clicked.connect(self._on_select_all_limbs)
        self.btn_sel_ik_limbs.clicked.connect(self._on_select_ik_limbs)
        self.btn_sel_from_maya.clicked.connect(self._on_select_limbs_from_maya)

        self.rb_time_full.toggled.connect(self._update_time_controls)
        self.rb_time_highlight.toggled.connect(self._update_time_controls)
        self.rb_time_custom.toggled.connect(self._update_time_controls)
        self.btn_pull_range.clicked.connect(self._pull_time_slider_to_custom)

        self.rb_mode_adaptive.toggled.connect(self._update_mode_controls)
        self.rb_mode_strict.toggled.connect(self._update_mode_controls)
        self.rb_mode_reduce.toggled.connect(self._update_mode_controls)

        self.btn_preset_tight.clicked.connect(lambda: self._set_tol_preset(0.05, 0.25))
        self.btn_preset_std.clicked.connect(lambda: self._set_tol_preset(0.15, 0.50))
        self.btn_preset_sparse.clicked.connect(lambda: self._set_tol_preset(0.45, 1.20))

        self.btn_bake.clicked.connect(self._on_bake_clicked)
        self.btn_snap_curr.clicked.connect(self._on_snap_current_frame)
        self.btn_verify.clicked.connect(self._on_verify_range)

        self.rb_dir_ik2fk.toggled.connect(self._update_direction_ui)
        self.rb_dir_fk2ik.toggled.connect(self._update_direction_ui)

        for key in adapter.LIMB_ORDER:
            self._limb_switch_spins[key].valueChanged.connect(
                lambda val, k=key: self._on_quick_switch_spin(k, val)
            )
            self._limb_btn_ik[key].clicked.connect(
                lambda _=False, k=key: self._on_quick_switch_preset(k, to_ik=True)
            )
            self._limb_btn_fk[key].clicked.connect(
                lambda _=False, k=key: self._on_quick_switch_preset(k, to_ik=False)
            )
            self._limb_btn_sel[key].clicked.connect(
                lambda _=False, k=key: self._on_select_switch_ctrl(k)
            )

    def _is_fk2ik(self) -> bool:
        return self.rb_dir_fk2ik.isChecked()

    def _update_direction_ui(self) -> None:
        if self._is_fk2ik():
            self.btn_bake.setText("执行 FK → IK 关键帧烘焙")
            self.btn_sel_ik_limbs.setText("仅选当前 FK 肢体")
            self.cb_switch_fk.setText("完成后自动切换开关到 IK")
            self.cb_clear_ik.setText("清除原 FK 在范围内的关键帧 (慎选)")
        else:
            self.btn_bake.setText("执行 IK → FK 关键帧烘焙")
            self.btn_sel_ik_limbs.setText("仅选当前 IK 肢体")
            self.cb_switch_fk.setText("完成后自动切换开关到 FK")
            self.cb_clear_ik.setText("清除原 IK 在范围内的关键帧 (慎选)")

    # ------------------------------------------------------------------
    # State Sync Helpers
    # ------------------------------------------------------------------

    def _log(self, text: str) -> None:
        self.log_box.appendPlainText(text)
        sb = self.log_box.verticalScrollBar()
        sb.setValue(sb.maximum())

    def _current_namespace(self) -> str:
        idx = self.ns_combo.currentIndex()
        if idx < 0:
            return ""
        data = self.ns_combo.itemData(idx)
        return "" if data is None else str(data)

    def refresh_scene_state(self) -> None:
        prev_ns = self._current_namespace()
        namespaces = adapter.discover_lz_namespaces()

        self.ns_combo.blockSignals(True)
        self.ns_combo.clear()
        if not namespaces:
            self.ns_combo.addItem("(未检测到 LZ_RIG_Grp 角色)", "")
        else:
            for ns in namespaces:
                label = ns.rstrip(":") if ns else "<Root 无命名空间>"
                self.ns_combo.addItem(label, ns)
            sel_ns = adapter.get_namespace_from_selection()
            target_ns = sel_ns if sel_ns in namespaces else (prev_ns if prev_ns in namespaces else namespaces[0])
            target_idx = self.ns_combo.findData(target_ns)
            if target_idx >= 0:
                self.ns_combo.setCurrentIndex(target_idx)
        self.ns_combo.blockSignals(False)

        pb_min, pb_max = adapter.get_playback_range()
        self.rb_time_full.setText(f"整个时间滑块 ({pb_min:g} ~ {pb_max:g})")
        self.spin_start.setValue(pb_min)
        self.spin_end.setValue(pb_max)

        self._update_limb_badges()
        self._update_time_controls()
        self._update_mode_controls()

    def _update_limb_badges(self) -> None:
        ns = self._current_namespace()
        profiles_seen = set()
        for key in adapter.LIMB_ORDER:
            spec = adapter.build_limb_spec(ns, key)
            cb = self._limb_checks[key]
            lbl = self._limb_status_labels[key]
            spin = self._limb_switch_spins[key]
            b_ik = self._limb_btn_ik[key]
            b_fk = self._limb_btn_fk[key]
            b_sel = self._limb_btn_sel[key]
            if spec is None:
                cb.setEnabled(False)
                cb.setChecked(False)
                spin.setEnabled(False)
                b_ik.setEnabled(False)
                b_fk.setEnabled(False)
                b_sel.setEnabled(False)
                lbl.setText("[未找到]")
                lbl.setStyleSheet("color: #777777;")
            else:
                profiles_seen.add(rig_profiles.RIG_PROFILE_LABELS.get(spec.rig_profile, spec.rig_profile))
                cb.setEnabled(True)
                spin.setEnabled(True)
                b_ik.setEnabled(True)
                b_fk.setEnabled(True)
                b_sel.setEnabled(True)
                min_v, max_v, step_v, is_enum = adapter.get_switch_attr_range(spec)
                cur_val = float(cmds.getAttr(f"{spec.switch_ctrl}.{spec.switch_attr}"))
                spin.blockSignals(True)
                spin.setRange(min_v, max_v)
                spin.setSingleStep(step_v)
                spin.setDecimals(0 if (is_enum or step_v >= 1.0) else 2)
                spin.setValue(cur_val)
                spin.blockSignals(False)
                mode = adapter.get_limb_current_mode(spec)
                lbl.setText(f"[{mode}]")
                if mode == "IK":
                    lbl.setStyleSheet("color: #ffb74d; font-weight: bold;")
                elif mode == "FK":
                    lbl.setStyleSheet("color: #81c784; font-weight: bold;")
                else:
                    lbl.setStyleSheet("color: #90caf9; font-weight: bold;")
        self.lbl_rig_profile.setText(" / ".join(sorted(profiles_seen)) if profiles_seen else "--")

    def _on_quick_switch_spin(self, limb_key: str, val: float) -> None:
        spec = adapter.build_limb_spec(self._current_namespace(), limb_key)
        if spec is None:
            return
        if adapter.set_switch_value_quick(spec, float(val), key_current_frame=self.cb_quick_key_curr.isChecked()):
            self._update_limb_badges()

    def _on_quick_switch_preset(self, limb_key: str, to_ik: bool) -> None:
        spec = adapter.build_limb_spec(self._current_namespace(), limb_key)
        if spec is None:
            return
        target = spec.ik_value if to_ik else spec.fk_value
        if adapter.set_switch_value_quick(spec, target, key_current_frame=self.cb_quick_key_curr.isChecked()):
            mode_txt = "IK" if to_ik else "FK"
            key_txt = "（已仅在当前帧 K 帧）" if self.cb_quick_key_curr.isChecked() else ""
            self._log(f"[快捷开关] {spec.label} → {mode_txt} ({target:g}) {key_txt}")
            self._update_limb_badges()

    def _on_select_switch_ctrl(self, limb_key: str) -> None:
        spec = adapter.build_limb_spec(self._current_namespace(), limb_key)
        if spec is None or not cmds.objExists(spec.switch_ctrl):
            return
        cmds.select(spec.switch_ctrl, replace=True)
        self._log(f"[选中] 已选中开关控制器: {spec.switch_ctrl}.{spec.switch_attr}")

    def _update_time_controls(self) -> None:
        is_custom = self.rb_time_custom.isChecked()
        self.spin_start.setEnabled(is_custom)
        self.spin_end.setEnabled(is_custom)
        self.btn_pull_range.setEnabled(is_custom)

    def _update_mode_controls(self) -> None:
        is_strict = self.rb_mode_strict.isChecked()
        for w in (
            self.spin_pos_tol,
            self.spin_rot_tol,
            self.btn_preset_tight,
            self.btn_preset_std,
            self.btn_preset_sparse,
        ):
            w.setEnabled(not is_strict)
        self.cb_upstream_keys.setEnabled(not self.rb_mode_reduce.isChecked())

    def _set_tol_preset(self, pos_cm: float, rot_deg: float) -> None:
        self.spin_pos_tol.setValue(pos_cm)
        self.spin_rot_tol.setValue(rot_deg)

    def _pull_time_slider_to_custom(self) -> None:
        hl = adapter.get_time_slider_selection_range()
        s, e = hl if hl is not None else adapter.get_playback_range()
        self.spin_start.setValue(s)
        self.spin_end.setValue(e)

    def _on_namespace_from_selection(self) -> None:
        ns = adapter.get_namespace_from_selection()
        if ns is None:
            self._log("[提示] 当前选中对象不属于已识别的绑定角色。")
            self._log(generic_rig_discovery.diagnose_selected_rig())
            return
        idx = self.ns_combo.findData(ns)
        if idx >= 0:
            self.ns_combo.setCurrentIndex(idx)
            self._log(f"[角色] 已切换到命名空间: {ns.rstrip(':') or '<Root>'}")

    def _on_select_all_limbs(self) -> None:
        for cb in self._limb_checks.values():
            if cb.isEnabled():
                cb.setChecked(True)

    def _on_select_ik_limbs(self) -> None:
        ns = self._current_namespace()
        want_fk = self._is_fk2ik()
        for key, cb in self._limb_checks.items():
            if not cb.isEnabled():
                continue
            spec = adapter.build_limb_spec(ns, key)
            if spec is None:
                cb.setChecked(False)
                continue
            mode = adapter.get_limb_current_mode(spec)
            cb.setChecked(mode != "IK" if want_fk else mode != "FK")

    def _on_select_limbs_from_maya(self) -> None:
        ns = self._current_namespace()
        detected = adapter.detect_limbs_from_selection(ns)
        if not detected:
            self._log("[提示] 未从当前选中识别出四肢控制器。")
            return
        for key, cb in self._limb_checks.items():
            if cb.isEnabled():
                cb.setChecked(key in detected)
        self._log(f"[选择] 已识别肢体: {', '.join(adapter.LIMB_LABELS[k] for k in detected)}")

    def _resolve_time_range(self) -> Optional[tuple[float, float]]:
        if self.rb_time_full.isChecked():
            return adapter.get_playback_range()
        if self.rb_time_highlight.isChecked():
            hl = adapter.get_time_slider_selection_range()
            if hl is None:
                QtWidgets.QMessageBox.warning(
                    self,
                    "未检测到时间滑块选区",
                    "请先在 Maya 时间滑块上按住 Shift 拖选红色帧区间，或改用【整个时间滑块】/【自定义起止帧】。",
                )
                return None
            return hl
        s = float(self.spin_start.value())
        e = float(self.spin_end.value())
        return (min(s, e), max(s, e))

    def _selected_specs(self) -> List[adapter.LimbSpec]:
        ns = self._current_namespace()
        specs: List[adapter.LimbSpec] = []
        for key in adapter.LIMB_ORDER:
            cb = self._limb_checks[key]
            if cb.isEnabled() and cb.isChecked():
                spec = adapter.build_limb_spec(ns, key)
                if spec is not None:
                    specs.append(spec)
        return specs

    # ------------------------------------------------------------------
    # Execution Handlers
    # ------------------------------------------------------------------

    def _on_snap_current_frame(self) -> None:
        specs = self._selected_specs()
        if not specs:
            self._log("[提示] 请先勾选至少一个有效肢体。")
            return
        curr_t = cmds.currentTime(q=True)
        fk2ik = self._is_fk2ik()
        key_only = self.cb_quick_key_curr.isChecked()
        dir_label = "FK → IK" if fk2ik else "IK → FK"
        mode_label = "单帧对齐并 K 帧" if key_only else "仅预览对齐（不 K 帧）"
        self._log(f"--- 当前帧 ({curr_t:g}) {dir_label} {mode_label} ---")
        for spec in specs:
            try:
                if fk2ik:
                    p_err, r_err = adapter.snap_limb_fk_to_ik(
                        spec,
                        switch_to_ik=self.cb_switch_fk.isChecked(),
                        key_current_frame=key_only,
                        match_toe=self.cb_match_toe.isChecked(),
                        match_stretch=self.cb_match_stretch.isChecked(),
                    )
                else:
                    p_err, r_err = adapter.snap_limb_single_frame(
                        spec,
                        switch_to_fk=self.cb_switch_fk.isChecked(),
                        match_toe=self.cb_match_toe.isChecked(),
                        match_stretch=self.cb_match_stretch.isChecked(),
                        key_current_frame=key_only,
                    )
                self._log(f"[{spec.label}] 对齐完成 | 末端位置误差: {p_err:.4f} cm | 最大旋转误差: {r_err:.4f}°")
            except Exception as exc:
                self._log(f"[错误] {spec.label}: {exc}")
                traceback.print_exc()
        self._update_limb_badges()

    def _on_verify_range(self) -> None:
        specs = self._selected_specs()
        rng = self._resolve_time_range()
        if not specs or rng is None:
            return
        s, e = rng
        self._log(f"--- 误差检测 ({s:g} ~ {e:g}) ---")
        for spec in specs:
            try:
                max_p, max_r, worst_t, fk_cnt, ms = adapter.verify_limb_error_over_range(
                    spec,
                    s,
                    e,
                    fast_eval_isolation=self.cb_fast_ctx.isChecked(),
                )
                total = int(round(e - s)) + 1
                ratio = (100.0 * fk_cnt / max(total, 1))
                self._log(
                    f"[{spec.label}] FK关键帧: {fk_cnt}/{total} ({ratio:.1f}%) | "
                    f"最大位置差: {max_p:.4f} cm (帧 {worst_t:g}) | 最大旋转差: {max_r:.3f}° | 耗时: {ms:.0f} ms"
                )
            except Exception as exc:
                self._log(f"[错误] {spec.label}: {exc}")

    def _on_bake_clicked(self) -> None:
        specs = self._selected_specs()
        if not specs:
            QtWidgets.QMessageBox.information(self, "提示", "请先勾选至少一个要转换的肢体。")
            return

        rng = self._resolve_time_range()
        if rng is None:
            return
        start_f, end_f = rng

        if self.rb_mode_strict.isChecked():
            mode = adapter.MODE_STRICT
        elif self.rb_mode_reduce.isChecked():
            mode = adapter.MODE_REDUCE
        else:
            mode = adapter.MODE_ADAPTIVE

        config = adapter.BakeConfig(
            start_frame=start_f,
            end_frame=end_f,
            mode=mode,
            include_upstream_keys=self.cb_upstream_keys.isChecked(),
            match_toe=self.cb_match_toe.isChecked(),
            match_stretch=self.cb_match_stretch.isChecked(),
            fit_tangents=self.cb_fit_tangents.isChecked(),
            euler_filter=self.cb_euler_filter.isChecked(),
            switch_to_fk=self.cb_switch_fk.isChecked(),
            clear_ik_keys=self.cb_clear_ik.isChecked(),
            pos_tolerance_cm=float(self.spin_pos_tol.value()),
            rot_tolerance_deg=float(self.spin_rot_tol.value()),
            fast_eval_isolation=self.cb_fast_ctx.isChecked(),
        )

        self.progress.setValue(0)
        fk2ik = self._is_fk2ik()
        dir_label = "FK → IK" if fk2ik else "IK → FK"
        self._log(f"=== 开始 {dir_label} 关键帧烘焙 ({start_f:g} ~ {end_f:g} | 模式: {mode} | 共 {len(specs)} 肢体) ===")
        QtWidgets.QApplication.processEvents()

        import time as _time

        t0_all = _time.perf_counter()
        try:
            def _cb(msg: str, pct: int) -> None:
                self.progress.setValue(min(99, max(0, int(pct))))
                self.progress.setFormat(f"{msg} (%p%)")
                # Repaint progress bar directly without processEvents() re-entry while ogs(pause=True)!
                self.progress.repaint()

            if fk2ik:
                reports = adapter.bake_limbs_fk_to_ik_batch(specs, config, progress_cb=_cb)
            else:
                reports = adapter.bake_limbs_batch(specs, config, progress_cb=_cb)
            total_ms = (_time.perf_counter() - t0_all) * 1000.0
            for report in reports:
                pct = 100.0 * report.baked_key_count / max(report.total_frames, 1)
                self._log(
                    f"[{report.limb_label}] 总帧 {report.total_frames} → 生成关键帧 {report.baked_key_count} 帧 ({pct:.1f}%)"
                    f" | 源关键帧 {report.source_key_count} 帧"
                    f" | 最大位置误差 {report.max_end_pos_err_cm:.3f} cm (帧 {report.worst_frame:g})"
                    f" | 最大旋转误差 {report.max_rot_err_deg:.2f}°"
                )
                for note in report.notes:
                    self._log(f"   * {note}")
            self._log(f"=== 全部完成！总耗时: {total_ms:.0f} ms ({total_ms/1000.0:.2f}s) | 支持 Ctrl+Z 一步撤销 ===")
        except Exception as exc:
            self._log(f"[错误] 烘焙中断: {exc}")
            traceback.print_exc()
            QtWidgets.QMessageBox.critical(self, "烘焙失败", f"执行过程中出现错误：\n{exc}")
        finally:
            self.progress.setValue(100)
            self.progress.setFormat("完成 (%p%)")
            self._update_limb_badges()


def show() -> LZIkToFkWindow:
    """Open or raise the single-instance IK-to-FK tool window inside Maya."""
    global _WINDOW_INSTANCE

    # Close any existing Maya dialog with the same objectName
    for widget in QtWidgets.QApplication.topLevelWidgets():
        if widget.objectName() == WINDOW_OBJECT_NAME:
            widget.close()
            widget.deleteLater()

    win = LZIkToFkWindow(parent=_maya_main_window())
    win.show()
    win.raise_()
    win.activateWindow()
    _WINDOW_INSTANCE = win
    return win
