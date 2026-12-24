# -*- coding: utf-8 -*-
"""
Commercial Drag-and-Drop Installer for Maya 2022 - Maya 2027.

Installation:
  Directly drag & drop this file (`install_to_maya.py`) into Maya's 3D viewport!
  - AUTOMATICALLY uninstalls & cleans any previous version first (stops old runtime,
    closes old windows, unloads stale VP2 plugin, removes shadowed copies across
    versioned & shared Maya script dirs, and removes duplicate old Shelf buttons).
  - Copies fresh `maya_ik_to_fk_tool` & `maya_motion_trail_tool` into Maya's
    `userScriptDir`, purges stale `sys.modules`, and adds fresh `IK2FK` & `MTrail`
    buttons onto your currently active Shelf (and saves shelves automatically).
"""

from __future__ import annotations

import importlib.util
import os
import shutil
import sys
from typing import Optional

import maya.cmds as cmds
import maya.mel as mel


PACKAGES = ("maya_ik_to_fk_tool", "maya_motion_trail_tool")
TOOLKIT_VERSION = "v2.3"

IK2FK_SHELF_CMD = (
    "import importlib\n"
    "import maya_ik_to_fk_tool.ik_fk_math as _m1\n"
    "import maya_ik_to_fk_tool.generic_rig_discovery as _m1a\n"
    "import maya_ik_to_fk_tool.rig_profiles as _m1b\n"
    "import maya_ik_to_fk_tool.fk_to_ik_solver as _m1c\n"
    "import maya_ik_to_fk_tool.lz_rig_adapter as _m2\n"
    "import maya_ik_to_fk_tool.ik_fk_ui as _m3\n"
    "importlib.reload(_m1); importlib.reload(_m1a); importlib.reload(_m1b); importlib.reload(_m1c); importlib.reload(_m2); importlib.reload(_m3)\n"
    "_m3.show()\n"
)

MTRAIL_SHELF_CMD = (
    "import importlib\n"
    "import maya_motion_trail_tool.motion_trail_core as _mt1\n"
    "import maya_motion_trail_tool.motion_trail_ui as _mt2\n"
    "importlib.reload(_mt1); importlib.reload(_mt2)\n"
    "_mt2.show()\n"
)


def _load_sibling_uninstaller(source_root: str):
    """Load `uninstall_from_maya.py` located alongside this installer."""
    uninst_path = os.path.join(source_root, "uninstall_from_maya.py")
    if not os.path.isfile(uninst_path):
        return None
    spec = importlib.util.spec_from_file_location("_lz_maya_uninstaller", uninst_path)
    if spec is None or spec.loader is None:
        return None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _copy_package_clean(src_dir: str, dst_dir: str) -> None:
    if os.path.normcase(os.path.realpath(src_dir)) == os.path.normcase(os.path.realpath(dst_dir)):
        return
    if os.path.isdir(dst_dir):
        shutil.rmtree(dst_dir, ignore_errors=True)
    shutil.copytree(
        src_dir,
        dst_dir,
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "*.pyo", ".DS_Store"),
    )


def _add_or_replace_shelf_button(
    shelf_layout: str,
    label: str,
    annotation: str,
    command: str,
    icon: str,
) -> None:
    existing = cmds.shelfLayout(shelf_layout, q=True, childArray=True) or []
    for btn in existing:
        if cmds.objectTypeUI(btn) == "shelfButton":
            if cmds.shelfButton(btn, q=True, imageOverlayLabel=True) == label:
                cmds.deleteUI(btn)

    cmds.shelfButton(
        parent=shelf_layout,
        label=label,
        imageOverlayLabel=label,
        overlayLabelColor=(0.95, 0.95, 0.95),
        overlayLabelBackColor=(0.12, 0.16, 0.22, 0.78),
        annotation=annotation,
        command=command,
        sourceType="python",
        image=icon,
        style="iconOnly",
    )


def install(
    source_root: Optional[str] = None,
    create_shelf_buttons: bool = True,
    show_dialog: bool = True,
) -> str:
    """Auto-uninstall any previous version, then install fresh tools & Shelf buttons."""
    if source_root is None:
        source_root = os.path.dirname(os.path.abspath(__file__))

    src_pkg_paths = [os.path.join(source_root, pkg) for pkg in PACKAGES]
    for src_pkg in src_pkg_paths:
        if not os.path.isdir(src_pkg):
            raise FileNotFoundError(f"找不到工具目录: {src_pkg}")

    user_scripts = os.path.normpath(cmds.internalVar(userScriptDir=True))
    os.makedirs(user_scripts, exist_ok=True)
    if user_scripts not in sys.path:
        sys.path.insert(0, user_scripts)

    # 1. Automatically uninstall & clean any previous version (runtime, UI, VP2 plugin, shadowed dirs, old shelf buttons)
    cleanup_report = {}
    uninst_mod = _load_sibling_uninstaller(source_root)
    if uninst_mod is not None:
        cleanup_report = uninst_mod.uninstall(
            all_maya_versions=False,
            exclude_paths=src_pkg_paths,
            confirm=False,
            show_dialog=False,
        )

    # 2. Copy fresh packages cleanly into Maya's userScriptDir
    for pkg in PACKAGES:
        src_pkg = os.path.join(source_root, pkg)
        dst_pkg = os.path.join(user_scripts, pkg)
        _copy_package_clean(src_pkg, dst_pkg)

    # 3. Create fresh Shelf buttons on currently active Shelf and persist
    shelf_added = False
    if create_shelf_buttons and not cmds.about(batch=True):
        try:
            top_shelf = mel.eval("$tmpVar=$gShelfTopLevel")
            cur_shelf = cmds.tabLayout(top_shelf, q=True, selectTab=True)
            if cur_shelf:
                _add_or_replace_shelf_button(
                    cur_shelf,
                    label="IK2FK",
                    annotation=f"Maya 双向 IK ⇄ FK 仅关键帧烘焙与快捷切换工具 ({TOOLKIT_VERSION}, Maya 2022-2027)",
                    command=IK2FK_SHELF_CMD,
                    icon="kinJoint.png",
                )
                _add_or_replace_shelf_button(
                    cur_shelf,
                    label="MTrail",
                    annotation=f"3ds Max 风格 VP2 常驻流畅运动轨迹工具 ({TOOLKIT_VERSION}, Maya 2022-2027)",
                    command=MTRAIL_SHELF_CMD,
                    icon="motionTrail.png",
                )
                try:
                    mel.eval("saveAllShelves $gShelfTopLevel;")
                except Exception:
                    pass
                shelf_added = True
        except Exception as exc:
            cmds.warning(f"创建工具架按钮失败（脚本已正常安装）: {exc}")

    old_dirs = cleanup_report.get("removed_paths") or []
    old_btns = cleanup_report.get("removed_shelf_buttons") or []

    msg_lines = [
        f"安装完成！（{TOOLKIT_VERSION}）",
        "",
        f"安装目录：\n{user_scripts}",
        "",
        "已包含工具：",
        "1. IK2FK  — LZ_RIG IK → FK 仅关键帧烘焙工具",
        "2. MTrail — 3ds Max 风格 VP2 常驻流畅运动轨迹工具",
    ]
    if old_dirs or old_btns or cleanup_report.get("plugin_unloaded"):
        msg_lines.append("")
        msg_lines.append(
            f"已自动卸载旧版本：清理 {len(old_dirs)} 个旧目录、{len(old_btns)} 个旧工具架按钮并刷新 VP2 插件。"
        )
    if shelf_added:
        msg_lines.append("")
        msg_lines.append("已在当前工具架自动添加【IK2FK】与【MTrail】按钮，点击即可打开！")
    msg_lines.append("（如需卸载，直接将包内 uninstall_from_maya.py 拖入 Maya 视口即可彻底清理）")

    msg = "\n".join(msg_lines)
    print("=" * 60)
    print(msg)
    print("=" * 60)

    if show_dialog and not cmds.about(batch=True):
        cmds.confirmDialog(
            title=f"LZ Maya 动画工具包 {TOOLKIT_VERSION} - 安装成功",
            message=msg,
            button=["确定"],
            defaultButton="确定",
        )

    return user_scripts


def onMayaDroppedPythonFile(*_args):
    """Maya native viewport drag-and-drop hook."""
    install(source_root=os.path.dirname(os.path.abspath(__file__)))


if __name__ == "__main__":
    install()
