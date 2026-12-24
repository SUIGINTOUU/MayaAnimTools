# -*- coding: utf-8 -*-
"""
Commercial Drag-and-Drop Uninstaller & Full Cleanup Script for LZ Maya AnimTools
(Maya 2022 PySide2 / Python 3.7 through Maya 2027 PySide6 / Python 3.13).

Supports 3 ways to run:
  1. Drag & drop `uninstall_from_maya.py` directly into Maya's 3D viewport (Recommended!)
  2. Run in Maya Script Editor (Python tab):
         exec(open(r"<path>/uninstall_from_maya.py", encoding="utf-8").read())
  3. Run standalone outside Maya (cleans disk packages across all Maya versions):
         python uninstall_from_maya.py

7-Stage Zero-Residue Cleanup:
  1. Closes open IK2FK & Motion Trail UI windows cleanly
  2. Stops persistent Motion Trail runtime timers, scriptJobs & OpenMaya callbacks
  3. Removes active VP2 display/helper nodes from current scene (zero Undo pollution)
  4. Disables autoLoad & unloads `fluid_motion_trail_vp2_plugin.py` cleanly
  5. Deletes `IK2FK` & `MTrail` shelf buttons across ALL Maya shelves & saves shelves
  6. Deletes installed `maya_ik_to_fk_tool` & `maya_motion_trail_tool` directories
     from Maya user script dirs (NEVER touches unrelated third-party tools!)
  7. Purges `sys.modules` & `__main__` runtime/render-bus state
"""

from __future__ import annotations

import os
import re
import shutil
import sys
from typing import Dict, List, Optional, Sequence, Set

try:
    import maya.cmds as cmds
    import maya.mel as mel
    IN_MAYA = True
except Exception:
    cmds = None
    mel = None
    IN_MAYA = False


PACKAGES = ("maya_ik_to_fk_tool", "maya_motion_trail_tool")
VP2_PLUGIN = "fluid_motion_trail_vp2_plugin.py"
VP2_NODE_TYPE = "fluidMotionTrailDisplay"
SHELF_LABELS = {"IK2FK", "MTrail"}
SHELF_CMD_MARKERS = ("maya_ik_to_fk_tool", "maya_motion_trail_tool")
UI_WINDOW_NAMES = ("FluidMotionTrailProWindow", "LZ_IK2FK_KeyframesOnly_Window")
SCENE_TEMP_GROUPS = ("motion_trail_pro_group", "fluid_motion_trail_vp2_display")
MAIN_ATTRS = ("_FLUID_MOTION_TRAIL_PERSISTENT_RUNTIME", "_FLUID_MOTION_TRAIL_VP2_BUS")


def _norm_path(path: str) -> str:
    return os.path.normcase(os.path.realpath(os.path.abspath(path)))


def _maya_documents_root() -> Optional[str]:
    """Locate the user's Maya root directory (MAYA_APP_DIR or ~/Documents/maya)."""
    env_dir = os.environ.get("MAYA_APP_DIR")
    if env_dir and os.path.isdir(env_dir):
        return os.path.normpath(env_dir)

    if IN_MAYA:
        try:
            uapp = cmds.internalVar(userAppDir=True)
            if uapp and os.path.isdir(uapp):
                return os.path.normpath(uapp)
        except Exception:
            pass

    home = os.path.expanduser("~")
    for cand in (
        os.path.join(home, "Documents", "maya"),
        os.path.join(home, "maya"),
        os.path.join(home, "Library", "Preferences", "Autodesk", "maya"),
    ):
        if os.path.isdir(cand):
            return os.path.normpath(cand)
    return None


def discover_maya_script_dirs(all_maya_versions: bool = False) -> List[str]:
    """
    Collect candidate Maya script directories that may hold installed copies of our packages.
    - When `all_maya_versions=False` (inside Maya): current Maya version's `userScriptDir`,
      versioned `<ver>/scripts`, `<ver>/<locale>/scripts`, `<ver>/prefs/scripts`, AND shared
      `<maya_root>/scripts` (to prevent shadowed stale imports!).
    - When `all_maya_versions=True` (or standalone): scans every Maya version folder under
      `<maya_root>` (`2020`, `2022`, ..., `2027`, etc.) + shared `<maya_root>/scripts`.
    """
    candidates: List[str] = []
    seen: Set[str] = set()

    def _add(p: Optional[str]) -> None:
        if not p:
            return
        np = os.path.normpath(p)
        if not os.path.isdir(np):
            return
        key = _norm_path(np)
        if key not in seen:
            seen.add(key)
            candidates.append(np)

    maya_root = _maya_documents_root()

    if IN_MAYA:
        try:
            _add(cmds.internalVar(userScriptDir=True))
        except Exception:
            pass
        try:
            pref_dir = cmds.internalVar(userPrefDir=True)
            if pref_dir:
                _add(os.path.join(pref_dir, "scripts"))
        except Exception:
            pass

        if maya_root and not all_maya_versions:
            try:
                ver_year = str(cmds.about(version=True)).strip().split()[0]
                ver_dir = os.path.join(maya_root, ver_year)
                if os.path.isdir(ver_dir):
                    _add(os.path.join(ver_dir, "scripts"))
                    _add(os.path.join(ver_dir, "prefs", "scripts"))
                    for sub in os.listdir(ver_dir):
                        sub_p = os.path.join(ver_dir, sub)
                        if os.path.isdir(sub_p):
                            _add(os.path.join(sub_p, "scripts"))
                            _add(os.path.join(sub_p, "prefs", "scripts"))
            except Exception:
                pass

    if maya_root:
        # Always include shared <maya_root>/scripts so shadowed copies never linger
        _add(os.path.join(maya_root, "scripts"))

        if all_maya_versions or not IN_MAYA:
            try:
                for entry in os.listdir(maya_root):
                    if not re.match(r"^20\d\d(\.\d+)?$", entry):
                        continue
                    ver_dir = os.path.join(maya_root, entry)
                    if not os.path.isdir(ver_dir):
                        continue
                    _add(os.path.join(ver_dir, "scripts"))
                    _add(os.path.join(ver_dir, "prefs", "scripts"))
                    for sub in os.listdir(ver_dir):
                        sub_p = os.path.join(ver_dir, sub)
                        if os.path.isdir(sub_p):
                            _add(os.path.join(sub_p, "scripts"))
                            _add(os.path.join(sub_p, "prefs", "scripts"))
            except Exception:
                pass

    return candidates


def close_tool_windows() -> List[str]:
    """Close any open IK2FK or Motion Trail Qt dialog windows cleanly."""
    closed: List[str] = []
    if not IN_MAYA or cmds.about(batch=True):
        return closed
    try:
        try:
            from PySide6 import QtWidgets
        except ImportError:
            from PySide2 import QtWidgets

        app = QtWidgets.QApplication.instance()
        if app is not None:
            for w in list(app.topLevelWidgets()):
                try:
                    obj_name = w.objectName()
                except Exception:
                    continue
                if obj_name in UI_WINDOW_NAMES:
                    try:
                        w._is_replacing = True
                        if hasattr(w, "runtime") and w.runtime is not None:
                            w.runtime.set_ui_listener(None)
                        w.close()
                        w.deleteLater()
                        closed.append(obj_name)
                    except Exception:
                        pass
    except Exception:
        pass
    return closed


def stop_runtime_and_unload_plugin() -> Dict[str, object]:
    """Stop persistent Motion Trail runtime, clean scene display nodes, and unload VP2 plugin."""
    info: Dict[str, object] = {
        "runtime_stopped": False,
        "scene_nodes_removed": 0,
        "plugin_unloaded": False,
    }
    if not IN_MAYA:
        return info

    # 1. Stop persistent runtime timers / scriptJobs / OpenMaya callbacks
    main_mod = sys.modules.get("__main__")
    if main_mod is not None:
        rt = getattr(main_mod, "_FLUID_MOTION_TRAIL_PERSISTENT_RUNTIME", None)
        if rt is not None:
            try:
                if hasattr(rt, "disable_and_clear"):
                    rt.disable_and_clear()
                elif hasattr(rt, "shutdown_for_reload"):
                    rt.shutdown_for_reload()
                info["runtime_stopped"] = True
            except Exception:
                pass
        for attr in MAIN_ATTRS:
            if hasattr(main_mod, attr):
                try:
                    delattr(main_mod, attr)
                except Exception:
                    pass

    # 2. Remove active scene trail display nodes without polluting Undo stack
    prev_undo = True
    try:
        prev_undo = bool(cmds.undoInfo(q=True, stateWithoutFlush=True))
        if prev_undo:
            cmds.undoInfo(stateWithoutFlush=False)

        removed = 0
        if cmds.pluginInfo(VP2_PLUGIN, q=True, loaded=True):
            for n in cmds.ls(type=VP2_NODE_TYPE, long=True) or []:
                if cmds.objExists(n):
                    try:
                        cmds.delete(n)
                        removed += 1
                    except Exception:
                        pass

        for grp in SCENE_TEMP_GROUPS:
            if cmds.objExists(grp):
                try:
                    cmds.delete(grp)
                    removed += 1
                except Exception:
                    pass
        info["scene_nodes_removed"] = removed

        # 3. Disable autoLoad & unload VP2 plugin cleanly
        if cmds.pluginInfo(VP2_PLUGIN, q=True, registered=True):
            try:
                cmds.pluginInfo(VP2_PLUGIN, edit=True, autoload=False)
            except Exception:
                pass
        if cmds.pluginInfo(VP2_PLUGIN, q=True, loaded=True):
            try:
                cmds.unloadPlugin(VP2_PLUGIN)
                info["plugin_unloaded"] = True
            except Exception:
                try:
                    cmds.unloadPlugin(VP2_PLUGIN, force=True)
                    info["plugin_unloaded"] = True
                except Exception:
                    pass
    finally:
        if prev_undo:
            try:
                cmds.undoInfo(stateWithoutFlush=True)
            except Exception:
                pass

    return info


def remove_shelf_buttons() -> List[str]:
    """Remove all `IK2FK` and `MTrail` shelf buttons across ALL Maya shelves and persist shelves."""
    removed: List[str] = []
    if not IN_MAYA or cmds.about(batch=True):
        return removed

    try:
        top_shelf = mel.eval("$tmpVar=$gShelfTopLevel")
        if not top_shelf or not cmds.tabLayout(top_shelf, exists=True):
            return removed
        shelves = cmds.tabLayout(top_shelf, q=True, childArray=True) or []
        for shelf in shelves:
            if not cmds.shelfLayout(shelf, exists=True):
                continue
            children = cmds.shelfLayout(shelf, q=True, childArray=True) or []
            for btn in children:
                try:
                    if cmds.objectTypeUI(btn) != "shelfButton":
                        continue
                    ov_lbl = str(cmds.shelfButton(btn, q=True, imageOverlayLabel=True) or "")
                    lbl = str(cmds.shelfButton(btn, q=True, label=True) or "")
                    cmd_str = str(cmds.shelfButton(btn, q=True, command=True) or "")
                    is_ours = (
                        ov_lbl in SHELF_LABELS
                        or lbl in SHELF_LABELS
                        or any(m in cmd_str for m in SHELF_CMD_MARKERS)
                    )
                    if is_ours:
                        cmds.deleteUI(btn)
                        removed.append(f"{shelf}:{ov_lbl or lbl}")
                except Exception:
                    pass

        if removed:
            try:
                mel.eval("saveAllShelves $gShelfTopLevel;")
            except Exception:
                pass
    except Exception:
        pass

    return removed


def remove_installed_packages(
    script_dirs: Sequence[str],
    exclude_paths: Sequence[str] = (),
) -> List[str]:
    """Delete installed `maya_ik_to_fk_tool` & `maya_motion_trail_tool` directories safely."""
    removed: List[str] = []
    excluded = {_norm_path(p) for p in exclude_paths if p}

    for sdir in script_dirs:
        if not os.path.isdir(sdir):
            continue
        for pkg in PACKAGES:
            target = os.path.join(sdir, pkg)
            if os.path.isdir(target):
                if _norm_path(target) in excluded:
                    continue
                shutil.rmtree(target, ignore_errors=False)
                removed.append(target)

        # Also clean any stray loose VP2 plugin file dropped directly in scripts/
        loose_plugin = os.path.join(sdir, VP2_PLUGIN)
        if os.path.isfile(loose_plugin) and _norm_path(loose_plugin) not in excluded:
            try:
                os.remove(loose_plugin)
                removed.append(loose_plugin)
            except Exception:
                pass

    return removed


def purge_sys_modules() -> int:
    """Evict cached plugin Python modules from `sys.modules` so reinstalls start completely fresh."""
    prefixes = ("maya_ik_to_fk_tool", "maya_motion_trail_tool", "fluid_motion_trail_vp2_plugin")
    to_del = [
        k for k in list(sys.modules.keys())
        if any(k == p or k.startswith(p + ".") for p in prefixes)
    ]
    for k in to_del:
        sys.modules.pop(k, None)
    return len(to_del)


def uninstall(
    all_maya_versions: bool = False,
    exclude_paths: Sequence[str] = (),
    confirm: bool = False,
    show_dialog: bool = True,
) -> Dict[str, object]:
    """
    Full 7-stage uninstall & cleanup of LZ Maya AnimTools (`IK2FK` + `MTrail`).
    Returns a structured report dict of everything cleaned.
    """
    if confirm and IN_MAYA and not cmds.about(batch=True):
        choice = cmds.confirmDialog(
            title="卸载 LZ Maya 动画工具包",
            message=(
                "即将彻底卸载并清理以下工具：\n"
                "  • IK2FK（maya_ik_to_fk_tool）\n"
                "  • MTrail（maya_motion_trail_tool + VP2 轨迹插件）\n\n"
                "不会影响场景中已有的角色或任何其他第三方插件。\n"
                "请选择清理范围："
            ),
            button=["仅卸载当前 Maya 版本", "卸载全部 Maya 版本 (2022-2027)", "取消"],
            defaultButton="仅卸载当前 Maya 版本",
            cancelButton="取消",
            dismissString="取消",
        )
        if choice == "取消":
            return {"cancelled": True}
        all_maya_versions = (choice == "卸载全部 Maya 版本 (2022-2027)")

    closed_windows = close_tool_windows()
    rt_info = stop_runtime_and_unload_plugin()
    removed_shelves = remove_shelf_buttons()
    script_dirs = discover_maya_script_dirs(all_maya_versions=all_maya_versions)
    removed_dirs = remove_installed_packages(script_dirs, exclude_paths=exclude_paths)
    purged_mods = purge_sys_modules()

    report: Dict[str, object] = {
        "cancelled": False,
        "all_maya_versions": all_maya_versions,
        "closed_windows": closed_windows,
        "runtime_stopped": rt_info["runtime_stopped"],
        "scene_nodes_removed": rt_info["scene_nodes_removed"],
        "plugin_unloaded": rt_info["plugin_unloaded"],
        "removed_shelf_buttons": removed_shelves,
        "removed_paths": removed_dirs,
        "purged_modules": purged_mods,
    }

    lines = ["LZ Maya 动画工具包卸载清理完成！", ""]
    if removed_dirs:
        lines.append(f"已删除插件目录 ({len(removed_dirs)}):")
        for p in removed_dirs:
            lines.append(f"  - {p}")
    else:
        lines.append("已检查 Maya 脚本目录：未发现残留安装目录。")

    if removed_shelves:
        lines.append(f"已移除工具架按钮 ({len(removed_shelves)}): " + ", ".join(removed_shelves))
    if rt_info["plugin_unloaded"]:
        lines.append("已安全卸载 VP2 轨迹插件 (fluid_motion_trail_vp2_plugin.py)。")
    if rt_info["runtime_stopped"] or closed_windows:
        lines.append("已关闭工具窗口并清理常驻后台任务与回调。")
    if not IN_MAYA:
        lines.append("提示：如需一并移除工具架按钮，请将本脚本直接拖入 Maya 视口运行。")

    msg = "\n".join(lines)
    print("=" * 60)
    print(msg)
    print("=" * 60)

    if show_dialog and IN_MAYA and not cmds.about(batch=True):
        cmds.confirmDialog(
            title="LZ Maya 动画工具包 - 卸载完成",
            message=msg,
            button=["确定"],
            defaultButton="确定",
        )

    return report


def onMayaDroppedPythonFile(*_args):
    """Maya native viewport drag-and-drop hook for one-click uninstall."""
    uninstall(all_maya_versions=False, confirm=True, show_dialog=True)


if __name__ == "__main__":
    uninstall(all_maya_versions=(not IN_MAYA), confirm=IN_MAYA, show_dialog=IN_MAYA)
