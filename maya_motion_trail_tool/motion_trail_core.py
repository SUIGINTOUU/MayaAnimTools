# -*- coding: utf-8 -*-
"""
Commercial-grade 3ds Max-Style Fluid Motion Trail Engine & Persistent Runtime
(Maya 2022 PySide2 / Python 3.7 through Maya 2027 PySide6 / Python 3.13).

Architecture highlights:
1. Persistent Singleton Runtime (`FluidMotionTrailRuntime` hosted on `__main__`):
   - Decoupled from the UI dialog! Closing the UI window keeps trails permanently
     visible and live-updating in Viewport 2.0 until explicitly disabled/cleared
     or a new scene is opened.
   - Clean commercial scene saves: `MSceneMessage.kBeforeSave` / `kAfterSave`
     (and Export) temporarily detach the display node before save and restore it
     immediately after, guaranteeing ZERO plugin `requires` or junk nodes in `.ma`/`.mb`.
2. Zero-Flicker In-Place Updates + Live Unkeyed Feedback:
   - NEVER calls `world_points.clear()` on curve/pose edits! Existing trajectory
     remains 100% solid in Viewport 2.0 while affected frames morph in-place.
   - Samples `currentTime` WITHOUT `time=` so live unkeyed viewport drags and
     Channel Box numeric edits immediately reflect on the trail.
   - Tracks exact world `rotatePivot` (including frozen transforms & `offsetParentMatrix`),
     deforming/skinned mesh centers, and animated vertices (`*.vtx[N]`) with ZERO
     DG helper/constraint nodes!
3. Real Maya OpenMaya Callbacks + Surgical Disjoint Dirty-Span Refresh:
   - Uses `MAnimMessage.addAnimCurveEditedCallback` (catches EVERY Graph Editor key
     value/time/tangent drag, add, delete, retime, scale, paste, Dope Sheet, AutoKey)
     + `scriptJob(cf=["playingBack", ...])` + `DragRelease` + `Undo`/`Redo` +
     `playbackRangeChanged` / `playbackRangeSliderChanged` + `animLayerAnimationChanged`.
   - Diffs `old_keys ^ new_keys` on both tracked entries and edited driver curves so
     deleted keys and retimed keys (e.g. f30 -> f95) refresh BOTH old & new spans
     while skipping untouched middle frames!
   - Probe-skips unrelated controller/curve edits in <2ms with 0 frames recomputed.
"""

from __future__ import annotations

import os
import re
import sys
import time
from bisect import bisect_left, bisect_right
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple

import maya.api.OpenMaya as om2
import maya.api.OpenMayaAnim as oma
import maya.api.OpenMayaRender as omr
import maya.api.OpenMayaUI as omui
import maya.cmds as cmds
import maya.utils as mutils

try:
    from PySide6 import QtCore, QtWidgets
except ImportError:
    from PySide2 import QtCore, QtWidgets

from . import fast_eval_graph


TOOL_GROUP_NAME = "motion_trail_pro_group"
DISPLAY_NODE_NAME = "fluid_motion_trail_vp2_display"
PLUGIN_FILENAME = "fluid_motion_trail_vp2_plugin.py"
PLUGIN_NODE_TYPE = "fluidMotionTrailDisplay"
EXPECTED_PLUGIN_VERSION = "2.4"
BUS_ATTR_NAME = "_FLUID_MOTION_TRAIL_VP2_BUS"
RUNTIME_ATTR_NAME = "_FLUID_MOTION_TRAIL_PERSISTENT_RUNTIME"

_MOUSE_BTN_ENUM = getattr(QtCore.Qt, "MouseButton", QtCore.Qt)
_NO_MOUSE_BUTTON = getattr(_MOUSE_BTN_ENUM, "NoButton", 0)


def _is_mouse_button_down() -> bool:
    """O(1) pure Qt mouse-button check (safe in batch/headless mode)."""
    if cmds.about(batch=True):
        return False
    try:
        app = QtWidgets.QApplication.instance()
        if app is None:
            return False
        return QtWidgets.QApplication.mouseButtons() != _NO_MOUSE_BUTTON
    except Exception:
        return False


def _is_playing_back() -> bool:
    """Pure C++ OpenMaya playback check (~25x faster than cmds.play)."""
    try:
        return bool(oma.MAnimControl.isPlaying())
    except Exception:
        try:
            return bool(cmds.play(q=True, state=True))
        except Exception:
            return False

_COMP_INDEX_RE = re.compile(r"^(.+)\.(vtx|cv)\[(\d+)\]$")
_PASSTHROUGH_CURVE_TYPES = {
    "unitConversion",
    "animBlendNodeAdditive",
    "animBlendNodeAdditiveDL",
    "animBlendNodeAdditiveF",
    "animBlendNodeAdditiveFA",
    "animBlendNodeAdditiveFL",
    "animBlendNodeAdditiveI16",
    "animBlendNodeAdditiveI32",
    "animBlendNodeAdditiveRotation",
    "animBlendNodeAdditiveScale",
    "blendWeighted",
    "pairBlend",
    "mute",
}


class _NoUndo:
    """Execute internal trail ops without polluting Maya's Undo stack."""

    __slots__ = ("_prev",)

    def __init__(self):
        self._prev = True

    def __enter__(self):
        self._prev = bool(cmds.undoInfo(q=True, stateWithoutFlush=True))
        if self._prev:
            cmds.undoInfo(stateWithoutFlush=False)
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        if self._prev:
            cmds.undoInfo(stateWithoutFlush=True)


def _safe_set_attr(plug: str, *values, **kwargs) -> None:
    if cmds.objExists(plug):
        try:
            cmds.setAttr(plug, *values, **kwargs)
        except Exception:
            pass


def _lock_transform_channels(node: str) -> None:
    for attr in ("tx", "ty", "tz", "rx", "ry", "rz", "sx", "sy", "sz"):
        plug = f"{node}.{attr}"
        if cmds.objExists(plug):
            try:
                cmds.setAttr(plug, lock=True, keyable=False, channelBox=False)
            except Exception:
                pass


def get_render_bus() -> dict:
    """Return the canonical in-memory render bus shared with the VP2 plugin."""
    main_mod = sys.modules.get("__main__")
    if main_mod is None:
        return {}
    bus = getattr(main_mod, BUS_ATTR_NAME, None)
    if bus is None:
        bus = {
            "enabled": False,
            "interactive_drag": False,
            "trails": [],
            "style": {},
            "camera_name": "world",
            "cam_inv_cache": {},
            "cam_now_matrix": None,
        }
        setattr(main_mod, BUS_ATTR_NAME, bus)
    return bus


def ensure_vp2_plugin_loaded() -> bool:
    """Ensure the current VP2 plugin version/path is loaded (auto-upgrades stale copies)."""
    plugin_path = os.path.normcase(
        os.path.realpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), PLUGIN_FILENAME))
    )
    if not os.path.isfile(plugin_path):
        raise FileNotFoundError(f"VP2 plugin not found: {plugin_path}")

    if cmds.pluginInfo(PLUGIN_FILENAME, q=True, loaded=True):
        try:
            loaded_ver = str(cmds.pluginInfo(PLUGIN_FILENAME, q=True, version=True) or "")
            loaded_path = os.path.normcase(
                os.path.realpath(str(cmds.pluginInfo(PLUGIN_FILENAME, q=True, path=True) or ""))
            )
            if loaded_ver == EXPECTED_PLUGIN_VERSION and loaded_path == plugin_path:
                return True
            # Attempt clean in-place plugin upgrade if stale version/path is loaded
            with _NoUndo():
                existing = cmds.ls(type=PLUGIN_NODE_TYPE, long=True) or []
                for n in existing:
                    if cmds.objExists(n):
                        try:
                            cmds.delete(n)
                        except Exception:
                            pass
                try:
                    cmds.unloadPlugin(PLUGIN_FILENAME)
                except Exception:
                    # Keep running with currently loaded plugin if undo queue holds a reference
                    return True
        except Exception:
            return True

    with _NoUndo():
        cmds.loadPlugin(plugin_path, quiet=True)
    return bool(cmds.pluginInfo(PLUGIN_FILENAME, q=True, loaded=True))


def refresh_vp2_views(
    display_shape: Optional[str] = None,
    force: bool = False,
    display_mobj_handle: Optional[om2.MObjectHandle] = None,
) -> None:
    """Mark VP2 draw override dirty and schedule viewport repaint (non-blocking by default)."""
    if cmds.about(batch=True):
        return
    if display_mobj_handle is not None and display_mobj_handle.isValid() and display_mobj_handle.isAlive():
        try:
            omr.MRenderer.setGeometryDrawDirty(display_mobj_handle.object(), True)
        except Exception:
            pass
    elif display_shape and cmds.objExists(display_shape):
        try:
            sl = om2.MSelectionList()
            sl.add(display_shape)
            omr.MRenderer.setGeometryDrawDirty(sl.getDependNode(0), True)
        except Exception:
            pass
    try:
        omui.M3dView.active3dView().refresh(True, bool(force))
    except Exception:
        try:
            cmds.refresh(currentView=False, force=bool(force))
        except Exception:
            pass


def ensure_tool_group() -> str:
    with _NoUndo():
        if not cmds.objExists(TOOL_GROUP_NAME):
            cmds.createNode("transform", name=TOOL_GROUP_NAME, skipSelect=True)
            _safe_set_attr(f"{TOOL_GROUP_NAME}.hiddenInOutliner", True)
            _safe_set_attr(f"{TOOL_GROUP_NAME}.inheritsTransform", False)
            _lock_transform_channels(TOOL_GROUP_NAME)
    return TOOL_GROUP_NAME


def compute_affected_key_spans(
    edited_frames: Sequence[int],
    sorted_key_frames: Sequence[int],
    start_frame: int,
    end_frame: int,
) -> Tuple[Tuple[int, int], List[Tuple[int, int]]]:
    """
    Given edited frame(s) and sorted curve keyframes, return:
      - tier1_span: (left1, right1) direct neighboring keyframe bounds
      - tier2_spans: optional outer neighbor spans [(left2, left1-1), (right1+1, right2)]
        affected when Maya uses Auto/Spline/Clamped tangents.
    """
    if not edited_frames:
        return (start_frame, end_frame), []

    k_min = max(start_frame, min(int(f) for f in edited_frames))
    k_max = min(end_frame, max(int(f) for f in edited_frames))
    keys = sorted(set(int(k) for k in sorted_key_frames if start_frame <= k <= end_frame))

    if not keys:
        return (start_frame, end_frame), []

    idx_left = bisect_left(keys, k_min)
    prev1 = keys[idx_left - 1] if idx_left >= 1 else start_frame
    prev2 = keys[idx_left - 2] if idx_left >= 2 else start_frame

    idx_right = bisect_right(keys, k_max)
    next1 = keys[idx_right] if idx_right < len(keys) else end_frame
    next2 = keys[idx_right + 1] if (idx_right + 1) < len(keys) else end_frame

    tier1 = (max(start_frame, prev1), min(end_frame, next1))
    tier2: List[Tuple[int, int]] = []
    if prev2 < tier1[0]:
        tier2.append((max(start_frame, prev2), tier1[0] - 1))
    if next2 > tier1[1]:
        tier2.append((tier1[1] + 1, min(end_frame, next2)))
    return tier1, tier2


def compute_disjoint_affected_spans(
    edited_frames: Sequence[int],
    sorted_key_frames: Sequence[int],
    start_frame: int,
    end_frame: int,
) -> Tuple[List[Tuple[int, int]], List[Tuple[int, int]]]:
    """
    Union per-edited-frame Tier-1 and Tier-2 spans so disjoint edits (such as
    retiming key 20 -> 100) skip untouched middle frames (e.g. 41..79)!
    """
    if not edited_frames:
        return [(start_frame, end_frame)], []

    keys = sorted(set(int(k) for k in sorted_key_frames if start_frame <= k <= end_frame))
    if not keys:
        return [(start_frame, end_frame)], []

    raw_t1: List[Tuple[int, int]] = []
    raw_t2: List[Tuple[int, int]] = []
    for ef in sorted(set(int(f) for f in edited_frames)):
        t1, t2_list = compute_affected_key_spans([ef], keys, start_frame, end_frame)
        raw_t1.append(t1)
        raw_t2.extend(t2_list)

    def _merge(intervals: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        if not intervals:
            return []
        ordered = sorted(intervals)
        merged = [ordered[0]]
        for s, e in ordered[1:]:
            ps, pe = merged[-1]
            if s <= pe + 1:
                merged[-1] = (ps, max(pe, e))
            else:
                merged.append((s, e))
        return merged

    merged_t1 = _merge(raw_t1)
    # Subtract Tier-1 frames from Tier-2 so frames aren't duplicated
    t1_set: Set[int] = set()
    for s, e in merged_t1:
        t1_set.update(range(s, e + 1))

    t2_frames = sorted(
        f for s, e in raw_t2 for f in range(s, e + 1) if f not in t1_set
    )
    merged_t2: List[Tuple[int, int]] = []
    for f in t2_frames:
        if not merged_t2 or f > merged_t2[-1][1] + 1:
            merged_t2.append((f, f))
        else:
            merged_t2[-1] = (merged_t2[-1][0], f)

    return merged_t1, merged_t2


def _dist_sq(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    dz = a[2] - b[2]
    return dx * dx + dy * dy + dz * dz


def _is_zero_vec3(v: Sequence[float], tol: float = 1e-6) -> bool:
    return abs(v[0]) <= tol and abs(v[1]) <= tol and abs(v[2]) <= tol


def _vec3_close(a: Sequence[float], b: Sequence[float], tol: float = 1e-6) -> bool:
    return abs(a[0] - b[0]) <= tol and abs(a[1] - b[1]) <= tol and abs(a[2] - b[2]) <= tol


def _resolve_curve_driven_nodes(curve_name: str, max_depth: int = 4) -> Set[str]:
    """Walk outgoing connections from an animCurve through blend/conversion nodes to find driven DAG/DG nodes."""
    driven: Set[str] = set()
    if not curve_name or not cmds.objExists(curve_name):
        return driven
    frontier = [curve_name]
    visited = {curve_name}
    for _ in range(max_depth):
        next_frontier: List[str] = []
        for n in frontier:
            try:
                outs = cmds.listConnections(n, source=False, destination=True, plugs=False) or []
            except Exception:
                outs = []
            for dst in outs:
                if dst in visited:
                    continue
                visited.add(dst)
                try:
                    nt = cmds.nodeType(dst)
                except Exception:
                    continue
                if nt in _PASSTHROUGH_CURVE_TYPES or nt.startswith("animBlendNode"):
                    next_frontier.append(dst)
                else:
                    driven.add(dst)
        if not next_frontier:
            break
        frontier = next_frontier
    return driven


def _mesh_has_deformer(shape_node: str) -> bool:
    """Return True if mesh shape has an active skinCluster/blendShape/geometryFilter deformer."""
    try:
        hist = cmds.listHistory(shape_node, pruneDagObjects=True) or []
        for h in hist:
            try:
                if cmds.objectType(h, isAType="geometryFilter"):
                    return True
            except Exception:
                pass
    except Exception:
        pass
    return False


def _is_safe_render_mesh_deformer(gf: str, excluded_shapes: Set[str]) -> bool:
    """True only when every geometry deformed by `gf` is an untracked render mesh with no rig pins."""
    try:
        geos = cmds.deformer(gf, q=True, geometry=True) or []
    except Exception:
        return False
    if not geos:
        return False
    for g in geos:
        if not cmds.objExists(g) or cmds.nodeType(g) != "mesh":
            return False
        if g in excluded_shapes or g.split("|")[-1] in excluded_shapes:
            return False
        try:
            future = cmds.listConnections(g, source=False, destination=True) or []
            for dst in future:
                dt = cmds.nodeType(dst)
                if dt in (
                    "follicle", "uvPin", "proximityPin", "pointOnPolyConstraint",
                    "geometryConstraint", "normalConstraint", "closestPointOnMesh",
                    "rivet", "joint", "motionPath",
                ) or dt.endswith("Constraint"):
                    return False
        except Exception:
            return False
    return True


def _cache_entry_om2_handles(entry: "TrackedTrailEntry") -> None:
    """Populate cached MObjectHandle / MDagPath / MPlug handles once per entry."""
    try:
        target = entry.mesh_shape if entry.mode in ("mesh_vtx", "mesh_center") else entry.eval_node
        sl = om2.MSelectionList()
        sl.add(target)
        mobj = sl.getDependNode(0)
        entry.obj_handle = om2.MObjectHandle(mobj)
        entry.dag_path = sl.getDagPath(0)
        fn_dep = om2.MFnDependencyNode(mobj)
        if entry.mode in ("mesh_vtx", "mesh_center"):
            entry.wmesh_plug = fn_dep.findPlug("worldMesh", False).elementByLogicalIndex(0)
        elif entry.mode in ("transform_wm", "transform_rp_wm", "transform_rp_pm"):
            entry.wm_plug = fn_dep.findPlug("worldMatrix", False).elementByLogicalIndex(0)
            entry.pm_plug = fn_dep.findPlug("parentMatrix", False).elementByLogicalIndex(0)
    except Exception:
        pass


@dataclass
class TrackedTrailEntry:
    source_obj: str
    eval_node: str
    mode: str = "transform_wm"  # transform_wm | transform_rp_wm | transform_rp_pm | mesh_vtx | mesh_center | cv_fallback
    mesh_shape: str = ""
    sample_vtx_indices: List[int] = field(default_factory=list)
    cached_rp: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    cached_rpt: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    rp_animated: bool = False
    key_frames: Set[int] = field(default_factory=set)
    world_points: Dict[int, Tuple[float, float, float]] = field(default_factory=dict)
    stale_frames: Set[int] = field(default_factory=set)
    start_frame: int = 1
    end_frame: int = 100
    # Cached OpenMaya handles & fast analytical eval state (zero-cmds steady state!)
    obj_handle: Optional[om2.MObjectHandle] = None
    dag_path: Optional[om2.MDagPath] = None
    wm_plug: Optional[om2.MPlug] = None
    pm_plug: Optional[om2.MPlug] = None
    wmesh_plug: Optional[om2.MPlug] = None
    upstream_curves: Set[str] = field(default_factory=set)
    fast_eval_fn: Optional[Callable[[om2.MTime, dict], Tuple[float, float, float]]] = None
    render_snap_dirty: bool = True
    render_snap: Optional[Tuple[Tuple[int, ...], Tuple[Tuple[float, float, float], ...], frozenset]] = None


class FluidMotionTrailEngine:
    """Zero-flicker, dirty-span incremental VP2 motion trail engine."""

    def __init__(self):
        self.entries: List[TrackedTrailEntry] = []
        self.tracked_sources: List[str] = []
        self.display_transform: Optional[str] = None
        self.display_shape: Optional[str] = None
        self._display_shape_handle: Optional[om2.MObjectHandle] = None

        # 3ds Max visual style parameters
        self.reference_camera: str = "world"
        self.fade_frames: int = 12            # 0 = all
        self.alpha_fade: bool = True
        self.increment: int = 1
        self.line_width: float = 1.5
        self.pre_color: Tuple[float, float, float] = (0.18, 0.90, 0.25)
        self.post_color: Tuple[float, float, float] = (0.95, 0.20, 0.20)
        self.key_x_color: Tuple[float, float, float] = (0.95, 0.95, 0.95)
        self.key_text_color: Tuple[float, float, float] = (1.0, 0.92, 0.25)
        self.show_frame_dots: bool = True
        self.show_key_x: bool = True
        self.show_key_labels: bool = True     # Real timeline frame numbers
        self.xray: bool = True
        self.font_size: int = 10
        self.budget_ms: float = 12.0

        # Priority frame queue (ordered highest-priority first; NEVER clears cached points!)
        self._pending_frames: List[int] = []
        self._pending_set: Set[int] = set()
        self._cam_inv_cache: Dict[int, om2.MMatrix] = {}
        self._curve_key_cache: Dict[str, Set[int]] = {}
        self._last_live_frame: Optional[int] = None
        self._last_live_pts: Dict[str, Tuple[float, float, float]] = {}
        self._use_live_for_cur: bool = False
        self._last_eval_ms: float = 0.0
        self._last_refresh_info: str = "就绪"
        self._fast_eval = fast_eval_graph.FastRigEvaluator()
        self._fast_eval_dirty: bool = True
        self._curve_to_entries: Dict[str, List[TrackedTrailEntry]] = {}

    # ------------------------------------------------------------------
    # Target Definition & Single-Node VP2 Display Lifecycle
    # ------------------------------------------------------------------

    def _extract_targets_from_selection(self) -> List[str]:
        """Extract valid spatial DAG/component targets from Maya selection without mutating state."""
        raw_sel = cmds.ls(selection=True, flatten=False) or []
        expanded: List[str] = []
        for s in raw_sel:
            if (
                DISPLAY_NODE_NAME in s
                or TOOL_GROUP_NAME in s
                or "fluid_motion_trail_" in s
            ):
                continue
            if ".vtx[" in s or ".cv[" in s:
                # Flatten component ranges (cap at 16 components so accidental whole-mesh selection stays fast)
                flat = cmds.ls(s, flatten=True) or []
                expanded.extend(flat[:16])
            else:
                # Ignore animCurves, animLayers, shaders, sets, etc. (critical for Graph Editor!)
                try:
                    if not (
                        cmds.objectType(s, isAType="transform")
                        or cmds.objectType(s) == "mesh"
                    ):
                        continue
                except Exception:
                    continue
                expanded.append(s)
        return expanded

    def set_targets_from_selection(self) -> List[str]:
        expanded = self._extract_targets_from_selection()
        if not expanded:
            return []
        self.tracked_sources = expanded
        return list(expanded)

    def set_targets(self, objects: Sequence[str]) -> List[str]:
        valid: List[str] = []
        for o in objects:
            if ".vtx[" in o or ".cv[" in o:
                flat = cmds.ls(o, flatten=True) or []
                valid.extend(c for c in flat[:16] if cmds.objExists(c))
            elif cmds.objExists(o):
                valid.append(o)
        self.tracked_sources = valid
        return list(valid)

    def _ensure_display_node(self) -> None:
        ensure_vp2_plugin_loaded()
        group = ensure_tool_group()
        with _NoUndo():
            if not self.display_transform or not cmds.objExists(self.display_transform):
                if cmds.objExists(DISPLAY_NODE_NAME):
                    self.display_transform = DISPLAY_NODE_NAME
                else:
                    self.display_transform = cmds.createNode(
                        "transform", name=DISPLAY_NODE_NAME, parent=group, skipSelect=True
                    )
                _safe_set_attr(f"{self.display_transform}.hiddenInOutliner", True)
                _lock_transform_channels(self.display_transform)

            shapes = cmds.listRelatives(self.display_transform, shapes=True, fullPath=True) or []
            if shapes and cmds.nodeType(shapes[0]) == PLUGIN_NODE_TYPE:
                self.display_shape = shapes[0]
            else:
                self.display_shape = cmds.createNode(
                    PLUGIN_NODE_TYPE,
                    name=f"{DISPLAY_NODE_NAME}Shape",
                    parent=self.display_transform,
                    skipSelect=True,
                )
            try:
                sl = om2.MSelectionList()
                sl.add(self.display_shape)
                self._display_shape_handle = om2.MObjectHandle(sl.getDependNode(0))
            except Exception:
                self._display_shape_handle = None

    def detach_scene_nodes_for_save(self) -> None:
        """
        Temporarily delete the lightweight VP2 display DAG node before Maya saves/exports
        so commercial `.ma`/`.mb` files contain ZERO plugin `requires` and ZERO trail nodes,
        while preserving 100% of cached trajectory points in memory!
        """
        with _NoUndo():
            for node in (self.display_transform, TOOL_GROUP_NAME):
                if node and cmds.objExists(node):
                    try:
                        cmds.delete(node)
                    except Exception:
                        pass
            if cmds.pluginInfo(PLUGIN_FILENAME, q=True, loaded=True):
                for orphan in cmds.ls(type=PLUGIN_NODE_TYPE, long=True) or []:
                    if cmds.objExists(orphan):
                        try:
                            cmds.delete(orphan)
                        except Exception:
                            pass
            self.display_transform = None
            self.display_shape = None
            self._display_shape_handle = None

    def restore_scene_nodes_after_save(self) -> None:
        """Instantaneously recreate the VP2 display node after save with all cached points intact."""
        if not self.entries:
            return
        self._ensure_display_node()
        self.push_to_render_bus(trigger_refresh=True)

    def clear_trails(self) -> None:
        bus = get_render_bus()
        bus["enabled"] = False
        bus["interactive_drag"] = False
        bus["version"] = int(bus.get("version", 0)) + 1
        bus["trails"] = []
        bus["cam_inv_cache"] = {}
        bus["cam_now_matrix"] = None

        with _NoUndo():
            self.entries.clear()
            self._pending_frames.clear()
            self._pending_set.clear()
            self._cam_inv_cache.clear()
            self._curve_key_cache.clear()
            self._last_live_frame = None
            self._last_live_pts.clear()
            self._use_live_for_cur = False
            self._fast_eval.clear()
            self._fast_eval_dirty = True
            self._curve_to_entries.clear()

            if self.display_transform and cmds.objExists(self.display_transform):
                try:
                    cmds.delete(self.display_transform)
                except Exception:
                    pass
            self.display_transform = None
            self.display_shape = None
            self._display_shape_handle = None

            if cmds.objExists(TOOL_GROUP_NAME):
                try:
                    cmds.delete(TOOL_GROUP_NAME)
                except Exception:
                    pass

            if cmds.pluginInfo(PLUGIN_FILENAME, q=True, loaded=True):
                for orphan in cmds.ls(type=PLUGIN_NODE_TYPE, long=True) or []:
                    if cmds.objExists(orphan):
                        try:
                            cmds.delete(orphan)
                        except Exception:
                            pass

        self._last_refresh_info = "已关闭"
        refresh_vp2_views()

    def _build_entry_for_source(self, src: str) -> Optional[TrackedTrailEntry]:
        if not cmds.objExists(src):
            return None

        # 1. Component vertex / CV (`obj.vtx[N]` or `obj.cv[N]`)
        m = _COMP_INDEX_RE.match(src)
        if m:
            base_obj, comp_kind, idx_str = m.group(1), m.group(2), m.group(3)
            comp_idx = int(idx_str)
            if comp_kind == "vtx":
                shape = base_obj
                if cmds.objectType(base_obj) != "mesh":
                    shapes = cmds.listRelatives(base_obj, shapes=True, noIntermediate=True, fullPath=True) or []
                    mesh_shapes = [s for s in shapes if cmds.objectType(s) == "mesh"]
                    if mesh_shapes:
                        shape = mesh_shapes[0]
                if cmds.objExists(shape) and cmds.objectType(shape) == "mesh":
                    return TrackedTrailEntry(
                        source_obj=src,
                        eval_node=base_obj,
                        mode="mesh_vtx",
                        mesh_shape=shape,
                        sample_vtx_indices=[comp_idx],
                    )
            return TrackedTrailEntry(source_obj=src, eval_node=base_obj, mode="cv_fallback")

        node_type = cmds.objectType(src)

        # 2. Mesh shape directly OR deforming/skinned mesh transform -> sample worldMesh center via MDGContext!
        mesh_shape_for_center = ""
        if node_type == "mesh":
            mesh_shape_for_center = src
        elif node_type == "transform":
            shapes = cmds.listRelatives(src, shapes=True, noIntermediate=True, fullPath=True) or []
            if shapes and all(cmds.objectType(s) == "mesh" for s in shapes):
                if _mesh_has_deformer(shapes[0]):
                    mesh_shape_for_center = shapes[0]

        if mesh_shape_for_center:
            # Pick up to 64 evenly-strided vertices so even 500k-poly skinned meshes evaluate in <0.05ms!
            try:
                sl = om2.MSelectionList()
                sl.add(mesh_shape_for_center)
                wmesh_plug = om2.MFnDependencyNode(sl.getDependNode(0)).findPlug("worldMesh", False).elementByLogicalIndex(0)
                n_verts = om2.MFnMesh(wmesh_plug.asMObject()).numVertices
                if n_verts <= 0:
                    return None
                if n_verts <= 64:
                    sample_indices = list(range(n_verts))
                else:
                    stride = max(1, n_verts // 64)
                    sample_indices = list(range(0, n_verts, stride))[:64]
                return TrackedTrailEntry(
                    source_obj=src,
                    eval_node=src,
                    mode="mesh_center",
                    mesh_shape=mesh_shape_for_center,
                    sample_vtx_indices=sample_indices,
                )
            except Exception:
                pass

        # 3. Joint or Transform — detect rotatePivot / rotatePivotTranslate / scalePivot accurately!
        if node_type == "joint":
            return TrackedTrailEntry(source_obj=src, eval_node=src, mode="transform_wm")

        if cmds.objExists(f"{src}.worldMatrix[0]"):
            rp = (0.0, 0.0, 0.0)
            rpt = (0.0, 0.0, 0.0)
            sp = (0.0, 0.0, 0.0)
            st = (0.0, 0.0, 0.0)
            rp_anim = False
            try:
                if cmds.objExists(f"{src}.rotatePivot"):
                    rp = tuple(float(v) for v in cmds.getAttr(f"{src}.rotatePivot")[0])
                    rp_anim = bool(cmds.listConnections(f"{src}.rotatePivot", s=True, d=False))
                if cmds.objExists(f"{src}.rotatePivotTranslate"):
                    rpt = tuple(float(v) for v in cmds.getAttr(f"{src}.rotatePivotTranslate")[0])
                    rp_anim = rp_anim or bool(cmds.listConnections(f"{src}.rotatePivotTranslate", s=True, d=False))
                if cmds.objExists(f"{src}.scalePivot"):
                    sp = tuple(float(v) for v in cmds.getAttr(f"{src}.scalePivot")[0])
                if cmds.objExists(f"{src}.scalePivotTranslate"):
                    st = tuple(float(v) for v in cmds.getAttr(f"{src}.scalePivotTranslate")[0])
            except Exception:
                pass

            if not rp_anim and _is_zero_vec3(rp) and _is_zero_vec3(rpt) and _is_zero_vec3(st):
                mode = "transform_wm"
            elif not rp_anim and _vec3_close(sp, rp) and _is_zero_vec3(st):
                # Exact with scale, rotate, translate, AND offsetParentMatrix in 1 getAttr!
                mode = "transform_rp_wm"
            else:
                # General exact formula: (rp + rpt + t) * parentMatrix[0]
                mode = "transform_rp_pm"

            return TrackedTrailEntry(
                source_obj=src,
                eval_node=src,
                mode=mode,
                cached_rp=rp,
                cached_rpt=rpt,
                rp_animated=rp_anim,
            )

        return None

    def rebuild_trails(self, preserve_display_node: bool = False) -> bool:
        """
        Create/recreate tracked entries for tracked_sources.
        NEVER calls `cmds.select(..., replace=True)` so Graph Editor key/curve
        selections and focus are never hijacked!
        When `preserve_display_node=True`, reuses the existing VP2 display DAG
        node with zero DAG churn (ideal for Auto-Select switching).
        """
        if not self.tracked_sources:
            self.clear_trails()
            return False

        if preserve_display_node and self.display_shape and cmds.objExists(self.display_shape):
            self.entries.clear()
            self._pending_frames.clear()
            self._pending_set.clear()
            self._cam_inv_cache.clear()
            self._curve_key_cache.clear()
            self._last_live_frame = None
            self._last_live_pts.clear()
            self._use_live_for_cur = False
            self._fast_eval.clear()
            self._fast_eval_dirty = True
            self._curve_to_entries.clear()
        else:
            self.clear_trails()
            self._ensure_display_node()

        with _NoUndo():
            for src in self.tracked_sources:
                entry = self._build_entry_for_source(src)
                if entry is not None:
                    _cache_entry_om2_handles(entry)
                    self.entries.append(entry)

        if not self.entries:
            self.clear_trails()
            return False

        self.schedule_full_refresh(clear_cache=True)
        return True

    def prune_missing_entries(self) -> bool:
        """Zero-cmds alive check using cached MObjectHandle; removes deleted entries."""
        alive: List[TrackedTrailEntry] = []
        changed = False
        for e in self.entries:
            if e.obj_handle is not None and e.mode != "cv_fallback":
                ok = bool(e.obj_handle.isValid() and e.obj_handle.isAlive())
            else:
                target = e.mesh_shape if e.mode in ("mesh_vtx", "mesh_center") else e.source_obj
                ok = bool(cmds.objExists(target))
            if ok:
                alive.append(e)
            else:
                changed = True
        if changed:
            self.entries = alive
            self.tracked_sources = [e.source_obj for e in alive]
            self._fast_eval_dirty = True
            self._curve_to_entries.clear()
            if not alive:
                self.clear_trails()
                return False
            self.push_to_render_bus(trigger_refresh=True)
        return bool(self.entries)

    def push_to_render_bus(self, trigger_refresh: bool = True) -> None:
        bus = get_render_bus()
        bus["enabled"] = bool(self.entries)
        bus["style"] = {
            "line_width": float(self.line_width),
            "pre_color": self.pre_color,
            "post_color": self.post_color,
            "key_x_color": self.key_x_color,
            "key_text_color": self.key_text_color,
            "show_frame_dots": bool(self.show_frame_dots),
            "show_key_x": bool(self.show_key_x),
            "show_key_labels": bool(self.show_key_labels),
            "xray": bool(self.xray),
            "fade_frames": int(self.fade_frames),
            "alpha_fade": bool(self.alpha_fade),
            "font_size": int(self.font_size),
            "increment": max(1, int(self.increment)),
        }
        bus["camera_name"] = self.reference_camera
        bus["cam_inv_cache"] = self._cam_inv_cache
        bus["cam_now_matrix"] = self._get_current_camera_matrix()

        # Rebuild immutable sorted snapshot ONLY for entries whose data actually changed!
        snaps = []
        for e in self.entries:
            if e.render_snap_dirty or e.render_snap is None:
                pts = e.world_points
                if pts:
                    frames_t = tuple(sorted(pts.keys()))
                    xyz_t = tuple(pts[f] for f in frames_t)
                    e.render_snap = (frames_t, xyz_t, frozenset(e.key_frames))
                else:
                    e.render_snap = None
                e.render_snap_dirty = False
            if e.render_snap is not None:
                snaps.append(e.render_snap)
        bus["trails"] = snaps
        bus["version"] = int(bus.get("version", 0)) + 1
        if trigger_refresh:
            refresh_vp2_views(self.display_shape, display_mobj_handle=self._display_shape_handle)

    def apply_styles_all(self) -> None:
        self.push_to_render_bus(trigger_refresh=True)

    def set_reference_camera(self, camera_name: str) -> None:
        self.reference_camera = camera_name or "world"
        self._cam_inv_cache.clear()
        if self.reference_camera != "world" and not cmds.objExists(self.reference_camera):
            self.reference_camera = "world"
        self.reproject_camera_space()

    # ------------------------------------------------------------------
    # Bounds, Keyframe Introspection & Dirty-Span Incremental Scheduling
    # ------------------------------------------------------------------

    def _playback_frame_bounds(self) -> Tuple[int, int]:
        s = int(round(cmds.playbackOptions(q=True, minTime=True)))
        e = int(round(cmds.playbackOptions(q=True, maxTime=True)))
        if e <= s:
            e = s + 1
        return s, e

    def _visible_window(self, cur_i: int, start_f: int, end_f: int) -> Tuple[int, int]:
        if self.fade_frames > 0:
            return (max(start_f, cur_i - self.fade_frames - 2), min(end_f, cur_i + self.fade_frames + 2))
        return (start_f, end_f)

    def _query_object_keyframes(self, obj: str, start_f: int, end_f: int) -> Set[int]:
        if not obj or ".vtx[" in obj or ".cv[" in obj or not cmds.objExists(obj):
            return set()
        try:
            ks = cmds.keyframe(obj, q=True, tc=True, time=(start_f, end_f)) or []
            return set(int(round(k)) for k in ks if start_f <= k <= end_f)
        except Exception:
            return set()

    def _query_curve_keyframes(self, curve_name: str, start_f: int, end_f: int) -> Set[int]:
        if not curve_name or not cmds.objExists(curve_name):
            return set()
        try:
            ks = cmds.keyframe(curve_name, q=True, tc=True, time=(start_f, end_f)) or []
            return set(int(round(k)) for k in ks if start_f <= k <= end_f)
        except Exception:
            return set()

    def _seed_entry_curve_caches(
        self,
        start_f: int,
        end_f: int,
        target_entries: Optional[Sequence[TrackedTrailEntry]] = None,
    ) -> None:
        """Pre-populate per-curve keyframe cache for tracked entries so single-channel retimes/deletes are ALWAYS caught."""
        pool = self.entries if target_entries is None else target_entries
        for entry in pool:
            src = entry.source_obj
            if not src or ".vtx[" in src or ".cv[" in src or not cmds.objExists(src):
                continue
            try:
                # cmds.keyframe(q=True, name=True) returns ALL driving animCurves (including AnimLayers!)
                crvs = cmds.keyframe(src, q=True, name=True) or []
            except Exception:
                crvs = []
            for crv in crvs:
                if crv not in self._curve_key_cache:
                    self._curve_key_cache[crv] = self._query_curve_keyframes(crv, start_f, end_f)

    def _refresh_all_entry_keyframes(
        self,
        start_f: int,
        end_f: int,
        target_entries: Optional[Sequence[TrackedTrailEntry]] = None,
    ) -> Tuple[bool, Set[int], Set[int]]:
        """
        Update cached keyframe sets on target entries (or all entries).
        Returns: (any_changed, symmetric_diff_keys, union_of_old_and_new_keys).
        """
        changed = False
        diff_keys: Set[int] = set()
        all_keys: Set[int] = set()
        pool = self.entries if target_entries is None else target_entries
        for entry in pool:
            entry.start_frame = start_f
            entry.end_frame = end_f
            old_keys = entry.key_frames
            new_keys = self._query_object_keyframes(entry.source_obj, start_f, end_f)
            all_keys.update(old_keys)
            all_keys.update(new_keys)
            if new_keys != old_keys:
                diff_keys.update(old_keys ^ new_keys)
                entry.key_frames = new_keys
                entry.render_snap_dirty = True
                changed = True
        self._seed_entry_curve_caches(start_f, end_f, target_entries=pool)
        return changed, diff_keys, all_keys

    def _ensure_fast_eval_compiled(self, start_f: int, end_f: int) -> None:
        """Compile analytical C++ MFnAnimCurve evaluators & curve->entries map."""
        if not self.entries:
            return
        if not self._fast_eval_dirty and self._fast_eval.is_valid():
            return
        self._fast_eval.clear()
        self._curve_to_entries.clear()
        ui_unit = om2.MTime.uiUnit()

        mid_f = (start_f + end_f) // 2
        probes = [start_f]
        if mid_f != start_f:
            probes.append(mid_f)
        elif end_f != start_f:
            probes.append(end_f)

        def _dg_verify_sample(entry: TrackedTrailEntry, f_int: int):
            ctx = om2.MDGContext(om2.MTime(float(f_int), ui_unit))
            return self._sample_single_entry(entry, f_int, is_live=False, ui_unit=ui_unit, dg_ctx=ctx)

        for entry in self.entries:
            fn, up_curves = self._fast_eval.compile_and_verify_entry(
                entry, probes, ui_unit, _dg_verify_sample, tol_cm=0.01
            )
            entry.fast_eval_fn = fn
            # Merge direct keyframe curves on the source so AnimLayer/key-only curves map too
            try:
                if entry.mode not in ("mesh_vtx", "mesh_center", "cv_fallback"):
                    up_curves.update(cmds.keyframe(entry.source_obj, q=True, name=True) or [])
            except Exception:
                pass
            entry.upstream_curves = up_curves
            for cn in up_curves:
                self._curve_to_entries.setdefault(cn, []).append(entry)

        self._fast_eval_dirty = False

    def _enqueue_frames_priority(self, frames: Sequence[int], prepend: bool = True) -> int:
        added = []
        for f in frames:
            if f not in self._pending_set:
                added.append(f)
                self._pending_set.add(f)
        if not added:
            return 0
        if prepend:
            self._pending_frames = added + self._pending_frames
        else:
            self._pending_frames.extend(added)
        return len(added)

    def schedule_full_refresh(
        self,
        center_frame: Optional[float] = None,
        full_range: bool = False,
        clear_cache: bool = False,
    ) -> int:
        """
        Schedule visible (or full) range refresh.
        By default (`clear_cache=False`), NEVER wipes existing `world_points`
        so the trail stays 100% solid and never disappears or flickers!
        """
        if not self.prune_missing_entries():
            return 0
        self._ensure_display_node()
        start_f, end_f = self._playback_frame_bounds()
        cur_f = float(cmds.currentTime(q=True)) if center_frame is None else float(center_frame)
        cur_i = int(round(cur_f))
        step = max(1, int(self.increment))

        self._refresh_all_entry_keyframes(start_f, end_f)

        if self.fade_frames > 0 and not full_range:
            win_s, win_e = self._visible_window(cur_i, start_f, end_f)
        else:
            win_s, win_e = start_f, end_f

        target_frames = list(range(win_s, win_e + 1, step))
        if win_e not in target_frames:
            target_frames.append(win_e)
        prioritized = sorted(target_frames, key=lambda f: abs(cur_f - f))

        self._pending_frames = list(prioritized)
        self._pending_set = set(prioritized)
        self._cam_inv_cache.clear()

        if clear_cache:
            for entry in self.entries:
                entry.world_points.clear()
                entry.stale_frames.clear()
                entry.render_snap_dirty = True
            self._fast_eval_dirty = True
        else:
            vis_set = set(prioritized)
            for entry in self.entries:
                for f in list(entry.world_points.keys()):
                    if f < start_f or f > end_f:
                        del entry.world_points[f]
                        entry.render_snap_dirty = True
                    elif f not in vis_set:
                        entry.stale_frames.add(f)

        # Immediately update current frame in-place (zero-lag feedback!)
        self._use_live_for_cur = False
        seed_pts = self._sample_all_entries_at_frame(self.entries, cur_i, use_live_cur=False)
        for entry in self.entries:
            if entry.source_obj in seed_pts:
                entry.world_points[cur_i] = seed_pts[entry.source_obj]
                entry.stale_frames.discard(cur_i)
                entry.render_snap_dirty = True
        self._snapshot_live_baseline()
        self._pending_set.discard(cur_i)
        if cur_i in self._pending_frames:
            self._pending_frames.remove(cur_i)

        self._last_refresh_info = f"刷新 {len(self._pending_frames)} 帧"
        self.push_to_render_bus(trigger_refresh=True)
        return len(self._pending_frames)

    def _probe_targets_changed(
        self,
        probe_frames: Sequence[int],
        live_frame: int,
        use_live_cur: bool = False,
        tol_cm: float = 1e-4,
        candidate_entries: Optional[Sequence[TrackedTrailEntry]] = None,
    ) -> List[TrackedTrailEntry]:
        """
        Ultra-fast dirty probe returning the EXACT list of entries that actually moved
        (empty list => unrelated edit, 0 frames recomputed!).
        """
        pool = self.entries if candidate_entries is None else candidate_entries
        if not pool:
            return []
        tol_sq = tol_cm * tol_cm
        moved: List[TrackedTrailEntry] = []
        moved_ids: Set[int] = set()

        for f in probe_frames:
            sampled = self._sample_all_entries_at_frame(
                pool, f, live_frame=live_frame, use_live_cur=use_live_cur
            )
            for entry in pool:
                new_pt = sampled.get(entry.source_obj)
                if new_pt is None:
                    continue
                old_pt = entry.world_points.get(f)
                if old_pt is None or _dist_sq(new_pt, old_pt) > tol_sq:
                    entry.world_points[f] = new_pt
                    entry.stale_frames.discard(f)
                    entry.render_snap_dirty = True
                    eid = id(entry)
                    if eid not in moved_ids:
                        moved_ids.add(eid)
                        moved.append(entry)
        return moved

    def schedule_dirty_span_refresh(
        self,
        edited_frames: Sequence[int],
        driver_objects: Sequence[str] = (),
        extra_keys: Sequence[int] = (),
        center_frame: Optional[float] = None,
        use_probe_skip: bool = False,
        force_visible_if_empty: bool = False,
        use_live_cur: bool = False,
        target_entries: Optional[Sequence[TrackedTrailEntry]] = None,
    ) -> int:
        """
        Surgical incremental refresh with PER-ENTRY selective dirty marking:
        When `target_entries` is identified (or discovered by probe), ONLY those
        entries are marked stale & recomputed — untouched trails cost 0 ms!
        """
        if not self.prune_missing_entries():
            return 0
        self._ensure_display_node()
        start_f, end_f = self._playback_frame_bounds()
        real_cur_i = int(round(cmds.currentTime(q=True)))
        cur_f = float(cmds.currentTime(q=True)) if center_frame is None else float(center_frame)
        cur_i = int(round(cur_f))
        step = max(1, int(self.increment))

        active_entries: List[TrackedTrailEntry] = (
            list(target_entries) if target_entries is not None else list(self.entries)
        )
        keys_changed, entry_key_diff, entry_all_keys = self._refresh_all_entry_keyframes(
            start_f, end_f, target_entries=active_entries
        )

        combined_keys: Set[int] = set(entry_all_keys)
        combined_keys.update(int(round(k)) for k in extra_keys if start_f <= k <= end_f)
        for obj in driver_objects:
            if obj and cmds.objExists(obj):
                combined_keys.update(self._query_object_keyframes(obj, start_f, end_f))

        eff_edited_set: Set[int] = set(
            int(round(f)) for f in edited_frames if start_f <= int(round(f)) <= end_f
        )
        eff_edited_set.update(f for f in entry_key_diff if start_f <= f <= end_f)

        win_s, win_e = self._visible_window(cur_i, start_f, end_f)

        if force_visible_if_empty and not edited_frames:
            probe_pts = [cur_i]
            span_w = max(1, win_e - win_s)
            for frac in (0.15, 0.35, 0.65, 0.85):
                pf = int(round(win_s + span_w * frac))
                if pf not in probe_pts and start_f <= pf <= end_f:
                    probe_pts.append(pf)
            if use_probe_skip and not keys_changed:
                moved = self._probe_targets_changed(
                    probe_pts, live_frame=real_cur_i, use_live_cur=use_live_cur, candidate_entries=active_entries
                )
                if not moved:
                    self._last_refresh_info = "无影响 (跳过)"
                    return 0
                active_entries = moved
            if target_entries is not None and len(active_entries) < len(self.entries):
                # Full visible refresh ONLY for affected entries!
                vis_frames = list(range(win_s, win_e + 1, step))
                if win_e not in vis_frames:
                    vis_frames.append(win_e)
                vis_frames.sort(key=lambda f: abs(cur_f - f))
                for entry in active_entries:
                    entry.stale_frames.update(vis_frames)
                n_q = self._enqueue_frames_priority(vis_frames, prepend=True)
                self._last_refresh_info = f"局部 {len(active_entries)}/{len(self.entries)} 条 ({n_q} 帧)"
                self.push_to_render_bus(trigger_refresh=True)
                return n_q
            return self.schedule_full_refresh(center_frame=cur_f, full_range=False, clear_cache=False)

        if not eff_edited_set:
            eff_edited_set.add(cur_i)

        eff_edited = sorted(eff_edited_set)
        tier1_spans, tier2_spans = compute_disjoint_affected_spans(
            eff_edited, sorted(combined_keys), start_f, end_f
        )

        # Probe check to skip unrelated edits AND narrow down moved entries!
        if use_probe_skip and not keys_changed:
            probe_set: List[int] = []
            for ef in eff_edited[:4]:
                if ef not in probe_set:
                    probe_set.append(ef)
            if cur_i not in probe_set and start_f <= cur_i <= end_f:
                probe_set.append(cur_i)
            for s1, e1 in tier1_spans[:3]:
                for pf in ((s1 + e1) // 2, (s1 + cur_i) // 2, (cur_i + e1) // 2):
                    if start_f <= pf <= end_f and pf not in probe_set:
                        probe_set.append(pf)
                        if len(probe_set) >= 6:
                            break
            moved = self._probe_targets_changed(
                probe_set, live_frame=real_cur_i, use_live_cur=use_live_cur, candidate_entries=active_entries
            )
            if not moved:
                self._last_refresh_info = "无影响 (跳过)"
                return 0
            active_entries = moved

        self._use_live_for_cur = bool(use_live_cur)

        t1_vis_set: Set[int] = set()
        t2_vis_set: Set[int] = set()
        offscreen_stale: Set[int] = set()

        for s1, e1 in tier1_spans:
            for f in range(s1, e1 + 1, step):
                if win_s <= f <= win_e:
                    t1_vis_set.add(f)
                else:
                    offscreen_stale.add(f)
            if win_s <= e1 <= win_e:
                t1_vis_set.add(e1)
            else:
                offscreen_stale.add(e1)

        for s2, e2 in tier2_spans:
            for f in range(s2, e2 + 1, step):
                if f in t1_vis_set:
                    continue
                if win_s <= f <= win_e:
                    t2_vis_set.add(f)
                else:
                    offscreen_stale.add(f)
            if e2 not in t1_vis_set:
                if win_s <= e2 <= win_e:
                    t2_vis_set.add(e2)
                else:
                    offscreen_stale.add(e2)

        t1_vis = sorted(t1_vis_set, key=lambda f: abs(cur_f - f))
        t2_vis = sorted(t2_vis_set, key=lambda f: abs(cur_f - f))

        # Selective dirty marking: ONLY active_entries get marked stale!
        for entry in active_entries:
            entry.stale_frames.update(offscreen_stale)
            entry.stale_frames.update(t1_vis)
            entry.stale_frames.update(t2_vis)

        if self.reference_camera != "world":
            for f in t1_vis:
                self._cam_inv_cache.pop(f, None)
            for f in t2_vis:
                self._cam_inv_cache.pop(f, None)
            for f in offscreen_stale:
                self._cam_inv_cache.pop(f, None)

        n1 = self._enqueue_frames_priority(t1_vis, prepend=True)
        n2 = self._enqueue_frames_priority(t2_vis, prepend=False)
        total_q = n1 + n2

        if total_q > 0 and tier1_spans:
            span_lo = tier1_spans[0][0]
            span_hi = tier1_spans[-1][1]
            self._last_refresh_info = f"局部 {len(active_entries)}/{len(self.entries)} 条 {span_lo}~{span_hi} ({total_q} 帧)"
        elif keys_changed:
            self._last_refresh_info = "关键帧标记已更新"

        if total_q == 0 and keys_changed:
            self.push_to_render_bus(trigger_refresh=True)
        return total_q

    def schedule_from_curve_edits(self, edited_curve_names: Sequence[str] = ()) -> int:
        """
        Smart handler triggered by Maya's real `MAnimMessage.addAnimCurveEditedCallback`.
        Selectively narrows dirty marking to ONLY entries driven by the edited curves!
        """
        if not self.prune_missing_entries():
            return 0
        start_f, end_f = self._playback_frame_bounds()
        if not self._fast_eval_dirty and not self._fast_eval.is_valid():
            self._fast_eval_dirty = True
        self._ensure_fast_eval_compiled(start_f, end_f)

        tracked_set = {e.source_obj for e in self.entries} | {e.eval_node for e in self.entries}
        edited_frames: Set[int] = set()
        driver_objs: Set[str] = set(cmds.ls(selection=True) or [])
        extra_keys: Set[int] = set()
        touches_tracked_directly = False
        affected_entries: List[TrackedTrailEntry] = []
        affected_ids: Set[int] = set()
        saw_unknown_curve = False

        try:
            sel_key_times = cmds.keyframe(q=True, selected=True, timeChange=True) or []
            for t in sel_key_times:
                edited_frames.add(int(round(t)))
        except Exception:
            pass

        saw_unseen_curve = False
        for crv in edited_curve_names:
            if not crv or not cmds.objExists(crv):
                continue
            new_ck = self._query_curve_keyframes(crv, start_f, end_f)
            old_ck = self._curve_key_cache.get(crv)
            if old_ck is not None:
                edited_frames.update(old_ck ^ new_ck)
                extra_keys.update(old_ck)
            else:
                saw_unseen_curve = True
            self._curve_key_cache[crv] = new_ck
            extra_keys.update(new_ck)

            try:
                crv_sel_times = cmds.keyframe(crv, q=True, selected=True, timeChange=True) or []
                for t in crv_sel_times:
                    edited_frames.add(int(round(t)))
            except Exception:
                pass

            mapped = self._curve_to_entries.get(crv)
            if mapped:
                touches_tracked_directly = True
                for e in mapped:
                    eid = id(e)
                    if eid not in affected_ids:
                        affected_ids.add(eid)
                        affected_entries.append(e)
            else:
                saw_unknown_curve = True
                driven = _resolve_curve_driven_nodes(crv)
                driver_objs.update(driven)
                if driven & tracked_set:
                    touches_tracked_directly = True
                    for e in self.entries:
                        if (e.source_obj in driven or e.eval_node in driven) and id(e) not in affected_ids:
                            affected_ids.add(id(e))
                            affected_entries.append(e)

        narrow_targets = affected_entries if (affected_entries and not saw_unknown_curve) else None
        has_any_edited_info = bool(edited_frames) and not saw_unseen_curve
        return self.schedule_dirty_span_refresh(
            edited_frames=sorted(edited_frames) if has_any_edited_info else [],
            driver_objects=list(driver_objs),
            extra_keys=list(extra_keys),
            use_probe_skip=(not touches_tracked_directly) or bool(saw_unknown_curve),
            force_visible_if_empty=not has_any_edited_info,
            target_entries=narrow_targets,
        )

    def schedule_from_graph_editor_edit(self) -> int:
        """Backwards-compatible alias for `schedule_from_curve_edits()`."""
        return self.schedule_from_curve_edits(())

    def schedule_from_drag_release(self) -> int:
        """Smart handler for `DragRelease`: finds moved entries via OM2 and updates ONLY their spans."""
        sel_objs = cmds.ls(selection=True) or []
        cur_i = int(round(cmds.currentTime(q=True)))
        # Detect specifically which entries moved at cur_i using fast live OM2 matrix reads!
        live_pts = self._sample_all_entries_at_frame(self.entries, cur_i, live_frame=cur_i, use_live_cur=True)
        moved_entries: List[TrackedTrailEntry] = []
        for e in self.entries:
            np = live_pts.get(e.source_obj)
            op = e.world_points.get(cur_i)
            if np is not None and (op is None or _dist_sq(np, op) > 1e-8):
                moved_entries.append(e)
        return self.schedule_dirty_span_refresh(
            edited_frames=[cur_i],
            driver_objects=sel_objs,
            use_probe_skip=not bool(moved_entries),
            use_live_cur=True,
            target_entries=moved_entries if moved_entries else None,
        )

    def schedule_from_undo_redo(self) -> int:
        """Smart handler for `Undo`/`Redo`: re-compiles fast graph & refreshes in-place."""
        self._curve_key_cache.clear()
        self._fast_eval_dirty = True
        return self.schedule_full_refresh(clear_cache=False)

    def schedule_visible_window_lazy(self, center_frame: Optional[float] = None) -> bool:
        """
        On timeline scrub (`timeChanged`), enqueue ONLY uncached or `stale` frames
        inside `[cur - fade - 2, cur + fade + 2]`. Clean cached frames cost 0 ms!
        """
        if not self.entries:
            return False
        start_f, end_f = self._playback_frame_bounds()
        cur_f = float(cmds.currentTime(q=True)) if center_frame is None else float(center_frame)
        cur_i = int(round(cur_f))
        step = max(1, int(self.increment))

        win_s, win_e = self._visible_window(cur_i, start_f, end_f)
        check_frames = list(range(win_s, win_e + 1, step))
        if win_e not in check_frames:
            check_frames.append(win_e)

        need_cam = self.reference_camera != "world"
        missing_or_stale: List[int] = []
        for f in check_frames:
            if f in self._pending_set:
                continue
            if need_cam and f not in self._cam_inv_cache:
                missing_or_stale.append(f)
                continue
            if any((f not in e.world_points) or (f in e.stale_frames) for e in self.entries):
                missing_or_stale.append(f)

        if not missing_or_stale:
            return False

        missing_or_stale.sort(key=lambda f: abs(cur_f - f))
        self._enqueue_frames_priority(missing_or_stale, prepend=True)
        return True

    def _snapshot_live_baseline(self) -> None:
        """Record current live viewport positions so the watchdog only reacts to REAL live edits."""
        if not self.entries:
            self._last_live_frame = None
            self._last_live_pts.clear()
            return
        cur_i = int(round(cmds.currentTime(q=True)))
        self._last_live_frame = cur_i
        self._last_live_pts = self._sample_all_entries_at_frame(
            self.entries, cur_i, live_frame=cur_i, use_live_cur=True
        )

    def sync_live_current_frame(self, tol_cm: float = 1e-4) -> bool:
        """
        Ultra-fast (~0.015 ms) live check at `currentTime` WITHOUT DG time re-eval.
        Compares against the previous live baseline at `cur_i` so it immediately reflects
        unkeyed viewport drags / Channel Box edits while NEVER overwriting curve edits!
        """
        if not self.entries:
            return False
        cur_i = int(round(cmds.currentTime(q=True)))
        sampled = self._sample_all_entries_at_frame(
            self.entries, cur_i, live_frame=cur_i, use_live_cur=True
        )
        if self._last_live_frame != cur_i:
            self._last_live_frame = cur_i
            self._last_live_pts = dict(sampled)
            return False

        tol_sq = tol_cm * tol_cm
        moved = False
        for entry in self.entries:
            new_pt = sampled.get(entry.source_obj)
            if new_pt is None:
                continue
            prev_live = self._last_live_pts.get(entry.source_obj)
            if prev_live is None or _dist_sq(new_pt, prev_live) > tol_sq:
                self._last_live_pts[entry.source_obj] = new_pt
                entry.world_points[cur_i] = new_pt
                entry.stale_frames.discard(cur_i)
                moved = True
        if moved:
            for entry in self.entries:
                if entry.source_obj in self._last_live_pts:
                    entry.render_snap_dirty = True
            self.push_to_render_bus(trigger_refresh=True)
        return moved

    # ------------------------------------------------------------------
    # Frame Sampling (Cached OM2 MPlugs + FastRigEvaluator + Isolated DG)
    # ------------------------------------------------------------------

    def _sample_single_entry(
        self,
        entry: TrackedTrailEntry,
        frame: int,
        is_live: bool,
        ui_unit: int,
        dg_ctx: Optional[om2.MDGContext] = None,
    ) -> Optional[Tuple[float, float, float]]:
        mode = entry.mode

        if mode == "transform_wm":
            try:
                if is_live and entry.dag_path is not None and entry.dag_path.isValid():
                    mat = entry.dag_path.inclusiveMatrix()
                    return (float(mat[12]), float(mat[13]), float(mat[14]))
                if entry.wm_plug is not None and not entry.wm_plug.isNull:
                    ctx = dg_ctx if dg_ctx is not None else om2.MDGContext(om2.MTime(float(frame), ui_unit))
                    mat = om2.MFnMatrixData(entry.wm_plug.asMObject(ctx)).matrix()
                    return (float(mat[12]), float(mat[13]), float(mat[14]))
                mat = (
                    cmds.getAttr(f"{entry.eval_node}.worldMatrix[0]")
                    if is_live
                    else cmds.getAttr(f"{entry.eval_node}.worldMatrix[0]", time=float(frame))
                )
                if mat and len(mat) >= 15:
                    return (float(mat[12]), float(mat[13]), float(mat[14]))
            except Exception:
                return None

        elif mode == "transform_rp_wm":
            try:
                rp = entry.cached_rp
                if is_live and entry.dag_path is not None and entry.dag_path.isValid():
                    m = entry.dag_path.inclusiveMatrix()
                    return (
                        float(rp[0] * m[0] + rp[1] * m[4] + rp[2] * m[8] + m[12]),
                        float(rp[0] * m[1] + rp[1] * m[5] + rp[2] * m[9] + m[13]),
                        float(rp[0] * m[2] + rp[1] * m[6] + rp[2] * m[10] + m[14]),
                    )
                if entry.wm_plug is not None and not entry.wm_plug.isNull:
                    ctx = dg_ctx if dg_ctx is not None else om2.MDGContext(om2.MTime(float(frame), ui_unit))
                    m = om2.MFnMatrixData(entry.wm_plug.asMObject(ctx)).matrix()
                    return (
                        float(rp[0] * m[0] + rp[1] * m[4] + rp[2] * m[8] + m[12]),
                        float(rp[0] * m[1] + rp[1] * m[5] + rp[2] * m[9] + m[13]),
                        float(rp[0] * m[2] + rp[1] * m[6] + rp[2] * m[10] + m[14]),
                    )
                mat = (
                    cmds.getAttr(f"{entry.eval_node}.worldMatrix[0]")
                    if is_live
                    else cmds.getAttr(f"{entry.eval_node}.worldMatrix[0]", time=float(frame))
                )
                if mat and len(mat) == 16:
                    pt = om2.MPoint(rp[0], rp[1], rp[2], 1.0) * om2.MMatrix(mat)
                    return (float(pt.x), float(pt.y), float(pt.z))
            except Exception:
                return None

        elif mode == "transform_rp_pm":
            try:
                f_val = float(frame)
                if is_live:
                    pm = (
                        entry.dag_path.exclusiveMatrix()
                        if (entry.dag_path is not None and entry.dag_path.isValid())
                        else om2.MMatrix(cmds.getAttr(f"{entry.eval_node}.parentMatrix[0]"))
                    )
                    t = cmds.getAttr(f"{entry.eval_node}.translate")[0]
                    rp = cmds.getAttr(f"{entry.eval_node}.rotatePivot")[0] if entry.rp_animated else entry.cached_rp
                    rpt = cmds.getAttr(f"{entry.eval_node}.rotatePivotTranslate")[0] if entry.rp_animated else entry.cached_rpt
                else:
                    if entry.pm_plug is not None and not entry.pm_plug.isNull:
                        ctx = dg_ctx if dg_ctx is not None else om2.MDGContext(om2.MTime(f_val, ui_unit))
                        pm = om2.MFnMatrixData(entry.pm_plug.asMObject(ctx)).matrix()
                    else:
                        pm = om2.MMatrix(cmds.getAttr(f"{entry.eval_node}.parentMatrix[0]", time=f_val))
                    t = cmds.getAttr(f"{entry.eval_node}.translate", time=f_val)[0]
                    rp = cmds.getAttr(f"{entry.eval_node}.rotatePivot", time=f_val)[0] if entry.rp_animated else entry.cached_rp
                    rpt = cmds.getAttr(f"{entry.eval_node}.rotatePivotTranslate", time=f_val)[0] if entry.rp_animated else entry.cached_rpt
                pt = om2.MPoint(rp[0] + rpt[0] + t[0], rp[1] + rpt[1] + t[1], rp[2] + rpt[2] + t[2], 1.0) * pm
                return (float(pt.x), float(pt.y), float(pt.z))
            except Exception:
                return None

        elif mode == "mesh_vtx":
            try:
                wplug = entry.wmesh_plug
                if wplug is None or wplug.isNull:
                    sl = om2.MSelectionList()
                    sl.add(entry.mesh_shape)
                    wplug = om2.MFnDependencyNode(sl.getDependNode(0)).findPlug("worldMesh", False).elementByLogicalIndex(0)
                    entry.wmesh_plug = wplug
                if is_live:
                    mesh_obj = wplug.asMObject()
                else:
                    ctx = dg_ctx if dg_ctx is not None else om2.MDGContext(om2.MTime(float(frame), ui_unit))
                    mesh_obj = wplug.asMObject(ctx)
                pt = om2.MFnMesh(mesh_obj).getPoint(entry.sample_vtx_indices[0], om2.MSpace.kObject)
                return (float(pt.x), float(pt.y), float(pt.z))
            except Exception:
                return None

        elif mode == "mesh_center":
            try:
                wplug = entry.wmesh_plug
                if wplug is None or wplug.isNull:
                    sl = om2.MSelectionList()
                    sl.add(entry.mesh_shape)
                    wplug = om2.MFnDependencyNode(sl.getDependNode(0)).findPlug("worldMesh", False).elementByLogicalIndex(0)
                    entry.wmesh_plug = wplug
                if is_live:
                    mesh_obj = wplug.asMObject()
                else:
                    ctx = dg_ctx if dg_ctx is not None else om2.MDGContext(om2.MTime(float(frame), ui_unit))
                    mesh_obj = wplug.asMObject(ctx)
                mfn = om2.MFnMesh(mesh_obj)
                bb = om2.MBoundingBox()
                for vi in entry.sample_vtx_indices:
                    bb.expand(mfn.getPoint(vi, om2.MSpace.kObject))
                c = bb.center
                return (float(c.x), float(c.y), float(c.z))
            except Exception:
                return None

        else:
            try:
                pos = cmds.pointPosition(entry.source_obj, world=True)
                return (float(pos[0]), float(pos[1]), float(pos[2]))
            except Exception:
                return None

        return None

    def _sample_all_entries_at_frame(
        self,
        entries: Sequence[TrackedTrailEntry],
        frame: int,
        live_frame: Optional[int] = None,
        use_live_cur: bool = False,
    ) -> Dict[str, Tuple[float, float, float]]:
        results: Dict[str, Tuple[float, float, float]] = {}
        if live_frame is None:
            live_frame = int(round(cmds.currentTime(q=True)))
        is_live = bool(use_live_cur and (frame == live_frame))
        ui_unit = om2.MTime.uiUnit()
        dg_ctx = None if is_live else om2.MDGContext(om2.MTime(float(frame), ui_unit))

        for entry in entries:
            pt = self._sample_single_entry(entry, frame, is_live=is_live, ui_unit=ui_unit, dg_ctx=dg_ctx)
            if pt is not None:
                results[entry.source_obj] = pt

        if (
            self.reference_camera != "world"
            and (is_live or frame not in self._cam_inv_cache)
            and cmds.objExists(self.reference_camera)
        ):
            try:
                cm = (
                    cmds.getAttr(f"{self.reference_camera}.worldMatrix[0]")
                    if is_live
                    else cmds.getAttr(f"{self.reference_camera}.worldMatrix[0]", time=float(frame))
                )
                if cm and len(cm) == 16:
                    self._cam_inv_cache[frame] = om2.MMatrix(cm).inverse()
            except Exception:
                pass

        return results

    def _isolated_dg_batch_sample(self, dg_entries: Sequence[TrackedTrailEntry], frames: Sequence[int]) -> None:
        """
        Fast single-pass isolated DG fallback for AnimLayers, dynamic constraints,
        and skinned meshes (suspends VP2, bypasses ONLY untracked render-mesh
        deformers, uses parallel EM for multi-target batches, restores everything).
        """
        if not dg_entries or not frames:
            return
        ui_unit = om2.MTime.uiUnit()
        orig_time = oma.MAnimControl.currentTime()
        orig_em = None
        ogs_paused = False
        gf_saved: Dict[str, int] = {}
        excluded_shapes: Set[str] = set()
        for e in self.entries:
            if e.mode in ("mesh_vtx", "mesh_center") and e.mesh_shape:
                excluded_shapes.add(e.mesh_shape)
                excluded_shapes.add(e.mesh_shape.split("|")[-1])
        need_cam = self.reference_camera != "world" and cmds.objExists(self.reference_camera)
        cam_dag = None
        if need_cam:
            try:
                sl = om2.MSelectionList()
                sl.add(self.reference_camera)
                cam_dag = sl.getDagPath(0)
            except Exception:
                cam_dag = None

        cmds.refresh(suspend=True)
        try:
            if not cmds.about(batch=True):
                try:
                    if not cmds.ogs(q=True, pause=True):
                        cmds.ogs(pause=True)
                        ogs_paused = True
                except Exception:
                    pass
            try:
                cur_em = cmds.evaluationManager(q=True, mode=True)
                orig_em = cur_em[0] if isinstance(cur_em, (list, tuple)) and cur_em else str(cur_em)
                want_em = "parallel" if len(dg_entries) >= 4 else "off"
                if orig_em != want_em:
                    cmds.evaluationManager(mode=want_em)
            except Exception:
                orig_em = None

            # Bypass only safe untracked render-mesh deformers outside Undo
            with _NoUndo():
                for gf in cmds.ls(type="geometryFilter") or []:
                    if not _is_safe_render_mesh_deformer(gf, excluded_shapes):
                        continue
                    try:
                        st = int(cmds.getAttr(f"{gf}.nodeState"))
                        if st == 0 and cmds.getAttr(f"{gf}.nodeState", settable=True):
                            cmds.setAttr(f"{gf}.nodeState", 1)
                            gf_saved[gf] = st
                    except Exception:
                        pass

            for f in frames:
                oma.MAnimControl.setCurrentTime(om2.MTime(float(f), ui_unit))
                for entry in dg_entries:
                    pt = self._sample_single_entry(entry, f, is_live=True, ui_unit=ui_unit)
                    if pt is not None:
                        entry.world_points[f] = pt
                        entry.stale_frames.discard(f)
                        entry.render_snap_dirty = True
                if cam_dag is not None and f not in self._cam_inv_cache:
                    try:
                        self._cam_inv_cache[f] = cam_dag.inclusiveMatrix().inverse()
                    except Exception:
                        pass
        finally:
            if gf_saved:
                with _NoUndo():
                    for gf, st in gf_saved.items():
                        if cmds.objExists(gf):
                            try:
                                cmds.setAttr(f"{gf}.nodeState", st)
                            except Exception:
                                pass
            if orig_em:
                try:
                    cmds.evaluationManager(mode=orig_em)
                except Exception:
                    pass
            try:
                oma.MAnimControl.setCurrentTime(orig_time)
            except Exception:
                pass
            if ogs_paused:
                try:
                    if cmds.ogs(q=True, pause=True):
                        cmds.ogs(pause=True)
                except Exception:
                    pass
            cmds.refresh(suspend=False)

    def _get_current_camera_matrix(self) -> Optional[om2.MMatrix]:
        if self.reference_camera == "world" or not cmds.objExists(self.reference_camera):
            return None
        try:
            cm = cmds.getAttr(f"{self.reference_camera}.worldMatrix[0]")
            if cm and len(cm) == 16:
                return om2.MMatrix(cm)
        except Exception:
            pass
        return None

    def reproject_camera_space(self) -> None:
        if not self.entries:
            return
        bus = get_render_bus()
        bus["camera_name"] = self.reference_camera
        bus["cam_inv_cache"] = self._cam_inv_cache
        bus["cam_now_matrix"] = self._get_current_camera_matrix()
        refresh_vp2_views(self.display_shape, display_mobj_handle=self._display_shape_handle)

    def has_pending_work(self) -> bool:
        return bool(self._pending_frames) and bool(self.entries)

    def pending_count(self) -> int:
        return len(self._pending_frames)

    def process_budgeted_step(self, budget_ms: Optional[float] = None) -> Tuple[int, int]:
        if not self.entries or not self._pending_frames:
            return 0, 0
        if not self.prune_missing_entries():
            return 0, 0

        limit_sec = max(0.002, (self.budget_ms if budget_ms is None else float(budget_ms)) / 1000.0)
        t0 = time.perf_counter()
        start_f, end_f = self._playback_frame_bounds()
        self._ensure_fast_eval_compiled(start_f, end_f)

        ui_unit = om2.MTime.uiUnit()
        live_frame = int(round(cmds.currentTime(q=True)))
        need_cam = self.reference_camera != "world" and cmds.objExists(self.reference_camera)

        fast_entries = [e for e in self.entries if e.fast_eval_fn is not None]
        dg_entries = [e for e in self.entries if e.fast_eval_fn is None]

        # 1) BURST-EVALUATE all fast-compiled entries across ALL pending frames in ~1-10 ms!
        fast_done = 0
        if fast_entries:
            for frame in self._pending_frames:
                if self._use_live_for_cur and frame == live_frame:
                    # Live unkeyed drag at current frame: read exact live OM2 matrix
                    for entry in fast_entries:
                        if frame not in entry.world_points or frame in entry.stale_frames:
                            pt = self._sample_single_entry(entry, frame, is_live=True, ui_unit=ui_unit)
                            if pt is not None:
                                entry.world_points[frame] = pt
                                entry.stale_frames.discard(frame)
                                entry.render_snap_dirty = True
                else:
                    mt = om2.MTime(float(frame), ui_unit)
                    fcache: dict = {}
                    for entry in fast_entries:
                        if frame not in entry.world_points or frame in entry.stale_frames:
                            pt = entry.fast_eval_fn(mt, fcache)
                            entry.world_points[frame] = pt
                            entry.stale_frames.discard(frame)
                            entry.render_snap_dirty = True
                fast_done += 1

        # 2) If ALL entries are fast-compiled (and camera cache is ready), we're DONE in 1 shot!
        if not dg_entries and not (need_cam and any(f not in self._cam_inv_cache for f in self._pending_frames)):
            self._pending_frames.clear()
            self._pending_set.clear()
            self._use_live_for_cur = False
            self._snapshot_live_baseline()
            self.push_to_render_bus(trigger_refresh=True)
            self._last_eval_ms = (time.perf_counter() - t0) * 1000.0
            return fast_done, 0

        # 3) Handle DG fallback entries (and/or reference camera)
        dg_needed = [
            f for f in self._pending_frames
            if (need_cam and f not in self._cam_inv_cache)
            or any((f not in e.world_points or f in e.stale_frames) for e in dg_entries)
        ]
        # Clean out already-satisfied frames from queue
        self._pending_frames = list(dg_needed)
        self._pending_set = set(dg_needed)

        processed = 0
        if len(dg_needed) >= 6 and not (self._use_live_for_cur and live_frame in dg_needed):
            # Single-pass isolated batch DG sweep (up to budget chunk, or all if budget >= 200ms)
            batch_frames = dg_needed if limit_sec >= 0.2 else dg_needed[: max(8, min(len(dg_needed), 30))]
            self._isolated_dg_batch_sample(dg_entries, batch_frames)
            done_set = set(batch_frames)
            self._pending_frames = [f for f in self._pending_frames if f not in done_set]
            self._pending_set -= done_set
            processed = len(batch_frames)
        else:
            while self._pending_frames and (processed == 0 or (time.perf_counter() - t0) < limit_sec):
                frame = self._pending_frames.pop(0)
                self._pending_set.discard(frame)
                need_e = [e for e in dg_entries if (frame not in e.world_points or frame in e.stale_frames)]
                sampled = self._sample_all_entries_at_frame(
                    need_e, frame, live_frame=live_frame, use_live_cur=self._use_live_for_cur
                )
                for entry in need_e:
                    pt = sampled.get(entry.source_obj)
                    if pt is not None:
                        entry.world_points[frame] = pt
                        entry.stale_frames.discard(frame)
                        entry.render_snap_dirty = True
                processed += 1

        if not self._pending_frames:
            self._use_live_for_cur = False
            self._snapshot_live_baseline()

        if processed > 0 or fast_done > 0:
            self.push_to_render_bus(trigger_refresh=True)

        self._last_eval_ms = (time.perf_counter() - t0) * 1000.0
        return max(processed, fast_done), len(self._pending_frames)

    def process_all_sync(self) -> float:
        t0 = time.perf_counter()
        while self.has_pending_work():
            self.process_budgeted_step(budget_ms=250.0)
        return (time.perf_counter() - t0) * 1000.0


# ---------------------------------------------------------------------------
# Persistent Singleton Runtime (Lives Independently of the UI Window!)
# ---------------------------------------------------------------------------

class FluidMotionTrailRuntime(QtCore.QObject):
    """
    Persistent background controller owning the engine, QTimers, Maya scriptJobs,
    and OpenMaya MAnimMessage/MSceneMessage callbacks so trails keep displaying
    and incrementally updating even after the UI panel is closed.
    """

    def __init__(self):
        super().__init__()
        self.engine = FluidMotionTrailEngine()
        self.enabled: bool = False
        self.auto_update: bool = True
        self.auto_select: bool = False
        self.persist_on_close: bool = True

        self._script_jobs: List[int] = []
        self._auto_sel_job: Optional[int] = None
        self._time_job: Optional[int] = None
        self._scene_jobs: List[int] = []
        self._om_callback_ids: List[int] = []

        self._step_in_flight: bool = False
        self._pending_event_kind: Optional[str] = None
        self._edited_curve_names: Set[str] = set()
        self._ui_listener: Optional[Callable[[str, str], None]] = None
        self._in_save_detach: bool = False
        self._external_pause: bool = False
        self._curve_drag_active: bool = False
        self._force_drag_active_for_test: Optional[bool] = None

        self._step_timer = QtCore.QTimer(self)
        self._step_timer.setInterval(18)
        self._step_timer.timeout.connect(self._schedule_safe_step_tick)

        self._debounce_timer = QtCore.QTimer(self)
        self._debounce_timer.setSingleShot(True)
        self._debounce_timer.setInterval(40)
        self._debounce_timer.timeout.connect(self._flush_debounced_event)

        # Dual-safety mouse-release watchdog for Graph Editor drags (even if released outside GE)
        self._drag_release_timer = QtCore.QTimer(self)
        self._drag_release_timer.setInterval(35)
        self._drag_release_timer.timeout.connect(self._check_drag_release)

        # Debounce Auto-Select so rapid clicks / Graph Editor channel clicks never hijack focus
        self._auto_sel_timer = QtCore.QTimer(self)
        self._auto_sel_timer.setSingleShot(True)
        self._auto_sel_timer.setInterval(80)
        self._auto_sel_timer.timeout.connect(self._flush_auto_select)

        # Lightweight 90ms live-pose watchdog: catches Channel Box typing, live unkeyed drag,
        # rig picker buttons, and deleted target objects with ~0.015ms idle cost!
        self._live_poll_timer = QtCore.QTimer(self)
        self._live_poll_timer.setInterval(90)
        self._live_poll_timer.timeout.connect(self._on_live_poll_tick)

    def _can_use_timers(self) -> bool:
        return not cmds.about(batch=True)

    def set_ui_listener(self, cb: Optional[Callable[[str, str], None]]) -> None:
        self._ui_listener = cb

    def _notify_ui(self, pill_text: str, status_text: str = "") -> None:
        if self._ui_listener is not None:
            try:
                self._ui_listener(pill_text, status_text)
            except Exception:
                self._ui_listener = None

    def _kill_all_jobs(self) -> None:
        for cid in self._om_callback_ids:
            try:
                om2.MMessage.removeCallback(cid)
            except Exception:
                pass
        self._om_callback_ids.clear()

        for jid in self._script_jobs + self._scene_jobs:
            try:
                if cmds.scriptJob(exists=jid):
                    cmds.scriptJob(kill=jid, force=True)
            except Exception:
                pass
        self._script_jobs.clear()
        self._scene_jobs.clear()

        for attr in ("_auto_sel_job", "_time_job"):
            jid = getattr(self, attr)
            if jid is not None:
                try:
                    if cmds.scriptJob(exists=jid):
                        cmds.scriptJob(kill=jid, force=True)
                except Exception:
                    pass
                setattr(self, attr, None)

    def install_jobs(self) -> None:
        self._kill_all_jobs()
        if not self.enabled:
            self._live_poll_timer.stop()
            return

        # 1. OpenMaya Scene lifecycle callbacks (clean .ma/.mb saves + Maya exit)
        for msg_enum, cb in (
            (om2.MSceneMessage.kBeforeSave, self._on_before_save),
            (om2.MSceneMessage.kAfterSave, self._on_after_save),
            (om2.MSceneMessage.kBeforeExport, self._on_before_save),
            (om2.MSceneMessage.kAfterExport, self._on_after_save),
            (om2.MSceneMessage.kMayaExiting, self._on_maya_exiting),
        ):
            try:
                self._om_callback_ids.append(om2.MSceneMessage.addCallback(msg_enum, cb))
            except Exception:
                pass

        # 2. Scene open/new reset
        for ev in ("NewSceneOpened", "SceneOpened"):
            try:
                jid = cmds.scriptJob(event=[ev, self._on_scene_reset])
                self._scene_jobs.append(jid)
            except Exception:
                pass

        # 3. Real OpenMaya AnimCurve callback + verified Maya scriptJob events & conditions
        if self.auto_update:
            try:
                self._om_callback_ids.append(
                    oma.MAnimMessage.addAnimCurveEditedCallback(self._on_anim_curves_edited)
                )
            except Exception:
                pass

            event_map = [
                ("DragRelease", self._on_drag_release),
                ("Undo", lambda: self._queue_event("undo")),
                ("Redo", lambda: self._queue_event("undo")),
                ("playbackRangeChanged", lambda: self._queue_event("range")),
                ("playbackRangeSliderChanged", lambda: self._queue_event("range")),
                ("animLayerAnimationChanged", lambda: self._queue_event("undo")),
            ]
            for ev, cb in event_map:
                try:
                    jid = cmds.scriptJob(event=[ev, cb], killWithScene=True)
                    self._script_jobs.append(jid)
                except Exception:
                    pass

            # `playingBack` is a Maya CONDITION (`cf` = conditionFalse when playback stops!)
            try:
                jid = cmds.scriptJob(
                    conditionFalse=["playingBack", lambda: self._queue_event("playback")],
                    killWithScene=True,
                )
                self._script_jobs.append(jid)
            except Exception:
                pass

            if self._can_use_timers() and not self._live_poll_timer.isActive():
                self._live_poll_timer.start()
        else:
            self._live_poll_timer.stop()

        if self.auto_select:
            try:
                self._auto_sel_job = cmds.scriptJob(
                    event=["SelectionChanged", self._on_maya_selection_changed],
                    killWithScene=True,
                )
            except Exception:
                self._auto_sel_job = None

        try:
            self._time_job = cmds.scriptJob(
                event=["timeChanged", self._on_time_changed],
                killWithScene=True,
            )
        except Exception:
            self._time_job = None

    def _on_before_save(self, client_data=None) -> None:
        if not self.enabled or self._in_save_detach:
            return
        self._in_save_detach = True
        self.engine.detach_scene_nodes_for_save()

    def _on_after_save(self, client_data=None) -> None:
        if not self._in_save_detach:
            return
        self._in_save_detach = False
        if self.enabled:
            self.engine.restore_scene_nodes_after_save()

    def _is_mouse_pressed(self) -> bool:
        if self._force_drag_active_for_test is not None:
            return bool(self._force_drag_active_for_test)
        return _is_mouse_button_down()

    def _is_graph_editor_focused(self) -> bool:
        if cmds.about(batch=True):
            return False
        try:
            focused = str(cmds.getPanel(withFocus=True) or "")
            return focused.startswith("graphEditor") or focused.startswith("dopeSheetPanel")
        except Exception:
            return False

    def _set_interactive_drag_state(self, active: bool) -> None:
        flag = bool(active)
        self._curve_drag_active = flag
        get_render_bus()["interactive_drag"] = flag

    def _enter_curve_drag_defer(self) -> None:
        if not self._curve_drag_active:
            self._set_interactive_drag_state(True)
            self._debounce_timer.stop()
            self._step_timer.stop()
        if self._can_use_timers() and not self._drag_release_timer.isActive():
            self._drag_release_timer.start()

    def _check_drag_release(self) -> None:
        if not self.enabled:
            self._drag_release_timer.stop()
            self._set_interactive_drag_state(False)
            return
        if self._is_mouse_pressed():
            return
        self._drag_release_timer.stop()
        self._set_interactive_drag_state(False)
        if self._pending_event_kind:
            self._flush_debounced_event()
        else:
            refresh_vp2_views(
                self.engine.display_shape,
                force=False,
                display_mobj_handle=self.engine._display_shape_handle,
            )

    def _on_drag_release(self) -> None:
        if self._curve_drag_active:
            self._drag_release_timer.stop()
            self._set_interactive_drag_state(False)
            if self._pending_event_kind:
                self._flush_debounced_event()
            else:
                refresh_vp2_views(
                    self.engine.display_shape,
                    force=False,
                    display_mobj_handle=self.engine._display_shape_handle,
                )
            return
        self._queue_event("drag")

    def _on_maya_exiting(self, client_data=None) -> None:
        self._step_timer.stop()
        self._debounce_timer.stop()
        self._drag_release_timer.stop()
        self._auto_sel_timer.stop()
        self._live_poll_timer.stop()
        self._set_interactive_drag_state(False)
        self._kill_all_jobs()

    def _on_anim_curves_edited(self, edited_objs, client_data=None) -> None:
        """OpenMaya MAnimMessage callback: records exact edited animCurve names!"""
        if not self.enabled or not self.auto_update or self._external_pause or _is_playing_back():
            return
        try:
            for obj in edited_objs:
                try:
                    name = om2.MFnDependencyNode(obj).name()
                    if name:
                        self._edited_curve_names.add(name)
                except Exception:
                    pass
        except Exception:
            pass
        if self._is_mouse_pressed():
            priority = {"drag": 1, "playback": 2, "curve": 3, "undo": 4, "range": 5}
            if priority["curve"] >= priority.get(self._pending_event_kind or "", 0):
                self._pending_event_kind = "curve"
            self._enter_curve_drag_defer()
            return
        self._queue_event("curve")

    def _on_scene_reset(self) -> None:
        self.disable_and_clear()
        self._notify_ui("已关闭", "检测到切换/新建场景，常驻轨迹已自动清理。")

    def _queue_event(self, kind: str) -> None:
        if not self.enabled or not self.auto_update or self._external_pause:
            return
        if _is_playing_back():
            return
        priority = {"drag": 1, "playback": 2, "curve": 3, "undo": 4, "range": 5}
        cur_p = priority.get(self._pending_event_kind or "", 0)
        new_p = priority.get(kind, 1)
        if new_p >= cur_p:
            self._pending_event_kind = kind
        if self._can_use_timers():
            self._debounce_timer.start()

    def _flush_debounced_event(self) -> None:
        if self._is_mouse_pressed() and (self._curve_drag_active or self._pending_event_kind == "curve"):
            self._enter_curve_drag_defer()
            return
        kind = self._pending_event_kind
        self._pending_event_kind = None
        edited_curves = list(self._edited_curve_names)
        self._edited_curve_names.clear()
        if not self.enabled or not kind:
            return

        queued = 0
        if kind == "curve":
            queued = self.engine.schedule_from_curve_edits(edited_curves)
        elif kind == "drag":
            queued = self.engine.schedule_from_drag_release()
        elif kind == "undo":
            queued = self.engine.schedule_from_undo_redo()
        elif kind == "range":
            queued = self.engine.schedule_full_refresh(clear_cache=False)
        elif kind == "playback":
            if self.engine.schedule_visible_window_lazy():
                queued = self.engine.pending_count()

        if not self.engine.entries:
            self.disable_and_clear()
            self._notify_ui("已关闭", "追踪对象已被删除，轨迹已自动关闭。")
            return

        if queued > 0 or self.engine.has_pending_work():
            self._run_step_now(budget_ms=8.0)
            if self.engine.has_pending_work() and self._can_use_timers() and not self._step_timer.isActive():
                self._step_timer.start()
        else:
            self._notify_ui("常驻 · 已同步", self.engine._last_refresh_info)

    def _on_live_poll_tick(self) -> None:
        """Catch live unkeyed viewport drag, Channel Box numeric edits, and deleted targets."""
        if not self.enabled or not self.auto_update or self._in_save_detach or self._external_pause:
            return
        if self._curve_drag_active or _is_playing_back():
            return
        if self._is_mouse_pressed() and self._is_graph_editor_focused():
            self._enter_curve_drag_defer()
            return
        if self._step_in_flight or self.engine.has_pending_work():
            return
        if not self.engine.prune_missing_entries():
            self.disable_and_clear()
            self._notify_ui("已关闭", "追踪对象已被删除，轨迹已自动关闭。")
            return
        if self.engine.sync_live_current_frame():
            # Live point updated immediately; also schedule dirty-span if curve/autokey changed neighbors
            self._notify_ui("实时同步中")

    def _on_time_changed(self) -> None:
        if not self.enabled or self._in_save_detach or self._external_pause:
            return
        self.engine._snapshot_live_baseline()
        if self.engine.reference_camera != "world":
            self.engine.reproject_camera_space()
        need_lazy = self.engine.schedule_visible_window_lazy()
        if need_lazy:
            if not _is_playing_back():
                # Instant 4ms seed so jumping to an uncached timeline section renders immediately!
                self._run_step_now(budget_ms=4.0)
            if self.engine.has_pending_work() and self._can_use_timers() and not self._step_timer.isActive():
                self._step_timer.start()

    def ensure_visible_frames_filled(self) -> None:
        if not self.enabled:
            return
        if self.engine.schedule_visible_window_lazy():
            self._run_step_now(budget_ms=10.0)
            if self.engine.has_pending_work() and self._can_use_timers() and not self._step_timer.isActive():
                self._step_timer.start()

    def _is_curve_editor_interacting(self) -> bool:
        """Return True while the user is actively selecting/editing inside Graph Editor or Dope Sheet."""
        if not cmds.about(batch=True):
            try:
                focused = str(cmds.getPanel(withFocus=True) or "")
                if focused.startswith("graphEditor") or focused.startswith("dopeSheetPanel"):
                    return True
            except Exception:
                pass
        try:
            if int(cmds.keyframe(q=True, selected=True, keyframeCount=True) or 0) > 0:
                return True
        except Exception:
            pass
        return False

    def _on_maya_selection_changed(self) -> None:
        if not self.enabled or not self.auto_select or self._external_pause:
            return
        if self._is_curve_editor_interacting():
            return
        if self._can_use_timers():
            self._auto_sel_timer.start()
        else:
            self._flush_auto_select()

    def _flush_auto_select(self) -> bool:
        """
        Switch tracked targets ONLY when spatial DAG selection actually changed
        and user is NOT editing in Graph Editor. Reuses display node in-place
        with zero DAG churn and zero selection hijacking!
        """
        if not self.enabled or not self.auto_select or self._external_pause:
            return False
        if self._is_curve_editor_interacting():
            return False
        new_targets = self.engine._extract_targets_from_selection()
        if not new_targets:
            return False
        if new_targets == self.engine.tracked_sources:
            return False
        self.engine.tracked_sources = list(new_targets)
        return self.switch_targets_in_place()

    def switch_targets_in_place(self) -> bool:
        """Swap tracked targets reusing existing VP2 display node & callbacks (zero Graph Editor flicker)."""
        self._step_timer.stop()
        self._debounce_timer.stop()
        self._drag_release_timer.stop()
        self._set_interactive_drag_state(False)
        self._edited_curve_names.clear()
        self._pending_event_kind = None

        ok = self.engine.rebuild_trails(preserve_display_node=True)
        if not ok:
            return False

        self._run_step_now(budget_ms=12.0)
        if self.engine.has_pending_work() and self._can_use_timers():
            self._step_timer.start()
        self._notify_ui("常驻 · 已切换", f"已切换追踪 {len(self.engine.entries)} 个目标")
        return True

    def _schedule_safe_step_tick(self) -> None:
        if not self.enabled or self._step_in_flight or self._in_save_detach or self._external_pause:
            return
        if self._curve_drag_active or (self._is_mouse_pressed() and self._is_graph_editor_focused()):
            return
        if _is_playing_back():
            return
        self._step_in_flight = True
        mutils.executeDeferred(self._run_step_now)

    def _run_step_now(self, budget_ms: Optional[float] = None) -> None:
        try:
            if not self.enabled:
                self._step_timer.stop()
                return
            if not self.engine.has_pending_work():
                self._step_timer.stop()
                self._notify_ui("常驻 · 已同步")
                return
            _, rem = self.engine.process_budgeted_step(budget_ms=budget_ms)
            if not self.engine.entries:
                self.disable_and_clear()
                self._notify_ui("已关闭", "追踪对象已被删除，轨迹已自动关闭。")
                return
            if rem <= 0:
                self._step_timer.stop()
                self._notify_ui("常驻 · 已同步", self.engine._last_refresh_info)
            else:
                self._notify_ui(f"局部刷新 · 剩 {rem} 帧")
        finally:
            self._step_in_flight = False

    def start_or_rebuild(self) -> bool:
        self._step_timer.stop()
        self._debounce_timer.stop()
        self._drag_release_timer.stop()
        self._auto_sel_timer.stop()
        self._live_poll_timer.stop()
        self._set_interactive_drag_state(False)
        self._edited_curve_names.clear()
        self._pending_event_kind = None

        ok = self.engine.rebuild_trails()
        if not ok:
            self.enabled = False
            self._kill_all_jobs()
            self._notify_ui("未开启", "所选对象无效或不存在。")
            return False

        self.enabled = True
        self.install_jobs()
        self._run_step_now(budget_ms=12.0)
        if self.engine.has_pending_work() and self._can_use_timers():
            self._step_timer.start()
        return True

    def trigger_manual_refresh(self, full_range: bool = False) -> None:
        if not self.enabled:
            return
        self.engine.schedule_full_refresh(full_range=full_range, clear_cache=False)
        self._run_step_now(budget_ms=15.0)
        if self.engine.has_pending_work() and self._can_use_timers() and not self._step_timer.isActive():
            self._step_timer.start()

    def disable_and_clear(self) -> None:
        self.enabled = False
        self._step_timer.stop()
        self._debounce_timer.stop()
        self._drag_release_timer.stop()
        self._auto_sel_timer.stop()
        self._live_poll_timer.stop()
        self._set_interactive_drag_state(False)
        self._pending_event_kind = None
        self._edited_curve_names.clear()
        self._in_save_detach = False
        self._external_pause = False
        self._kill_all_jobs()
        self.engine.clear_trails()
        self._notify_ui("已关闭", "轨迹已彻底关闭并清理。")

    def shutdown_for_reload(self) -> dict:
        """Snapshot state & stop timers/jobs cleanly when hot-reloading module."""
        snap = {
            "enabled": self.enabled,
            "auto_update": self.auto_update,
            "auto_select": self.auto_select,
            "persist_on_close": self.persist_on_close,
            "tracked_sources": list(self.engine.tracked_sources),
            "reference_camera": self.engine.reference_camera,
            "fade_frames": self.engine.fade_frames,
            "alpha_fade": self.engine.alpha_fade,
            "line_width": self.engine.line_width,
            "pre_color": self.engine.pre_color,
            "post_color": self.engine.post_color,
            "show_frame_dots": self.engine.show_frame_dots,
            "show_key_x": self.engine.show_key_x,
            "show_key_labels": self.engine.show_key_labels,
            "xray": self.engine.xray,
            "budget_ms": self.engine.budget_ms,
        }
        self._step_timer.stop()
        self._debounce_timer.stop()
        self._drag_release_timer.stop()
        self._auto_sel_timer.stop()
        self._live_poll_timer.stop()
        self._set_interactive_drag_state(False)
        self._kill_all_jobs()
        self._ui_listener = None
        return snap


def get_persistent_runtime() -> FluidMotionTrailRuntime:
    """Return the persistent singleton runtime (migrating cleanly across hot reloads)."""
    main_mod = sys.modules.get("__main__")
    existing = getattr(main_mod, RUNTIME_ATTR_NAME, None) if main_mod is not None else None
    if existing is not None and type(existing) is FluidMotionTrailRuntime:
        return existing

    snap = None
    if existing is not None and hasattr(existing, "shutdown_for_reload"):
        try:
            snap = existing.shutdown_for_reload()
        except Exception:
            snap = None

    rt = FluidMotionTrailRuntime()
    if snap:
        rt.auto_update = snap["auto_update"]
        rt.auto_select = snap["auto_select"]
        rt.persist_on_close = snap["persist_on_close"]
        e = rt.engine
        e.reference_camera = snap["reference_camera"]
        e.fade_frames = snap["fade_frames"]
        e.alpha_fade = snap["alpha_fade"]
        e.line_width = snap["line_width"]
        e.pre_color = snap["pre_color"]
        e.post_color = snap["post_color"]
        e.show_frame_dots = snap["show_frame_dots"]
        e.show_key_x = snap["show_key_x"]
        e.show_key_labels = snap["show_key_labels"]
        e.xray = snap["xray"]
        e.budget_ms = snap["budget_ms"]
        if snap["enabled"] and snap["tracked_sources"]:
            if e.set_targets(snap["tracked_sources"]):
                rt.start_or_rebuild()

    if main_mod is not None:
        setattr(main_mod, RUNTIME_ATTR_NAME, rt)
    return rt
