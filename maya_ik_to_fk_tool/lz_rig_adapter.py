# -*- coding: utf-8 -*-
"""
Maya 2027 (Python 3.13 / OpenMaya API 2.0) commercial-grade IK-to-FK
keyframes-only baker for LZ_RIG_Grp referenced characters.

Key guarantees:
1. 100% Left & Right symmetry accuracy — handles mirrored negative-scale
   parent groups (*_ctrlneg with scale=(1, 1, -1), det=-1) via signed
   orthonormal O(3) basis decomposition.
2. Exact FK stretch (default=1.0, clamped >= 1.0) & foot-roll toe0_ctrl
   compensation matching.
3. True Keyframes-Only output — NEVER full-frame bakes; compares candidate
   sparse Bezier-fitted curves against exact FK targets so un-reducible rig
   clamps never trigger runaway splitting.
4. Ultra-fast multi-limb single-pass sampling:
   - Pauses Viewport 2.0 (cmds.ogs(pause=True)), suspends refresh, temporarily
     bypasses geometryFilter deformers (skinClusters) and switches EM to lazy
     DG mode ('off'), restoring everything safely in finally.
   - Strict mode visits ONLY original keyframe times (not every frame!).
   - Multi-limb batch bakes ALL selected limbs in ONE shared timeline pass,
     with pure in-memory analytical FK solving, refinement, and pruning.
"""

from __future__ import annotations

import math
import sys
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterator, List, Optional, Sequence, Tuple

import maya.api.OpenMaya as om2
import maya.cmds as cmds
import maya.mel as mel

from . import fk_to_ik_solver, ik_fk_math, rig_profiles


# ---------------------------------------------------------------------------
# Constants & Session Caches
# ---------------------------------------------------------------------------

LIMB_ORDER = ("lf_arm", "rt_arm", "lf_leg", "rt_leg")

LIMB_LABELS = {
    "lf_arm": "左臂 (LF Arm)",
    "rt_arm": "右臂 (RT Arm)",
    "lf_leg": "左腿 (LF Leg)",
    "rt_leg": "右腿 (RT Leg)",
}

MODE_ADAPTIVE = "adaptive"
MODE_STRICT = "strict"
MODE_REDUCE = "reduce"

_TANGENT_SCALE_CACHE: Dict[Tuple[str, str, str, str], float] = {}


# ---------------------------------------------------------------------------
# Data Models
# ---------------------------------------------------------------------------

@dataclass
class LimbSpec:
    key: str
    label: str
    namespace: str
    switch_ctrl: str
    switch_attr: str
    ik_ctrls: List[str]
    fk_ctrls: List[str]
    ik_joints: List[str]
    fk_joints: List[str]
    drv_joints: List[str]
    upstream_ctrls: List[str]
    stretch_nodes: List[str] = field(default_factory=list)
    toe_ctrl: Optional[str] = None
    toe_jnt: Optional[str] = None
    toe_ik_loc: Optional[str] = None
    ik_value: float = 1.0
    fk_value: float = 0.0
    rig_profile: str = "lz_rig"
    extra_ik_ctrls: List[str] = field(default_factory=list)
    ik_align_node: Optional[str] = None
    ik_toe_ctrl: Optional[str] = None
    ik_toe_align_node: Optional[str] = None
    fk_space_attrs: List[Tuple[str, str]] = field(default_factory=list)
    ik_reset_attrs: List[Tuple[str, str, float]] = field(default_factory=list)
    ik_stretch_attr: Optional[Tuple[str, str, float, float]] = None
    ik_length_attrs: Optional[Tuple[str, str, str, float]] = None


@dataclass
class BakeConfig:
    start_frame: float
    end_frame: float
    mode: str = MODE_ADAPTIVE  # adaptive | strict | reduce
    include_upstream_keys: bool = True
    match_toe: bool = True
    match_stretch: bool = True
    fit_tangents: bool = True
    euler_filter: bool = True
    switch_to_fk: bool = True
    clear_ik_keys: bool = False
    pos_tolerance_cm: float = 0.15
    rot_tolerance_deg: float = 0.5
    source_mode: str = "auto"  # auto | drv | ik
    prune_extra_keys: bool = True
    fast_eval_isolation: bool = True  # Freeze Viewport 2.0 + deformers + lazy DG


@dataclass
class LimbBakeReport:
    limb_key: str
    limb_label: str
    total_frames: int
    source_key_count: int
    baked_key_count: int
    max_end_pos_err_cm: float
    max_rot_err_deg: float
    worst_frame: float
    baked_frames: List[float]
    elapsed_ms: float = 0.0
    notes: List[str] = field(default_factory=list)


@dataclass
class _CtrlChainMeta:
    """Cached transform metadata for exact signed-O(3) analytical FK math."""

    node: str
    parent_node: str
    rotate_order: int
    ra_mat: Optional[om2.MMatrix]
    ra_inv: Optional[om2.MMatrix]
    jo_mat: Optional[om2.MMatrix]
    jo_inv: Optional[om2.MMatrix]
    local_translate: Tuple[float, float, float]
    local_scale: Tuple[float, float, float]
    ctrl_to_fkjnt_rot: om2.MMatrix  # Q_ctrl * Q_fkjnt^-1 (preserves det=-1!)
    fkjnt_rel_to_ctrl: om2.MMatrix  # M_fkjnt * M_ctrl^-1
    parent_rel_to_prev_ctrl: Optional[om2.MMatrix]  # M_parent * M_prev_ctrl^-1 (at rest stretch=1)
    has_external_constraint: bool = False
    parent_is_mirrored: bool = False
    fkjnt_det_neg: bool = False
    rest_local_translate: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    rp: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    rt: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    sp: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    st: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    translate_free: Tuple[bool, bool, bool] = (False, False, False)


# ---------------------------------------------------------------------------
# Fast Evaluation Isolation Context Manager
# ---------------------------------------------------------------------------

def _is_safe_render_mesh_deformer(gf: str) -> bool:
    """
    Return True ONLY when every geometry deformed by `gf` is a polygon `mesh`
    with NO downstream rig-driving attachments (follicles, uvPins, constraints,
    joints, motionPaths, etc.).
    Prevents breaking spline-spine / ribbon / twist nurbsCurve deformers!
    """
    try:
        geos = cmds.deformer(gf, q=True, geometry=True) or []
    except Exception:
        return False
    if not geos:
        return False
    for g in geos:
        if not cmds.objExists(g) or cmds.nodeType(g) != "mesh":
            return False
        try:
            future = cmds.listConnections(g, source=False, destination=True) or []
            for dst in future:
                dt = cmds.nodeType(dst)
                if dt in (
                    "follicle",
                    "uvPin",
                    "proximityPin",
                    "pointOnPolyConstraint",
                    "geometryConstraint",
                    "normalConstraint",
                    "closestPointOnMesh",
                    "rivet",
                    "joint",
                    "motionPath",
                ) or dt.endswith("Constraint"):
                    return False
        except Exception:
            return False
    return True


@contextmanager
def _fast_maya_eval_context(isolate: bool = True) -> Iterator[None]:
    """
    Temporarily suspend Maya viewport redraw, pause Viewport 2.0 (ogs),
    pause any active Motion Trail background runtime, switch Evaluation Manager
    to lazy DG ('off'), and bypass ONLY pure render-mesh deformers (never
    rig-driving nurbsCurve/spline/ribbon deformers!).
    """
    orig_refresh_suspended = False
    ogs_paused_by_us = False
    orig_em_mode = None
    orig_gf_states: Dict[str, int] = {}
    mt_runtime = None
    mt_paused_by_us = False

    # Pause persistent FluidMotionTrailRuntime (if running) so scrubbing mid-bake never collides
    try:
        main_mod = sys.modules.get("__main__")
        rt = getattr(main_mod, "_FLUID_MOTION_TRAIL_PERSISTENT_RUNTIME", None) if main_mod else None
        if rt is not None and hasattr(rt, "_external_pause") and not rt._external_pause:
            rt._external_pause = True
            mt_runtime = rt
            mt_paused_by_us = True
    except Exception:
        pass

    cmds.refresh(suspend=True)
    orig_refresh_suspended = True

    try:
        if isolate:
            # 1) Pause Viewport 2.0 if running in interactive Maya GUI
            if not cmds.about(batch=True):
                try:
                    if not cmds.ogs(q=True, pause=True):
                        cmds.ogs(pause=True)
                        ogs_paused_by_us = True
                except Exception:
                    pass

            # 2) Switch Evaluation Manager to lazy DG ('off')
            try:
                cur_em = cmds.evaluationManager(q=True, mode=True)
                orig_em_mode = cur_em[0] if isinstance(cur_em, (list, tuple)) and cur_em else str(cur_em)
                if orig_em_mode != "off":
                    cmds.evaluationManager(mode="off")
            except Exception:
                orig_em_mode = None

            # 3) Bypass ONLY pure render-mesh deformers outside undo queue
            #    (NEVER disable nurbsCurve spline-spine / twist / polevector skinClusters!)
            undo_was_on = bool(cmds.undoInfo(q=True, stateWithoutFlush=True))
            cmds.undoInfo(stateWithoutFlush=False)
            try:
                for gf in cmds.ls(type="geometryFilter") or []:
                    if not _is_safe_render_mesh_deformer(gf):
                        continue
                    try:
                        st = int(cmds.getAttr(f"{gf}.nodeState"))
                        if st == 0 and cmds.getAttr(f"{gf}.nodeState", settable=True):
                            cmds.setAttr(f"{gf}.nodeState", 1)
                            orig_gf_states[gf] = st
                    except Exception:
                        pass
            finally:
                cmds.undoInfo(stateWithoutFlush=undo_was_on)

        yield
    finally:
        # Restore deformers outside undo queue
        if orig_gf_states:
            undo_was_on = bool(cmds.undoInfo(q=True, stateWithoutFlush=True))
            cmds.undoInfo(stateWithoutFlush=False)
            try:
                for gf, st in orig_gf_states.items():
                    if cmds.objExists(gf):
                        try:
                            cmds.setAttr(f"{gf}.nodeState", st)
                        except Exception:
                            pass
            finally:
                cmds.undoInfo(stateWithoutFlush=undo_was_on)

        if orig_em_mode and orig_em_mode != "off":
            try:
                cmds.evaluationManager(mode=orig_em_mode)
            except Exception:
                pass

        if ogs_paused_by_us:
            try:
                if cmds.ogs(q=True, pause=True):
                    cmds.ogs(pause=True)
            except Exception:
                pass

        if orig_refresh_suspended:
            cmds.refresh(suspend=False)

        if mt_paused_by_us and mt_runtime is not None:
            try:
                mt_runtime._external_pause = False
                if getattr(mt_runtime, "enabled", False) and hasattr(mt_runtime, "trigger_manual_refresh"):
                    mt_runtime.trigger_manual_refresh()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# Namespace & Rig Discovery
# ---------------------------------------------------------------------------

def _split_namespace(node_name: str) -> str:
    short = node_name.split("|")[-1]
    if ":" in short:
        return short.rsplit(":", 1)[0] + ":"
    return ""


def discover_lz_namespaces() -> List[str]:
    """Find all namespaces (or '' for root) containing supported IK/FK rigs."""
    found = set()
    for pattern in (
        "*:*_upperarm_switch_ctrl",
        "*_upperarm_switch_ctrl",
        "*:*_thigh_switch_ctrl",
        "*_thigh_switch_ctrl",
    ):
        for node in cmds.ls(pattern, type="transform") or []:
            found.add(_split_namespace(node))
    found.update(rig_profiles.discover_extra_namespaces())
    return sorted(found)


def get_namespace_from_selection() -> Optional[str]:
    sel = cmds.ls(selection=True, long=True) or []
    valid_ns = set(discover_lz_namespaces())
    for node in sel:
        ns = _split_namespace(node)
        if ns in valid_ns:
            return ns
    return None


def detect_limbs_from_selection(namespace: str) -> List[str]:
    sel = cmds.ls(selection=True, shortNames=True) or []
    limbs = set()
    for item in sel:
        name = item.split("|")[-1]
        short = name[len(namespace) :] if (namespace and name.startswith(namespace)) else name.split(":")[-1]
        low = short.lower()
        side = "lf" if low.startswith("lf_") else ("rt" if low.startswith("rt_") else None)
        if not side:
            continue
        if any(tok in low for tok in ("upperarm", "forearm", "lowerarm", "hand", "clavicle", "finger")):
            limbs.add(f"{side}_arm")
        elif any(tok in low for tok in ("thigh", "calf", "foot", "toe")):
            limbs.add(f"{side}_leg")
    if not limbs:
        return rig_profiles.detect_limbs_from_selection_extra(namespace)
    return [k for k in LIMB_ORDER if k in limbs]


def _detect_ik_fk_values(
    switch_ctrl: str,
    switch_attr: str,
    ik_ctrl: str,
    fk_ctrl: str,
    drv_joint: str,
    ik_joint: str,
    fk_joint: str,
) -> Tuple[float, float]:
    plug = f"{switch_ctrl}.{switch_attr}"
    attr_type = cmds.getAttr(plug, type=True)

    if attr_type == "enum":
        enum_str = (cmds.attributeQuery(switch_attr, node=switch_ctrl, listEnum=True) or [""])[0]
        parts = [p.strip().upper() for p in enum_str.split(":")]
        ik_idx = next((i for i, p in enumerate(parts) if "IK" in p and "FK" not in p), None)
        fk_idx = next((i for i, p in enumerate(parts) if "FK" in p and "IK" not in p), None)
        if ik_idx is not None and fk_idx is not None:
            return float(ik_idx), float(fk_idx)

    min_val = 0.0
    max_val = 1.0
    if cmds.attributeQuery(switch_attr, node=switch_ctrl, minExists=True):
        min_val = float((cmds.attributeQuery(switch_attr, node=switch_ctrl, min=True) or [0.0])[0])
    if cmds.attributeQuery(switch_attr, node=switch_ctrl, maxExists=True):
        max_val = float((cmds.attributeQuery(switch_attr, node=switch_ctrl, max=True) or [1.0])[0])

    ik_zero = f"{ik_ctrl}_zero"
    if cmds.objExists(ik_zero):
        vis_conns = cmds.listConnections(f"{ik_zero}.visibility", source=True, destination=False) or []
        for node in vis_conns:
            if cmds.nodeType(node).startswith("animCurveU"):
                fcs = cmds.keyframe(node, q=True, fc=True) or []
                vcs = cmds.keyframe(node, q=True, vc=True) or []
                if len(fcs) >= 2 and len(fcs) == len(vcs):
                    ik_cands = [fc for fc, vc in zip(fcs, vcs) if vc > 0.5]
                    fk_cands = [fc for fc, vc in zip(fcs, vcs) if vc <= 0.5]
                    if ik_cands and fk_cands:
                        return float(ik_cands[0]), float(fk_cands[0])

    if cmds.objExists(drv_joint):
        conns = cmds.listConnections(f"{drv_joint}.rotate", source=True, destination=False) or []
        for node in conns:
            if cmds.nodeType(node) == "blendColors":
                c1 = cmds.listConnections(f"{node}.color1", source=True, destination=False) or []
                c2 = cmds.listConnections(f"{node}.color2", source=True, destination=False) or []
                c1_is_ik = any(ik_joint.split("|")[-1] in n for n in c1)
                c2_is_ik = any(ik_joint.split("|")[-1] in n for n in c2)
                c1_is_fk = any(fk_joint.split("|")[-1] in n for n in c1)
                c2_is_fk = any(fk_joint.split("|")[-1] in n for n in c2)
                if c1_is_ik or c2_is_fk:
                    return max_val, min_val
                if c2_is_ik or c1_is_fk:
                    return min_val, max_val

    return max_val, min_val


def build_limb_spec(namespace: str, limb_key: str) -> Optional[LimbSpec]:
    ns = namespace or ""
    if limb_key in ("lf_arm", "rt_arm"):
        side = "lf" if limb_key == "lf_arm" else "rt"
        switch_ctrl = f"{ns}{side}_upperarm_switch_ctrl"
        ik_ctrls = [f"{ns}{side}_hand_ik_ctrl", f"{ns}{side}_forearm_polevector_ctrl"]
        fk_ctrls = [f"{ns}{side}_upperarm_ctrl", f"{ns}{side}_forearm_ctrl", f"{ns}{side}_hand_ctrl"]
        ik_joints = [f"{ns}{side}_upperarm_ik", f"{ns}{side}_forearm_ik", f"{ns}{side}_hand_ik"]
        fk_joints = [f"{ns}{side}_upperarm_fk", f"{ns}{side}_forearm_fk", f"{ns}{side}_hand_fk"]
        drv_joints = [f"{ns}{side}_upperarm_drv", f"{ns}{side}_forearm_drv", f"{ns}{side}_hand_drv"]
        stretch_nodes = [f"{ns}{side}_upperarm_stretch", f"{ns}{side}_forearm_stretch", f"{ns}{side}_hand_stretch"]
        upstream_candidates = [
            f"{ns}{side}_clavicle_ctrl",
            f"{ns}spine2_ctrl",
            f"{ns}spine2_ik_ctrl",
            f"{ns}spine1_ctrl",
            f"{ns}spine_ctrl",
            f"{ns}body_ctrl",
            f"{ns}body_offset_ctrl",
            f"{ns}all_ctrl",
            f"{ns}global_ctrl",
            f"{ns}root_motion_ctrl",
        ]
        toe_ctrl = None
        toe_jnt = None
        toe_ik_loc = None
    elif limb_key in ("lf_leg", "rt_leg"):
        side = "lf" if limb_key == "lf_leg" else "rt"
        switch_ctrl = f"{ns}{side}_thigh_switch_ctrl"
        ik_ctrls = [f"{ns}{side}_foot_ik_ctrl", f"{ns}{side}_thigh_polevector_ctrl"]
        fk_ctrls = [f"{ns}{side}_thigh_ctrl", f"{ns}{side}_calf_ctrl", f"{ns}{side}_foot_ctrl"]
        ik_joints = [f"{ns}{side}_thigh_ik", f"{ns}{side}_calf_ik", f"{ns}{side}_foot_ik"]
        fk_joints = [f"{ns}{side}_thigh_fk", f"{ns}{side}_calf_fk", f"{ns}{side}_foot_fk"]
        drv_joints = [f"{ns}{side}_thigh_drv", f"{ns}{side}_calf_drv", f"{ns}{side}_foot_drv"]
        stretch_nodes = [f"{ns}{side}_thigh_stretch", f"{ns}{side}_calf_stretch", f"{ns}{side}_foot_stretch"]
        upstream_candidates = [
            f"{ns}pelvis_ctrl",
            f"{ns}pelvis_ik_ctrl",
            f"{ns}body_ctrl",
            f"{ns}body_offset_ctrl",
            f"{ns}all_ctrl",
            f"{ns}global_ctrl",
            f"{ns}root_motion_ctrl",
        ]
        toe_ctrl = f"{ns}{side}_toe0_ctrl" if cmds.objExists(f"{ns}{side}_toe0_ctrl") else None
        toe_jnt = f"{ns}{side}_toe0_jnt" if cmds.objExists(f"{ns}{side}_toe0_jnt") else None
        toe_ik_loc = f"{ns}{side}_toe0_ik_loc" if cmds.objExists(f"{ns}{side}_toe0_ik_loc") else None
    else:
        return None

    required = [switch_ctrl] + fk_ctrls + ik_joints + fk_joints + drv_joints
    if not all(cmds.objExists(n) for n in required):
        return rig_profiles.build_extra_limb_spec(ns, limb_key, LimbSpec, LIMB_LABELS[limb_key])

    switch_attr = "ikfk_switch"
    if not cmds.attributeQuery(switch_attr, node=switch_ctrl, exists=True):
        ud = cmds.listAttr(switch_ctrl, ud=True) or []
        cand = next((a for a in ud if "ik" in a.lower() and "fk" in a.lower()), None)
        if not cand:
            return rig_profiles.build_extra_limb_spec(ns, limb_key, LimbSpec, LIMB_LABELS[limb_key])
        switch_attr = cand

    ik_val, fk_val = _detect_ik_fk_values(
        switch_ctrl,
        switch_attr,
        ik_ctrls[0],
        fk_ctrls[0],
        drv_joints[-1],
        ik_joints[-1],
        fk_joints[-1],
    )

    return LimbSpec(
        key=limb_key,
        label=LIMB_LABELS[limb_key],
        namespace=ns,
        switch_ctrl=switch_ctrl,
        switch_attr=switch_attr,
        ik_ctrls=[n for n in ik_ctrls if cmds.objExists(n)],
        fk_ctrls=fk_ctrls,
        ik_joints=ik_joints,
        fk_joints=fk_joints,
        drv_joints=drv_joints,
        upstream_ctrls=[n for n in upstream_candidates if cmds.objExists(n)],
        stretch_nodes=[n for n in stretch_nodes if cmds.objExists(n)],
        toe_ctrl=toe_ctrl,
        toe_jnt=toe_jnt,
        toe_ik_loc=toe_ik_loc,
        ik_value=ik_val,
        fk_value=fk_val,
    )


def get_limb_current_mode(spec: LimbSpec, time_val: Optional[float] = None) -> str:
    plug = f"{spec.switch_ctrl}.{spec.switch_attr}"
    val = float(cmds.getAttr(plug) if time_val is None else cmds.getAttr(plug, time=time_val))
    if abs(val - spec.ik_value) < 1e-3:
        return "IK"
    if abs(val - spec.fk_value) < 1e-3:
        return "FK"
    return f"BLEND ({val:.2f})"


def get_switch_attr_range(spec: LimbSpec) -> Tuple[float, float, float, bool]:
    """Return (min_val, max_val, step, is_enum) for the limb's switch attribute."""
    return rig_profiles.detect_switch_attr_range(spec.switch_ctrl, spec.switch_attr)


def set_switch_value_quick(spec: LimbSpec, value: float, key_current_frame: bool = False) -> bool:
    """
    Quickly set the limb's IK/FK switch attribute to `value`.
    When `key_current_frame=True`, writes ONLY a single key at `currentTime`
    (zero extra t-1/t+1 frames) and respects AnimLayers.
    """
    plug = f"{spec.switch_ctrl}.{spec.switch_attr}"
    if not cmds.objExists(plug):
        return False
    if not cmds.getAttr(plug, settable=True) or cmds.getAttr(plug, lock=True):
        return False
    curr_t = float(cmds.currentTime(q=True))
    cmds.setAttr(plug, float(value))
    if key_current_frame:
        write_plug, _ = _resolve_anim_layer_write_plan(plug)
        cmds.setKeyframe(write_plug, time=(curr_t, curr_t), value=float(value))
    return True


# ---------------------------------------------------------------------------
# Signed-O(3) OpenMaya Matrix & Rotation Math (Handles Mirrored *_ctrlneg!)
# ---------------------------------------------------------------------------

def _dag_path(node: str) -> om2.MDagPath:
    sel = om2.MSelectionList()
    sel.add(node)
    return sel.getDagPath(0)


def _get_world_matrix(node: str) -> om2.MMatrix:
    return _dag_path(node).inclusiveMatrix()


def _get_parent_world_matrix(node: str) -> om2.MMatrix:
    return _dag_path(node).exclusiveMatrix()


def _signed_orthonormal_rot(m: om2.MMatrix) -> om2.MMatrix:
    """
    Extract pure 3x3 orthonormal basis Q in O(3) from a Maya row-major matrix,
    removing scale/shear while PRESERVING reflection sign (det = -1) on
    mirrored negative-scale groups such as rt_*_ctrlneg.
    """
    rx = om2.MVector(m[0], m[1], m[2])
    ry = om2.MVector(m[4], m[5], m[6])
    rz = om2.MVector(m[8], m[9], m[10])

    lx = rx.length()
    if lx > 1e-12:
        rx = rx / lx
    else:
        rx = om2.MVector(1.0, 0.0, 0.0)

    ry = ry - rx * (ry * rx)
    ly = ry.length()
    if ly > 1e-12:
        ry = ry / ly
    else:
        ry = om2.MVector(0.0, 1.0, 0.0)

    rz_cross = rx ^ ry
    if (rz_cross * rz) < 0.0:
        rz = -rz_cross
    else:
        rz = rz_cross
    lz = rz.length()
    if lz > 1e-12:
        rz = rz / lz

    out = om2.MMatrix()
    out[0], out[1], out[2], out[3] = rx.x, rx.y, rx.z, 0.0
    out[4], out[5], out[6], out[7] = ry.x, ry.y, ry.z, 0.0
    out[8], out[9], out[10], out[11] = rz.x, rz.y, rz.z, 0.0
    out[12], out[13], out[14], out[15] = 0.0, 0.0, 0.0, 1.0
    return out


def _negate_rot3(m: om2.MMatrix) -> om2.MMatrix:
    """Multiply the upper-left 3x3 block by -I (preserves translation/row4)."""
    out = om2.MMatrix(m)
    for i in (0, 1, 2, 4, 5, 6, 8, 9, 10):
        out[i] = -out[i]
    return out


def _match_rot_handedness(q: om2.MMatrix, want_neg: bool) -> om2.MMatrix:
    """
    Bridge handedness between det=+1 (SO(3)) and det=-1 (reflected O(3)) frames
    via -I, matching Maya's orientConstraint reflection convention exactly.
    """
    if (q.det3x3() < 0.0) != want_neg:
        return _negate_rot3(q)
    return q


def _world_pos(m: om2.MMatrix) -> om2.MVector:
    return om2.MVector(m[12], m[13], m[14])


def _rotation_error_deg(m1: om2.MMatrix, m2: om2.MMatrix) -> float:
    r1 = _signed_orthonormal_rot(m1)
    r2 = _match_rot_handedness(_signed_orthonormal_rot(m2), r1.det3x3() < 0.0)
    # Relative rotation R_diff = R1 * R2^T (same det => det=+1)
    # trace(R_diff) = 1 + 2*cos(theta)
    dot_sum = (
        r1[0] * r2[0] + r1[1] * r2[1] + r1[2] * r2[2]
        + r1[4] * r2[4] + r1[5] * r2[5] + r1[6] * r2[6]
        + r1[8] * r2[8] + r1[9] * r2[9] + r1[10] * r2[10]
    )
    cos_theta = max(-1.0, min(1.0, (dot_sum - 1.0) * 0.5))
    return math.degrees(math.acos(cos_theta))


def _solve_local_euler_from_parent(
    meta: _CtrlChainMeta,
    parent_world_mat: om2.MMatrix,
    desired_world_mat: om2.MMatrix,
    prev_euler_rad: Optional[om2.MEulerRotation] = None,
) -> Tuple[Tuple[float, float, float], om2.MEulerRotation]:
    """
    Exact local Euler solver supporting BOTH normal (det=+1) AND mirrored
    negative-scale parent transforms (det=-1, e.g. *_ctrlneg / AS5 FKOffset*_R).
    """
    q_parent = _signed_orthonormal_rot(parent_world_mat)
    q_desired = _match_rot_handedness(_signed_orthonormal_rot(desired_world_mat), q_parent.det3x3() < 0.0)
    # Since Q_parent is orthogonal and handedness matches, local_mat has det == +1!
    local_mat = q_desired * q_parent.transpose()

    if meta.ra_inv is not None:
        local_mat = meta.ra_inv * local_mat
    if meta.jo_inv is not None:
        local_mat = local_mat * meta.jo_inv

    tm = om2.MTransformationMatrix(local_mat)
    euler = tm.rotation(asQuaternion=False)
    euler.reorderIt(meta.rotate_order)

    if prev_euler_rad is not None:
        euler = euler.closestSolution(prev_euler_rad)

    return (math.degrees(euler.x), math.degrees(euler.y), math.degrees(euler.z)), euler


def _vec_is_nonzero(v: Tuple[float, float, float], eps: float = 1e-6) -> bool:
    return abs(v[0]) > eps or abs(v[1]) > eps or abs(v[2]) > eps


def _compose_local_matrix(
    meta: _CtrlChainMeta,
    rx_deg: float,
    ry_deg: float,
    rz_deg: float,
    scale_override: Optional[Tuple[float, float, float]] = None,
    translate_override: Optional[Tuple[float, float, float]] = None,
) -> om2.MMatrix:
    tx, ty, tz = translate_override if translate_override is not None else meta.local_translate
    sx, sy, sz = scale_override if scale_override is not None else meta.local_scale

    has_pivots = (
        _vec_is_nonzero(meta.rp)
        or _vec_is_nonzero(meta.rt)
        or _vec_is_nonzero(meta.sp)
        or _vec_is_nonzero(meta.st)
    )
    if not has_pivots:
        rot_m = om2.MEulerRotation(
            math.radians(rx_deg),
            math.radians(ry_deg),
            math.radians(rz_deg),
            meta.rotate_order,
        ).asMatrix()

        m = rot_m
        if meta.ra_mat is not None:
            m = meta.ra_mat * m
        if meta.jo_mat is not None:
            m = m * meta.jo_mat

        if abs(sx - 1.0) > 1e-6 or abs(sy - 1.0) > 1e-6 or abs(sz - 1.0) > 1e-6:
            sm = om2.MMatrix()
            sm[0], sm[5], sm[10] = sx, sy, sz
            m = sm * m

        m[12] = tx
        m[13] = ty
        m[14] = tz
        m[15] = 1.0
        return m

    # Full Maya transform matrix composition with non-zero pivots
    euler = om2.MEulerRotation(
        math.radians(rx_deg),
        math.radians(ry_deg),
        math.radians(rz_deg),
        meta.rotate_order,
    )
    rot_m = euler.asMatrix()
    if meta.ra_mat is not None:
        rot_m = meta.ra_mat * rot_m
    if meta.jo_mat is not None:
        rot_m = rot_m * meta.jo_mat
    eff_euler = om2.MTransformationMatrix(rot_m).rotation(asQuaternion=False)

    tm = om2.MTransformationMatrix()
    tm.setScale((sx, sy, sz), om2.MSpace.kTransform)
    tm.setScalePivot(om2.MPoint(*meta.sp), om2.MSpace.kTransform, False)
    tm.setScalePivotTranslation(om2.MVector(*meta.st), om2.MSpace.kTransform)
    tm.setRotation(eff_euler)
    tm.setRotatePivot(om2.MPoint(*meta.rp), om2.MSpace.kTransform, False)
    tm.setRotatePivotTranslation(om2.MVector(*meta.rt), om2.MSpace.kTransform)
    tm.setTranslation(om2.MVector(tx, ty, tz), om2.MSpace.kTransform)
    return tm.asMatrix()


def _solve_local_translate_for_target_pos(
    meta: _CtrlChainMeta,
    parent_world_mat: om2.MMatrix,
    rx_deg: float,
    ry_deg: float,
    rz_deg: float,
    target_world_pos: om2.MVector,
    scale_override: Optional[Tuple[float, float, float]] = None,
) -> Tuple[float, float, float]:
    """
    Solve exact local translate (tx, ty, tz) for `meta.node` so its attached
    FK joint origin reaches `target_world_pos` under rotation (rx, ry, rz).
    """
    m_zero_t = _compose_local_matrix(
        meta, rx_deg, ry_deg, rz_deg, scale_override=scale_override, translate_override=(0.0, 0.0, 0.0)
    )
    p_jnt_in_ctrl = om2.MPoint(
        meta.fkjnt_rel_to_ctrl[12], meta.fkjnt_rel_to_ctrl[13], meta.fkjnt_rel_to_ctrl[14]
    )
    p_jnt_in_parent_zero_t = p_jnt_in_ctrl * m_zero_t
    p_tgt_in_parent = om2.MPoint(target_world_pos.x, target_world_pos.y, target_world_pos.z) * parent_world_mat.inverse()
    return (
        p_tgt_in_parent.x - p_jnt_in_parent_zero_t.x,
        p_tgt_in_parent.y - p_jnt_in_parent_zero_t.y,
        p_tgt_in_parent.z - p_jnt_in_parent_zero_t.z,
    )


def _has_external_constraint_between(child_node: str, ancestor_node: str) -> bool:
    anc_long = (cmds.ls(ancestor_node, long=True) or [ancestor_node])[0]
    curr = (cmds.listRelatives(child_node, parent=True, fullPath=True) or [None])[0]
    visited = 0
    while curr and curr != anc_long and visited < 20:
        conns = cmds.listConnections(curr, source=True, destination=False, type="constraint") or []
        if conns:
            return True
        curr = (cmds.listRelatives(curr, parent=True, fullPath=True) or [None])[0]
        visited += 1
    return False


def _detect_fk_stretch_attr(ctrl: str) -> Optional[str]:
    for cand in ("stretch", "length", "Stretch", "Length", "scaleLen", "stretch_up", "stretch_low"):
        if cmds.attributeQuery(cand, node=ctrl, exists=True):
            plug = f"{ctrl}.{cand}"
            if cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True):
                return cand
    for ud in cmds.listAttr(ctrl, ud=True, keyable=True) or []:
        low = ud.lower()
        if "stretch" in low or "len" in low:
            plug = f"{ctrl}.{ud}"
            if cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True):
                return ud
    return None


def _is_attr_free(node: str, attr: str) -> bool:
    plug = f"{node}.{attr}"
    if not cmds.objExists(plug):
        return False
    return bool(cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True))


def _scale_matrix_translation(m: om2.MMatrix, factor: float) -> om2.MMatrix:
    if abs(factor - 1.0) <= 1e-6:
        return m
    out = om2.MMatrix(m)
    out[12] = m[12] * factor
    out[13] = m[13] * factor
    out[14] = m[14] * factor
    return out


def _measure_stretch_specs_and_chain_meta(
    spec: LimbSpec,
    match_stretch: bool,
) -> Tuple[List[_CtrlChainMeta], List[Tuple[int, str, str, float, float, bool]], List[float]]:
    """
    Measure FK rest lengths & chain metadata cleanly while FK stretch is at its
    default (unstretched) value — guarantees ZERO stretch-offset mismatch!

    Returns:
        (metas, stretch_specs, rest_seg_lengths)
        where each stretch_spec is (seg_idx, ctrl, attr, default_val, rest_len, clamps_below_one)
    """
    # Temporarily set FK stretch attrs (or zero-default transform FK translate
    # on rigs without dedicated FK stretch attrs, like AdvancedSkeleton) outside
    # Undo so rest_len & parent_rel are unstretched!
    saved_stretch: List[Tuple[str, float, Optional[str]]] = []
    stretch_candidates: List[Tuple[int, str, str, float]] = []

    for j_idx in (0, 1):
        ctrl = spec.fk_ctrls[j_idx]
        s_attr = _detect_fk_stretch_attr(ctrl)
        if s_attr:
            def_val = float((cmds.attributeQuery(s_attr, node=ctrl, listDefault=True) or [1.0])[0])
            stretch_candidates.append((j_idx, ctrl, s_attr, def_val))

    trans_reset_plugs: List[str] = []
    if not stretch_candidates:
        for j_idx in (1, 2):
            ctrl = spec.fk_ctrls[j_idx]
            if not cmds.objExists(ctrl) or cmds.nodeType(ctrl) != "transform":
                continue
            for ax in ("translateX", "translateY", "translateZ"):
                if not _is_attr_free(ctrl, ax):
                    continue
                def_v = float((cmds.attributeQuery(ax, node=ctrl, listDefault=True) or [0.0])[0])
                if abs(def_v) < 1e-6:
                    trans_reset_plugs.append(f"{ctrl}.{ax}")

    undo_was_on = bool(cmds.undoInfo(q=True, stateWithoutFlush=True))
    cmds.undoInfo(stateWithoutFlush=False)
    try:
        for _, ctrl, s_attr, def_val in stretch_candidates:
            plug = f"{ctrl}.{s_attr}"
            old_v = float(cmds.getAttr(plug))
            saved_stretch.append((plug, old_v, None))
            if abs(old_v - def_val) > 1e-6:
                try:
                    cmds.setAttr(plug, def_val)
                except Exception:
                    pass

        for plug in trans_reset_plugs:
            old_v = float(cmds.getAttr(plug))
            if abs(old_v) > 1e-6:
                saved_stretch.append((plug, old_v, None))
                try:
                    cmds.setAttr(plug, 0.0)
                except Exception:
                    pass

        # Measure unstretched segment lengths and chain metadata!
        p0 = _world_pos(_get_world_matrix(spec.fk_joints[0]))
        p1 = _world_pos(_get_world_matrix(spec.fk_joints[1]))
        p2 = _world_pos(_get_world_matrix(spec.fk_joints[2]))
        root_scale = sum(abs(v) for v in om2.MTransformationMatrix(_get_parent_world_matrix(spec.fk_ctrls[0])).scale(om2.MSpace.kWorld)) / 3.0
        if root_scale < 1e-6:
            root_scale = 1.0
        rest_seg_lengths = [(p1 - p0).length() / root_scale, (p2 - p1).length() / root_scale]

        metas = _build_chain_metadata(spec)

        # Check whether FK stretch clamps below 1.0 (as in LZ_RIG_Grp!)
        stretch_specs: List[Tuple[int, str, str, float, float, bool]] = []
        if match_stretch:
            for j_idx, ctrl, s_attr, def_val in stretch_candidates:
                rest_len = rest_seg_lengths[j_idx]
                if rest_len <= 1e-6:
                    continue
                clamps_below = False
                if abs(def_val - 1.0) < 1e-6:
                    try:
                        cmds.setAttr(f"{ctrl}.{s_attr}", 0.5)
                        pa = _world_pos(_get_world_matrix(spec.fk_joints[j_idx]))
                        pb = _world_pos(_get_world_matrix(spec.fk_joints[j_idx + 1]))
                        half_len = (pb - pa).length() / root_scale
                        clamps_below = abs(half_len - rest_len) < rest_len * 0.1
                        cmds.setAttr(f"{ctrl}.{s_attr}", def_val)
                    except Exception:
                        pass
                stretch_specs.append((j_idx, ctrl, s_attr, def_val, rest_len, clamps_below))
    finally:
        for plug, old_v, _ in saved_stretch:
            try:
                cmds.setAttr(plug, old_v)
            except Exception:
                pass
        cmds.undoInfo(stateWithoutFlush=undo_was_on)

    return metas, stretch_specs, rest_seg_lengths


def _build_chain_metadata(spec: LimbSpec) -> List[_CtrlChainMeta]:
    metas: List[_CtrlChainMeta] = []
    prev_ctrl_world: Optional[om2.MMatrix] = None

    for idx, (ctrl, fk_jnt) in enumerate(zip(spec.fk_ctrls, spec.fk_joints)):
        parent = (cmds.listRelatives(ctrl, parent=True, fullPath=True) or [""])[0]
        rot_order = int(cmds.getAttr(f"{ctrl}.rotateOrder"))

        ra = cmds.getAttr(f"{ctrl}.rotateAxis")[0]
        if any(abs(v) > 1e-6 for v in ra):
            ra_mat = om2.MEulerRotation(math.radians(ra[0]), math.radians(ra[1]), math.radians(ra[2])).asMatrix()
            ra_inv = ra_mat.inverse()
        else:
            ra_mat = None
            ra_inv = None

        if cmds.nodeType(ctrl) == "joint":
            jo = cmds.getAttr(f"{ctrl}.jointOrient")[0]
            if any(abs(v) > 1e-6 for v in jo):
                jo_mat = om2.MEulerRotation(math.radians(jo[0]), math.radians(jo[1]), math.radians(jo[2])).asMatrix()
                jo_inv = jo_mat.inverse()
            else:
                jo_mat = None
                jo_inv = None
        else:
            jo_mat = None
            jo_inv = None

        lt = tuple(float(v) for v in cmds.getAttr(f"{ctrl}.translate")[0])
        ls = tuple(float(v) for v in cmds.getAttr(f"{ctrl}.scale")[0])
        rp = tuple(float(v) for v in cmds.getAttr(f"{ctrl}.rotatePivot")[0])
        rt = tuple(float(v) for v in cmds.getAttr(f"{ctrl}.rotatePivotTranslate")[0])
        sp = tuple(float(v) for v in cmds.getAttr(f"{ctrl}.scalePivot")[0])
        st = tuple(float(v) for v in cmds.getAttr(f"{ctrl}.scalePivotTranslate")[0])
        t_free = tuple(_is_attr_free(ctrl, ax) for ax in ("translateX", "translateY", "translateZ"))

        def_tx = float((cmds.attributeQuery("translateX", node=ctrl, listDefault=True) or [0.0])[0])
        def_ty = float((cmds.attributeQuery("translateY", node=ctrl, listDefault=True) or [0.0])[0])
        def_tz = float((cmds.attributeQuery("translateZ", node=ctrl, listDefault=True) or [0.0])[0])
        if cmds.nodeType(ctrl) == "transform" and all(t_free) and abs(def_tx) < 1e-6 and abs(def_ty) < 1e-6 and abs(def_tz) < 1e-6:
            rest_lt = (0.0, 0.0, 0.0)
        else:
            rest_lt = lt

        m_ctrl = _get_world_matrix(ctrl)
        m_jnt = _get_world_matrix(fk_jnt)
        q_ctrl = _signed_orthonormal_rot(m_ctrl)
        q_jnt = _signed_orthonormal_rot(m_jnt)
        ctrl_to_fkjnt_rot = q_ctrl * q_jnt.transpose()
        fkjnt_rel_to_ctrl = m_jnt * m_ctrl.inverse()
        fkjnt_det_neg = q_jnt.det3x3() < 0.0

        # exclusiveMatrix() already equals offsetParentMatrix * parent_worldMatrix!
        m_eff_parent = _get_parent_world_matrix(ctrl)
        parent_mirrored = m_eff_parent.det3x3() < 0.0

        if idx == 0:
            parent_rel = None
            has_ext = False
        else:
            parent_rel = m_eff_parent * prev_ctrl_world.inverse()
            # Note: on right side of LZ_RIG_Grp, rt_forearm_ctrl lives under
            # rt_upperarm_ctrlold (parent-constrained to rt_upperarm_ctrl), NOT
            # directly as a DAG child of rt_upperarm_ctrl! Still rigidly linked
            # to prev_ctrl, so only mark external constraint if parent's follow
            # group has an orient/parentConstraint to chest/world/etc.
            has_ext = False
            if parent.split("|")[-1].endswith("_follow"):
                conns = cmds.listConnections(parent, source=True, destination=False, type="constraint") or []
                has_ext = bool(conns)

        metas.append(
            _CtrlChainMeta(
                node=ctrl,
                parent_node=parent,
                rotate_order=rot_order,
                ra_mat=ra_mat,
                ra_inv=ra_inv,
                jo_mat=jo_mat,
                jo_inv=jo_inv,
                local_translate=lt,
                local_scale=ls,
                ctrl_to_fkjnt_rot=ctrl_to_fkjnt_rot,
                fkjnt_rel_to_ctrl=fkjnt_rel_to_ctrl,
                parent_rel_to_prev_ctrl=parent_rel,
                has_external_constraint=has_ext,
                parent_is_mirrored=parent_mirrored,
                fkjnt_det_neg=fkjnt_det_neg,
                rest_local_translate=rest_lt,
                rp=rp,
                rt=rt,
                sp=sp,
                st=st,
                translate_free=t_free,
            )
        )
        prev_ctrl_world = m_ctrl

    return metas


def _build_single_ctrl_meta(node: str, target_jnt: str) -> _CtrlChainMeta:
    parent = (cmds.listRelatives(node, parent=True, fullPath=True) or [""])[0]
    rot_order = int(cmds.getAttr(f"{node}.rotateOrder"))
    ra = cmds.getAttr(f"{node}.rotateAxis")[0]
    if any(abs(v) > 1e-6 for v in ra):
        ra_mat = om2.MEulerRotation(math.radians(ra[0]), math.radians(ra[1]), math.radians(ra[2])).asMatrix()
        ra_inv = ra_mat.inverse()
    else:
        ra_mat = None
        ra_inv = None

    if cmds.nodeType(node) == "joint":
        jo = cmds.getAttr(f"{node}.jointOrient")[0]
        if any(abs(v) > 1e-6 for v in jo):
            jo_mat = om2.MEulerRotation(math.radians(jo[0]), math.radians(jo[1]), math.radians(jo[2])).asMatrix()
            jo_inv = jo_mat.inverse()
        else:
            jo_mat = None
            jo_inv = None
    else:
        jo_mat = None
        jo_inv = None

    lt = tuple(float(v) for v in cmds.getAttr(f"{node}.translate")[0])
    ls = tuple(float(v) for v in cmds.getAttr(f"{node}.scale")[0])
    rp = tuple(float(v) for v in cmds.getAttr(f"{node}.rotatePivot")[0])
    rt = tuple(float(v) for v in cmds.getAttr(f"{node}.rotatePivotTranslate")[0])
    sp = tuple(float(v) for v in cmds.getAttr(f"{node}.scalePivot")[0])
    st = tuple(float(v) for v in cmds.getAttr(f"{node}.scalePivotTranslate")[0])
    t_free = tuple(_is_attr_free(node, ax) for ax in ("translateX", "translateY", "translateZ"))
    m_ctrl = _get_world_matrix(node)
    m_jnt = _get_world_matrix(target_jnt)
    q_ctrl = _signed_orthonormal_rot(m_ctrl)
    q_jnt = _signed_orthonormal_rot(m_jnt)
    m_eff_parent = _get_parent_world_matrix(node)
    return _CtrlChainMeta(
        node=node,
        parent_node=parent,
        rotate_order=rot_order,
        ra_mat=ra_mat,
        ra_inv=ra_inv,
        jo_mat=jo_mat,
        jo_inv=jo_inv,
        local_translate=lt,
        local_scale=ls,
        ctrl_to_fkjnt_rot=q_ctrl * q_jnt.transpose(),
        fkjnt_rel_to_ctrl=m_jnt * m_ctrl.inverse(),
        parent_rel_to_prev_ctrl=None,
        parent_is_mirrored=m_eff_parent.det3x3() < 0.0,
        fkjnt_det_neg=q_jnt.det3x3() < 0.0,
        rest_local_translate=lt,
        rp=rp,
        rt=rt,
        sp=sp,
        st=st,
        translate_free=t_free,
    )


# ---------------------------------------------------------------------------
# Time Range & Keyframe Discovery
# ---------------------------------------------------------------------------

def get_playback_range() -> Tuple[float, float]:
    return (
        float(cmds.playbackOptions(q=True, minTime=True)),
        float(cmds.playbackOptions(q=True, maxTime=True)),
    )


def get_time_slider_selection_range() -> Optional[Tuple[float, float]]:
    try:
        slider = mel.eval("$tmpVar=$gPlayBackSlider")
        if slider and cmds.timeControl(slider, q=True, rangeVisible=True):
            rng = cmds.timeControl(slider, q=True, rangeArray=True)
            if rng and len(rng) == 2 and rng[1] > rng[0]:
                return float(rng[0]), float(rng[1] - 1.0)
    except Exception:
        pass
    return None


def collect_source_keyframes(
    spec: LimbSpec,
    start_frame: float,
    end_frame: float,
    include_upstream: bool = True,
    direction: str = "ik2fk",
) -> List[float]:
    nodes = list(spec.fk_ctrls if direction == "fk2ik" else spec.ik_ctrls) + [spec.switch_ctrl]
    if direction == "ik2fk" and spec.extra_ik_ctrls:
        nodes.extend(spec.extra_ik_ctrls)
    if include_upstream:
        nodes.extend(spec.upstream_ctrls)
    if spec.toe_ctrl and cmds.objExists(spec.toe_ctrl):
        nodes.append(spec.toe_ctrl)

    for ctrl, attr in spec.fk_space_attrs:
        plug = f"{ctrl}.{attr}"
        if cmds.objExists(plug):
            ks = cmds.keyframe(plug, q=True, tc=True, time=(start_frame, end_frame)) or []
            if ks:
                nodes.append(plug)

    for ctrl in list(spec.fk_ctrls) + list(spec.ik_ctrls):
        for s_attr in ("follow", "Global"):
            if cmds.objExists(ctrl) and cmds.attributeQuery(s_attr, node=ctrl, exists=True):
                plug = f"{ctrl}.{s_attr}"
                if plug not in nodes:
                    ks = cmds.keyframe(plug, q=True, tc=True, time=(start_frame, end_frame)) or []
                    if ks:
                        nodes.append(plug)

    times = {float(start_frame), float(end_frame)}
    for item in nodes:
        if not cmds.objExists(item):
            continue
        ks = cmds.keyframe(item, q=True, tc=True, time=(start_frame, end_frame)) or []
        for t in ks:
            ft = float(t)
            if start_frame <= ft <= end_frame:
                times.add(ft)
                if item.endswith(".follow") or item.endswith(".Global") or item == spec.switch_ctrl:
                    if ft - 1.0 >= start_frame:
                        times.add(ft - 1.0)

    return sorted(times)


def build_sample_times(start_frame: float, end_frame: float, extra_times: Sequence[float] = ()) -> List[float]:
    s_int = int(math.floor(start_frame))
    e_int = int(math.ceil(end_frame))
    tset = {float(start_frame), float(end_frame)}
    for f in range(s_int, e_int + 1):
        if start_frame <= float(f) <= end_frame:
            tset.add(float(f))
    for t in extra_times:
        ft = float(t)
        if start_frame <= ft <= end_frame:
            tset.add(ft)
    return sorted(tset)


# ---------------------------------------------------------------------------
# Curve Writing & Session-Cached Tangent Scale Calibration
# ---------------------------------------------------------------------------

def _get_tangent_scale(curve_type: str) -> float:
    cache_key = (
        curve_type,
        str(cmds.currentUnit(q=True, time=True)),
        str(cmds.currentUnit(q=True, angle=True)),
        str(cmds.currentUnit(q=True, linear=True)),
    )
    if cache_key in _TANGENT_SCALE_CACHE:
        return _TANGENT_SCALE_CACHE[cache_key]

    undo_was_on = bool(cmds.undoInfo(q=True, stateWithoutFlush=True))
    cmds.undoInfo(stateWithoutFlush=False)
    temp = None
    try:
        temp = cmds.createNode(curve_type, skipSelect=True)
        h = 10.0
        cmds.setKeyframe(temp, time=0.0, value=0.0)
        cmds.setKeyframe(temp, time=h, value=0.0)
        cmds.keyTangent(temp, edit=True, weightedTangents=False)
        cmds.keyTangent(temp, edit=True, time=(0.0, 0.0), lock=False, outTangentType="fixed", outAngle=45.0)
        cmds.keyTangent(temp, edit=True, time=(h, h), lock=False, inTangentType="fixed", inAngle=0.0)
        eps = 1e-2
        u = eps / h
        _, _, h10, _ = ik_fk_math.hermite_basis(u)
        y_eps = float(cmds.keyframe(temp, q=True, eval=True, time=(eps, eps))[0])
        slope = y_eps / (h * h10)
        k = abs(slope) if abs(slope) > 1e-9 else 1.0
        _TANGENT_SCALE_CACHE[cache_key] = k
        return k
    finally:
        if temp and cmds.objExists(temp):
            cmds.delete(temp)
        cmds.undoInfo(stateWithoutFlush=undo_was_on)


def _resolve_anim_layer_write_plan(
    plug: str,
) -> Tuple[str, List[Tuple[str, float]]]:
    """
    Inspect upstream `animBlendNode*` chain (if `plug` participates in Maya AnimLayers).
    Returns:
      - `target_plug`: exact plug whose direct upstream connection is the `animCurve` to write
        (topmost non-muted Override layer's `inputB` if any; else bottom `BaseAnimation` `inputA`;
        or `plug` itself when no AnimLayers exist).
      - `neutralize_plugs`: list of `(inputB_plug, neutral_val)` for every active additive
        AnimLayer sitting ABOVE `target_plug` that must be zeroed (or 1.0 for scale) over
        `[start_frame, end_frame]` so real Maya DG matches our baked FK curve with 0 drift!
    """
    in_conns = cmds.listConnections(plug, source=True, destination=False, plugs=True) or []
    if not in_conns:
        return plug, []

    first_node = in_conns[0].split(".", 1)[0]
    if not cmds.nodeType(first_node).startswith("animBlendNode"):
        return plug, []

    # Walk from top animBlendNode down through inputA toward BaseAnimation
    curr_src = in_conns[0]
    layers_top_down: List[Tuple[str, str, bool, bool, float]] = []
    # Each tuple: (inputA_plug, inputB_plug, is_override, is_muted, neutral_val)
    visited = set()

    while curr_src:
        node, attr = curr_src.split(".", 1)
        if node in visited:
            break
        visited.add(node)
        ntype = cmds.nodeType(node)
        if not ntype.startswith("animBlendNode"):
            break

        # Map output -> (inputA, inputB) preserving axis suffix (X/Y/Z) if vector blend node
        suffix = attr[6:] if attr.startswith("output") else ""
        in_a = f"{node}.inputA{suffix}"
        in_b = f"{node}.inputB{suffix}"
        if not cmds.objExists(in_a) or not cmds.objExists(in_b):
            in_a = f"{node}.inputA"
            in_b = f"{node}.inputB"
            if not cmds.objExists(in_a) or not cmds.objExists(in_b):
                break

        # Find the owning animLayer driving weightB
        layer_node = None
        w_conns = cmds.listConnections(f"{node}.weightB", source=True, destination=False) or []
        for wn in w_conns:
            if cmds.nodeType(wn) == "animLayer":
                layer_node = wn
                break

        is_override = False
        is_muted = False
        if layer_node:
            try:
                is_override = bool(cmds.animLayer(layer_node, q=True, override=True))
                is_muted = bool(cmds.animLayer(layer_node, q=True, mute=True))
            except Exception:
                pass
        else:
            try:
                is_muted = abs(float(cmds.getAttr(f"{node}.weightB"))) < 1e-6
            except Exception:
                pass

        neutral_val = 1.0 if "Scale" in ntype else 0.0
        layers_top_down.append((in_a, in_b, is_override, is_muted, neutral_val))

        next_a = cmds.listConnections(in_a, source=True, destination=False, plugs=True) or []
        curr_src = next_a[0] if next_a else ""

    if not layers_top_down:
        return plug, []

    # Check if there is an active (non-muted) Override layer; topmost override wins!
    neutralize: List[Tuple[str, float]] = []
    for in_a, in_b, is_override, is_muted, neutral_val in layers_top_down:
        if is_muted:
            continue
        if is_override:
            return in_b, neutralize
        neutralize.append((in_b, neutral_val))

    # No active Override layer: write to bottom BaseAnimation inputA and neutralize additive layers above!
    bottom_in_a = layers_top_down[-1][0]
    return bottom_in_a, neutralize


def _neutralize_layer_plug_range(
    layer_plug: str,
    start_frame: float,
    end_frame: float,
    neutral_val: float,
) -> None:
    """Zero out (or set to 1.0 for scale) an active additive AnimLayer plug on [start_frame, end_frame], preserving outside keys."""
    if not cmds.objExists(layer_plug):
        return
    try:
        if not cmds.getAttr(layer_plug, settable=True) or cmds.getAttr(layer_plug, lock=True):
            return
    except Exception:
        return

    all_keys = cmds.keyframe(layer_plug, q=True, tc=True) or []
    has_before = any(t < start_frame - 1e-4 for t in all_keys)
    has_after = any(t > end_frame + 1e-4 for t in all_keys)
    val_before = float(cmds.getAttr(layer_plug, time=start_frame - 1.0)) if has_before else None
    val_after = float(cmds.getAttr(layer_plug, time=end_frame + 1.0)) if has_after else None

    in_range = cmds.keyframe(layer_plug, q=True, tc=True, time=(start_frame, end_frame)) or []
    if in_range:
        cmds.cutKey(layer_plug, time=(start_frame, end_frame), clear=True)

    if has_before and val_before is not None and abs(val_before - neutral_val) > 1e-5:
        cmds.setKeyframe(layer_plug, time=(start_frame - 1.0, start_frame - 1.0), value=val_before)
        cmds.keyTangent(layer_plug, edit=True, time=(start_frame - 1.0, start_frame - 1.0), outTangentType="step")

    if has_before or has_after or abs(float(cmds.getAttr(layer_plug)) - neutral_val) > 1e-5 or all_keys:
        cmds.setKeyframe(layer_plug, time=(start_frame, start_frame), value=neutral_val)
        cmds.keyTangent(layer_plug, edit=True, time=(start_frame, start_frame), inTangentType="linear", outTangentType="linear")
        if abs(end_frame - start_frame) > 1e-4:
            cmds.setKeyframe(layer_plug, time=(end_frame, end_frame), value=neutral_val)
            cmds.keyTangent(layer_plug, edit=True, time=(end_frame, end_frame), inTangentType="linear", outTangentType="linear")

    if has_after and val_after is not None and abs(val_after - neutral_val) > 1e-5:
        cmds.keyTangent(layer_plug, edit=True, time=(end_frame, end_frame), outTangentType="step")
        cmds.setKeyframe(layer_plug, time=(end_frame + 1.0, end_frame + 1.0), value=val_after)


def _write_sparse_channel_keys(
    plug: str,
    start_frame: float,
    end_frame: float,
    key_times: Sequence[float],
    key_values: Sequence[float],
    tangents: Optional[Sequence[Tuple[float, float, bool]]] = None,
) -> Optional[str]:
    if not cmds.getAttr(plug, settable=True) or cmds.getAttr(plug, lock=True):
        return None

    # Resolve AnimLayer blend chain if present so both key values AND custom tangents hit the real curve!
    write_plug, neutralize_list = _resolve_anim_layer_write_plan(plug)
    for layer_plug, neutral_val in neutralize_list:
        _neutralize_layer_plug_range(layer_plug, start_frame, end_frame, neutral_val)

    existing = cmds.keyframe(write_plug, q=True, tc=True, time=(start_frame, end_frame)) or []
    if existing:
        cmds.cutKey(write_plug, time=(start_frame, end_frame), clear=True)

    for t, v in zip(key_times, key_values):
        cmds.setKeyframe(write_plug, time=(t, t), value=float(v))

    curves = cmds.listConnections(write_plug, source=True, destination=False, type="animCurve") or []
    if not curves:
        return None
    curve = curves[0]

    if tangents and len(tangents) == len(key_times):
        cmds.keyTangent(curve, edit=True, weightedTangents=False)
        k_scale = _get_tangent_scale(cmds.nodeType(curve))

        for t, (m_in, m_out, locked) in zip(key_times, tangents):
            in_ang = max(-89.5, min(89.5, math.degrees(math.atan2(float(m_in), k_scale))))
            out_ang = max(-89.5, min(89.5, math.degrees(math.atan2(float(m_out), k_scale))))
            cmds.keyTangent(
                curve,
                edit=True,
                time=(t, t),
                lock=False,
                inTangentType="fixed",
                outTangentType="fixed",
                inAngle=in_ang,
                outAngle=out_ang,
            )
            if locked:
                cmds.keyTangent(curve, edit=True, time=(t, t), lock=True)
    else:
        for t in key_times:
            cmds.keyTangent(curve, edit=True, time=(t, t), inTangentType="auto", outTangentType="auto")

    return curve


def _apply_ikfk_switch_range(
    spec: LimbSpec,
    start_frame: float,
    end_frame: float,
    target_value: Optional[float] = None,
) -> None:
    plug = f"{spec.switch_ctrl}.{spec.switch_attr}"
    if not cmds.getAttr(plug, settable=True) or cmds.getAttr(plug, lock=True):
        return

    val = spec.fk_value if target_value is None else float(target_value)
    write_plug, neutralize_list = _resolve_anim_layer_write_plan(plug)
    for layer_plug, neutral_val in neutralize_list:
        _neutralize_layer_plug_range(layer_plug, start_frame, end_frame, neutral_val)

    # Single-frame switch: ONLY write a single clean key at start_frame (zero t-1/t+1 junk!)
    if abs(end_frame - start_frame) < 1e-4:
        cmds.setKeyframe(write_plug, time=(start_frame, start_frame), value=val)
        cmds.keyTangent(write_plug, edit=True, time=(start_frame, start_frame), outTangentType="step")
        return

    all_keys = cmds.keyframe(write_plug, q=True, tc=True) or []
    has_before = any(t < start_frame - 1e-4 for t in all_keys)
    has_after = any(t > end_frame + 1e-4 for t in all_keys)

    val_before = float(cmds.getAttr(write_plug, time=start_frame - 1.0)) if has_before else None
    val_after = float(cmds.getAttr(write_plug, time=end_frame + 1.0)) if has_after else None

    in_range = cmds.keyframe(write_plug, q=True, tc=True, time=(start_frame, end_frame)) or []
    if in_range:
        cmds.cutKey(write_plug, time=(start_frame, end_frame), clear=True)

    if has_before and val_before is not None and abs(val_before - val) > 1e-4:
        cmds.setKeyframe(write_plug, time=(start_frame - 1.0, start_frame - 1.0), value=val_before)
        cmds.keyTangent(write_plug, edit=True, time=(start_frame - 1.0, start_frame - 1.0), outTangentType="step")

    cmds.setKeyframe(write_plug, time=(start_frame, start_frame), value=val)
    cmds.keyTangent(write_plug, edit=True, time=(start_frame, start_frame), outTangentType="step")

    if has_after and val_after is not None and abs(val_after - val) > 1e-4:
        cmds.setKeyframe(write_plug, time=(end_frame, end_frame), value=val)
        cmds.keyTangent(write_plug, edit=True, time=(end_frame, end_frame), outTangentType="step")
        cmds.setKeyframe(write_plug, time=(end_frame + 1.0, end_frame + 1.0), value=val_after)
        cmds.keyTangent(write_plug, edit=True, time=(end_frame + 1.0, end_frame + 1.0), outTangentType="step")


# ---------------------------------------------------------------------------
# Single-Frame Snap (Supports Left AND Mirrored Right *_ctrlneg!)
# ---------------------------------------------------------------------------

def _choose_source_joints_for_value(spec: LimbSpec, source_mode: str, switch_val: float) -> List[str]:
    if source_mode == "ik":
        return spec.ik_joints
    if source_mode == "drv":
        return spec.drv_joints
    if abs(switch_val - spec.fk_value) < 1e-3:
        return spec.ik_joints
    return spec.drv_joints


def snap_limb_single_frame(
    spec: LimbSpec,
    switch_to_fk: bool = True,
    match_toe: bool = True,
    match_stretch: bool = True,
    source_mode: str = "auto",
    key_current_frame: bool = True,
) -> Tuple[float, float]:
    """
    Snap a single limb from IK (or current DRV) to FK at the current frame.
    When `key_current_frame=True`, writes ONLY a single clean key at `currentTime`
    (zero extra t-1/t+1 frames) and respects AnimLayers.
    """
    curr_t = float(cmds.currentTime(q=True))
    cmds.undoInfo(openChunk=True, chunkName=f"LZ_IK2FK_Snap_{spec.key}")
    try:
        metas, stretch_specs, _ = _measure_stretch_specs_and_chain_meta(spec, match_stretch)
        sw_val = float(cmds.getAttr(f"{spec.switch_ctrl}.{spec.switch_attr}"))
        src_joints = _choose_source_joints_for_value(spec, source_mode, sw_val)

        target_mats = [_get_world_matrix(j) for j in src_joints]
        toe_target_mat = None
        toe_meta = None
        if match_toe and spec.toe_ctrl and spec.toe_jnt and cmds.objExists(spec.toe_jnt):
            toe_target_mat = _get_world_matrix(spec.toe_jnt)
            toe_meta = _build_single_ctrl_meta(spec.toe_ctrl, spec.toe_jnt)

        def _apply_val(plug: str, val: float) -> None:
            cmds.setAttr(plug, val)
            if key_current_frame:
                write_plug, _ = _resolve_anim_layer_write_plan(plug)
                cmds.setKeyframe(write_plug, time=(curr_t, curr_t), value=float(val))

        # Temporarily suppress AutoKey so only explicitly targeted plugs are keyed at curr_t
        autokey_was_on = False
        try:
            autokey_was_on = bool(cmds.autoKeyframe(q=True, state=True))
            if autokey_was_on:
                cmds.autoKeyframe(edit=True, state=False)
        except Exception:
            autokey_was_on = False

        try:
            # 1) Match FK stretch first
            root_scale = sum(abs(v) for v in om2.MTransformationMatrix(_get_parent_world_matrix(spec.fk_ctrls[0])).scale(om2.MSpace.kWorld)) / 3.0
            if root_scale < 1e-6:
                root_scale = 1.0
            for s_idx, ctrl, s_attr, def_val, rest_len, clamps_below in stretch_specs:
                tgt_len = (_world_pos(target_mats[s_idx + 1]) - _world_pos(target_mats[s_idx])).length()
                ratio = tgt_len / (rest_len * root_scale)
                if clamps_below:
                    ratio = max(1.0, ratio)
                s_val = (ratio - 1.0) if abs(def_val) < 1e-6 else (def_val * ratio)
                _apply_val(f"{ctrl}.{s_attr}", s_val)

            # 2) Solve parent -> child FK rotations (exact signed O(3) + -I handedness bridge!)
            for meta, tmat in zip(metas, target_mats):
                q_tgt = _match_rot_handedness(_signed_orthonormal_rot(tmat), meta.fkjnt_det_neg)
                desired = meta.ctrl_to_fkjnt_rot * q_tgt
                parent_wm = _get_parent_world_matrix(meta.node)
                deg, _ = _solve_local_euler_from_parent(meta, parent_wm, desired)
                for axis, val in zip(("rotateX", "rotateY", "rotateZ"), deg):
                    if _is_attr_free(meta.node, axis):
                        _apply_val(f"{meta.node}.{axis}", val)

                # Match IK stretch via FK translate when rig has no FK stretch attr (e.g. AS5/6)
                if match_stretch and not stretch_specs and all(meta.translate_free):
                    t_sol = _solve_local_translate_for_target_pos(
                        meta, parent_wm, deg[0], deg[1], deg[2], _world_pos(tmat)
                    )
                    rest_t = meta.rest_local_translate
                    delta = math.sqrt(
                        (t_sol[0] - rest_t[0]) ** 2
                        + (t_sol[1] - rest_t[1]) ** 2
                        + (t_sol[2] - rest_t[2]) ** 2
                    )
                    if delta > 0.05:
                        for axis, val in zip(("translateX", "translateY", "translateZ"), t_sol):
                            _apply_val(f"{meta.node}.{axis}", val)
                    else:
                        cur_t = cmds.getAttr(f"{meta.node}.translate")[0]
                        if any(abs(cur_t[i] - rest_t[i]) > 1e-4 for i in range(3)):
                            for axis, val in zip(("translateX", "translateY", "translateZ"), rest_t):
                                _apply_val(f"{meta.node}.{axis}", val)

            # 3) Match end hand scale if keyable & unlocked
            if spec.key.endswith("_arm") and spec.ik_ctrls:
                for axis in ("scaleX", "scaleY", "scaleZ"):
                    if _is_attr_free(spec.fk_ctrls[-1], axis) and cmds.objExists(f"{spec.ik_ctrls[0]}.{axis}"):
                        _apply_val(f"{spec.fk_ctrls[-1]}.{axis}", float(cmds.getAttr(f"{spec.ik_ctrls[0]}.{axis}")))

            # 4) Switch to FK (single clean key at curr_t when requested)
            if switch_to_fk:
                plug = f"{spec.switch_ctrl}.{spec.switch_attr}"
                if cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True):
                    _apply_val(plug, spec.fk_value)

            # 5) Match toe in FK space
            if toe_meta is not None and toe_target_mat is not None:
                q_toe_tgt = _match_rot_handedness(_signed_orthonormal_rot(toe_target_mat), toe_meta.fkjnt_det_neg)
                desired_toe = toe_meta.ctrl_to_fkjnt_rot * q_toe_tgt
                toe_parent_wm = _get_parent_world_matrix(toe_meta.node)
                tdeg, _ = _solve_local_euler_from_parent(toe_meta, toe_parent_wm, desired_toe)
                for axis, val in zip(("rotateX", "rotateY", "rotateZ"), tdeg):
                    if _is_attr_free(toe_meta.node, axis):
                        _apply_val(f"{toe_meta.node}.{axis}", val)
        finally:
            if autokey_was_on:
                try:
                    cmds.autoKeyframe(edit=True, state=True)
                except Exception:
                    pass

        fk_end_m = _get_world_matrix(spec.fk_joints[-1])
        pos_err = (_world_pos(fk_end_m) - _world_pos(target_mats[-1])).length()
        rot_err = max(
            _rotation_error_deg(_get_world_matrix(fj), tm) for fj, tm in zip(spec.fk_joints, target_mats)
        )
        return pos_err, rot_err
    finally:
        cmds.undoInfo(closeChunk=True)


def snap_limb_fk_to_ik(
    spec: LimbSpec,
    switch_to_ik: bool = True,
    key_current_frame: bool = True,
    match_toe: bool = True,
    match_stretch: bool = True,
) -> Tuple[float, float]:
    """Snap a single limb from FK -> IK at the current frame."""
    return fk_to_ik_solver.snap_limb_fk_to_ik_single_frame(
        spec,
        switch_to_ik=switch_to_ik,
        key_current_frame=key_current_frame,
        match_toe=match_toe,
        match_stretch=match_stretch,
        resolve_anim_layer_fn=_resolve_anim_layer_write_plan,
    )


def bake_limbs_fk_to_ik_batch(
    specs: Sequence[LimbSpec],
    config: BakeConfig,
    progress_cb: Optional[Callable[[str, int], None]] = None,
) -> List[LimbBakeReport]:
    """Bake one or multiple limbs from FK -> IK with sparse keyframes."""
    return fk_to_ik_solver.bake_limbs_fk_to_ik_batch(
        specs,
        config,
        report_cls=LimbBakeReport,
        fast_eval_ctx=_fast_maya_eval_context,
        collect_src_keys_fn=collect_source_keyframes,
        build_sample_times_fn=build_sample_times,
        write_sparse_keys_fn=_write_sparse_channel_keys,
        apply_switch_range_fn=_apply_ikfk_switch_range,
        progress_cb=progress_cb,
    )


# ---------------------------------------------------------------------------
# Ultra-Fast Multi-Limb Single-Pass Batch Baker
# ---------------------------------------------------------------------------

def bake_limbs_batch(
    specs: Sequence[LimbSpec],
    config: BakeConfig,
    progress_cb: Optional[Callable[[str, int], None]] = None,
) -> List[LimbBakeReport]:
    """
    Bake one or multiple limbs from IK -> FK in a SINGLE shared Maya evaluation
    pass with Viewport 2.0 & deformer isolation + pure in-memory analytical FK
    solving/refinement/pruning.

    - Strict mode: samples ONLY original keyframe times (NOT every frame!).
    - Adaptive/Reduce mode: 1 shared timeline pass across all limbs, ZERO
      redundant Maya re-evaluations during refine/prune or post-verification!
    """
    if not specs:
        return []

    t_wall_start = time.perf_counter()
    start_f = float(config.start_frame)
    end_f = float(config.end_frame)
    if end_f < start_f:
        start_f, end_f = end_f, start_f

    orig_time = cmds.currentTime(q=True)
    rot_axes = ("rotateX", "rotateY", "rotateZ")

    cmds.undoInfo(openChunk=True, chunkName="LZ_IK2FK_BatchBake")
    try:
        with _fast_maya_eval_context(isolate=config.fast_eval_isolation):
            # ---------------------------------------------------------------
            # STEP 0: Collect keyframe sets & static chain metadata per limb
            # ---------------------------------------------------------------
            if progress_cb:
                progress_cb("初始化绑定元数据与关键帧列表...", 5)

            cmds.currentTime(start_f, edit=True)

            limb_ctx = []
            union_sample_times = set()

            for spec in specs:
                src_keys = collect_source_keyframes(
                    spec, start_f, end_f, include_upstream=config.include_upstream_keys
                )
                if config.mode == MODE_STRICT and not config.fit_tangents:
                    # Strictly only evaluate original keyframe times!
                    sample_times = list(src_keys)
                else:
                    sample_times = build_sample_times(start_f, end_f, src_keys)

                union_sample_times.update(sample_times)

                metas, stretch_specs, rest_lens = _measure_stretch_specs_and_chain_meta(
                    spec, config.match_stretch
                )
                use_toe = bool(
                    config.match_toe
                    and config.switch_to_fk
                    and spec.toe_ctrl
                    and spec.toe_jnt
                    and cmds.objExists(spec.toe_jnt)
                )
                toe_meta = _build_single_ctrl_meta(spec.toe_ctrl, spec.toe_jnt) if use_toe else None

                # Pre-resolve fast MDagPaths for zero-string-lookup matrix reads
                # Store ctrl dagPaths for exclusiveMatrix() so offsetParentMatrix is always included!
                drv_dags = [_dag_path(j) for j in spec.drv_joints]
                ik_dags = [_dag_path(j) for j in spec.ik_joints]
                rp_dag = _dag_path(metas[0].node)
                ext_dags = [
                    _dag_path(m.node) if (i > 0 and m.has_external_constraint) else None
                    for i, m in enumerate(metas)
                ]
                toe_jnt_dag = _dag_path(spec.toe_jnt) if use_toe else None
                check_hand_scale = bool(
                    spec.key.endswith("_arm")
                    and spec.ik_ctrls
                    and _is_attr_free(spec.fk_ctrls[-1], "scaleX")
                    and cmds.objExists(f"{spec.ik_ctrls[0]}.scaleX")
                )

                limb_ctx.append(
                    {
                        "spec": spec,
                        "src_keys": src_keys,
                        "sample_times": sample_times,
                        "time_set": set(sample_times),
                        "metas": metas,
                        "stretch_specs": stretch_specs,
                        "rest_lens": rest_lens,
                        "use_toe": use_toe,
                        "toe_meta": toe_meta,
                        "drv_dags": drv_dags,
                        "ik_dags": ik_dags,
                        "rp_dag": rp_dag,
                        "ext_dags": ext_dags,
                        "toe_jnt_dag": toe_jnt_dag,
                        "check_hand_scale": check_hand_scale,
                        "target_mats": {},
                        "rp_mats": {},
                        "ext_mats": {},
                        "hand_scales": {},
                        "toe_mats": {},
                    }
                )

            sorted_union_times = sorted(union_sample_times)
            total_union = max(len(sorted_union_times), 1)

            # ---------------------------------------------------------------
            # STEP 1: SINGLE SHARED PASS across ALL selected limbs!
            # ---------------------------------------------------------------
            if progress_cb:
                progress_cb(f"单遍高速采样 {len(specs)} 个肢体 ({len(sorted_union_times)} 帧)...", 15)

            for u_idx, t in enumerate(sorted_union_times):
                cmds.currentTime(t, edit=True)
                for lc in limb_ctx:
                    if t not in lc["time_set"]:
                        continue
                    spec = lc["spec"]
                    sw_val = float(cmds.getAttr(f"{spec.switch_ctrl}.{spec.switch_attr}"))
                    use_ik = (
                        config.source_mode == "ik"
                        or (config.source_mode == "auto" and abs(sw_val - spec.fk_value) < 1e-3)
                    )
                    dags = lc["ik_dags"] if use_ik else lc["drv_dags"]
                    lc["target_mats"][t] = [d.inclusiveMatrix() for d in dags]
                    lc["rp_mats"][t] = lc["rp_dag"].exclusiveMatrix() if lc["rp_dag"] else om2.MMatrix()
                    lc["ext_mats"][t] = [d.exclusiveMatrix() if d is not None else None for d in lc["ext_dags"]]
                    if lc["check_hand_scale"]:
                        ik_c = spec.ik_ctrls[0]
                        lc["hand_scales"][t] = (
                            float(cmds.getAttr(f"{ik_c}.scaleX")),
                            float(cmds.getAttr(f"{ik_c}.scaleY")),
                            float(cmds.getAttr(f"{ik_c}.scaleZ")),
                        )
                    else:
                        lc["hand_scales"][t] = None
                    lc["toe_mats"][t] = lc["toe_jnt_dag"].inclusiveMatrix() if lc["toe_jnt_dag"] else None

                if progress_cb and (u_idx % 20 == 0 or u_idx == total_union - 1):
                    pct = 15 + int(40 * (u_idx + 1) / total_union)
                    progress_cb(f"采样进度 {u_idx + 1}/{total_union} 帧...", pct)

            # Switch ikfk_switch cleanly to FK & measure FK toe parent relation ONCE at start_f
            if config.switch_to_fk:
                for lc in limb_ctx:
                    _apply_ikfk_switch_range(lc["spec"], start_f, end_f)

            need_toe_fk_rel = any(lc["use_toe"] for lc in limb_ctx)
            if need_toe_fk_rel:
                cmds.currentTime(start_f, edit=True)
                for lc in limb_ctx:
                    if lc["use_toe"] and lc["toe_meta"] and lc["toe_meta"].parent_node:
                        q_toe_par = _signed_orthonormal_rot(_get_parent_world_matrix(lc["toe_meta"].node))
                        q_foot_ctrl = _signed_orthonormal_rot(_get_world_matrix(lc["spec"].fk_ctrls[-1]))
                        lc["toe_parent_rel_rot"] = q_toe_par * q_foot_ctrl.transpose()
                    else:
                        lc["toe_parent_rel_rot"] = None
            else:
                for lc in limb_ctx:
                    lc["toe_parent_rel_rot"] = None

            # ---------------------------------------------------------------
            # STEP 2 & 3 & 4: Pure In-Memory Analytical Solve, Refine & Write
            # ---------------------------------------------------------------
            reports: List[LimbBakeReport] = []
            num_limbs = len(limb_ctx)
            t_post_sample = time.perf_counter()
            shared_sample_ms = (t_post_sample - t_wall_start) * 1000.0 / max(num_limbs, 1)

            for limb_idx, lc in enumerate(limb_ctx):
                t_limb_solve_start = time.perf_counter()
                spec: LimbSpec = lc["spec"]
                all_times: List[float] = lc["sample_times"]
                src_keys: List[float] = lc["src_keys"]
                metas: List[_CtrlChainMeta] = lc["metas"]
                stretch_specs = lc["stretch_specs"]
                rest_lens: List[float] = lc["rest_lens"]
                num_frames = len(all_times)
                time_to_idx = {t: i for i, t in enumerate(all_times)}
                notes: List[str] = []

                if progress_cb:
                    pct = 58 + int(38 * limb_idx / max(num_limbs, 1))
                    progress_cb(f"[{spec.label}] 内存中求解稀疏关键帧并写入曲线...", pct)

                if config.mode == MODE_STRICT and num_frames >= 6 and len(src_keys) >= int(num_frames * 0.85):
                    notes.append(
                        f"源动画在范围内近乎满帧 ({len(src_keys)}/{num_frames})；如需精简请改用【稀疏精简重拟合】模式。"
                    )

                lever_arms = [max(rest_lens[0] + rest_lens[1], 1.0), max(rest_lens[1], 1.0), 0.0]

                channels: Dict[str, List[float]] = {}
                channel_tols: Dict[str, float] = {}
                ctrl_rot_plugs: List[Tuple[str, str, str]] = []

                for j_idx, meta in enumerate(metas):
                    lever = lever_arms[j_idx] if j_idx < len(lever_arms) else 0.0
                    if lever > 1e-3:
                        pos_based_deg = math.degrees(math.atan2(config.pos_tolerance_cm, lever))
                        joint_rot_tol = max(min(config.rot_tolerance_deg, pos_based_deg), 0.05)
                    else:
                        joint_rot_tol = max(config.rot_tolerance_deg, 0.05)
                    plugs_3 = tuple(f"{meta.node}.{ax}" for ax in rot_axes)
                    ctrl_rot_plugs.append(plugs_3)
                    for ax, plug in zip(rot_axes, plugs_3):
                        if _is_attr_free(meta.node, ax):
                            channels[plug] = []
                            channel_tols[plug] = joint_rot_tol

                # Prepare optional stretch channels (only kept if limb actually stretches!)
                raw_stretch_chans: Dict[int, Tuple[str, float, float, bool, List[float]]] = {}
                for s_idx, ctrl, s_attr, def_val, rest_len, clamps_below in stretch_specs:
                    raw_stretch_chans[s_idx] = (f"{ctrl}.{s_attr}", def_val, rest_len, clamps_below, [])

                hand_scale_list = [lc["hand_scales"][t] for t in all_times]
                use_hand_scale = lc["check_hand_scale"] and any(
                    s is not None and any(abs(v - 1.0) > 1e-4 for v in s) for s in hand_scale_list
                )
                hand_scale_chan_plugs: List[str] = []
                if use_hand_scale:
                    for ax in ("scaleX", "scaleY", "scaleZ"):
                        plug = f"{spec.fk_ctrls[-1]}.{ax}"
                        if _is_attr_free(spec.fk_ctrls[-1], ax):
                            channels[plug] = []
                            channel_tols[plug] = 0.005
                            hand_scale_chan_plugs.append(plug)

                toe_meta: Optional[_CtrlChainMeta] = lc["toe_meta"]
                toe_parent_rel_rot: Optional[om2.MMatrix] = lc["toe_parent_rel_rot"]
                toe_channels: Dict[str, List[float]] = {}
                if lc["use_toe"] and toe_meta is not None:
                    for ax in rot_axes:
                        if _is_attr_free(toe_meta.node, ax):
                            toe_channels[f"{toe_meta.node}.{ax}"] = []

                # Prepare optional FK translate stretch channels (for rigs without dedicated FK stretch attrs, e.g. AS5/6)
                raw_fk_trans: Dict[int, List[Tuple[float, float, float]]] = {}
                if config.match_stretch and not stretch_specs:
                    for j_idx, meta in enumerate(metas):
                        if all(meta.translate_free):
                            raw_fk_trans[j_idx] = []

                # Pass 2: Pure in-memory analytical FK solve + record exact achievable FK world matrices
                exact_fk_jnt_mats: List[List[om2.MMatrix]] = []
                eff_stretch_ratios: List[List[float]] = []
                prev_eulers: List[Optional[om2.MEulerRotation]] = [None] * len(metas)
                prev_toe_euler: Optional[om2.MEulerRotation] = None

                rp_mats_seq = [lc["rp_mats"][t] for t in all_times]
                ext_mats_seq = [lc["ext_mats"][t] for t in all_times]
                tgt_mats_seq = [lc["target_mats"][t] for t in all_times]
                toe_mats_seq = [lc["toe_mats"][t] for t in all_times]

                for i in range(num_frames):
                    tmats = tgt_mats_seq[i]
                    rp_m = rp_mats_seq[i]

                    # Compute parent scale cleanly via basis lengths (immune to det=-1!)
                    p_scale = (
                        om2.MVector(rp_m[0], rp_m[1], rp_m[2]).length()
                        + om2.MVector(rp_m[4], rp_m[5], rp_m[6]).length()
                        + om2.MVector(rp_m[8], rp_m[9], rp_m[10]).length()
                    ) / 3.0
                    if p_scale < 1e-6:
                        p_scale = 1.0

                    ratios = [1.0, 1.0]
                    for s_idx, (plug, def_val, rest_len, clamps_below, vals) in raw_stretch_chans.items():
                        tgt_len = (_world_pos(tmats[s_idx + 1]) - _world_pos(tmats[s_idx])).length()
                        ratio = tgt_len / (rest_len * p_scale)
                        if clamps_below:
                            ratio = max(1.0, ratio)
                        ratios[s_idx] = ratio
                        s_val = (ratio - 1.0) if abs(def_val) < 1e-6 else (def_val * ratio)
                        vals.append(s_val)
                    eff_stretch_ratios.append(ratios)

                    w_prev_ctrl: Optional[om2.MMatrix] = None
                    w_foot_ctrl: Optional[om2.MMatrix] = None
                    frame_fk_jnts: List[om2.MMatrix] = []

                    for j_idx, meta in enumerate(metas):
                        if j_idx == 0:
                            w_parent = rp_m
                        elif ext_mats_seq[i][j_idx] is not None:
                            w_parent = ext_mats_seq[i][j_idx]
                        else:
                            rel_m = _scale_matrix_translation(meta.parent_rel_to_prev_ctrl, ratios[j_idx - 1])
                            w_parent = rel_m * w_prev_ctrl

                        q_tgt = _match_rot_handedness(_signed_orthonormal_rot(tmats[j_idx]), meta.fkjnt_det_neg)
                        desired_rot = meta.ctrl_to_fkjnt_rot * q_tgt
                        deg, euler = _solve_local_euler_from_parent(meta, w_parent, desired_rot, prev_eulers[j_idx])
                        prev_eulers[j_idx] = euler

                        p_rx, p_ry, p_rz = ctrl_rot_plugs[j_idx]
                        rx = deg[0] if p_rx in channels else 0.0
                        ry = deg[1] if p_ry in channels else 0.0
                        rz = deg[2] if p_rz in channels else 0.0
                        if p_rx in channels:
                            channels[p_rx].append(rx)
                        if p_ry in channels:
                            channels[p_ry].append(ry)
                        if p_rz in channels:
                            channels[p_rz].append(rz)

                        sc_ov = hand_scale_list[i] if (j_idx == 2 and use_hand_scale) else None
                        t_ov: Optional[Tuple[float, float, float]] = None
                        if j_idx in raw_fk_trans:
                            t_sol = _solve_local_translate_for_target_pos(
                                meta, w_parent, rx, ry, rz, _world_pos(tmats[j_idx]), scale_override=sc_ov
                            )
                            raw_fk_trans[j_idx].append(t_sol)
                            t_ov = t_sol

                        m_local = _compose_local_matrix(meta, rx, ry, rz, sc_ov, translate_override=t_ov)
                        w_ctrl = m_local * w_parent
                        w_jnt = meta.fkjnt_rel_to_ctrl * w_ctrl
                        frame_fk_jnts.append(w_jnt)
                        w_prev_ctrl = w_ctrl
                        if j_idx == len(metas) - 1:
                            w_foot_ctrl = w_ctrl

                    exact_fk_jnt_mats.append(frame_fk_jnts)

                    if use_hand_scale and hand_scale_list[i] is not None:
                        for ax_i, plug in enumerate(hand_scale_chan_plugs):
                            channels[plug].append(hand_scale_list[i][ax_i])

                    if toe_meta is not None and toe_parent_rel_rot is not None and toe_mats_seq[i] is not None:
                        q_toe_parent = toe_parent_rel_rot * _signed_orthonormal_rot(w_foot_ctrl)
                        q_toe_tgt = _match_rot_handedness(_signed_orthonormal_rot(toe_mats_seq[i]), toe_meta.fkjnt_det_neg)
                        desired_toe = toe_meta.ctrl_to_fkjnt_rot * q_toe_tgt
                        tdeg, teuler = _solve_local_euler_from_parent(toe_meta, q_toe_parent, desired_toe, prev_toe_euler)
                        prev_toe_euler = teuler
                        for ax, val in zip(rot_axes, tdeg):
                            plug = f"{toe_meta.node}.{ax}"
                            if plug in toe_channels:
                                toe_channels[plug].append(val)

                # Only write FK translate stretch channels if displacement actually exceeds 0.05 cm!
                active_fk_trans_plugs: Dict[int, Tuple[str, str, str]] = {}
                for j_idx, t_seq in raw_fk_trans.items():
                    meta = metas[j_idx]
                    rest_t = meta.rest_local_translate
                    max_dev = max(
                        math.sqrt((tv[0] - rest_t[0]) ** 2 + (tv[1] - rest_t[1]) ** 2 + (tv[2] - rest_t[2]) ** 2)
                        for tv in t_seq
                    ) if t_seq else 0.0
                    p_tx = f"{meta.node}.translateX"
                    p_ty = f"{meta.node}.translateY"
                    p_tz = f"{meta.node}.translateZ"
                    if max_dev > 0.05:
                        channels[p_tx] = [tv[0] for tv in t_seq]
                        channels[p_ty] = [tv[1] for tv in t_seq]
                        channels[p_tz] = [tv[2] for tv in t_seq]
                        t_tol = max(config.pos_tolerance_cm, 0.05)
                        channel_tols[p_tx] = t_tol
                        channel_tols[p_ty] = t_tol
                        channel_tols[p_tz] = t_tol
                        active_fk_trans_plugs[j_idx] = (p_tx, p_ty, p_tz)
                    else:
                        for plug, rv in zip((p_tx, p_ty, p_tz), rest_t):
                            if cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True):
                                ex = cmds.keyframe(plug, q=True, tc=True, time=(start_f, end_f)) or []
                                if ex:
                                    cmds.cutKey(plug, time=(start_f, end_f), clear=True)
                                if abs(float(cmds.getAttr(plug)) - rv) > 1e-4:
                                    cmds.setAttr(plug, rv)

                # Only write stretch channels if stretch actually deviated from default!
                active_stretch_plugs: Dict[int, Tuple[str, float]] = {}
                for s_idx, (plug, def_val, _, _, vals) in raw_stretch_chans.items():
                    if any(abs(v - def_val) > 1e-3 for v in vals):
                        channels[plug] = vals
                        channel_tols[plug] = 0.005
                        active_stretch_plugs[s_idx] = (plug, def_val)
                    else:
                        # Reset stretch attr cleanly to default (avoids leftover manual stretch!)
                        if cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True):
                            ex = cmds.keyframe(plug, q=True, tc=True, time=(start_f, end_f)) or []
                            if ex:
                                cmds.cutKey(plug, time=(start_f, end_f), clear=True)
                            cmds.setAttr(plug, def_val)

                if toe_channels:
                    toe_moved = any(
                        (max(vals) - min(vals)) > 0.15 or max(abs(v) for v in vals) > 0.15
                        for vals in toe_channels.values()
                        if vals
                    )
                    if toe_moved:
                        for plug, vals in toe_channels.items():
                            channels[plug] = vals
                            channel_tols[plug] = max(config.rot_tolerance_deg * 1.2, 0.25)

                # Pass 3: Pure In-Memory 3D FK Refinement & Pruning (compares against
                # exact_fk_jnt_mats so un-reducible rig clamps NEVER cause runaway 120/120 keys!)
                source_indices = sorted(time_to_idx[t] for t in src_keys if t in time_to_idx)
                if 0 not in source_indices:
                    source_indices.insert(0, 0)
                if (num_frames - 1) not in source_indices:
                    source_indices.append(num_frames - 1)

                pos_tol = max(config.pos_tolerance_cm, 1e-4)
                rot_tol = max(config.rot_tolerance_deg, 1e-3)
                p0_rx, p0_ry, p0_rz = ctrl_rot_plugs[0]
                p1_rx, p1_ry, p1_rz = ctrl_rot_plugs[1]
                p2_rx, p2_ry, p2_rz = ctrl_rot_plugs[2]
                m0, m1, m2 = metas[0], metas[1], metas[2]

                def _eval_3d_fk_errors(
                    trial_keys: Sequence[int],
                    tangents_by_chan: Dict[str, List[Tuple[float, float, bool]]],
                    compare_to_target: bool = False,
                ) -> Tuple[List[float], List[float], List[float]]:
                    eval_ch: Dict[str, List[float]] = {}
                    for plug, vals in channels.items():
                        tangs = tangents_by_chan.get(plug)
                        if tangs is None:
                            tangs = ik_fk_math.fit_curve_tangents(all_times, vals, trial_keys)
                        eval_ch[plug] = ik_fk_math.evaluate_fitted_curve(all_times, vals, trial_keys, tangs)

                    norm_errs: List[float] = []
                    pos_errs: List[float] = []
                    rot_errs: List[float] = []
                    ref_seq = tgt_mats_seq if compare_to_target else exact_fk_jnt_mats

                    for i in range(num_frames):
                        # Segment stretch ratios from fitted curves
                        r0 = 1.0
                        if 0 in active_stretch_plugs:
                            sp0, dv0 = active_stretch_plugs[0]
                            v0 = eval_ch[sp0][i]
                            r0 = (1.0 + v0) if abs(dv0) < 1e-6 else max(1e-3, v0 / dv0)
                        r1 = 1.0
                        if 1 in active_stretch_plugs:
                            sp1, dv1 = active_stretch_plugs[1]
                            v1 = eval_ch[sp1][i]
                            r1 = (1.0 + v1) if abs(dv1) < 1e-6 else max(1e-3, v1 / dv1)

                        t0_ov = (
                            (eval_ch[active_fk_trans_plugs[0][0]][i], eval_ch[active_fk_trans_plugs[0][1]][i], eval_ch[active_fk_trans_plugs[0][2]][i])
                            if 0 in active_fk_trans_plugs
                            else (m0.rest_local_translate if (all(m0.translate_free) and not stretch_specs) else None)
                        )
                        w_c0 = (
                            _compose_local_matrix(
                                m0,
                                eval_ch[p0_rx][i] if p0_rx in eval_ch else 0.0,
                                eval_ch[p0_ry][i] if p0_ry in eval_ch else 0.0,
                                eval_ch[p0_rz][i] if p0_rz in eval_ch else 0.0,
                                translate_override=t0_ov,
                            )
                            * rp_mats_seq[i]
                        )
                        w_j0 = m0.fkjnt_rel_to_ctrl * w_c0

                        w_p1 = (
                            ext_mats_seq[i][1]
                            if ext_mats_seq[i][1] is not None
                            else _scale_matrix_translation(m1.parent_rel_to_prev_ctrl, r0) * w_c0
                        )
                        t1_ov = (
                            (eval_ch[active_fk_trans_plugs[1][0]][i], eval_ch[active_fk_trans_plugs[1][1]][i], eval_ch[active_fk_trans_plugs[1][2]][i])
                            if 1 in active_fk_trans_plugs
                            else (m1.rest_local_translate if (all(m1.translate_free) and not stretch_specs) else None)
                        )
                        w_c1 = (
                            _compose_local_matrix(
                                m1,
                                eval_ch[p1_rx][i] if p1_rx in eval_ch else 0.0,
                                eval_ch[p1_ry][i] if p1_ry in eval_ch else 0.0,
                                eval_ch[p1_rz][i] if p1_rz in eval_ch else 0.0,
                                translate_override=t1_ov,
                            )
                            * w_p1
                        )
                        w_j1 = m1.fkjnt_rel_to_ctrl * w_c1

                        w_p2 = (
                            ext_mats_seq[i][2]
                            if ext_mats_seq[i][2] is not None
                            else _scale_matrix_translation(m2.parent_rel_to_prev_ctrl, r1) * w_c1
                        )
                        t2_ov = (
                            (eval_ch[active_fk_trans_plugs[2][0]][i], eval_ch[active_fk_trans_plugs[2][1]][i], eval_ch[active_fk_trans_plugs[2][2]][i])
                            if 2 in active_fk_trans_plugs
                            else (m2.rest_local_translate if (all(m2.translate_free) and not stretch_specs) else None)
                        )
                        w_c2 = (
                            _compose_local_matrix(
                                m2,
                                eval_ch[p2_rx][i] if p2_rx in eval_ch else 0.0,
                                eval_ch[p2_ry][i] if p2_ry in eval_ch else 0.0,
                                eval_ch[p2_rz][i] if p2_rz in eval_ch else 0.0,
                                translate_override=t2_ov,
                            )
                            * w_p2
                        )
                        w_j2 = m2.fkjnt_rel_to_ctrl * w_c2

                        rmats = ref_seq[i]
                        p_err = (_world_pos(w_j2) - _world_pos(rmats[2])).length()
                        mid_err = (_world_pos(w_j1) - _world_pos(rmats[1])).length()
                        r_err = max(
                            _rotation_error_deg(w_j0, rmats[0]),
                            _rotation_error_deg(w_j1, rmats[1]),
                            _rotation_error_deg(w_j2, rmats[2]),
                        )
                        pos_errs.append(p_err)
                        rot_errs.append(r_err)
                        norm_errs.append(max(p_err / pos_tol, mid_err / (pos_tol * 1.5), r_err / rot_tol))

                    return norm_errs, pos_errs, rot_errs

                def _norm_err_cb(tk, tbc):
                    return _eval_3d_fk_errors(tk, tbc, compare_to_target=False)[0]

                if config.mode == MODE_STRICT:
                    final_indices = list(source_indices)
                    tangents_by_chan = (
                        {
                            plug: ik_fk_math.fit_curve_tangents(all_times, vals, final_indices)
                            for plug, vals in channels.items()
                        }
                        if config.fit_tangents
                        else {}
                    )
                elif config.mode == MODE_REDUCE:
                    seed_indices = ik_fk_math.detect_channel_seeds(
                        all_times, channels, angle_tol=max(config.rot_tolerance_deg, 0.25)
                    )
                    final_indices, tangents_by_chan = ik_fk_math.refine_keyframes_adaptive(
                        all_times=all_times,
                        channels=channels,
                        initial_key_indices=seed_indices,
                        channel_tols=channel_tols,
                        external_error_fn=_norm_err_cb,
                        external_tol=1.0,
                    )
                    if config.prune_extra_keys:
                        final_indices, tangents_by_chan = ik_fk_math.prune_redundant_keyframes(
                            all_times,
                            channels,
                            final_indices,
                            channel_tols,
                            protected_indices=[0, num_frames - 1],
                            external_error_fn=_norm_err_cb,
                            external_tol=1.0,
                        )
                else:
                    if num_frames >= 6 and len(source_indices) >= int(num_frames * 0.85):
                        notes.append(
                            f"源 IK 动画接近满帧 ({len(source_indices)}/{num_frames})，已自动切换稀疏精简种子以避免满帧烘焙。"
                        )
                        seed_indices = ik_fk_math.detect_channel_seeds(
                            all_times, channels, angle_tol=max(config.rot_tolerance_deg, 0.25)
                        )
                        protected = [0, num_frames - 1]
                    else:
                        seed_indices = list(source_indices)
                        protected = list(source_indices)

                    final_indices, tangents_by_chan = ik_fk_math.refine_keyframes_adaptive(
                        all_times=all_times,
                        channels=channels,
                        initial_key_indices=seed_indices,
                        channel_tols=channel_tols,
                        external_error_fn=_norm_err_cb,
                        external_tol=1.0,
                    )
                    if config.prune_extra_keys:
                        final_indices, tangents_by_chan = ik_fk_math.prune_redundant_keyframes(
                            all_times,
                            channels,
                            final_indices,
                            channel_tols,
                            protected_indices=protected,
                            external_error_fn=_norm_err_cb,
                            external_tol=1.0,
                        )

                # Pass 4: Write ONLY the final sparse keys once!
                final_times = [all_times[i] for i in final_indices]
                written_rot_curves: List[str] = []
                for plug, vals in channels.items():
                    k_vals = [vals[i] for i in final_indices]
                    tangs = tangents_by_chan.get(plug) if config.fit_tangents else None
                    curve = _write_sparse_channel_keys(plug, start_f, end_f, final_times, k_vals, tangs)
                    if curve and any(plug.endswith(f".{ax}") for ax in rot_axes):
                        written_rot_curves.append(curve)

                if config.euler_filter and not config.fit_tangents and written_rot_curves:
                    try:
                        cmds.filterCurve(*written_rot_curves, filter="euler", startTime=start_f, endTime=end_f)
                    except Exception:
                        try:
                            cmds.filterCurve(*written_rot_curves)
                        except Exception:
                            pass

                if config.clear_ik_keys:
                    for ik_ctrl in spec.ik_ctrls:
                        ex = cmds.keyframe(ik_ctrl, q=True, tc=True, time=(start_f, end_f)) or []
                        if ex:
                            cmds.cutKey(ik_ctrl, time=(start_f, end_f), clear=True)

                # Analytical vs original target report (0 ms extra Maya scrubbing!)
                _, pos_errs, rot_errs = _eval_3d_fk_errors(
                    final_indices, tangents_by_chan, compare_to_target=True
                )
                max_pos_err = max(pos_errs) if pos_errs else 0.0
                max_rot_err = max(rot_errs) if rot_errs else 0.0
                worst_idx = pos_errs.index(max_pos_err) if pos_errs else 0
                worst_frame = all_times[worst_idx]

                limb_ms = shared_sample_ms + (time.perf_counter() - t_limb_solve_start) * 1000.0
                reports.append(
                    LimbBakeReport(
                        limb_key=spec.key,
                        limb_label=spec.label,
                        total_frames=num_frames,
                        source_key_count=len(source_indices),
                        baked_key_count=len(final_times),
                        max_end_pos_err_cm=max_pos_err,
                        max_rot_err_deg=max_rot_err,
                        worst_frame=worst_frame,
                        baked_frames=final_times,
                        elapsed_ms=limb_ms,
                        notes=notes,
                    )
                )

            return reports
    finally:
        cmds.currentTime(orig_time, edit=True)
        cmds.undoInfo(closeChunk=True)


def bake_limb_ik_to_fk(
    spec: LimbSpec,
    config: BakeConfig,
    progress_cb: Optional[Callable[[str, int], None]] = None,
) -> LimbBakeReport:
    """Single-limb convenience wrapper around bake_limbs_batch."""
    return bake_limbs_batch([spec], config, progress_cb=progress_cb)[0]


def verify_limb_error_over_range(
    spec: LimbSpec,
    start_frame: float,
    end_frame: float,
    fast_eval_isolation: bool = True,
) -> Tuple[float, float, float, int, float]:
    """
    Compare real Maya FK joint chain vs IK joint chain across [start_frame, end_frame].
    Returns (max_end_pos_err_cm, max_rot_err_deg, worst_frame, fk_key_count, elapsed_ms).
    """
    t0 = time.perf_counter()
    orig_time = cmds.currentTime(q=True)
    all_times = build_sample_times(start_frame, end_frame)

    ik_dags = [_dag_path(j) for j in spec.ik_joints]
    fk_dags = [_dag_path(j) for j in spec.fk_joints]

    max_p = 0.0
    max_r = 0.0
    worst_t = start_frame

    try:
        undo_was_on = bool(cmds.undoInfo(q=True, stateWithoutFlush=True))
        cmds.undoInfo(stateWithoutFlush=False)
        try:
            with _fast_maya_eval_context(isolate=fast_eval_isolation):
                for t in all_times:
                    cmds.currentTime(t, edit=True)
                    ik_mats = [d.inclusiveMatrix() for d in ik_dags]
                    fk_mats = [d.inclusiveMatrix() for d in fk_dags]
                    p_err = (_world_pos(fk_mats[-1]) - _world_pos(ik_mats[-1])).length()
                    r_err = max(_rotation_error_deg(fm, im) for fm, im in zip(fk_mats, ik_mats))
                    if p_err > max_p:
                        max_p = p_err
                        worst_t = t
                    if r_err > max_r:
                        max_r = r_err
        finally:
            cmds.currentTime(orig_time, edit=True)
            cmds.undoInfo(stateWithoutFlush=undo_was_on)
    finally:
        pass

    fk_keys = set()
    for ctrl in spec.fk_ctrls:
        ks = cmds.keyframe(ctrl, q=True, tc=True, time=(start_frame, end_frame)) or []
        fk_keys.update(float(k) for k in ks)

    return max_p, max_r, worst_t, len(fk_keys), (time.perf_counter() - t0) * 1000.0
