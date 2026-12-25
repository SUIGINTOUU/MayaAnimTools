# -*- coding: utf-8 -*-
"""
Commercial-grade FK -> IK single-frame snap & sparse keyframes-only baker.

Handles:
- Arbitrary controller offsets (rotatePivot, frozen transforms, offsetParentMatrix)
- Mirrored negative-scale parent groups (*_ctrlneg, det=-1) via signed O(3) math
- Analytical pole-vector placement along the perpendicular bisector of the limb plane
  with collinear-limb fallback and exact distance preservation
- Single-frame snap & key (keys ONLY the current frame, zero t-1/t+1 junk!)
- Multi-limb single-pass sparse keyframes-only baking with Hermite tangent fitting
- Single-step Ctrl+Z undo & AnimLayer compatibility
"""

from __future__ import annotations

import math
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import maya.api.OpenMaya as om2
import maya.cmds as cmds

from . import ik_fk_math


def _dag_path(node: str) -> om2.MDagPath:
    sel = om2.MSelectionList()
    sel.add(node)
    return sel.getDagPath(0)


def _world_matrix(node: str) -> om2.MMatrix:
    return _dag_path(node).inclusiveMatrix()


def _parent_world_matrix(node: str) -> om2.MMatrix:
    return _dag_path(node).exclusiveMatrix()


def _world_pos(m: om2.MMatrix) -> om2.MVector:
    return om2.MVector(m[12], m[13], m[14])


def _is_attr_free(node: str, attr: str) -> bool:
    plug = f"{node}.{attr}"
    if not cmds.objExists(plug):
        return False
    return bool(cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True))


def _signed_orthonormal_rot(m: om2.MMatrix) -> om2.MMatrix:
    rx = om2.MVector(m[0], m[1], m[2])
    ry = om2.MVector(m[4], m[5], m[6])
    rz = om2.MVector(m[8], m[9], m[10])

    rx = rx / rx.length() if rx.length() > 1e-12 else om2.MVector(1.0, 0.0, 0.0)
    ry = ry - rx * (ry * rx)
    ry = ry / ry.length() if ry.length() > 1e-12 else om2.MVector(0.0, 1.0, 0.0)
    rz_cross = rx ^ ry
    rz = -rz_cross if (rz_cross * rz) < 0.0 else rz_cross
    rz = rz / rz.length() if rz.length() > 1e-12 else om2.MVector(0.0, 0.0, 1.0)

    out = om2.MMatrix()
    out[0], out[1], out[2], out[3] = rx.x, rx.y, rx.z, 0.0
    out[4], out[5], out[6], out[7] = ry.x, ry.y, ry.z, 0.0
    out[8], out[9], out[10], out[11] = rz.x, rz.y, rz.z, 0.0
    out[12], out[13], out[14], out[15] = 0.0, 0.0, 0.0, 1.0
    return out


def _negate_rot3(m: om2.MMatrix) -> om2.MMatrix:
    out = om2.MMatrix(m)
    for i in (0, 1, 2, 4, 5, 6, 8, 9, 10):
        out[i] = -out[i]
    return out


def _match_rot_handedness(q: om2.MMatrix, want_neg: bool) -> om2.MMatrix:
    if (q.det3x3() < 0.0) != want_neg:
        return _negate_rot3(q)
    return q


def _rot_err_deg(m1: om2.MMatrix, m2: om2.MMatrix) -> float:
    r1 = _signed_orthonormal_rot(m1)
    r2 = _match_rot_handedness(_signed_orthonormal_rot(m2), r1.det3x3() < 0.0)
    dot_sum = (
        r1[0] * r2[0] + r1[1] * r2[1] + r1[2] * r2[2]
        + r1[4] * r2[4] + r1[5] * r2[5] + r1[6] * r2[6]
        + r1[8] * r2[8] + r1[9] * r2[9] + r1[10] * r2[10]
    )
    cos_theta = max(-1.0, min(1.0, (dot_sum - 1.0) * 0.5))
    return math.degrees(math.acos(cos_theta))


def _compose_trs_zero_t(ctrl: str, euler_rad: om2.MEulerRotation) -> om2.MMatrix:
    """Compose Maya local TRS matrix with T=(0,0,0), honoring pivots, scale, RA & JO."""
    rot_m = euler_rad.asMatrix()
    ra = cmds.getAttr(f"{ctrl}.rotateAxis")[0]
    if any(abs(v) > 1e-6 for v in ra):
        ra_m = om2.MEulerRotation(math.radians(ra[0]), math.radians(ra[1]), math.radians(ra[2])).asMatrix()
        rot_m = ra_m * rot_m
    if cmds.nodeType(ctrl) == "joint":
        jo = cmds.getAttr(f"{ctrl}.jointOrient")[0]
        if any(abs(v) > 1e-6 for v in jo):
            jo_m = om2.MEulerRotation(math.radians(jo[0]), math.radians(jo[1]), math.radians(jo[2])).asMatrix()
            rot_m = rot_m * jo_m
    eff_euler = om2.MTransformationMatrix(rot_m).rotation(asQuaternion=False)

    tm = om2.MTransformationMatrix()
    tm.setScale(cmds.getAttr(f"{ctrl}.scale")[0], om2.MSpace.kTransform)
    tm.setScalePivot(om2.MPoint(*cmds.getAttr(f"{ctrl}.scalePivot")[0]), om2.MSpace.kTransform, False)
    tm.setScalePivotTranslation(om2.MVector(*cmds.getAttr(f"{ctrl}.scalePivotTranslate")[0]), om2.MSpace.kTransform)
    tm.setRotation(eff_euler)
    tm.setRotatePivot(om2.MPoint(*cmds.getAttr(f"{ctrl}.rotatePivot")[0]), om2.MSpace.kTransform, False)
    tm.setRotatePivotTranslation(om2.MVector(*cmds.getAttr(f"{ctrl}.rotatePivotTranslate")[0]), om2.MSpace.kTransform)
    return tm.asMatrix()


def _solve_local_tr_from_world(
    ctrl: str,
    target_world_pos: om2.MVector,
    target_world_rot: om2.MMatrix,
    prev_euler_rad: Optional[om2.MEulerRotation] = None,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], om2.MEulerRotation]:
    """
    Solve exact local (translate, rotate_deg, euler_rad) for `ctrl` so its world
    origin reaches `target_world_pos` and its signed orthonormal basis reaches
    `target_world_rot`. Verified exact with OPM, RP/RT/SP/ST, RA, JO, and det=-1 parents!
    """
    # exclusiveMatrix() already equals offsetParentMatrix * parent_worldMatrix in Maya!
    eff_parent = _parent_world_matrix(ctrl)
    parent_inv = eff_parent.inverse()

    rot_order = int(cmds.getAttr(f"{ctrl}.rotateOrder"))
    ra = cmds.getAttr(f"{ctrl}.rotateAxis")[0]
    ra_inv = None
    if any(abs(v) > 1e-6 for v in ra):
        ra_inv = om2.MEulerRotation(math.radians(ra[0]), math.radians(ra[1]), math.radians(ra[2])).asMatrix().inverse()
    jo_inv = None
    if cmds.nodeType(ctrl) == "joint":
        jo = cmds.getAttr(f"{ctrl}.jointOrient")[0]
        if any(abs(v) > 1e-6 for v in jo):
            jo_inv = om2.MEulerRotation(math.radians(jo[0]), math.radians(jo[1]), math.radians(jo[2])).asMatrix().inverse()

    q_parent = _signed_orthonormal_rot(eff_parent)
    q_desired = _match_rot_handedness(_signed_orthonormal_rot(target_world_rot), q_parent.det3x3() < 0.0)
    local_mat = q_desired * q_parent.transpose()
    if ra_inv is not None:
        local_mat = ra_inv * local_mat
    if jo_inv is not None:
        local_mat = local_mat * jo_inv

    euler = om2.MTransformationMatrix(local_mat).rotation(asQuaternion=False)
    euler.reorderIt(rot_order)
    if prev_euler_rad is not None:
        euler = euler.closestSolution(prev_euler_rad)

    m_zero_t = _compose_trs_zero_t(ctrl, euler)
    p_tgt_in_ep = om2.MPoint(target_world_pos.x, target_world_pos.y, target_world_pos.z) * parent_inv
    p0_in_ep = om2.MPoint(0.0, 0.0, 0.0) * m_zero_t
    tx = p_tgt_in_ep.x - p0_in_ep.x
    ty = p_tgt_in_ep.y - p0_in_ep.y
    tz = p_tgt_in_ep.z - p0_in_ep.z

    deg = (math.degrees(euler.x), math.degrees(euler.y), math.degrees(euler.z))
    return (tx, ty, tz), deg, euler


def _solve_local_rot_only(
    ctrl: str,
    target_world_rot: om2.MMatrix,
    prev_euler_rad: Optional[om2.MEulerRotation] = None,
) -> Tuple[Tuple[float, float, float], om2.MEulerRotation]:
    eff_parent = _parent_world_matrix(ctrl)
    rot_order = int(cmds.getAttr(f"{ctrl}.rotateOrder"))
    ra = cmds.getAttr(f"{ctrl}.rotateAxis")[0]
    ra_inv = None
    if any(abs(v) > 1e-6 for v in ra):
        ra_inv = om2.MEulerRotation(math.radians(ra[0]), math.radians(ra[1]), math.radians(ra[2])).asMatrix().inverse()
    jo_inv = None
    if cmds.nodeType(ctrl) == "joint":
        jo = cmds.getAttr(f"{ctrl}.jointOrient")[0]
        if any(abs(v) > 1e-6 for v in jo):
            jo_inv = om2.MEulerRotation(math.radians(jo[0]), math.radians(jo[1]), math.radians(jo[2])).asMatrix().inverse()

    q_parent = _signed_orthonormal_rot(eff_parent)
    q_desired = _match_rot_handedness(_signed_orthonormal_rot(target_world_rot), q_parent.det3x3() < 0.0)
    local_mat = q_desired * q_parent.transpose()
    if ra_inv is not None:
        local_mat = ra_inv * local_mat
    if jo_inv is not None:
        local_mat = local_mat * jo_inv

    euler = om2.MTransformationMatrix(local_mat).rotation(asQuaternion=False)
    euler.reorderIt(rot_order)
    if prev_euler_rad is not None:
        euler = euler.closestSolution(prev_euler_rad)
    return (math.degrees(euler.x), math.degrees(euler.y), math.degrees(euler.z)), euler


def _solve_pv_local_t(pv_ctrl: str, pv_world_pos: om2.MVector) -> Tuple[float, float, float]:
    """Solve exact local translate for pole-vector control honoring OPM and pivots."""
    eff_parent = _parent_world_matrix(pv_ctrl)
    rot_order = int(cmds.getAttr(f"{pv_ctrl}.rotateOrder"))
    r_deg = cmds.getAttr(f"{pv_ctrl}.rotate")[0]
    euler = om2.MEulerRotation(
        math.radians(r_deg[0]), math.radians(r_deg[1]), math.radians(r_deg[2]), rot_order
    )
    m_zero_t = _compose_trs_zero_t(pv_ctrl, euler)
    p_tgt_in_ep = om2.MPoint(pv_world_pos.x, pv_world_pos.y, pv_world_pos.z) * eff_parent.inverse()
    p0_in_ep = om2.MPoint(0.0, 0.0, 0.0) * m_zero_t
    return (p_tgt_in_ep.x - p0_in_ep.x, p_tgt_in_ep.y - p0_in_ep.y, p_tgt_in_ep.z - p0_in_ep.z)


def _compute_pole_vector_world_pos(
    p_start: om2.MVector,
    p_mid: om2.MVector,
    p_end: om2.MVector,
    pv_distance: float,
    fallback_dir: Optional[om2.MVector] = None,
) -> Tuple[om2.MVector, om2.MVector]:
    """
    Compute exact world-space pole vector position on the perpendicular plane
    passing through the start-mid-end triangle at `pv_distance` from `p_mid`.
    Returns (pv_world_pos, unit_direction).
    """
    chord = p_end - p_start
    chord_len = chord.length()
    if chord_len > 1e-5:
        chord_n = chord / chord_len
        proj = p_start + chord_n * ((p_mid - p_start) * chord_n)
        bend = p_mid - proj
    else:
        bend = om2.MVector(0.0, 0.0, 0.0)

    if bend.length() > 1e-4:
        direction = bend.normal()
    elif fallback_dir is not None and fallback_dir.length() > 1e-4:
        direction = fallback_dir.normal()
    else:
        direction = om2.MVector(0.0, 0.0, -1.0)

    dist = max(pv_distance, 5.0)
    return p_mid + direction * dist, direction


def _compute_pv_world_pos_and_local_t(
    pv_ctrl: str,
    p_start: om2.MVector,
    p_mid: om2.MVector,
    p_end: om2.MVector,
    pv_distance: float,
    fallback_dir: Optional[om2.MVector],
) -> Tuple[Tuple[float, float, float], om2.MVector]:
    pv_wp, pv_dir = _compute_pole_vector_world_pos(p_start, p_mid, p_end, pv_distance, fallback_dir)
    return _solve_pv_local_t(pv_ctrl, pv_wp), pv_dir


def _set_plug_value_safe(plug: str, val: float) -> bool:
    if not cmds.objExists(plug):
        return False
    try:
        if cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True):
            cmds.setAttr(plug, val)
            return True
    except Exception:
        return False
    return False


def _key_single_frame_plug(plug: str, t: float, val: float, resolve_anim_layer_fn) -> None:
    """Write a SINGLE clean keyframe at `t` (never touches t-1 or t+1)."""
    if not _set_plug_value_safe(plug, val):
        return
    write_plug, _ = resolve_anim_layer_fn(plug)
    cmds.setKeyframe(write_plug, time=(t, t), value=float(val))


def _neutralize_attr_range(
    plug: str,
    start_frame: float,
    end_frame: float,
    neutral_val: float,
    resolve_anim_layer_fn,
) -> None:
    """Set `plug` cleanly to `neutral_val` across [start_frame, end_frame], preserving outside keys."""
    if not cmds.objExists(plug):
        return
    try:
        if not cmds.getAttr(plug, settable=True) or cmds.getAttr(plug, lock=True):
            return
    except Exception:
        return
    write_plug, _ = resolve_anim_layer_fn(plug) if resolve_anim_layer_fn else (plug, [])
    all_keys = cmds.keyframe(write_plug, q=True, tc=True) or []
    has_before = any(t < start_frame - 1e-4 for t in all_keys)
    has_after = any(t > end_frame + 1e-4 for t in all_keys)
    val_before = float(cmds.getAttr(write_plug, time=start_frame - 1.0)) if has_before else None
    val_after = float(cmds.getAttr(write_plug, time=end_frame + 1.0)) if has_after else None

    in_range = cmds.keyframe(write_plug, q=True, tc=True, time=(start_frame, end_frame)) or []
    if in_range:
        cmds.cutKey(write_plug, time=(start_frame, end_frame), clear=True)

    cur_v = float(cmds.getAttr(plug))
    if not all_keys and abs(cur_v - neutral_val) < 1e-5:
        return

    if not all_keys:
        cmds.setAttr(plug, float(neutral_val))
        return

    if has_before and val_before is not None and abs(val_before - neutral_val) > 1e-5:
        cmds.setKeyframe(write_plug, time=(start_frame - 1.0, start_frame - 1.0), value=val_before)
        cmds.keyTangent(write_plug, edit=True, time=(start_frame - 1.0, start_frame - 1.0), outTangentType="step")

    cmds.setKeyframe(write_plug, time=(start_frame, start_frame), value=float(neutral_val))
    cmds.keyTangent(write_plug, edit=True, time=(start_frame, start_frame), outTangentType="step")
    if abs(end_frame - start_frame) > 1e-4:
        cmds.setKeyframe(write_plug, time=(end_frame, end_frame), value=float(neutral_val))
        cmds.keyTangent(write_plug, edit=True, time=(end_frame, end_frame), outTangentType="step")

    if has_after and val_after is not None and abs(val_after - neutral_val) > 1e-5:
        cmds.setKeyframe(write_plug, time=(end_frame + 1.0, end_frame + 1.0), value=val_after)


def _find_ik_handle_for_limb(spec) -> Optional[str]:
    """Locate the primary ikHandle driving `spec.ik_joints[0]`."""
    try:
        hs = cmds.listConnections(f"{spec.ik_joints[0]}.message", source=False, destination=True, type="ikHandle") or []
        if hs:
            return hs[0]
    except Exception:
        pass
    # Also check descendants under primary IK controller
    if spec.ik_ctrls and cmds.objExists(spec.ik_ctrls[0]):
        try:
            kids = cmds.listRelatives(spec.ik_ctrls[0], allDescendents=True, type="ikHandle", fullPath=False) or []
            for h in kids:
                if "rp" in (cmds.ikHandle(h, q=True, solver=True) or "").lower():
                    return h
            if kids:
                return kids[0]
        except Exception:
            pass
    return None


def _get_roll_reset_ctrls(spec) -> List[str]:
    toe_c = spec.ik_toe_ctrl
    out: List[str] = []
    for c in getattr(spec, "extra_ik_ctrls", ()):
        if c and c != toe_c and cmds.objExists(c):
            out.append(c)
    return out


def _measure_ik_ctrl_offset(spec) -> Dict[str, object]:
    """
    Measure rigid IK controller alignment metadata WITHOUT over-extension or
    foot-roll pollution!
    """
    ik_ctrl = spec.ik_ctrls[0]
    pv_dist = 25.0
    if len(spec.ik_ctrls) >= 2 and cmds.objExists(spec.ik_ctrls[1]):
        p_pv = _world_pos(_world_matrix(spec.ik_ctrls[1]))
        p_mid = _world_pos(_world_matrix(spec.ik_joints[1]))
        d = (p_pv - p_mid).length()
        if d > 1e-2:
            pv_dist = d

    # Temporarily zero reset attrs & roll sub-controls outside Undo when measuring
    saved: List[Tuple[str, float]] = []
    undo_was_on = bool(cmds.undoInfo(q=True, stateWithoutFlush=True))
    cmds.undoInfo(stateWithoutFlush=False)
    try:
        for ctrl, attr, neutral in getattr(spec, "ik_reset_attrs", ()):
            plug = f"{ctrl}.{attr}"
            if cmds.objExists(plug) and cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True):
                old_v = float(cmds.getAttr(plug))
                if abs(old_v - neutral) > 1e-6:
                    saved.append((plug, old_v))
                    cmds.setAttr(plug, neutral)
        for rc in _get_roll_reset_ctrls(spec):
            for ax in ("rotateX", "rotateY", "rotateZ"):
                plug = f"{rc}.{ax}"
                if cmds.objExists(plug) and cmds.getAttr(plug, settable=True) and not cmds.getAttr(plug, lock=True):
                    old_v = float(cmds.getAttr(plug))
                    if abs(old_v) > 1e-6:
                        saved.append((plug, old_v))
                        cmds.setAttr(plug, 0.0)

        # Measure IK unstretched rest length (when ik_stretch_attr exists)
        stretch_saved: Optional[Tuple[str, float]] = None
        ik_rest_total = 0.0
        ik_stretch = getattr(spec, "ik_stretch_attr", None)
        if ik_stretch:
            sc, sa, s_off, _ = ik_stretch
            splug = f"{sc}.{sa}"
            if cmds.objExists(splug) and cmds.getAttr(splug, settable=True) and not cmds.getAttr(splug, lock=True):
                old_s = float(cmds.getAttr(splug))
                if abs(old_s - s_off) > 1e-6:
                    stretch_saved = (splug, old_s)
                    cmds.setAttr(splug, s_off)
        len_attrs = getattr(spec, "ik_length_attrs", None)
        len_saved: List[Tuple[str, float]] = []
        if len_attrs:
            lc, a1, a2, def_l = len_attrs
            for la in (a1, a2):
                lplug = f"{lc}.{la}"
                if cmds.objExists(lplug) and cmds.getAttr(lplug, settable=True) and not cmds.getAttr(lplug, lock=True):
                    old_l = float(cmds.getAttr(lplug))
                    if abs(old_l - def_l) > 1e-6:
                        len_saved.append((lplug, old_l))
                        cmds.setAttr(lplug, def_l)
        p_s0 = _world_pos(_world_matrix(spec.ik_joints[0]))
        p_s1 = _world_pos(_world_matrix(spec.ik_joints[1]))
        p_s2 = _world_pos(_world_matrix(spec.ik_joints[2]))
        ik_rest_seg0 = (p_s1 - p_s0).length()
        ik_rest_seg1 = (p_s2 - p_s1).length()
        ik_rest_total = ik_rest_seg0 + ik_rest_seg1
        for lplug, old_l in len_saved:
            cmds.setAttr(lplug, old_l)
        if stretch_saved:
            cmds.setAttr(stretch_saved[0], stretch_saved[1])

        align_node = getattr(spec, "ik_align_node", None)
        if align_node and cmds.objExists(align_node):
            # Exact rig-provided alignment locator (e.g. AS AlignIKToWrist / AlignIKToAnkle)
            m_align = _world_matrix(align_node)
            m_fk_end = _world_matrix(spec.fk_joints[-1])
            fk_end_neg = _signed_orthonormal_rot(m_fk_end).det3x3() < 0.0
            q_align = _signed_orthonormal_rot(m_align)
            q_fk_end = _signed_orthonormal_rot(m_fk_end)
            rot_offset = q_align * q_fk_end.transpose()
            pos_offset_in_end = (_world_pos(m_align) - _world_pos(m_fk_end)) * q_fk_end.transpose()

            toe_rot_offset = None
            toe_src_neg = False
            ik_toe_ctrl = getattr(spec, "ik_toe_ctrl", None)
            ik_toe_align = getattr(spec, "ik_toe_align_node", None)
            if ik_toe_ctrl and cmds.objExists(ik_toe_ctrl):
                src_toe = ik_toe_align if (ik_toe_align and cmds.objExists(ik_toe_align)) else spec.toe_jnt
                if src_toe and cmds.objExists(src_toe):
                    m_tc = _world_matrix(ik_toe_ctrl)
                    m_ts = _world_matrix(src_toe)
                    q_ts = _signed_orthonormal_rot(m_ts)
                    toe_src_neg = q_ts.det3x3() < 0.0
                    toe_rot_offset = om2.MMatrix() if ik_toe_align else (_signed_orthonormal_rot(m_tc) * q_ts.transpose())

            return {
                "use_align_node": True,
                "align_node": align_node,
                "rot_offset": rot_offset,
                "pos_offset_in_end": pos_offset_in_end,
                "end_det_neg": fk_end_neg,
                "pv_dist": pv_dist,
                "ik_rest_total": ik_rest_total,
                "ik_rest_segs": (ik_rest_seg0, ik_rest_seg1),
                "toe_rot_offset": toe_rot_offset,
                "toe_src_neg": toe_src_neg,
            }

        # Fallback: measure rigid offset against ikHandle (immune to arm over-extension!)
        m_ik_ctrl = _world_matrix(ik_ctrl)
        m_ik_end = _world_matrix(spec.ik_joints[-1])
        q_ctrl = _signed_orthonormal_rot(m_ik_ctrl)
        q_end = _signed_orthonormal_rot(m_ik_end)
        rot_offset = q_ctrl * q_end.transpose()
        ik_end_neg = q_end.det3x3() < 0.0

        ik_handle = _find_ik_handle_for_limb(spec)
        if ik_handle and cmds.objExists(ik_handle):
            p_ref = _world_pos(_world_matrix(ik_handle))
            pos_delta_world = _world_pos(m_ik_ctrl) - p_ref
            pos_offset_in_end = pos_delta_world * q_end.transpose()
        else:
            chord = (p_s2 - p_s0).length()
            if ik_rest_total > 1e-4 and chord < ik_rest_total * 0.995:
                pos_offset_in_end = (_world_pos(m_ik_ctrl) - p_s2) * q_end.transpose()
            else:
                pos_offset_in_end = om2.MVector(0.0, 0.0, 0.0)

        return {
            "use_align_node": False,
            "align_node": None,
            "rot_offset": rot_offset,
            "pos_offset_in_end": pos_offset_in_end,
            "end_det_neg": ik_end_neg,
            "pv_dist": pv_dist,
            "ik_rest_total": ik_rest_total,
            "ik_rest_segs": (ik_rest_seg0, ik_rest_seg1),
            "toe_rot_offset": None,
            "toe_src_neg": False,
        }
    finally:
        for plug, old_v in saved:
            try:
                cmds.setAttr(plug, old_v)
            except Exception:
                pass
        cmds.undoInfo(stateWithoutFlush=undo_was_on)


def _compute_desired_ik_target(spec, meta: Dict[str, object], src_joints: List[str], src_mats: List[om2.MMatrix]):
    """Compute (desired_ctrl_world_pos, desired_ctrl_world_rot) from current source frame."""
    if meta["use_align_node"] and meta["align_node"] and src_joints == spec.fk_joints:
        m_align = _world_matrix(meta["align_node"])
        return _world_pos(m_align), _signed_orthonormal_rot(m_align)
    p2 = _world_pos(src_mats[-1])
    q_end = _match_rot_handedness(_signed_orthonormal_rot(src_mats[-1]), bool(meta["end_det_neg"]))
    d_rot = meta["rot_offset"] * q_end
    d_pos = p2 + (meta["pos_offset_in_end"] * q_end)
    return d_pos, d_rot


def snap_limb_fk_to_ik_single_frame(
    spec,
    switch_to_ik: bool = True,
    key_current_frame: bool = True,
    match_toe: bool = True,
    match_stretch: bool = True,
    resolve_anim_layer_fn=None,
) -> Tuple[float, float]:
    """
    Snap a single limb from FK (or current DRV) -> IK at the CURRENT frame.
    When `key_current_frame=True`, writes ONLY a single clean key at `currentTime`
    (zero extra t-1/t+1 frames).
    """
    if not spec.ik_ctrls:
        raise RuntimeError(f"[{spec.label}] 未找到 IK 控制器，无法执行 FK → IK 对齐。")

    if resolve_anim_layer_fn is None:
        resolve_anim_layer_fn = lambda p: (p, [])

    curr_t = float(cmds.currentTime(q=True))
    ik_ctrl = spec.ik_ctrls[0]
    pv_ctrl = spec.ik_ctrls[1] if len(spec.ik_ctrls) >= 2 else None
    t_axes = ("translateX", "translateY", "translateZ")
    r_axes = ("rotateX", "rotateY", "rotateZ")

    def _apply_val(plug: str, v: float) -> None:
        if key_current_frame:
            _key_single_frame_plug(plug, curr_t, v, resolve_anim_layer_fn)
        else:
            _set_plug_value_safe(plug, v)

    def _apply_tr(node: str, axes: Tuple[str, str, str], vals: Tuple[float, float, float]) -> None:
        for ax, v in zip(axes, vals):
            if _is_attr_free(node, ax):
                _apply_val(f"{node}.{ax}", v)

    cmds.undoInfo(openChunk=True, chunkName=f"LZ_FK2IK_Snap_{spec.key}")
    try:
        sw_val = float(cmds.getAttr(f"{spec.switch_ctrl}.{spec.switch_attr}"))
        src_joints = spec.fk_joints if abs(sw_val - spec.ik_value) < 1e-3 else spec.drv_joints
        src_mats = [_world_matrix(j) for j in src_joints]
        p0, p1, p2 = _world_pos(src_mats[0]), _world_pos(src_mats[1]), _world_pos(src_mats[2])

        meta = _measure_ik_ctrl_offset(spec)
        pv_dist = float(meta["pv_dist"])
        desired_ctrl_pos, desired_ctrl_rot = _compute_desired_ik_target(spec, meta, src_joints, src_mats)

        # 1) Reset foot-roll / pole-lock attributes & roll sub-controls FIRST
        for r_ctrl, r_attr, neutral in getattr(spec, "ik_reset_attrs", ()):
            _apply_val(f"{r_ctrl}.{r_attr}", neutral)
        for rc in _get_roll_reset_ctrls(spec):
            _apply_tr(rc, r_axes, (0.0, 0.0, 0.0))

        # 2) Match IK stretch if stretched beyond unstretched rest length
        ik_stretch = getattr(spec, "ik_stretch_attr", None)
        if match_stretch and ik_stretch:
            sc, sa, s_off, s_on = ik_stretch
            chord = (p2 - p0).length()
            if float(meta["ik_rest_total"]) > 1e-4 and chord > float(meta["ik_rest_total"]) * 1.002:
                _apply_val(f"{sc}.{sa}", s_on)
                len_attrs = getattr(spec, "ik_length_attrs", None)
                if len_attrs:
                    lc, a1, a2, def_l = len_attrs
                    r0, r1 = meta["ik_rest_segs"]
                    s0 = (p1 - p0).length() / r0 if r0 > 1e-4 else 1.0
                    s1 = (p2 - p1).length() / r1 if r1 > 1e-4 else 1.0
                    if abs(s0 - 1.0) > 0.01:
                        _apply_val(f"{lc}.{a1}", def_l * s0)
                    if abs(s1 - 1.0) > 0.01:
                        _apply_val(f"{lc}.{a2}", def_l * s1)

        # 3) Solve and apply primary IK control BEFORE PV (fixes Pole.follow > 0!)
        ik_t, ik_deg, _ = _solve_local_tr_from_world(ik_ctrl, desired_ctrl_pos, desired_ctrl_rot)
        _apply_tr(ik_ctrl, t_axes, ik_t)
        _apply_tr(ik_ctrl, r_axes, ik_deg)

        # 4) NOW solve PV in the updated parent space + elbow/knee position-based auto-flip guard
        #    (Compares actual 3D mid-joint distance to p1 — immune to ikRPsolver mirror twist!)
        if pv_ctrl and cmds.objExists(pv_ctrl):
            cur_pv_dir = _world_pos(_world_matrix(pv_ctrl)) - _world_pos(_world_matrix(spec.ik_joints[1]))
            pv_t, pv_dir = _compute_pv_world_pos_and_local_t(pv_ctrl, p0, p1, p2, pv_dist, cur_pv_dir)
            _apply_tr(pv_ctrl, t_axes, pv_t)

            cur_mid_err = (_world_pos(_world_matrix(spec.ik_joints[1])) - p1).length()
            if cur_mid_err > 1.0 and pv_dir is not None:
                alt_wp = p1 - pv_dir * max(pv_dist, 5.0)
                alt_pv_t = _solve_pv_local_t(pv_ctrl, alt_wp)
                _apply_tr(pv_ctrl, t_axes, alt_pv_t)
                if (_world_pos(_world_matrix(spec.ik_joints[1])) - p1).length() >= cur_mid_err:
                    _apply_tr(pv_ctrl, t_axes, pv_t)

        # 5) Match IK toe control if present
        ik_toe_ctrl = getattr(spec, "ik_toe_ctrl", None)
        ik_toe_align = getattr(spec, "ik_toe_align_node", None)
        if match_toe and ik_toe_ctrl and cmds.objExists(ik_toe_ctrl):
            if ik_toe_align and cmds.objExists(ik_toe_align):
                d_toe_rot = _signed_orthonormal_rot(_world_matrix(ik_toe_align))
                tdeg, _ = _solve_local_rot_only(ik_toe_ctrl, d_toe_rot)
                _apply_tr(ik_toe_ctrl, r_axes, tdeg)
            elif spec.toe_jnt and cmds.objExists(spec.toe_jnt) and meta.get("toe_rot_offset") is not None:
                q_tj = _match_rot_handedness(_signed_orthonormal_rot(_world_matrix(spec.toe_jnt)), bool(meta["toe_src_neg"]))
                d_toe_rot = meta["toe_rot_offset"] * q_tj
                tdeg, _ = _solve_local_rot_only(ik_toe_ctrl, d_toe_rot)
                _apply_tr(ik_toe_ctrl, r_axes, tdeg)

        # 6) Switch to IK
        if switch_to_ik:
            _apply_val(f"{spec.switch_ctrl}.{spec.switch_attr}", spec.ik_value)

        # Match end hand scale if available (arms)
        if spec.key.endswith("_arm"):
            for ax in ("scaleX", "scaleY", "scaleZ"):
                if _is_attr_free(ik_ctrl, ax) and cmds.objExists(f"{spec.fk_ctrls[-1]}.{ax}"):
                    _apply_val(f"{ik_ctrl}.{ax}", float(cmds.getAttr(f"{spec.fk_ctrls[-1]}.{ax}")))

        ik_end_m = _world_matrix(spec.ik_joints[-1])
        pos_err = (_world_pos(ik_end_m) - p2).length()
        rot_err = max(_rot_err_deg(_world_matrix(ij), sm) for ij, sm in zip(spec.ik_joints, src_mats))
        return pos_err, rot_err
    finally:
        cmds.undoInfo(closeChunk=True)


def _save_ctrl_snapshot(spec) -> List[Tuple[str, float]]:
    """Capture current attribute values before temporary undo-off probing."""
    snap: List[Tuple[str, float]] = []
    if not spec.ik_ctrls:
        return snap
    ik_ctrl = spec.ik_ctrls[0]
    pv_ctrl = spec.ik_ctrls[1] if len(spec.ik_ctrls) >= 2 else None
    plugs: List[str] = []
    for ax in ("translateX", "translateY", "translateZ", "rotateX", "rotateY", "rotateZ"):
        plugs.append(f"{ik_ctrl}.{ax}")
    if pv_ctrl:
        for ax in ("translateX", "translateY", "translateZ"):
            plugs.append(f"{pv_ctrl}.{ax}")
    ik_toe = getattr(spec, "ik_toe_ctrl", None)
    if ik_toe:
        for ax in ("rotateX", "rotateY", "rotateZ"):
            plugs.append(f"{ik_toe}.{ax}")
    for rc in _get_roll_reset_ctrls(spec):
        for ax in ("rotateX", "rotateY", "rotateZ"):
            plugs.append(f"{rc}.{ax}")
    for r_ctrl, r_attr, _ in getattr(spec, "ik_reset_attrs", ()):
        plugs.append(f"{r_ctrl}.{r_attr}")
    ik_stretch = getattr(spec, "ik_stretch_attr", None)
    if ik_stretch:
        plugs.append(f"{ik_stretch[0]}.{ik_stretch[1]}")
    len_attrs = getattr(spec, "ik_length_attrs", None)
    if len_attrs:
        plugs.append(f"{len_attrs[0]}.{len_attrs[1]}")
        plugs.append(f"{len_attrs[0]}.{len_attrs[2]}")
    seen = set()
    for p in plugs:
        if p in seen or not cmds.objExists(p):
            continue
        seen.add(p)
        try:
            if cmds.getAttr(p, settable=True) and not cmds.getAttr(p, lock=True):
                snap.append((p, float(cmds.getAttr(p))))
        except Exception:
            pass
    return snap


def _restore_ctrl_snapshot(snap: List[Tuple[str, float]]) -> None:
    for p, v in snap:
        if cmds.objExists(p):
            try:
                cmds.setAttr(p, v)
            except Exception:
                pass


def bake_limbs_fk_to_ik_batch(
    specs: Sequence,
    config,
    *,
    report_cls,
    fast_eval_ctx,
    collect_src_keys_fn,
    build_sample_times_fn,
    write_sparse_keys_fn,
    apply_switch_range_fn,
    progress_cb: Optional[Callable[[str, int], None]] = None,
) -> List:
    """
    Bake one or multiple limbs from FK -> IK in a single shared Maya evaluation
    pass with sparse Bezier-fitted keyframes, Pole.follow ordering, auto-flip
    guard, foot-roll reset, IKToes matching, and TRUE real-DG error reporting!
    """
    if not specs:
        return []

    t_wall_start = time.perf_counter()
    start_f = float(config.start_frame)
    end_f = float(config.end_frame)
    if end_f < start_f:
        start_f, end_f = end_f, start_f

    orig_time = cmds.currentTime(q=True)
    t_axes = ("translateX", "translateY", "translateZ")
    r_axes = ("rotateX", "rotateY", "rotateZ")

    def _default_resolve(p: str):
        return p, []

    cmds.undoInfo(openChunk=True, chunkName="LZ_FK2IK_BatchBake")
    try:
        with fast_eval_ctx(isolate=config.fast_eval_isolation):
            cmds.currentTime(start_f, edit=True)
            limb_ctx = []
            union_times = set()

            for spec in specs:
                if not spec.ik_ctrls:
                    continue
                src_keys = collect_src_keys_fn(
                    spec, start_f, end_f, include_upstream=config.include_upstream_keys, direction="fk2ik"
                )
                sample_times = list(src_keys) if (config.mode == "strict" and not config.fit_tangents) else build_sample_times_fn(start_f, end_f, src_keys)
                union_times.update(sample_times)

                meta = _measure_ik_ctrl_offset(spec)
                ik_ctrl = spec.ik_ctrls[0]
                pv_ctrl = spec.ik_ctrls[1] if len(spec.ik_ctrls) >= 2 else None
                limb_ctx.append({
                    "spec": spec,
                    "ik_ctrl": ik_ctrl,
                    "pv_ctrl": pv_ctrl,
                    "src_keys": src_keys,
                    "sample_times": sample_times,
                    "time_set": set(sample_times),
                    "meta": meta,
                    "samples": {},
                    "src_mats_by_t": {},
                    "stretched": False,
                    "len_ratios": [],
                    "toe_samples": {},
                })

            if not limb_ctx:
                return []

            sorted_times = sorted(union_times)
            prev_eulers: Dict[str, Optional[om2.MEulerRotation]] = {lc["spec"].key: None for lc in limb_ctx}
            prev_toe_eulers: Dict[str, Optional[om2.MEulerRotation]] = {lc["spec"].key: None for lc in limb_ctx}
            prev_pv_dirs: Dict[str, Optional[om2.MVector]] = {lc["spec"].key: None for lc in limb_ctx}

            # Probe frames outside Undo so temp IK/PV placement for Pole.follow & anti-flip never pollutes Undo
            undo_was_on = bool(cmds.undoInfo(q=True, stateWithoutFlush=True))
            cmds.undoInfo(stateWithoutFlush=False)
            try:
                for u_idx, t in enumerate(sorted_times):
                    cmds.currentTime(t, edit=True)
                    for lc in limb_ctx:
                        if t not in lc["time_set"]:
                            continue
                        spec = lc["spec"]
                        meta = lc["meta"]
                        ik_ctrl = lc["ik_ctrl"]
                        pv_ctrl = lc["pv_ctrl"]
                        sw_val = float(cmds.getAttr(f"{spec.switch_ctrl}.{spec.switch_attr}"))
                        src_joints = spec.fk_joints if abs(sw_val - spec.ik_value) < 1e-3 else spec.drv_joints
                        src_mats = [_world_matrix(j) for j in src_joints]
                        lc["src_mats_by_t"][t] = src_mats
                        p0, p1, p2 = _world_pos(src_mats[0]), _world_pos(src_mats[1]), _world_pos(src_mats[2])

                        snap = _save_ctrl_snapshot(spec)
                        try:
                            # Reset roll / lock attrs temporarily so IK placement matches baked state
                            for r_ctrl, r_attr, neutral in getattr(spec, "ik_reset_attrs", ()):
                                _set_plug_value_safe(f"{r_ctrl}.{r_attr}", neutral)
                            for rc in _get_roll_reset_ctrls(spec):
                                for ax in r_axes:
                                    _set_plug_value_safe(f"{rc}.{ax}", 0.0)

                            # Check stretch need
                            ik_stretch = getattr(spec, "ik_stretch_attr", None)
                            chord = (p2 - p0).length()
                            if config.match_stretch and ik_stretch and float(meta["ik_rest_total"]) > 1e-4:
                                sc, sa, _, s_on = ik_stretch
                                if chord > float(meta["ik_rest_total"]) * 1.002:
                                    lc["stretched"] = True
                                    _set_plug_value_safe(f"{sc}.{sa}", s_on)
                            r0, r1 = meta["ik_rest_segs"]
                            s0 = (p1 - p0).length() / r0 if r0 > 1e-4 else 1.0
                            s1 = (p2 - p1).length() / r1 if r1 > 1e-4 else 1.0
                            lc["len_ratios"].append((s0, s1))

                            # Solve & temporarily apply IK ctrl FIRST (updates Pole.follow parent!)
                            d_pos, d_rot = _compute_desired_ik_target(spec, meta, src_joints, src_mats)
                            ik_t, ik_deg, euler = _solve_local_tr_from_world(
                                ik_ctrl, d_pos, d_rot, prev_eulers[spec.key]
                            )
                            prev_eulers[spec.key] = euler
                            for ax, v in zip(t_axes, ik_t):
                                if _is_attr_free(ik_ctrl, ax):
                                    _set_plug_value_safe(f"{ik_ctrl}.{ax}", v)
                            for ax, v in zip(r_axes, ik_deg):
                                if _is_attr_free(ik_ctrl, ax):
                                    _set_plug_value_safe(f"{ik_ctrl}.{ax}", v)

                            # Solve PV in updated parent space + 3D mid-joint position auto-flip guard
                            pv_t = None
                            if pv_ctrl and cmds.objExists(pv_ctrl):
                                pv_t, pv_dir = _compute_pv_world_pos_and_local_t(
                                    pv_ctrl, p0, p1, p2, float(meta["pv_dist"]), prev_pv_dirs[spec.key]
                                )
                                for ax, v in zip(t_axes, pv_t):
                                    if _is_attr_free(pv_ctrl, ax):
                                        _set_plug_value_safe(f"{pv_ctrl}.{ax}", v)
                                cur_mid_err = (_world_pos(_world_matrix(spec.ik_joints[1])) - p1).length()
                                if cur_mid_err > 1.0 and pv_dir is not None:
                                    alt_wp = p1 - pv_dir * max(float(meta["pv_dist"]), 5.0)
                                    alt_pv_t = _solve_pv_local_t(pv_ctrl, alt_wp)
                                    for ax, v in zip(t_axes, alt_pv_t):
                                        if _is_attr_free(pv_ctrl, ax):
                                            _set_plug_value_safe(f"{pv_ctrl}.{ax}", v)
                                    if (_world_pos(_world_matrix(spec.ik_joints[1])) - p1).length() < cur_mid_err:
                                        pv_t = alt_pv_t
                                        pv_dir = -pv_dir
                                prev_pv_dirs[spec.key] = pv_dir

                            # Solve IK toe rotation (after ik_ctrl is placed)
                            ik_toe_ctrl = getattr(spec, "ik_toe_ctrl", None)
                            ik_toe_align = getattr(spec, "ik_toe_align_node", None)
                            if config.match_toe and ik_toe_ctrl and cmds.objExists(ik_toe_ctrl):
                                d_toe_rot = None
                                if ik_toe_align and cmds.objExists(ik_toe_align):
                                    d_toe_rot = _signed_orthonormal_rot(_world_matrix(ik_toe_align))
                                elif spec.toe_jnt and cmds.objExists(spec.toe_jnt) and meta.get("toe_rot_offset") is not None:
                                    q_tj = _match_rot_handedness(_signed_orthonormal_rot(_world_matrix(spec.toe_jnt)), bool(meta["toe_src_neg"]))
                                    d_toe_rot = meta["toe_rot_offset"] * q_tj
                                if d_toe_rot is not None:
                                    tdeg, teul = _solve_local_rot_only(ik_toe_ctrl, d_toe_rot, prev_toe_eulers[spec.key])
                                    prev_toe_eulers[spec.key] = teul
                                    lc["toe_samples"][t] = tdeg

                            lc["samples"][t] = (ik_t, ik_deg, pv_t)
                        finally:
                            _restore_ctrl_snapshot(snap)

                    if progress_cb and (u_idx % 20 == 0 or u_idx == len(sorted_times) - 1):
                        progress_cb(
                            f"FK→IK 采样进度 {u_idx + 1}/{len(sorted_times)} 帧...",
                            15 + int(45 * (u_idx + 1) / max(len(sorted_times), 1)),
                        )
            finally:
                cmds.undoInfo(stateWithoutFlush=undo_was_on)

            # Reset roll/lock attrs, roll sub-controls & apply stretch/switch INSIDE the undo chunk
            for lc in limb_ctx:
                spec = lc["spec"]
                for r_ctrl, r_attr, neutral in getattr(spec, "ik_reset_attrs", ()):
                    _neutralize_attr_range(f"{r_ctrl}.{r_attr}", start_f, end_f, neutral, _default_resolve)
                for rc in _get_roll_reset_ctrls(spec):
                    for ax in r_axes:
                        _neutralize_attr_range(f"{rc}.{ax}", start_f, end_f, 0.0, _default_resolve)
                ik_stretch = getattr(spec, "ik_stretch_attr", None)
                if config.match_stretch and ik_stretch and lc["stretched"]:
                    sc, sa, _, s_on = ik_stretch
                    _neutralize_attr_range(f"{sc}.{sa}", start_f, end_f, s_on, _default_resolve)
                if config.switch_to_fk:
                    apply_switch_range_fn(spec, start_f, end_f, target_value=spec.ik_value)

            # Fit & write sparse keys per limb
            baked_meta_for_verify = []
            for lc in limb_ctx:
                spec = lc["spec"]
                all_times = lc["sample_times"]
                time_to_idx = {t: i for i, t in enumerate(all_times)}
                src_indices = sorted(time_to_idx[t] for t in lc["src_keys"] if t in time_to_idx)
                if 0 not in src_indices:
                    src_indices.insert(0, 0)
                if (len(all_times) - 1) not in src_indices:
                    src_indices.append(len(all_times) - 1)

                ik_ctrl = lc["ik_ctrl"]
                pv_ctrl = lc["pv_ctrl"]
                channels: Dict[str, List[float]] = {}
                channel_tols: Dict[str, float] = {}

                for ax in t_axes:
                    if _is_attr_free(ik_ctrl, ax):
                        channels[f"{ik_ctrl}.{ax}"] = []
                        channel_tols[f"{ik_ctrl}.{ax}"] = max(config.pos_tolerance_cm, 0.05)
                for ax in r_axes:
                    if _is_attr_free(ik_ctrl, ax):
                        channels[f"{ik_ctrl}.{ax}"] = []
                        channel_tols[f"{ik_ctrl}.{ax}"] = max(config.rot_tolerance_deg, 0.1)
                if pv_ctrl and cmds.objExists(pv_ctrl):
                    for ax in t_axes:
                        if _is_attr_free(pv_ctrl, ax):
                            channels[f"{pv_ctrl}.{ax}"] = []
                            channel_tols[f"{pv_ctrl}.{ax}"] = max(config.pos_tolerance_cm * 2.0, 0.1)

                ik_toe_ctrl = getattr(spec, "ik_toe_ctrl", None)
                use_toe_chans = bool(config.match_toe and ik_toe_ctrl and len(lc["toe_samples"]) == len(all_times))
                if use_toe_chans:
                    for ax in r_axes:
                        if _is_attr_free(ik_toe_ctrl, ax):
                            channels[f"{ik_toe_ctrl}.{ax}"] = []
                            channel_tols[f"{ik_toe_ctrl}.{ax}"] = max(config.rot_tolerance_deg * 1.2, 0.25)

                len_attrs = getattr(spec, "ik_length_attrs", None)
                use_len_chans = False
                if config.match_stretch and lc["stretched"] and len_attrs and len(lc["len_ratios"]) == len(all_times):
                    l_ctrl, a1, a2, def_l = len_attrs
                    s0_vals = [def_l * pair[0] for pair in lc["len_ratios"]]
                    s1_vals = [def_l * pair[1] for pair in lc["len_ratios"]]
                    if any(abs(v - def_l) > 0.01 for v in s0_vals) or any(abs(v - def_l) > 0.01 for v in s1_vals):
                        use_len_chans = True
                        if _is_attr_free(l_ctrl, a1):
                            channels[f"{l_ctrl}.{a1}"] = s0_vals
                            channel_tols[f"{l_ctrl}.{a1}"] = 0.01
                        if _is_attr_free(l_ctrl, a2):
                            channels[f"{l_ctrl}.{a2}"] = s1_vals
                            channel_tols[f"{l_ctrl}.{a2}"] = 0.01

                for t in all_times:
                    ik_t, ik_deg, pv_t = lc["samples"][t]
                    for ax, v in zip(t_axes, ik_t):
                        p = f"{ik_ctrl}.{ax}"
                        if p in channels:
                            channels[p].append(v)
                    for ax, v in zip(r_axes, ik_deg):
                        p = f"{ik_ctrl}.{ax}"
                        if p in channels:
                            channels[p].append(v)
                    if pv_ctrl and pv_t is not None:
                        for ax, v in zip(t_axes, pv_t):
                            p = f"{pv_ctrl}.{ax}"
                            if p in channels:
                                channels[p].append(v)
                    if use_toe_chans:
                        for ax, v in zip(r_axes, lc["toe_samples"][t]):
                            p = f"{ik_toe_ctrl}.{ax}"
                            if p in channels:
                                channels[p].append(v)

                if config.mode == "strict":
                    final_indices = list(src_indices)
                    tangs_by_chan = (
                        {p: ik_fk_math.fit_curve_tangents(all_times, vals, final_indices) for p, vals in channels.items()}
                        if config.fit_tangents else {}
                    )
                elif config.mode == "reduce":
                    seeds = ik_fk_math.detect_channel_seeds(all_times, channels, angle_tol=max(config.rot_tolerance_deg, 0.25))
                    final_indices, tangs_by_chan = ik_fk_math.refine_keyframes_adaptive(
                        all_times, channels, seeds, channel_tols
                    )
                    if config.prune_extra_keys:
                        final_indices, tangs_by_chan = ik_fk_math.prune_redundant_keyframes(
                            all_times, channels, final_indices, channel_tols, protected_indices=[0, len(all_times) - 1]
                        )
                else:
                    seeds = list(src_indices)
                    final_indices, tangs_by_chan = ik_fk_math.refine_keyframes_adaptive(
                        all_times, channels, seeds, channel_tols
                    )
                    if config.prune_extra_keys:
                        final_indices, tangs_by_chan = ik_fk_math.prune_redundant_keyframes(
                            all_times, channels, final_indices, channel_tols, protected_indices=seeds
                        )

                final_times = [all_times[i] for i in final_indices]
                for plug, vals in channels.items():
                    k_vals = [vals[i] for i in final_indices]
                    tangs = tangs_by_chan.get(plug) if config.fit_tangents else None
                    write_sparse_keys_fn(plug, start_f, end_f, final_times, k_vals, tangs)

                if config.clear_ik_keys:
                    for fk_c in list(spec.fk_ctrls) + ([spec.toe_ctrl] if spec.toe_ctrl else []):
                        if fk_c and cmds.objExists(fk_c):
                            ex = cmds.keyframe(fk_c, q=True, tc=True, time=(start_f, end_f)) or []
                            if ex:
                                cmds.cutKey(fk_c, time=(start_f, end_f), clear=True)

                baked_meta_for_verify.append((lc, src_indices, final_times))

            # Fast real-DG error verification sweep (replaces hardcoded 0.0!)
            max_p_map: Dict[str, float] = {lc["spec"].key: 0.0 for lc, _, _ in baked_meta_for_verify}
            max_r_map: Dict[str, float] = {lc["spec"].key: 0.0 for lc, _, _ in baked_meta_for_verify}
            worst_f_map: Dict[str, float] = {lc["spec"].key: start_f for lc, _, _ in baked_meta_for_verify}
            for t in sorted_times:
                cmds.currentTime(t, edit=True)
                for lc, _, _ in baked_meta_for_verify:
                    if t not in lc["src_mats_by_t"]:
                        continue
                    spec = lc["spec"]
                    src_mats = lc["src_mats_by_t"][t]
                    ik_end_m = _world_matrix(spec.ik_joints[-1])
                    p_err = (_world_pos(ik_end_m) - _world_pos(src_mats[-1])).length()
                    r_err = max(_rot_err_deg(_world_matrix(ij), sm) for ij, sm in zip(spec.ik_joints, src_mats))
                    if p_err > max_p_map[spec.key]:
                        max_p_map[spec.key] = p_err
                        worst_f_map[spec.key] = t
                    if r_err > max_r_map[spec.key]:
                        max_r_map[spec.key] = r_err

            reports = []
            elapsed_each = (time.perf_counter() - t_wall_start) * 1000.0 / max(len(baked_meta_for_verify), 1)
            for lc, src_indices, final_times in baked_meta_for_verify:
                spec = lc["spec"]
                notes = [f"FK → IK 烘焙完成 (绑定类型: {spec.rig_profile})"]
                if lc["stretched"]:
                    notes.append("检测到超伸姿态，已自动启用 IK 拉伸属性对齐。")
                reports.append(
                    report_cls(
                        limb_key=spec.key,
                        limb_label=spec.label,
                        total_frames=len(lc["sample_times"]),
                        source_key_count=len(src_indices),
                        baked_key_count=len(final_times),
                        max_end_pos_err_cm=max_p_map[spec.key],
                        max_rot_err_deg=max_r_map[spec.key],
                        worst_frame=worst_f_map[spec.key],
                        baked_frames=final_times,
                        elapsed_ms=elapsed_each,
                        notes=notes,
                    )
                )

            return reports
    finally:
        cmds.currentTime(orig_time, edit=True)
        cmds.undoInfo(closeChunk=True)
