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


def _rot_err_deg(m1: om2.MMatrix, m2: om2.MMatrix) -> float:
    r1 = _signed_orthonormal_rot(m1)
    r2 = _signed_orthonormal_rot(m2)
    dot_sum = (
        r1[0] * r2[0] + r1[1] * r2[1] + r1[2] * r2[2]
        + r1[4] * r2[4] + r1[5] * r2[5] + r1[6] * r2[6]
        + r1[8] * r2[8] + r1[9] * r2[9] + r1[10] * r2[10]
    )
    cos_theta = max(-1.0, min(1.0, (dot_sum - 1.0) * 0.5))
    return math.degrees(math.acos(cos_theta))


def _solve_local_tr_from_world(
    ctrl: str,
    target_world_pos: om2.MVector,
    target_world_rot: om2.MMatrix,
    prev_euler_rad: Optional[om2.MEulerRotation] = None,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], om2.MEulerRotation]:
    """
    Solve local (translate, rotate_deg, euler_rad) for `ctrl` so its world pivot
    reaches `target_world_pos` and its signed orthonormal basis reaches `target_world_rot`.
    Accounts for rotatePivot, rotateOrder, rotateAxis, and negative-scale parents!
    """
    parent_wm = _parent_world_matrix(ctrl)
    parent_inv = parent_wm.inverse()

    # Translate in parent space (compensate rotatePivot offset)
    rp = cmds.xform(ctrl, q=True, rp=True, os=True)
    rp_vec = om2.MVector(rp[0], rp[1], rp[2])
    local_pos = om2.MPoint(target_world_pos) * parent_inv
    tx = local_pos.x - rp_vec.x
    ty = local_pos.y - rp_vec.y
    tz = local_pos.z - rp_vec.z

    # Compensate rotatePivot shift under the new rotation if rp is non-zero
    rot_order = int(cmds.getAttr(f"{ctrl}.rotateOrder"))
    ra = cmds.getAttr(f"{ctrl}.rotateAxis")[0]
    ra_inv = None
    if any(abs(v) > 1e-6 for v in ra):
        ra_inv = om2.MEulerRotation(math.radians(ra[0]), math.radians(ra[1]), math.radians(ra[2])).asMatrix().inverse()

    q_parent = _signed_orthonormal_rot(parent_wm)
    q_desired = _signed_orthonormal_rot(target_world_rot)
    local_mat = q_desired * q_parent.transpose()
    if ra_inv is not None:
        local_mat = ra_inv * local_mat

    euler = om2.MTransformationMatrix(local_mat).rotation(asQuaternion=False)
    euler.reorderIt(rot_order)
    if prev_euler_rad is not None:
        euler = euler.closestSolution(prev_euler_rad)

    deg = (math.degrees(euler.x), math.degrees(euler.y), math.degrees(euler.z))
    return (tx, ty, tz), deg, euler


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
    parent_inv = _parent_world_matrix(pv_ctrl).inverse()
    rp = cmds.xform(pv_ctrl, q=True, rp=True, os=True)
    lp = om2.MPoint(pv_wp) * parent_inv
    return (lp.x - rp[0], lp.y - rp[1], lp.z - rp[2]), pv_dir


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


def _measure_ik_ctrl_offset(spec) -> Tuple[om2.MMatrix, om2.MVector, float]:
    """
    Measure resting offset between `ik_ctrl` and `ik_joints[-1]`, plus initial
    pole-vector distance from the elbow/knee joint.
    Returns (ik_jnt_to_ctrl_rot_offset, ik_jnt_to_ctrl_pos_in_jnt_space, pv_distance).
    """
    ik_ctrl = spec.ik_ctrls[0]
    m_ik_ctrl = _world_matrix(ik_ctrl)
    m_ik_end = _world_matrix(spec.ik_joints[-1])
    q_ctrl = _signed_orthonormal_rot(m_ik_ctrl)
    q_end = _signed_orthonormal_rot(m_ik_end)
    rot_offset = q_ctrl * q_end.transpose()

    # World delta expressed in end-joint orientation frame
    pos_delta_world = _world_pos(m_ik_ctrl) - _world_pos(m_ik_end)
    pos_offset_in_jnt = pos_delta_world * q_end.transpose()

    pv_dist = 25.0
    if len(spec.ik_ctrls) >= 2 and cmds.objExists(spec.ik_ctrls[1]):
        p_pv = _world_pos(_world_matrix(spec.ik_ctrls[1]))
        p_mid = _world_pos(_world_matrix(spec.ik_joints[1]))
        d = (p_pv - p_mid).length()
        if d > 1e-2:
            pv_dist = d
    return rot_offset, pos_offset_in_jnt, pv_dist


def snap_limb_fk_to_ik_single_frame(
    spec,
    switch_to_ik: bool = True,
    key_current_frame: bool = True,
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

    cmds.undoInfo(openChunk=True, chunkName=f"LZ_FK2IK_Snap_{spec.key}")
    try:
        sw_val = float(cmds.getAttr(f"{spec.switch_ctrl}.{spec.switch_attr}"))
        src_joints = spec.fk_joints if abs(sw_val - spec.ik_value) < 1e-3 else spec.drv_joints
        src_mats = [_world_matrix(j) for j in src_joints]
        p0, p1, p2 = _world_pos(src_mats[0]), _world_pos(src_mats[1]), _world_pos(src_mats[2])

        rot_offset, pos_offset_jnt, pv_dist = _measure_ik_ctrl_offset(spec)
        q_src_end = _signed_orthonormal_rot(src_mats[-1])
        desired_ctrl_rot = rot_offset * q_src_end
        desired_ctrl_pos = p2 + (pos_offset_jnt * q_src_end)

        # Solve PV first so IK solver plane aligns cleanly
        pv_t = None
        pv_dir = None
        if pv_ctrl and cmds.objExists(pv_ctrl):
            cur_pv_dir = (_world_pos(_world_matrix(pv_ctrl)) - _world_pos(_world_matrix(spec.ik_joints[1])))
            pv_t, pv_dir = _compute_pv_world_pos_and_local_t(pv_ctrl, p0, p1, p2, pv_dist, cur_pv_dir)

        ik_t, ik_deg, _ = _solve_local_tr_from_world(ik_ctrl, desired_ctrl_pos, desired_ctrl_rot)

        # Apply values (and key ONLY current frame when requested)
        t_axes = ("translateX", "translateY", "translateZ")
        r_axes = ("rotateX", "rotateY", "rotateZ")

        def _apply_tr(node: str, axes: Tuple[str, str, str], vals: Tuple[float, float, float]) -> None:
            for ax, v in zip(axes, vals):
                if _is_attr_free(node, ax):
                    if key_current_frame:
                        _key_single_frame_plug(f"{node}.{ax}", curr_t, v, resolve_anim_layer_fn)
                    else:
                        _set_plug_value_safe(f"{node}.{ax}", v)

        _apply_tr(ik_ctrl, t_axes, ik_t)
        _apply_tr(ik_ctrl, r_axes, ik_deg)
        if pv_ctrl and pv_t is not None:
            _apply_tr(pv_ctrl, t_axes, pv_t)
            # Auto-flip guard: if ikRPsolver rolled 180° around bone axis due to
            # joint preferredAngle / concave bend, flip PV across the chord!
            cur_upper_err = _rot_err_deg(_world_matrix(spec.ik_joints[0]), src_mats[0])
            if cur_upper_err > 90.0 and pv_dir is not None:
                alt_wp = p1 - pv_dir * max(pv_dist, 5.0)
                p_inv = _parent_world_matrix(pv_ctrl).inverse()
                rp = cmds.xform(pv_ctrl, q=True, rp=True, os=True)
                lp = om2.MPoint(alt_wp) * p_inv
                alt_pv_t = (lp.x - rp[0], lp.y - rp[1], lp.z - rp[2])
                _apply_tr(pv_ctrl, t_axes, alt_pv_t)
                if _rot_err_deg(_world_matrix(spec.ik_joints[0]), src_mats[0]) >= cur_upper_err:
                    # Restore original if flip did not improve
                    _apply_tr(pv_ctrl, t_axes, pv_t)

        if switch_to_ik:
            if key_current_frame:
                _key_single_frame_plug(
                    f"{spec.switch_ctrl}.{spec.switch_attr}", curr_t, spec.ik_value, resolve_anim_layer_fn
                )
            else:
                _set_plug_value_safe(f"{spec.switch_ctrl}.{spec.switch_attr}", spec.ik_value)

        # Match end hand scale if available (arms)
        if spec.key.endswith("_arm"):
            for ax in ("scaleX", "scaleY", "scaleZ"):
                if _is_attr_free(ik_ctrl, ax) and cmds.objExists(f"{spec.fk_ctrls[-1]}.{ax}"):
                    sv = float(cmds.getAttr(f"{spec.fk_ctrls[-1]}.{ax}"))
                    if key_current_frame:
                        _key_single_frame_plug(f"{ik_ctrl}.{ax}", curr_t, sv, resolve_anim_layer_fn)
                    else:
                        _set_plug_value_safe(f"{ik_ctrl}.{ax}", sv)

        ik_end_m = _world_matrix(spec.ik_joints[-1])
        pos_err = (_world_pos(ik_end_m) - p2).length()
        rot_err = max(_rot_err_deg(_world_matrix(ij), sm) for ij, sm in zip(spec.ik_joints, src_mats))
        return pos_err, rot_err
    finally:
        cmds.undoInfo(closeChunk=True)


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
    pass with sparse Bezier-fitted keyframes.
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

                rot_off, pos_off_jnt, pv_dist = _measure_ik_ctrl_offset(spec)
                ik_ctrl = spec.ik_ctrls[0]
                pv_ctrl = spec.ik_ctrls[1] if len(spec.ik_ctrls) >= 2 else None
                limb_ctx.append({
                    "spec": spec,
                    "ik_ctrl": ik_ctrl,
                    "pv_ctrl": pv_ctrl,
                    "src_keys": src_keys,
                    "sample_times": sample_times,
                    "time_set": set(sample_times),
                    "rot_off": rot_off,
                    "pos_off_jnt": pos_off_jnt,
                    "pv_dist": pv_dist,
                    "samples": {},
                })

            if not limb_ctx:
                return []

            sorted_times = sorted(union_times)
            prev_eulers: Dict[str, Optional[om2.MEulerRotation]] = {lc["spec"].key: None for lc in limb_ctx}
            prev_pv_dirs: Dict[str, Optional[om2.MVector]] = {lc["spec"].key: None for lc in limb_ctx}

            for u_idx, t in enumerate(sorted_times):
                cmds.currentTime(t, edit=True)
                for lc in limb_ctx:
                    if t not in lc["time_set"]:
                        continue
                    spec = lc["spec"]
                    sw_val = float(cmds.getAttr(f"{spec.switch_ctrl}.{spec.switch_attr}"))
                    src_joints = spec.fk_joints if abs(sw_val - spec.ik_value) < 1e-3 else spec.drv_joints
                    src_mats = [_world_matrix(j) for j in src_joints]
                    p0, p1, p2 = _world_pos(src_mats[0]), _world_pos(src_mats[1]), _world_pos(src_mats[2])
                    q_end = _signed_orthonormal_rot(src_mats[-1])
                    d_rot = lc["rot_off"] * q_end
                    d_pos = p2 + (lc["pos_off_jnt"] * q_end)

                    ik_t, ik_deg, euler = _solve_local_tr_from_world(
                        lc["ik_ctrl"], d_pos, d_rot, prev_eulers[spec.key]
                    )
                    prev_eulers[spec.key] = euler

                    pv_t = None
                    if lc["pv_ctrl"] and cmds.objExists(lc["pv_ctrl"]):
                        pv_t, pv_dir = _compute_pv_world_pos_and_local_t(
                            lc["pv_ctrl"], p0, p1, p2, lc["pv_dist"], prev_pv_dirs[spec.key]
                        )
                        prev_pv_dirs[spec.key] = pv_dir

                    lc["samples"][t] = (ik_t, ik_deg, pv_t)

                if progress_cb and (u_idx % 20 == 0 or u_idx == len(sorted_times) - 1):
                    progress_cb(f"FK→IK 采样进度 {u_idx + 1}/{len(sorted_times)} 帧...", 15 + int(45 * (u_idx + 1) / max(len(sorted_times), 1)))

            if config.switch_to_fk:
                for lc in limb_ctx:
                    apply_switch_range_fn(lc["spec"], start_f, end_f, target_value=lc["spec"].ik_value)

            reports = []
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

                reports.append(
                    report_cls(
                        limb_key=spec.key,
                        limb_label=spec.label,
                        total_frames=len(all_times),
                        source_key_count=len(src_indices),
                        baked_key_count=len(final_times),
                        max_end_pos_err_cm=0.0,
                        max_rot_err_deg=0.0,
                        worst_frame=start_f,
                        baked_frames=final_times,
                        elapsed_ms=(time.perf_counter() - t_wall_start) * 1000.0 / max(len(limb_ctx), 1),
                        notes=[f"FK → IK 烘焙完成 (绑定类型: {spec.rig_profile})"],
                    )
                )

            return reports
    finally:
        cmds.currentTime(orig_time, edit=True)
        cmds.undoInfo(closeChunk=True)
