# -*- coding: utf-8 -*-
"""
Extensible multi-rig discovery & profile registry for Maya IK/FK tools.

Supported profiles (tried in priority order):
  1. lz_rig            - LZ_RIG_Grp convention (handled natively in lz_rig_adapter)
  2. advanced_skeleton - Advanced Skeleton 5/6 (FKIKArm_L / FKIKLeg_L, 0=FK 10=IK)
  3. mgear             - mGear biped template (arm_L0_*_ctl / leg_L0_*_ctl)
  4. generic_auto      - Heuristic blendColors / pairBlend / custom-attr rig fallback

All functions are pure Maya cmds queries (no scene modification, zero Undo pollution).
"""

from __future__ import annotations

from typing import Dict, List, Optional, Tuple

import maya.cmds as cmds

from . import generic_rig_discovery

RIG_PROFILE_LABELS: Dict[str, str] = {
    "lz_rig": "LZ_RIG",
    "advanced_skeleton": "AdvancedSkeleton",
    "mgear": "mGear",
    "bip001_cn": "CN_Bip001",
    "generic_auto": "通用自动识别",
}

_BIP001_LIMB_DEFS = {
    "lf_arm": ("L", "Arm", "UpperArm", "Forearm", "Hand", "ik_Hand", "pv_Arm", None),
    "rt_arm": ("R", "Arm", "UpperArm", "Forearm", "Hand", "ik_Hand", "pv_Arm", None),
    "lf_leg": ("L", "Leg", "Thigh", "Calf", "Foot", "ik_Foot", "pv_Leg", "Toe"),
    "rt_leg": ("R", "Leg", "Thigh", "Calf", "Foot", "ik_Foot", "pv_Leg", "Toe"),
}

_AS_LIMB_DEFS = {
    "lf_arm": ("L", "Arm", "Shoulder", "Elbow", "Wrist", "PoleArm", "IKArm", None),
    "rt_arm": ("R", "Arm", "Shoulder", "Elbow", "Wrist", "PoleArm", "IKArm", None),
    "lf_leg": ("L", "Leg", "Hip", "Knee", "Ankle", "PoleLeg", "IKLeg", "FKToes"),
    "rt_leg": ("R", "Leg", "Hip", "Knee", "Ankle", "PoleLeg", "IKLeg", "FKToes"),
}

_MGEAR_LIMB_DEFS = {
    "lf_arm": ("arm", "L0", None),
    "rt_arm": ("arm", "R0", None),
    "lf_leg": ("leg", "L0", "foot_L0_fk0_ctl"),
    "rt_leg": ("leg", "R0", "foot_R0_fk0_ctl"),
}

_SWITCH_ATTR_CANDIDATES = (
    "ikfk_switch",
    "FKIKBlend",
    "ikFkBlend",
    "ik_fk_blend",
    "fk_ik_blend",
    "fkik_blend",
    "ikfk",
    "fkik",
    "IKFK",
    "FKIK",
    "ik_fk",
    "fk_ik",
    "ikBlend",
    "ik_blend",
    "arm_blend",
    "leg_blend",
    "blend",
)


def split_namespace(node_name: str) -> str:
    """Return 'ns:' for namespaced nodes or '' for root namespace."""
    short = node_name.split("|")[-1]
    if ":" in short:
        return short.rsplit(":", 1)[0] + ":"
    return ""


def _first_existing(candidates: List[str]) -> Optional[str]:
    for c in candidates:
        if cmds.objExists(c):
            return c
    return None


def _find_switch_attr(node: str) -> Optional[str]:
    if not cmds.objExists(node):
        return None
    for cand in _SWITCH_ATTR_CANDIDATES:
        if cmds.attributeQuery(cand, node=node, exists=True):
            return cand
    ud = cmds.listAttr(node, ud=True, keyable=True) or cmds.listAttr(node, ud=True) or []
    for attr in ud:
        low = attr.lower()
        if ("ik" in low and "fk" in low) or low in ("blend", "ikblend", "fkblend"):
            return attr
    return None


def detect_switch_attr_range(switch_ctrl: str, switch_attr: str) -> Tuple[float, float, float, bool]:
    """
    Query the valid numeric range of a switch attribute for UI controls.
    Returns (min_val, max_val, step, is_enum).
    """
    plug = f"{switch_ctrl}.{switch_attr}"
    if not cmds.objExists(plug):
        return 0.0, 1.0, 0.1, False

    attr_type = cmds.getAttr(plug, type=True)
    if attr_type == "enum":
        enum_str = (cmds.attributeQuery(switch_attr, node=switch_ctrl, listEnum=True) or [""])[0]
        parts = [p for p in enum_str.split(":") if p != ""]
        max_v = float(max(len(parts) - 1, 1))
        return 0.0, max_v, 1.0, True

    min_val = 0.0
    max_val = 1.0
    if cmds.attributeQuery(switch_attr, node=switch_ctrl, minExists=True):
        min_val = float((cmds.attributeQuery(switch_attr, node=switch_ctrl, min=True) or [0.0])[0])
    if cmds.attributeQuery(switch_attr, node=switch_ctrl, maxExists=True):
        max_val = float((cmds.attributeQuery(switch_attr, node=switch_ctrl, max=True) or [1.0])[0])
    if max_val <= min_val:
        max_val = min_val + 1.0
    span = max_val - min_val
    step = 1.0 if span >= 5.0 else 0.1
    return min_val, max_val, step, False


def detect_ik_fk_values_generic(
    switch_ctrl: str,
    switch_attr: str,
    ik_ctrl: Optional[str],
    drv_joint: Optional[str],
    ik_joint: Optional[str],
    fk_joint: Optional[str],
    default_ik: float = 1.0,
    default_fk: float = 0.0,
) -> Tuple[float, float]:
    """Infer (ik_value, fk_value) from enum, setDrivenKey visibility, or blendColors."""
    plug = f"{switch_ctrl}.{switch_attr}"
    if not cmds.objExists(plug):
        return default_ik, default_fk

    attr_type = cmds.getAttr(plug, type=True)
    if attr_type == "enum":
        enum_str = (cmds.attributeQuery(switch_attr, node=switch_ctrl, listEnum=True) or [""])[0]
        parts = [p.strip().upper() for p in enum_str.split(":")]
        ik_idx = next((i for i, p in enumerate(parts) if "IK" in p and "FK" not in p), None)
        fk_idx = next((i for i, p in enumerate(parts) if "FK" in p and "IK" not in p), None)
        if ik_idx is not None and fk_idx is not None:
            return float(ik_idx), float(fk_idx)

    min_val, max_val, _, _ = detect_switch_attr_range(switch_ctrl, switch_attr)

    if ik_ctrl:
        for grp in (f"{ik_ctrl}_zero", ik_ctrl):
            if not cmds.objExists(grp):
                continue
            vis_conns = cmds.listConnections(f"{grp}.visibility", source=True, destination=False) or []
            for node in vis_conns:
                if cmds.nodeType(node).startswith("animCurveU"):
                    fcs = cmds.keyframe(node, q=True, fc=True) or []
                    vcs = cmds.keyframe(node, q=True, vc=True) or []
                    if len(fcs) >= 2 and len(fcs) == len(vcs):
                        ik_cands = [fc for fc, vc in zip(fcs, vcs) if vc > 0.5]
                        fk_cands = [fc for fc, vc in zip(fcs, vcs) if vc <= 0.5]
                        if ik_cands and fk_cands:
                            return float(ik_cands[0]), float(fk_cands[0])

    if drv_joint and cmds.objExists(drv_joint):
        conns = cmds.listConnections(f"{drv_joint}.rotate", source=True, destination=False) or []
        # Step through implicit unitConversion nodes between blendColors/pairBlend and drv_joint.rotate
        expanded: List[str] = []
        for n in conns:
            if cmds.nodeType(n) == "unitConversion":
                expanded.extend(cmds.listConnections(f"{n}.input", source=True, destination=False) or [])
            else:
                expanded.append(n)
        ik_short = ik_joint.split("|")[-1] if ik_joint else ""
        fk_short = fk_joint.split("|")[-1] if fk_joint else ""
        for node in expanded:
            ntype = cmds.nodeType(node)
            if ntype == "blendColors":
                c1 = generic_rig_discovery._connected_joints(f"{node}.color1", source=True, destination=False)
                c2 = generic_rig_discovery._connected_joints(f"{node}.color2", source=True, destination=False)
                if (ik_short and any(ik_short in n for n in c1)) or (fk_short and any(fk_short in n for n in c2)):
                    return max_val, min_val
                if (ik_short and any(ik_short in n for n in c2)) or (fk_short and any(fk_short in n for n in c1)):
                    return min_val, max_val
            elif ntype == "pairBlend":
                in1 = generic_rig_discovery._connected_joints(f"{node}.inRotate1", source=True, destination=False)
                in2 = generic_rig_discovery._connected_joints(f"{node}.inRotate2", source=True, destination=False)
                if (ik_short and any(ik_short in n for n in in2)) or (fk_short and any(fk_short in n for n in in1)):
                    return max_val, min_val
                if (ik_short and any(ik_short in n for n in in1)) or (fk_short and any(fk_short in n for n in in2)):
                    return min_val, max_val
            elif ntype in ("orientConstraint", "parentConstraint"):
                try:
                    if ntype == "orientConstraint":
                        wal = cmds.orientConstraint(node, q=True, wal=True) or []
                        tgts = cmds.orientConstraint(node, q=True, targetList=True) or []
                    else:
                        wal = cmds.parentConstraint(node, q=True, wal=True) or []
                        tgts = cmds.parentConstraint(node, q=True, targetList=True) or []
                except Exception:
                    wal, tgts = [], []
                for w_attr, tgt in zip(wal, tgts):
                    w_plug = f"{node}.{w_attr}"
                    if not cmds.objExists(w_plug):
                        continue
                    t_short = tgt.split("|")[-1]
                    is_ik_tgt = bool(ik_short and ik_short in t_short)
                    is_fk_tgt = bool(fk_short and fk_short in t_short)
                    if not (is_ik_tgt or is_fk_tgt):
                        continue
                    # Trace upstream from weight plug back to switch_ctrl.switch_attr counting reverse nodes
                    seen_w = set()
                    stack = [(w_plug, False)]
                    found_rev = None
                    while stack:
                        cur_p, rev_parity = stack.pop()
                        srcs = cmds.listConnections(cur_p, source=True, destination=False, plugs=True) or []
                        for s_plug in srcs:
                            s_node = s_plug.split(".", 1)[0]
                            if s_node == switch_ctrl and s_plug.split(".", 1)[-1] == switch_attr:
                                found_rev = rev_parity
                                break
                            if s_node in seen_w:
                                continue
                            seen_w.add(s_node)
                            st = cmds.nodeType(s_node)
                            if st == "reverse":
                                stack.append((f"{s_node}.input", not rev_parity))
                                stack.append((f"{s_node}.inputX", not rev_parity))
                            elif st in ("unitConversion", "setRange", "multiplyDivide", "remapValue", "clamp"):
                                for ia in ("input", "value", "input1", "input1X", "inputValue"):
                                    ip = f"{s_node}.{ia}"
                                    if cmds.objExists(ip):
                                        stack.append((ip, rev_parity))
                        if found_rev is not None:
                            break
                    if found_rev is not None:
                        if is_ik_tgt:
                            return (min_val, max_val) if found_rev else (max_val, min_val)
                        if is_fk_tgt:
                            return (max_val, min_val) if found_rev else (min_val, max_val)

    if default_ik <= max_val and default_fk >= min_val:
        return default_ik, default_fk
    return max_val, min_val


def discover_extra_namespaces() -> List[str]:
    """Discover namespaces for Advanced Skeleton, mGear, and generic IK/FK rigs."""
    found = set()
    patterns = (
        # Advanced Skeleton
        "*:FKIKArm_L", "FKIKArm_L", "*:FKIKArm_R", "FKIKArm_R",
        "*:FKIKLeg_L", "FKIKLeg_L", "*:FKIKLeg_R", "FKIKLeg_R",
        # mGear
        "*:arm_L0_ui_ctl", "arm_L0_ui_ctl", "*:leg_L0_ui_ctl", "leg_L0_ui_ctl",
        "*:arm_L0_fk0_ctl", "arm_L0_fk0_ctl", "*:leg_L0_fk0_ctl", "leg_L0_fk0_ctl",
        # CN_Bip001 (Zelda / Link BOTW template)
        "*:CN_Bip001_ArmSettings_L", "CN_Bip001_ArmSettings_L",
        "*:CN_Bip001_LegSettings_L", "CN_Bip001_LegSettings_L",
        # Generic common switch naming
        "*:*switch_ctrl", "*switch_ctrl",
        "*:*_IKFK*", "*_IKFK*", "*:*_ikfk*", "*_ikfk*",
        "*:*FKIK*", "*FKIK*",
    )
    for pat in patterns:
        for node in cmds.ls(pat, type="transform") or []:
            if _find_switch_attr(node):
                found.add(split_namespace(node))
    # Fallback scan for arbitrary/custom rigs (e.g. Zelda, studio rigs, shared Settings_Ctrl)
    found.update(generic_rig_discovery.discover_generic_namespaces())
    return sorted(found)


def detect_limbs_from_selection_extra(namespace: str) -> List[str]:
    """Extend selection-based limb detection for AS / mGear / generic names."""
    sel = cmds.ls(selection=True, shortNames=True) or []
    limbs = set()
    for item in sel:
        name = item.split("|")[-1]
        short = name[len(namespace):] if (namespace and name.startswith(namespace)) else name.split(":")[-1]
        low = short.lower()
        side = None
        if any(t in low for t in ("_l", "l0_", "lf_", "left")):
            if not any(t in low for t in ("_r", "r0_", "rt_", "right")) or low.startswith(("lf_", "l_", "left")):
                side = "lf"
        if side is None and any(t in low for t in ("_r", "r0_", "rt_", "right")):
            side = "rt"
        if not side:
            continue
        if any(tok in low for tok in ("arm", "shoulder", "elbow", "wrist", "hand", "clavicle", "finger")):
            limbs.add(f"{side}_arm")
        elif any(tok in low for tok in ("leg", "thigh", "hip", "calf", "knee", "ankle", "foot", "toe")):
            limbs.add(f"{side}_leg")
    return [k for k in ("lf_arm", "rt_arm", "lf_leg", "rt_leg") if k in limbs]


_AS_LIMB_FALLBACKS = {
    "Arm": (
        ("Shoulder", "Elbow", "Wrist"),
        ("UpperArm", "ForeArm", "Hand"),
        ("Arm", "ForeArm", "Hand"),
    ),
    "Leg": (
        ("Hip", "Knee", "Ankle"),
        ("Thigh", "Knee", "Foot"),
        ("UpLeg", "Leg", "Foot"),
    ),
}


def _build_advanced_skeleton_spec(ns: str, limb_key: str, limb_cls, label: str):
    if limb_key not in _AS_LIMB_DEFS:
        return None
    side, grp, j0, j1, j2, pole, ik_name, toe = _AS_LIMB_DEFS[limb_key]
    switch_ctrl = f"{ns}FKIK{grp}_{side}"
    if not cmds.objExists(switch_ctrl):
        return None
    switch_attr = _find_switch_attr(switch_ctrl)
    if not switch_attr:
        return None

    # Try standard AS naming first, then common studio FitSkeleton renames
    chosen = None
    for cand_j0, cand_j1, cand_j2 in _AS_LIMB_FALLBACKS.get(grp, ((j0, j1, j2),)):
        fk_c = [f"{ns}FK{cand_j0}_{side}", f"{ns}FK{cand_j1}_{side}", f"{ns}FK{cand_j2}_{side}"]
        ik_j = [f"{ns}IKX{cand_j0}_{side}", f"{ns}IKX{cand_j1}_{side}", f"{ns}IKX{cand_j2}_{side}"]
        if all(cmds.objExists(c) for c in fk_c) and all(cmds.objExists(j) for j in ik_j):
            chosen = (cand_j0, cand_j1, cand_j2)
            break
    if chosen is None:
        return None
    j0, j1, j2 = chosen

    fk_ctrls = [f"{ns}FK{j0}_{side}", f"{ns}FK{j1}_{side}", f"{ns}FK{j2}_{side}"]
    ik_ctrl = f"{ns}{ik_name}_{side}"
    pv_ctrl = f"{ns}{pole}_{side}"
    ik_ctrls = [c for c in (ik_ctrl, pv_ctrl) if cmds.objExists(c)]

    fk_joints = [f"{ns}FKX{j0}_{side}", f"{ns}FKX{j1}_{side}", f"{ns}FKX{j2}_{side}"]
    ik_joints = [f"{ns}IKX{j0}_{side}", f"{ns}IKX{j1}_{side}", f"{ns}IKX{j2}_{side}"]
    drv_joints = [f"{ns}{j0}_{side}", f"{ns}{j1}_{side}", f"{ns}{j2}_{side}"]

    # Allow fallback to FK/IK control nodes if FKX/IKX naming differs
    if not all(cmds.objExists(j) for j in fk_joints):
        fk_joints = list(fk_ctrls)
    if not all(cmds.objExists(j) for j in ik_joints):
        return None
    if not all(cmds.objExists(j) for j in drv_joints):
        drv_joints = list(fk_joints)
    if not all(cmds.objExists(c) for c in fk_ctrls):
        return None

    # Prefer IKX2* joints if they exist and drive drv_joints via constraints
    for i, dj in enumerate(drv_joints):
        ikx2 = f"{ns}IKX2{chosen[i]}_{side}"
        if cmds.objExists(ikx2):
            cons = cmds.listConnections(dj, source=True, destination=False, type="constraint") or []
            for cn in cons:
                tgts = cmds.listConnections(f"{cn}.target", source=True, destination=False, type="transform") or []
                if any(t.split("|")[-1] == ikx2.split("|")[-1] for t in tgts):
                    ik_joints[i] = ikx2
                    break

    if grp == "Arm":
        upstream_cands = [
            f"{ns}FKScapula_{side}", f"{ns}FKChest_M", f"{ns}FKSpine1_M",
            f"{ns}FKRoot_M", f"{ns}RootX_M", f"{ns}Main",
        ]
    else:
        upstream_cands = [
            f"{ns}FKRoot_M", f"{ns}RootX_M", f"{ns}Main",
        ]

    extra_ik_ctrls: List[str] = []
    if grp == "Leg":
        for nm in (
            f"{ns}RollHeel_{side}",
            f"{ns}RollToesEnd_{side}",
            f"{ns}RollToes_{side}",
            f"{ns}IKToes_{side}",
        ):
            if cmds.objExists(nm):
                extra_ik_ctrls.append(nm)

    align_cand = f"{ns}AlignIKTo{j2}_{side}"
    ik_align_node = align_cand if cmds.objExists(align_cand) else None

    toe_ctrl = f"{ns}{toe}_{side}" if toe and cmds.objExists(f"{ns}{toe}_{side}") else None
    toe_jnt = f"{ns}Toes_{side}" if toe and cmds.objExists(f"{ns}Toes_{side}") else None
    ik_toe_ctrl = f"{ns}IKToes_{side}" if toe and cmds.objExists(f"{ns}IKToes_{side}") else None
    ik_toe_align = f"{ns}AlignIKToToes_{side}" if toe and cmds.objExists(f"{ns}AlignIKToToes_{side}") else None

    fk_space_attrs: List[Tuple[str, str]] = []
    if cmds.attributeQuery("Global", node=fk_ctrls[0], exists=True):
        fk_space_attrs.append((fk_ctrls[0], "Global"))

    ik_reset_attrs: List[Tuple[str, str, float]] = []
    if grp == "Leg" and cmds.objExists(ik_ctrl):
        for r_attr in ("roll", "rock", "swivel"):
            if cmds.attributeQuery(r_attr, node=ik_ctrl, exists=True):
                ik_reset_attrs.append((ik_ctrl, r_attr, 0.0))
    if cmds.objExists(pv_ctrl) and cmds.attributeQuery("lock", node=pv_ctrl, exists=True):
        ik_reset_attrs.append((pv_ctrl, "lock", 0.0))

    ik_stretch_attr = None
    if cmds.objExists(ik_ctrl) and cmds.attributeQuery("stretchy", node=ik_ctrl, exists=True):
        s_min, s_max, _, _ = detect_switch_attr_range(ik_ctrl, "stretchy")
        ik_stretch_attr = (ik_ctrl, "stretchy", s_min, s_max)

    ik_length_attrs = None
    if cmds.objExists(ik_ctrl):
        for a1, a2 in (("Lenght1", "Lenght2"), ("Length1", "Length2")):
            if cmds.attributeQuery(a1, node=ik_ctrl, exists=True) and cmds.attributeQuery(a2, node=ik_ctrl, exists=True):
                def_l = float((cmds.attributeQuery(a1, node=ik_ctrl, listDefault=True) or [1.0])[0])
                ik_length_attrs = (ik_ctrl, a1, a2, def_l if def_l > 1e-4 else 1.0)
                break

    ik_val, fk_val = detect_ik_fk_values_generic(
        switch_ctrl, switch_attr, ik_ctrl, drv_joints[-1], ik_joints[-1], fk_joints[-1],
        default_ik=10.0, default_fk=0.0,
    )
    return limb_cls(
        key=limb_key,
        label=label,
        namespace=ns,
        switch_ctrl=switch_ctrl,
        switch_attr=switch_attr,
        ik_ctrls=ik_ctrls,
        fk_ctrls=fk_ctrls,
        ik_joints=ik_joints,
        fk_joints=fk_joints,
        drv_joints=drv_joints,
        upstream_ctrls=[n for n in upstream_cands if cmds.objExists(n)],
        stretch_nodes=[],
        toe_ctrl=toe_ctrl,
        toe_jnt=toe_jnt,
        toe_ik_loc=None,
        ik_value=ik_val,
        fk_value=fk_val,
        rig_profile="advanced_skeleton",
        extra_ik_ctrls=extra_ik_ctrls,
        ik_align_node=ik_align_node,
        ik_toe_ctrl=ik_toe_ctrl,
        ik_toe_align_node=ik_toe_align,
        fk_space_attrs=fk_space_attrs,
        ik_reset_attrs=ik_reset_attrs,
        ik_stretch_attr=ik_stretch_attr,
        ik_length_attrs=ik_length_attrs,
    )


def _build_mgear_spec(ns: str, limb_key: str, limb_cls, label: str):
    if limb_key not in _MGEAR_LIMB_DEFS:
        return None
    prefix, side_idx, toe_name = _MGEAR_LIMB_DEFS[limb_key]
    fk_ctrls = [
        f"{ns}{prefix}_{side_idx}_fk0_ctl",
        f"{ns}{prefix}_{side_idx}_fk1_ctl",
        f"{ns}{prefix}_{side_idx}_fk2_ctl",
    ]
    if not all(cmds.objExists(c) for c in fk_ctrls):
        return None

    ik_ctrl = _first_existing([
        f"{ns}{prefix}_{side_idx}_ik_ctl",
        f"{ns}{prefix}_{side_idx}_ik_cns",
    ])
    pv_ctrl = _first_existing([
        f"{ns}{prefix}_{side_idx}_upv_ctl",
    ])
    ik_ctrls = [c for c in (ik_ctrl, pv_ctrl) if c]

    switch_ctrl = _first_existing([
        f"{ns}{prefix}_{side_idx}_ui_ctl",
        f"{ns}{prefix}UI_{side_idx}_ctl",
        f"{ns}global_C0_ctl",
    ])
    if not switch_ctrl:
        return None
    switch_attr = None
    for cand in (f"{prefix}_blend", f"{prefix}_{side_idx}_blend", "blend", "ikfk"):
        if cmds.attributeQuery(cand, node=switch_ctrl, exists=True):
            switch_attr = cand
            break
    if not switch_attr:
        switch_attr = _find_switch_attr(switch_ctrl)
    if not switch_attr:
        return None

    fk_joints = [
        _first_existing([f"{ns}{prefix}_{side_idx}_fk0_jnt", fk_ctrls[0]]),
        _first_existing([f"{ns}{prefix}_{side_idx}_fk1_jnt", fk_ctrls[1]]),
        _first_existing([f"{ns}{prefix}_{side_idx}_fk2_jnt", fk_ctrls[2]]),
    ]
    ik_joints = [
        _first_existing([f"{ns}{prefix}_{side_idx}_ik0_jnt", f"{ns}{prefix}_{side_idx}_0_jnt"]),
        _first_existing([f"{ns}{prefix}_{side_idx}_ik1_jnt", f"{ns}{prefix}_{side_idx}_1_jnt"]),
        _first_existing([f"{ns}{prefix}_{side_idx}_ik2_jnt", f"{ns}{prefix}_{side_idx}_2_jnt"]),
    ]
    drv_joints = [
        _first_existing([f"{ns}{prefix}_{side_idx}_0_jnt", fk_joints[0]]),
        _first_existing([f"{ns}{prefix}_{side_idx}_1_jnt", fk_joints[1]]),
        _first_existing([f"{ns}{prefix}_{side_idx}_2_jnt", fk_joints[2]]),
    ]
    if not all(fk_joints) or not all(ik_joints) or not all(drv_joints):
        return None

    upstream_cands = [
        f"{ns}shoulder_{side_idx}_ctl", f"{ns}spine_C0_fk2_ctl",
        f"{ns}body_C0_ctl", f"{ns}global_C0_ctl",
    ]
    toe_ctrl = f"{ns}{toe_name}" if toe_name and cmds.objExists(f"{ns}{toe_name}") else None
    ik_val, fk_val = detect_ik_fk_values_generic(
        switch_ctrl, switch_attr, ik_ctrl, drv_joints[-1], ik_joints[-1], fk_joints[-1],
        default_ik=1.0, default_fk=0.0,
    )
    return limb_cls(
        key=limb_key,
        label=label,
        namespace=ns,
        switch_ctrl=switch_ctrl,
        switch_attr=switch_attr,
        ik_ctrls=ik_ctrls,
        fk_ctrls=fk_ctrls,
        ik_joints=ik_joints,
        fk_joints=fk_joints,
        drv_joints=drv_joints,
        upstream_ctrls=[n for n in upstream_cands if cmds.objExists(n)],
        stretch_nodes=[],
        toe_ctrl=toe_ctrl,
        toe_jnt=None,
        toe_ik_loc=None,
        ik_value=ik_val,
        fk_value=fk_val,
        rig_profile="mgear",
    )


def _build_bip001_cn_spec(ns: str, limb_key: str, limb_cls, label: str):
    """Build LimbSpec for CN_Bip001_* rigs (e.g. Zelda / Link BOTW rigs)."""
    if limb_key not in _BIP001_LIMB_DEFS:
        return None
    side, grp, j0, j1, j2, ik_name, pv_name, toe_name = _BIP001_LIMB_DEFS[limb_key]
    switch_ctrl = f"{ns}CN_Bip001_{grp}Settings_{side}"
    if not cmds.objExists(switch_ctrl):
        return None
    switch_attr = _find_switch_attr(switch_ctrl)
    if not switch_attr:
        return None

    fk_ctrls = [
        f"{ns}CN_Bip001_fk_{j0}_{side}",
        f"{ns}CN_Bip001_fk_{j1}_{side}",
        f"{ns}CN_Bip001_fk_{j2}_{side}",
    ]
    ik_ctrl = f"{ns}CN_Bip001_{ik_name}_{side}"
    pv_ctrl = f"{ns}CN_Bip001_{pv_name}_{side}"
    ik_ctrls = [c for c in (ik_ctrl, pv_ctrl) if cmds.objExists(c)]

    fk_joints = [f"{ns}fk_Bip001_{j0}_{side}", f"{ns}fk_Bip001_{j1}_{side}", f"{ns}fk_Bip001_{j2}_{side}"]
    ik_joints = [f"{ns}ik_Bip001_{j0}_{side}", f"{ns}ik_Bip001_{j1}_{side}", f"{ns}ik_Bip001_{j2}_{side}"]
    drv_joints = [f"{ns}Bip001_{j0}_{side}", f"{ns}Bip001_{j1}_{side}", f"{ns}Bip001_{j2}_{side}"]

    if not all(cmds.objExists(n) for n in fk_ctrls + fk_joints + ik_joints + drv_joints):
        return None

    upstream_cands = [
        f"{ns}CN_Bip001_Clavicle_{side}",
        f"{ns}CN_Bip001_Pelvis",
        f"{ns}CN_Bip001_COG",
    ]
    toe_ctrl = f"{ns}CN_Bip001_fk_{toe_name}_{side}" if toe_name and cmds.objExists(f"{ns}CN_Bip001_fk_{toe_name}_{side}") else None
    toe_jnt = f"{ns}Bip001_{toe_name}_{side}" if toe_name and cmds.objExists(f"{ns}Bip001_{toe_name}_{side}") else None

    ik_val, fk_val = detect_ik_fk_values_generic(
        switch_ctrl, switch_attr, ik_ctrl, drv_joints[-1], ik_joints[-1], fk_joints[-1],
        default_ik=1.0, default_fk=0.0,
    )
    return limb_cls(
        key=limb_key,
        label=label,
        namespace=ns,
        switch_ctrl=switch_ctrl,
        switch_attr=switch_attr,
        ik_ctrls=ik_ctrls,
        fk_ctrls=fk_ctrls,
        ik_joints=ik_joints,
        fk_joints=fk_joints,
        drv_joints=drv_joints,
        upstream_ctrls=[n for n in upstream_cands if cmds.objExists(n)],
        stretch_nodes=[],
        toe_ctrl=toe_ctrl,
        toe_jnt=toe_jnt,
        toe_ik_loc=None,
        ik_value=ik_val,
        fk_value=fk_val,
        rig_profile="bip001_cn",
    )


def _build_generic_auto_spec(ns: str, limb_key: str, limb_cls, label: str):
    """Delegate arbitrary/custom rig discovery to multi-hop DG-graph detector."""
    return generic_rig_discovery.build_generic_limb_spec(
        ns, limb_key, limb_cls, label, detect_ik_fk_values_generic
    )


def build_extra_limb_spec(ns: str, limb_key: str, limb_cls, label: str):
    """Try non-LZ_RIG profiles in priority order."""
    for builder in (
        _build_advanced_skeleton_spec,
        _build_mgear_spec,
        _build_bip001_cn_spec,
        _build_generic_auto_spec,
    ):
        spec = builder(ns, limb_key, limb_cls, label)
        if spec is not None:
            return spec
    return None
