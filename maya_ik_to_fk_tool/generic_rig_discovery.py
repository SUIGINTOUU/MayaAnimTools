# -*- coding: utf-8 -*-
"""
DG-graph heuristic IK/FK rig discovery for arbitrary/custom Maya rigs
(e.g., Zelda fan rigs, studio rigs, RapidRig, custom blendColors/pairBlend/constraint setups).

Improvements over naive name matching:
- Scans BOTH limb-named switch controllers AND shared settings/master controllers
  (e.g. `Settings_Ctrl.L_Arm_IKFK`, `master_ctl.arm_L_blend`).
- Multi-hop DG traversal (up to 4 hops through multiplyDivide, unitConversion,
  setRange, reverse, remapValue, condition, plusMinusAverage).
- Supports `blendColors`, `pairBlend`, AND `parentConstraint`/`orientConstraint`
  IK/FK switching networks.
- Traces real upstream `parentConstraint`/`orientConstraint`/`connectAttr`
  connections to find FK/IK controls instead of guessing only by suffix.
"""

from __future__ import annotations

from collections import deque
from typing import List, Optional, Sequence, Set, Tuple

import maya.cmds as cmds

_RELAY_TYPES = frozenset({
    "multiplyDivide",
    "unitConversion",
    "setRange",
    "reverse",
    "remapValue",
    "condition",
    "plusMinusAverage",
    "clamp",
    "addDoubleLinear",
    "multDoubleLinear",
    "blendTwoAttr",
    "blendWeighted",
    "choice",
})

_HELPER_JOINT_TOKENS = ("twist", "part", "bendy", "ribbon", "roll", "helper", "support", "sec", "micro")

_SETTINGS_NAME_HINTS = (
    "switch", "setting", "option", "prop", "config",
    "fkik", "ikfk", "blend", "ui", "master", "global", "main",
)

_SIDE_LEFT = ("lf_", "_lf", "l_", "_l_", "_l", "l0_", "left")
_SIDE_RIGHT = ("rt_", "_rt", "r_", "_r_", "_r", "r0_", "right")
_ARM_TOKENS = ("arm", "upperarm", "shoulder", "elbow", "forearm", "wrist", "hand")
_LEG_TOKENS = ("leg", "thigh", "hip", "calf", "knee", "shin", "ankle", "foot")


def _split_ns(node_name: str) -> str:
    short = node_name.split("|")[-1]
    return short.rsplit(":", 1)[0] + ":" if ":" in short else ""


def _strip_ns(node_name: str, ns: str) -> str:
    short = node_name.split("|")[-1]
    if ns and short.startswith(ns):
        return short[len(ns):]
    return short.split(":")[-1]


def _has_side_token(text: str, is_left: bool) -> bool:
    low = text.lower()
    if is_left:
        if any(t in low for t in _SIDE_LEFT):
            return True
        return low.startswith("l") and len(low) > 1 and low[1] in ("_", "0")
    if any(t in low for t in _SIDE_RIGHT):
        return True
    return low.startswith("r") and len(low) > 1 and low[1] in ("_", "0")


def _has_limb_token(text: str, is_arm: bool) -> bool:
    low = text.lower()
    return any(t in low for t in (_ARM_TOKENS if is_arm else _LEG_TOKENS))


def _is_switch_attr_name(attr: str) -> bool:
    low = attr.lower()
    if any(skip in low for skip in ("vis", "color", "scale", "stretch", "twist", "roll", "follow", "space", "pin", "soft", "lock")):
        return False
    return ("ik" in low and "fk" in low) or low in ("blend", "ikblend", "fkblend", "ik_blend", "fk_blend", "arm_blend", "leg_blend")


def _attr_is_numeric_switch(node: str, attr: str) -> bool:
    plug = f"{node}.{attr}"
    try:
        atype = cmds.getAttr(plug, type=True)
        return atype in ("double", "float", "long", "short", "byte", "bool", "enum")
    except Exception:
        return False


def _is_helper_joint(name: str) -> bool:
    low = name.split("|")[-1].lower()
    return any(tok in low for tok in _HELPER_JOINT_TOKENS)


def _trace_chain_3(root_joint: str) -> List[str]:
    """
    Trace a 3-joint limb chain skipping BOTH helper/twist/part joints AND
    intermediate transform control/offset groups (e.g. fk_UpperArm -> fk_Forearm_ctrl -> fk_Forearm).
    """
    chain = [root_joint]
    curr = root_joint
    hops = 0
    while len(chain) < 3 and hops < 12:
        hops += 1
        kids = cmds.listRelatives(curr, children=True, type="joint", fullPath=False) or []
        primary = [k for k in kids if not _is_helper_joint(k)]
        if primary:
            nxt = primary[0]
            chain.append(nxt)
            curr = nxt
            continue

        # BFS through helper joints and intermediate transform wrappers to reach the next primary joint
        all_kids = cmds.listRelatives(curr, children=True, type="transform", fullPath=False) or []
        found_next = None
        q_h: deque[str] = deque(all_kids)
        seen_h: Set[str] = set(all_kids)
        while q_h and found_next is None:
            h_n = q_h.popleft()
            hkids = cmds.listRelatives(h_n, children=True, type="transform", fullPath=False) or []
            for hk in hkids:
                if hk in seen_h:
                    continue
                seen_h.add(hk)
                if cmds.nodeType(hk) == "joint" and not _is_helper_joint(hk):
                    found_next = hk
                    break
                # Continue walking through helper joints or non-joint transform wrappers
                if cmds.nodeType(hk) != "joint" or _is_helper_joint(hk):
                    q_h.append(hk)
        if found_next is None:
            break
        chain.append(found_next)
        curr = found_next
    return chain


def _walk_downstream_blenders(start_plug: str, max_hops: int = 6) -> List[Tuple[str, str]]:
    """
    Walk downstream up to `max_hops` through relay math nodes to find
    (node_name, node_type) for blendColors, pairBlend, parentConstraint, orientConstraint.
    """
    found: List[Tuple[str, str]] = []
    seen_nodes: Set[str] = set()
    q: deque[Tuple[str, int]] = deque([(start_plug, 0)])

    while q:
        plug, depth = q.popleft()
        if depth > max_hops:
            continue
        conns = cmds.listConnections(plug, source=False, destination=True, plugs=False) or []
        for dst in conns:
            if dst in seen_nodes:
                continue
            seen_nodes.add(dst)
            try:
                ntype = cmds.nodeType(dst)
            except Exception:
                continue
            if ntype in ("blendColors", "pairBlend", "parentConstraint", "orientConstraint"):
                found.append((dst, ntype))
            elif ntype in _RELAY_TYPES and depth < max_hops:
                # Follow standard output plugs on relay nodes (including setRange.outValueX/Y/Z!)
                for out_attr in (
                    "output", "outputX", "outputY", "outputZ",
                    "outputR", "outValue", "outValueX", "outValueY", "outValueZ",
                    "outColorR", "output1D",
                ):
                    op = f"{dst}.{out_attr}"
                    if cmds.objExists(op):
                        q.append((op, depth + 1))
    return found


def _connected_joints(plug: str, *, source: bool, destination: bool) -> List[str]:
    """Resolve joint(s) connected to `plug`, stepping through any implicit unitConversion nodes."""
    out: List[str] = []
    seen: Set[str] = set()
    q: deque[str] = deque([plug])
    while q:
        p = q.popleft()
        nodes = cmds.listConnections(p, source=source, destination=destination) or []
        for n in nodes:
            if n in seen:
                continue
            seen.add(n)
            try:
                nt = cmds.nodeType(n)
            except Exception:
                continue
            if nt == "joint":
                out.append(n)
            elif nt == "unitConversion":
                next_attr = "input" if source else "output"
                if cmds.objExists(f"{n}.{next_attr}"):
                    q.append(f"{n}.{next_attr}")
    return out


def _extract_triplet_from_blender(node: str, ntype: str) -> Optional[Tuple[List[str], List[str], List[str]]]:
    """Return (drv_chain, fk_chain, ik_chain) if `node` blends two 3-joint chains."""
    drv_j = None
    c1: List[str] = []
    c2: List[str] = []

    if ntype == "blendColors":
        outs = _connected_joints(f"{node}.output", source=False, destination=True)
        drv_j = outs[0] if outs else None
        c1 = _connected_joints(f"{node}.color1", source=True, destination=False)
        c2 = _connected_joints(f"{node}.color2", source=True, destination=False)
    elif ntype == "pairBlend":
        outs = _connected_joints(f"{node}.outRotate", source=False, destination=True)
        drv_j = outs[0] if outs else None
        c1 = _connected_joints(f"{node}.inRotate1", source=True, destination=False)
        c2 = _connected_joints(f"{node}.inRotate2", source=True, destination=False)
    elif ntype in ("parentConstraint", "orientConstraint"):
        outs = _connected_joints(f"{node}.constraintRotateX", source=False, destination=True)
        if not outs:
            outs = _connected_joints(f"{node}.constraintRotate", source=False, destination=True)
        drv_j = outs[0] if outs else None
        try:
            targets = cmds.listConnections(f"{node}.target", source=True, destination=False, type="transform") or []
            # Deduplicate preserving order (type="transform" includes both transform and joint!)
            uniq: List[str] = []
            for t in targets:
                if t != node and t != drv_j and t not in uniq:
                    uniq.append(t)
            if len(uniq) >= 2:
                c1, c2 = [uniq[0]], [uniq[1]]
        except Exception:
            return None

    if not drv_j or not c1 or not c2:
        return None
    # Skip auxiliary bendy/twist deformation chains so real limb driver joints win
    drv_low = drv_j.lower()
    if any(tok in drv_low for tok in ("bendy", "twist", "ribbon", "helper")):
        return None

    ch_drv = _trace_chain_3(drv_j)
    ch1 = _trace_chain_3(c1[0])
    ch2 = _trace_chain_3(c2[0])
    if len(ch_drv) != 3 or len(ch1) != 3 or len(ch2) != 3:
        return None

    n1 = c1[0].lower()
    n2 = c2[0].lower()
    if "fk" in n1 or "ik" in n2:
        return ch_drv, ch1, ch2
    if "ik" in n1 or "fk" in n2:
        return ch_drv, ch2, ch1
    return ch_drv, ch1, ch2


def _is_group_name(node: str) -> bool:
    low = node.split("|")[-1].lower()
    return any(low.endswith(suf) for suf in ("_grp", "_gr", "_group", "_offset", "_zero", "_sdk"))


def _find_driving_ctrl_for_node(node: str) -> Optional[str]:
    """Trace upstream constraint or direct rotation connection to find a real control transform."""
    # Check constraints on this joint/node
    cons = cmds.listConnections(node, source=True, destination=False, type="constraint") or []
    for c in cons:
        if cmds.nodeType(c) in ("parentConstraint", "orientConstraint", "pointConstraint"):
            tgts = cmds.listConnections(f"{c}.target", source=True, destination=False, type="transform") or []
            for t in tgts:
                if t != c and t != node and cmds.nodeType(t) == "transform" and not _is_group_name(t):
                    return t
    # Check direct rotate connection
    rot_src = cmds.listConnections(f"{node}.rotate", source=True, destination=False, type="transform") or []
    for t in rot_src:
        if t != node and cmds.nodeType(t) == "transform":
            return t
    # Suffix fallback
    base = node.split("|")[-1]
    for old, new in (("_jnt", "_ctrl"), ("_JNT", "_CTRL"), ("_fk", "_ctrl"), ("_fk", "_ctl"), ("FKX", "FK")):
        if old in base:
            cand = base.replace(old, new)
            if cmds.objExists(cand):
                return cand
    for suf in ("_ctrl", "_ctl", "_CTRL", "_CTL"):
        if cmds.objExists(f"{base}{suf}"):
            return f"{base}{suf}"
    return None


def _find_pv_ctrl_for_ik_joint(ik_root: str) -> Optional[str]:
    """Find the pole-vector control driving the ikRPsolver attached to `ik_root`."""
    try:
        hs = cmds.listConnections(f"{ik_root}.message", source=False, destination=True, type="ikHandle") or []
        for h in hs:
            pvs = cmds.listConnections(h, source=True, destination=False, type="poleVectorConstraint") or []
            for pv in pvs:
                tgts = cmds.listConnections(f"{pv}.target", source=True, destination=False, type="transform") or []
                for t in tgts:
                    if t != pv and cmds.nodeType(t) == "transform":
                        return t
    except Exception:
        return None
    return None


def _find_switch_candidates_in_ns(ns: str) -> List[Tuple[str, str, int]]:
    """
    Scan namespace for (node, attr, priority_score) pairs that look like IK/FK switches.
    Checks BOTH limb-named controls AND shared settings/master controls.
    """
    out: List[Tuple[str, str, int]] = []
    nodes = cmds.ls(f"{ns}*" if ns else "*", type="transform") or []
    for node in nodes:
        short = _strip_ns(node, ns).lower()
        name_matches = any(h in short for h in _SETTINGS_NAME_HINTS)
        if not name_matches:
            # Skip obvious geometry/group nodes quickly to keep scan fast
            if any(short.endswith(suf) for suf in ("_grp", "_geo", "_mesh", "_jnt", "_zero", "_offset", "_sdk")):
                continue
        ud = cmds.listAttr(node, ud=True, keyable=True) or []
        if not ud:
            continue
        for attr in ud:
            if not _is_switch_attr_name(attr):
                continue
            if not _attr_is_numeric_switch(node, attr):
                continue
            score = 2 if name_matches else 1
            out.append((node, attr, score))
    out.sort(key=lambda item: item[2], reverse=True)
    return out


def discover_generic_namespaces() -> List[str]:
    """Find namespaces containing any transform with a keyable IK/FK switch attribute."""
    found: Set[str] = set()
    for node in cmds.ls(type="transform") or []:
        short = node.split("|")[-1].lower()
        if any(short.endswith(suf) for suf in ("_grp", "_geo", "_mesh", "_zero", "_offset")):
            continue
        ud = cmds.listAttr(node, ud=True, keyable=True) or []
        if not ud:
            continue
        for attr in ud:
            if _is_switch_attr_name(attr) and _attr_is_numeric_switch(node, attr):
                found.add(_split_ns(node))
                break
    return sorted(found)


def build_generic_limb_spec(ns: str, limb_key: str, limb_cls, label: str, detect_values_fn):
    """Build a LimbSpec for arbitrary custom rigs using multi-hop DG graph tracing."""
    is_left = limb_key.startswith("lf_")
    is_arm = limb_key.endswith("_arm")

    candidates = _find_switch_candidates_in_ns(ns)
    if not candidates:
        return None

    # Score candidate (node, attr) pairs for THIS specific limb (side + arm/leg)
    matched: List[Tuple[int, str, str]] = []
    for node, attr, base_score in candidates:
        short = _strip_ns(node, ns)
        combined = f"{short}_{attr}"
        node_has_limb = _has_limb_token(short, is_arm)
        attr_has_limb = _has_limb_token(attr, is_arm)
        node_has_side = _has_side_token(short, is_left)
        attr_has_side = _has_side_token(attr, is_left)

        if not (node_has_limb or attr_has_limb):
            continue
        if not (node_has_side or attr_has_side):
            continue

        score = base_score
        if attr_has_limb and attr_has_side:
            score += 3
        elif node_has_limb and node_has_side:
            score += 2
        matched.append((score, node, attr))

    matched.sort(key=lambda x: x[0], reverse=True)

    for _, switch_ctrl, switch_attr in matched:
        blenders = _walk_downstream_blenders(f"{switch_ctrl}.{switch_attr}", max_hops=6)
        candidate_triplets: List[Tuple[List[str], List[str], List[str]]] = []

        # Collect per-joint blenders so multi-blender switches (e.g. separate Shoulder/Elbow/Wrist constraints) assemble cleanly!
        per_joint_entries: List[Tuple[int, str, str, str]] = []
        seen_drv: Set[str] = set()
        for bnode, btype in blenders:
            drv_j = None
            c1: List[str] = []
            c2: List[str] = []
            if btype == "blendColors":
                outs = _connected_joints(f"{bnode}.output", source=False, destination=True)
                drv_j = outs[0] if outs else None
                c1 = _connected_joints(f"{bnode}.color1", source=True, destination=False)
                c2 = _connected_joints(f"{bnode}.color2", source=True, destination=False)
            elif btype == "pairBlend":
                outs = _connected_joints(f"{bnode}.outRotate", source=False, destination=True)
                drv_j = outs[0] if outs else None
                c1 = _connected_joints(f"{bnode}.inRotate1", source=True, destination=False)
                c2 = _connected_joints(f"{bnode}.inRotate2", source=True, destination=False)
            elif btype in ("parentConstraint", "orientConstraint"):
                outs = _connected_joints(f"{bnode}.constraintRotateX", source=False, destination=True)
                if not outs:
                    outs = _connected_joints(f"{bnode}.constraintRotate", source=False, destination=True)
                drv_j = outs[0] if outs else None
                try:
                    tgts = cmds.listConnections(f"{bnode}.target", source=True, destination=False, type="transform") or []
                    uniq = []
                    for t in tgts:
                        if t != bnode and t != drv_j and t not in uniq:
                            uniq.append(t)
                    if len(uniq) >= 2:
                        c1, c2 = [uniq[0]], [uniq[1]]
                except Exception:
                    pass
            if drv_j and c1 and c2 and not _is_helper_joint(drv_j) and drv_j not in seen_drv:
                seen_drv.add(drv_j)
                long_p = (cmds.ls(drv_j, long=True) or [drv_j])[0]
                depth = long_p.count("|")
                n1, n2 = c1[0].lower(), c2[0].lower()
                if "fk" in n1 or "ik" in n2:
                    per_joint_entries.append((depth, drv_j, c1[0], c2[0]))
                elif "ik" in n1 or "fk" in n2:
                    per_joint_entries.append((depth, drv_j, c2[0], c1[0]))
                else:
                    per_joint_entries.append((depth, drv_j, c1[0], c2[0]))

        if len(per_joint_entries) >= 3:
            per_joint_entries.sort(key=lambda item: item[0])
            limb_only = [e for e in per_joint_entries if _has_limb_token(e[1], is_arm)]
            picked = limb_only[:3] if len(limb_only) >= 3 else per_joint_entries[:3]
            candidate_triplets.append((
                [e[1] for e in picked],
                [e[2] for e in picked],
                [e[3] for e in picked],
            ))

        for bnode, btype in blenders:
            triplet = _extract_triplet_from_blender(bnode, btype)
            if triplet is not None:
                candidate_triplets.append(triplet)

        for drv_jnts, fk_jnts, ik_jnts in candidate_triplets:
            fk_ctrls = [_find_driving_ctrl_for_node(j) for j in fk_jnts]
            if not all(fk_ctrls):
                continue
            # Ensure IK end control exists (via constraint on end joint or ikHandle parent)
            ik_ctrl = _find_driving_ctrl_for_node(ik_jnts[-1])
            if not ik_ctrl:
                try:
                    hs = cmds.listConnections(f"{ik_jnts[0]}.message", source=False, destination=True, type="ikHandle") or []
                    if hs:
                        par = cmds.listRelatives(hs[0], parent=True, fullPath=False) or []
                        if par and not _is_group_name(par[0]):
                            ik_ctrl = par[0]
                except Exception:
                    ik_ctrl = None
            pv_ctrl = _find_pv_ctrl_for_ik_joint(ik_jnts[0])
            ik_ctrls = [c for c in (ik_ctrl, pv_ctrl) if c]

            ik_val, fk_val = detect_values_fn(
                switch_ctrl, switch_attr, ik_ctrl, drv_jnts[-1], ik_jnts[-1], fk_jnts[-1],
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
                ik_joints=ik_jnts,
                fk_joints=fk_jnts,
                drv_joints=drv_jnts,
                upstream_ctrls=[],
                stretch_nodes=[],
                toe_ctrl=None,
                toe_jnt=None,
                toe_ik_loc=None,
                ik_value=ik_val,
                fk_value=fk_val,
                rig_profile="generic_auto",
            )
    return None


def diagnose_selected_rig() -> str:
    """Return a concise diagnostic report for the currently selected node(s) in Maya."""
    sel = cmds.ls(selection=True, long=False) or []
    if not sel:
        return "[诊断] 当前未选中任何对象，请先选中角色的任意控制器后重试。"

    lines = [f"[诊断] 选中对象 ({len(sel)}): {', '.join(sel[:5])}"]
    for node in sel[:3]:
        ns = _split_ns(node)
        ud = cmds.listAttr(node, ud=True, keyable=True) or []
        sw_attrs = [a for a in ud if _is_switch_attr_name(a)]
        extra = ""
        if sw_attrs:
            bl = _walk_downstream_blenders(f"{node}.{sw_attrs[0]}", max_hops=6)
            extra = f" | 下游混合节点数: {len(bl)}"
        lines.append(f"  - {node} | namespace='{ns or '<Root>'}' | 开关候选属性: {sw_attrs or '无'}{extra}")
    ns_all = discover_generic_namespaces()
    lines.append(f"  - 全场景扫描到含 IK/FK 属性的命名空间: {ns_all or '无'}")
    return "\n".join(lines)
