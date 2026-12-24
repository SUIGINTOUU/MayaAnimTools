# -*- coding: utf-8 -*-
"""
Maya Viewport 2.0 MPxDrawOverride Plugin for 3ds Max-Style Fluid Motion Trail.
Compatible with Maya 2022 (Python 3.7) through Maya 2027 (Python 3.13).

Draws directly onto Viewport 2.0 GPU using MUIDrawManager:
- 100% click-through via MUIDrawManager.kNonSelectable (never hijacks selection!)
- Pre-frame (past) crisp green + Post-frame (future) crisp red with exact sub-frame split
- Gap-aware segment drawing (never draws ugly shortcut chords across unsampled gaps!)
- Adjustable line thickness (1.0 - 6.0 px)
- Smooth optional alpha fade on BOTH lines and hollow frame circles
- Constant-screen-pixel hollow circles at every frame (Spacing visualization)
- Crisp white 'X' crosshairs at keyframes + current-frame focus box
- Toggleable compact yellow real timeline frame numbers beside keyframes
- Toggleable X-Ray (always-on-top) mode
- Live 60+ FPS camera-space projection while tumbling the reference camera
- Robust matrix fallbacks across Perspective / Ortho / DX11 / OpenGL / Core Profile
"""

from __future__ import annotations

import math
import sys

import maya.api.OpenMaya as om2
import maya.api.OpenMayaAnim as oma
import maya.api.OpenMayaRender as omr
import maya.api.OpenMayaUI as omui


def maya_useNewAPI():
    """Tell Maya this plugin uses OpenMaya Python API 2.0."""


PLUGIN_VERSION = "2.2"
NODE_TYPE_NAME = "fluidMotionTrailDisplay"
NODE_TYPE_ID = om2.MTypeId(0x0013F7C1)
DRAW_CLASSIFICATION = "drawdb/geometry/fluidMotionTrailDisplay"
DRAW_REGISTRANT_ID = "fluidMotionTrailDisplayPlugin"

BUS_ATTR_NAME = "_FLUID_MOTION_TRAIL_VP2_BUS"

# Precomputed 8-segment unit circle for ultra-fast batched GPU hollow frame dots
_RING_STEPS = 8
_RING_UNIT = [
    (math.cos(2.0 * math.pi * i / _RING_STEPS), math.sin(2.0 * math.pi * i / _RING_STEPS))
    for i in range(_RING_STEPS)
]


def get_render_bus() -> dict:
    """
    Canonical shared in-memory render state dictionary accessible identically
    from both the Maya-loaded plugin module and maya_motion_trail_tool modules.
    """
    main_mod = sys.modules.get("__main__")
    if main_mod is None:
        return {}
    bus = getattr(main_mod, BUS_ATTR_NAME, None)
    if bus is None:
        bus = {
            "enabled": False,
            "trails": [],
            "style": {
                "line_width": 1.5,
                "pre_color": (0.18, 0.90, 0.25),
                "post_color": (0.95, 0.20, 0.20),
                "key_x_color": (0.95, 0.95, 0.95),
                "key_text_color": (1.0, 0.92, 0.25),
                "show_frame_dots": True,
                "show_key_x": True,
                "show_key_labels": True,
                "xray": True,
                "fade_frames": 12,
                "alpha_fade": True,
                "font_size": 10,
                "increment": 1,
            },
            "camera_name": "world",
            "cam_inv_cache": {},
            "cam_now_matrix": None,
        }
        setattr(main_mod, BUS_ATTR_NAME, bus)
    return bus


def _live_dag_world_matrix(node_name: str):
    """Query a DAG node's current world inclusiveMatrix via OM2 (~2 us, zero cmds overhead)."""
    if not node_name or node_name == "world":
        return None
    try:
        sl = om2.MSelectionList()
        sl.add(node_name)
        dag = sl.getDagPath(0)
        return dag.inclusiveMatrix()
    except Exception:
        return None


class FluidMotionTrailDrawData(om2.MUserData):
    """Lightweight per-frame draw snapshot handed from prepareForDraw to addUIDrawables."""

    def __init__(self):
        super().__init__(False)  # reused across redraws; never deleteAfterUse
        self.enabled = False
        self.cur_frame = 1.0
        self.style = {}
        self.trails = []
        self.cam_inv_cache = {}
        self.cam_now_matrix = None
        self.fallback_view_inv = None
        self.fallback_view = None


class FluidMotionTrailDisplayNode(omui.MPxLocatorNode):
    @staticmethod
    def creator():
        return FluidMotionTrailDisplayNode()

    @staticmethod
    def initialize():
        pass

    def isBounded(self):
        # Never frustum-cull based on origin; trail can span anywhere in world space!
        return False

    def excludeAsLocator(self):
        # Keep visible even when user hides Locators in Viewport Show menu!
        return False


class FluidMotionTrailDrawOverride(omr.MPxDrawOverride):
    def __init__(self, obj):
        # isAlwaysDirty=True ensures live green/red split and screen-sized dots on every redraw
        super().__init__(obj, None, True)

    @staticmethod
    def creator(obj):
        return FluidMotionTrailDrawOverride(obj)

    def supportedDrawAPIs(self):
        return getattr(
            omr.MRenderer,
            "kAllDevices",
            omr.MRenderer.kOpenGL | omr.MRenderer.kDirectX11 | omr.MRenderer.kOpenGLCoreProfile,
        )

    def isBounded(self, objPath, cameraPath):
        return False

    def hasUIDrawables(self):
        return True

    def prepareForDraw(self, objPath, cameraPath, frameContext, oldData):
        data = oldData if isinstance(oldData, FluidMotionTrailDrawData) else FluidMotionTrailDrawData()
        bus = get_render_bus()
        data.enabled = bool(bus.get("enabled", False))
        if not data.enabled:
            data.trails = []
            return data

        data.cur_frame = float(oma.MAnimControl.currentTime().value)
        data.style = dict(bus.get("style", {}))

        # Shallow-copy points/keys snapshots so addUIDrawables always sees a consistent frame
        raw_trails = bus.get("trails", [])
        trails_snap = []
        for t in raw_trails:
            pts = t.get("points")
            if pts:
                trails_snap.append({
                    "points": dict(pts),
                    "keys": set(t.get("keys", ())),
                })
        data.trails = trails_snap

        cam_name = bus.get("camera_name", "world")
        if cam_name and cam_name != "world":
            data.cam_inv_cache = dict(bus.get("cam_inv_cache", {}))
            live_cam = _live_dag_world_matrix(cam_name)
            data.cam_now_matrix = live_cam if live_cam is not None else bus.get("cam_now_matrix", None)
        else:
            data.cam_inv_cache = {}
            data.cam_now_matrix = None

        # Always keep cameraPath matrices as fallback in case frameContext omits a matrix semantic
        try:
            if cameraPath is not None and cameraPath.isValid():
                data.fallback_view_inv = cameraPath.inclusiveMatrix()
                data.fallback_view = cameraPath.inclusiveMatrixInverse()
            else:
                data.fallback_view_inv = None
                data.fallback_view = None
        except Exception:
            data.fallback_view_inv = None
            data.fallback_view = None

        return data

    def addUIDrawables(self, objPath, drawManager, frameContext, data):
        if not isinstance(data, FluidMotionTrailDrawData) or not data.enabled or not data.trails:
            return

        style = data.style
        line_width = max(1.0, float(style.get("line_width", 1.5)))
        pre_rgb = style.get("pre_color", (0.18, 0.90, 0.25))
        post_rgb = style.get("post_color", (0.95, 0.20, 0.20))
        key_x_rgb = style.get("key_x_color", (0.95, 0.95, 0.95))
        key_txt_rgb = style.get("key_text_color", (1.0, 0.92, 0.25))
        show_dots = bool(style.get("show_frame_dots", True))
        show_key_x = bool(style.get("show_key_x", True))
        show_key_labels = bool(style.get("show_key_labels", True))
        xray = bool(style.get("xray", True))
        fade_frames = int(style.get("fade_frames", 12))
        alpha_fade = bool(style.get("alpha_fade", True))
        font_size = max(8, int(style.get("font_size", 10)))
        max_gap = max(1, int(style.get("increment", 1)))

        cur_f = data.cur_frame
        cur_i = int(round(cur_f))
        cam_now = data.cam_now_matrix
        cam_inv_cache = data.cam_inv_cache

        # Query viewport & camera basis ONCE per viewport redraw (Persp / Ortho / Multi-view)
        try:
            _, _, vp_w, vp_h = frameContext.getViewportDimensions()
            vp_h = max(float(vp_h), 1.0)
            proj_mtx = frameContext.getMatrix(omr.MFrameContext.kProjectionMtx)
            if proj_mtx is None:
                return
            view_inv = frameContext.getMatrix(omr.MFrameContext.kViewInverseMtx)
            if view_inv is None:
                view_inv = data.fallback_view_inv
            if view_inv is None:
                view_m = frameContext.getMatrix(omr.MFrameContext.kViewMtx)
                if view_m is not None:
                    view_inv = view_m.inverse()
            if view_inv is None:
                return

            vp_mtx = frameContext.getMatrix(omr.MFrameContext.kViewProjMtx)
            if vp_mtx is None:
                view_m = frameContext.getMatrix(omr.MFrameContext.kViewMtx) or data.fallback_view
                if view_m is None:
                    view_m = view_inv.inverse()
                vp_mtx = view_m * proj_mtx

            proj_y = max(abs(float(proj_mtx[5])), 1e-6)
            cam_right = om2.MVector(view_inv[0], view_inv[1], view_inv[2]).normal()
            cam_up = om2.MVector(view_inv[4], view_inv[5], view_inv[6]).normal()
        except Exception:
            return

        dot_px = 2.2 + 0.30 * line_width
        key_x_px = 4.2 + 0.40 * line_width
        cur_box_px = 4.5 + 0.35 * line_width
        txt_off_x_px = 5.5 + 0.45 * line_width
        txt_off_y_px = -4.0

        def _px_world(pt: om2.MPoint) -> float:
            clip = pt * vp_mtx
            if clip.w <= 1e-6:
                return -1.0
            return (2.0 * abs(clip.w)) / (vp_h * proj_y)

        def _project_point(f_int: int, xyz: tuple) -> om2.MPoint:
            mp = om2.MPoint(xyz[0], xyz[1], xyz[2], 1.0)
            if cam_now is not None:
                mp = mp * cam_inv_cache[f_int] * cam_now
            return mp

        def _fade_band(f_val: float) -> int:
            if fade_frames <= 0 or not alpha_fade:
                return 0
            dist = abs(f_val - cur_f)
            half = fade_frames * 0.5
            if dist <= half:
                return 0
            t = max(0.0, min(1.0, (dist - half) / max(half, 1.0)))
            a = 1.0 - 0.72 * t
            return 0 if a >= 0.80 else (1 if a >= 0.50 else 2)

        non_sel = getattr(omr.MUIDrawManager, "kNonSelectable", 0)
        drawManager.beginDrawable(non_sel)
        if xray:
            drawManager.beginDrawInXray()

        try:
            line_alphas = (1.0, 0.65, 0.32)
            ring_alphas = (0.95, 0.62, 0.30)

            for trail in data.trails:
                pts_map = trail.get("points")
                if not pts_map:
                    continue
                key_set = trail.get("keys", set())

                # Visible frame range
                all_f = sorted(pts_map.keys())
                if fade_frames > 0:
                    min_v = cur_i - fade_frames
                    max_v = cur_i + fade_frames
                    vis_frames = [f for f in all_f if min_v <= f <= max_v]
                else:
                    vis_frames = all_f

                # In Camera Space mode, skip frames not yet in cam_inv_cache to prevent world-space spikes!
                if cam_now is not None:
                    vis_frames = [f for f in vis_frames if f in cam_inv_cache]

                if not vis_frames:
                    continue

                # Project visible points once
                proj_pts = [(f, _project_point(f, pts_map[f])) for f in vis_frames]

                # -----------------------------------------------------------
                # 1. Pre-frame (Green) & Post-frame (Red) Gap-Aware Polylines
                # -----------------------------------------------------------
                drawManager.setLineWidth(line_width)
                interp_cur_pt = None

                if len(proj_pts) >= 2:
                    pre_bands = ([], [], [])
                    post_bands = ([], [], [])

                    for idx in range(len(proj_pts) - 1):
                        f0, p0 = proj_pts[idx]
                        f1, p1 = proj_pts[idx + 1]
                        # Never bridge unsampled gaps with ugly straight shortcut chords!
                        if (f1 - f0) > max_gap:
                            continue

                        if f1 <= cur_f:
                            band = _fade_band(0.5 * (f0 + f1))
                            pre_bands[band].append(p0)
                            pre_bands[band].append(p1)
                        elif f0 >= cur_f:
                            band = _fade_band(0.5 * (f0 + f1))
                            post_bands[band].append(p0)
                            post_bands[band].append(p1)
                        else:
                            # Exact sub-frame split when f0 < cur_f < f1
                            t_frac = (cur_f - f0) / float(f1 - f0)
                            p_split = om2.MPoint(
                                p0.x + (p1.x - p0.x) * t_frac,
                                p0.y + (p1.y - p0.y) * t_frac,
                                p0.z + (p1.z - p0.z) * t_frac,
                                1.0,
                            )
                            interp_cur_pt = p_split
                            pre_bands[0].append(p0)
                            pre_bands[0].append(p_split)
                            post_bands[0].append(p_split)
                            post_bands[0].append(p1)

                    for b_idx, segs in enumerate(pre_bands):
                        if segs:
                            a = line_alphas[b_idx] if (fade_frames > 0 and alpha_fade) else 1.0
                            drawManager.setColor(om2.MColor((pre_rgb[0], pre_rgb[1], pre_rgb[2], a)))
                            drawManager.lineList(om2.MPointArray(segs), False)
                    for b_idx, segs in enumerate(post_bands):
                        if segs:
                            a = line_alphas[b_idx] if (fade_frames > 0 and alpha_fade) else 1.0
                            drawManager.setColor(om2.MColor((post_rgb[0], post_rgb[1], post_rgb[2], a)))
                            drawManager.lineList(om2.MPointArray(segs), False)

                # -----------------------------------------------------------
                # 2. Per-Frame Crisp Hollow Circles + Keyframe White 'X'
                # -----------------------------------------------------------
                pre_ring_bands = ([], [], [])
                post_ring_bands = ([], [], [])
                key_x_segs = []
                cur_box_segs = []
                label_items = []
                drew_cur_box = False

                def _emit_cur_box(pt_c: om2.MPoint) -> None:
                    px_c = _px_world(pt_c)
                    if px_c <= 0.0:
                        return
                    r_c = cur_box_px * px_c
                    rv = cam_right * r_c
                    uv = cam_up * r_c
                    c0 = pt_c - rv - uv
                    c1 = pt_c + rv - uv
                    c2 = pt_c + rv + uv
                    c3 = pt_c - rv + uv
                    cur_box_segs.extend((c0, c1, c1, c2, c2, c3, c3, c0))

                for f, p in proj_pts:
                    px_w = _px_world(p)
                    if px_w <= 0.0:
                        continue
                    is_key = f in key_set
                    is_cur_exact = abs(f - cur_f) < 1e-3

                    if is_cur_exact:
                        _emit_cur_box(p)
                        drew_cur_box = True

                    if is_key and show_key_x:
                        r_k = key_x_px * px_w
                        d1 = (cam_right + cam_up) * r_k
                        d2 = (cam_right - cam_up) * r_k
                        key_x_segs.extend((p - d1, p + d1, p - d2, p + d2))
                    elif show_dots and not is_cur_exact:
                        r_d = dot_px * px_w
                        band = _fade_band(float(f))
                        target_list = pre_ring_bands[band] if f <= cur_f else post_ring_bands[band]
                        ring_pts = [p + cam_right * (cx * r_d) + cam_up * (cy * r_d) for cx, cy in _RING_UNIT]
                        for ri in range(_RING_STEPS):
                            target_list.append(ring_pts[ri])
                            target_list.append(ring_pts[(ri + 1) % _RING_STEPS])

                    if is_key and show_key_labels:
                        t_pos = p + cam_right * (txt_off_x_px * px_w) + cam_up * (txt_off_y_px * px_w)
                        label_items.append((t_pos, str(f)))

                if not drew_cur_box and interp_cur_pt is not None:
                    _emit_cur_box(interp_cur_pt)

                # Batched GPU draws for rings, X crosshairs, current-frame box
                drawManager.setLineWidth(1.0)
                for b_idx, segs in enumerate(pre_ring_bands):
                    if segs:
                        a = ring_alphas[b_idx] if (fade_frames > 0 and alpha_fade) else 0.95
                        drawManager.setColor(om2.MColor((pre_rgb[0], pre_rgb[1], pre_rgb[2], a)))
                        drawManager.lineList(om2.MPointArray(segs), False)
                for b_idx, segs in enumerate(post_ring_bands):
                    if segs:
                        a = ring_alphas[b_idx] if (fade_frames > 0 and alpha_fade) else 0.95
                        drawManager.setColor(om2.MColor((post_rgb[0], post_rgb[1], post_rgb[2], a)))
                        drawManager.lineList(om2.MPointArray(segs), False)
                if key_x_segs:
                    drawManager.setLineWidth(max(1.2, line_width * 0.9))
                    drawManager.setColor(om2.MColor((key_x_rgb[0], key_x_rgb[1], key_x_rgb[2], 1.0)))
                    drawManager.lineList(om2.MPointArray(key_x_segs), False)
                if cur_box_segs:
                    drawManager.setLineWidth(1.2)
                    drawManager.setColor(om2.MColor((0.92, 0.92, 0.92, 0.95)))
                    drawManager.lineList(om2.MPointArray(cur_box_segs), False)

                # -----------------------------------------------------------
                # 3. Keyframe Real Timeline Frame Numbers (Yellow, Compact)
                # -----------------------------------------------------------
                if label_items:
                    drawManager.setFontSize(font_size)
                    drawManager.setColor(om2.MColor((key_txt_rgb[0], key_txt_rgb[1], key_txt_rgb[2], 1.0)))
                    for t_pos, txt in label_items:
                        drawManager.text(
                            t_pos,
                            txt,
                            alignment=omr.MUIDrawManager.kLeft,
                            backgroundSize=None,
                            backgroundColor=None,
                            dynamic=False,
                        )
        finally:
            if xray:
                drawManager.endDrawInXray()
            drawManager.endDrawable()


def initializePlugin(plugin):
    fn = om2.MFnPlugin(plugin, "FluidMotionTrail", PLUGIN_VERSION, "Any")
    fn.registerNode(
        NODE_TYPE_NAME,
        NODE_TYPE_ID,
        FluidMotionTrailDisplayNode.creator,
        FluidMotionTrailDisplayNode.initialize,
        om2.MPxNode.kLocatorNode,
        DRAW_CLASSIFICATION,
    )
    omr.MDrawRegistry.registerDrawOverrideCreator(
        DRAW_CLASSIFICATION,
        DRAW_REGISTRANT_ID,
        FluidMotionTrailDrawOverride.creator,
    )


def uninitializePlugin(plugin):
    fn = om2.MFnPlugin(plugin)
    omr.MDrawRegistry.deregisterDrawOverrideCreator(
        DRAW_CLASSIFICATION,
        DRAW_REGISTRANT_ID,
    )
    fn.deregisterNode(NODE_TYPE_ID)
