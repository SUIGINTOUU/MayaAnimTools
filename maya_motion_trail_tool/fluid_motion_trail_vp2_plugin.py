# -*- coding: utf-8 -*-
"""
Maya Viewport 2.0 MPxDrawOverride Plugin for 3ds Max-Style Fluid Motion Trail.
Compatible with Maya 2022 (Python 3.7) through Maya 2027 (Python 3.13).

v2.3 Performance Architecture:
- Zero-copy prepareForDraw consuming immutable sorted tuples pushed from engine
- World-space line & point-record caching (0 ms rebuild while orbiting camera!)
- Global cross-trail GPU batching (~6-10 draw calls even for 20-30 trails!)
- Pure float projection + viewport frustum culling + screen-space label dedup
- Adaptive hollow-ring point sprites when > 400 visible dots (1 vertex/dot!)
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


PLUGIN_VERSION = "2.4"
NODE_TYPE_NAME = "fluidMotionTrailDisplay"
NODE_TYPE_ID = om2.MTypeId(0x0013F7C1)
DRAW_CLASSIFICATION = "drawdb/geometry/fluidMotionTrailDisplay"
DRAW_REGISTRANT_ID = "fluidMotionTrailDisplayPlugin"

BUS_ATTR_NAME = "_FLUID_MOTION_TRAIL_VP2_BUS"

# Precomputed 6-segment unit circle for crisp, fast batched hollow frame dots
_RING_STEPS = 6
_RING_UNIT = tuple(
    (math.cos(2.0 * math.pi * i / _RING_STEPS), math.sin(2.0 * math.pi * i / _RING_STEPS))
    for i in range(_RING_STEPS)
)
_HIGH_DENSITY_DOT_THRESHOLD = 400
_MAX_VISIBLE_LABELS = 96


def get_render_bus() -> dict:
    """Canonical shared in-memory render state dictionary."""
    main_mod = sys.modules.get("__main__")
    if main_mod is None:
        return {}
    bus = getattr(main_mod, BUS_ATTR_NAME, None)
    if bus is None:
        bus = {
            "enabled": False,
            "version": 0,
            "interactive_drag": False,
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
    """Query a DAG node's current world inclusiveMatrix via OM2 (~2 us)."""
    if not node_name or node_name == "world":
        return None
    try:
        sl = om2.MSelectionList()
        sl.add(node_name)
        return sl.getDagPath(0).inclusiveMatrix()
    except Exception:
        return None


def _normalize_trail_item(item):
    """Accept immutable tuple (frames_t, xyz_t, keys_fs) or legacy dict."""
    if isinstance(item, tuple) and len(item) == 3:
        return item
    if isinstance(item, dict):
        pts = item.get("points")
        if not pts:
            return None
        frames_t = tuple(sorted(pts.keys()))
        xyz_t = tuple(pts[f] for f in frames_t)
        return (frames_t, xyz_t, frozenset(item.get("keys", ())))
    return None


class FluidMotionTrailDrawData(om2.MUserData):
    """Reusable per-frame snapshot with cached world-space GPU geometry."""

    def __init__(self):
        super().__init__(False)
        self.enabled = False
        self.version = -1
        self.interactive_drag = False
        self.cur_frame = 1.0
        self.style = {}
        self.trails = []
        self.cam_inv_cache = {}
        self.cam_now_matrix = None
        self.fallback_view_inv = None
        self.fallback_view = None
        # Cached world-space line arrays (0 ms rebuild on camera orbit!)
        self.line_cache_key = None
        self.cached_pre_lines = (None, None, None)
        self.cached_post_lines = (None, None, None)
        self.cached_vis_pts = []
        self.cached_interp_pts = []
        # Second-level static-camera screen-geometry cache (0 ms rebuild on Graph Editor drag!)
        self.screen_cache_key = None
        self.cached_use_sprite_dots = False
        self.cached_pre_ring_arrs = (None, None, None)
        self.cached_post_ring_arrs = (None, None, None)
        self.cached_pre_dot_arrs = (None, None, None)
        self.cached_post_dot_arrs = (None, None, None)
        self.cached_all_dot_centers_arr = None
        self.cached_key_x_arr = None
        self.cached_cur_box_arr = None
        self.cached_label_items = []


class FluidMotionTrailDisplayNode(omui.MPxLocatorNode):
    @staticmethod
    def creator():
        return FluidMotionTrailDisplayNode()

    @staticmethod
    def initialize():
        pass

    def isBounded(self):
        return False

    def excludeAsLocator(self):
        return False


class FluidMotionTrailDrawOverride(omr.MPxDrawOverride):
    def __init__(self, obj):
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
        data.style = bus.get("style", {})
        data.version = int(bus.get("version", 0))
        data.interactive_drag = bool(bus.get("interactive_drag", False))
        # Zero-copy read of immutable snapshot list built in push_to_render_bus()
        data.trails = bus.get("trails", ())

        cam_name = bus.get("camera_name", "world")
        if cam_name and cam_name != "world":
            data.cam_inv_cache = bus.get("cam_inv_cache", {})
            live_cam = _live_dag_world_matrix(cam_name)
            data.cam_now_matrix = live_cam if live_cam is not None else bus.get("cam_now_matrix", None)
        else:
            data.cam_inv_cache = {}
            data.cam_now_matrix = None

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

    def _build_global_lines(self, data, cur_f, cur_i, fade_frames, alpha_fade, max_gap, cam_now, cam_inv_cache):
        """Build globally batched pre/post line MPointArrays + visible point records."""
        pre_bands = ([], [], [])
        post_bands = ([], [], [])
        vis_pts = []       # (x, y, z, f, is_key, is_cur_exact, band)
        interp_pts = []    # (x, y, z)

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

        min_v = cur_i - fade_frames if fade_frames > 0 else -10**9
        max_v = cur_i + fade_frames if fade_frames > 0 else 10**9
        use_cam = cam_now is not None

        for raw_item in data.trails:
            norm = _normalize_trail_item(raw_item)
            if norm is None:
                continue
            frames_t, xyz_t, key_set = norm
            if not frames_t:
                continue

            # Collect visible (f, x, y, z) slice
            proj = []
            for f, xyz in zip(frames_t, xyz_t):
                if f < min_v or f > max_v:
                    continue
                if use_cam:
                    inv_m = cam_inv_cache.get(f)
                    if inv_m is None:
                        continue
                    mp = om2.MPoint(xyz[0], xyz[1], xyz[2], 1.0) * inv_m * cam_now
                    proj.append((f, float(mp.x), float(mp.y), float(mp.z)))
                else:
                    proj.append((f, xyz[0], xyz[1], xyz[2]))

            n_p = len(proj)
            if n_p == 0:
                continue

            drew_cur = False
            interp_cur = None

            if n_p >= 2:
                for i in range(n_p - 1):
                    f0, x0, y0, z0 = proj[i]
                    f1, x1, y1, z1 = proj[i + 1]
                    if (f1 - f0) > max_gap:
                        continue
                    if f1 <= cur_f:
                        b = _fade_band(0.5 * (f0 + f1))
                        lst = pre_bands[b]
                        lst.append((x0, y0, z0))
                        lst.append((x1, y1, z1))
                    elif f0 >= cur_f:
                        b = _fade_band(0.5 * (f0 + f1))
                        lst = post_bands[b]
                        lst.append((x0, y0, z0))
                        lst.append((x1, y1, z1))
                    else:
                        t_frac = (cur_f - f0) / float(f1 - f0)
                        sx = x0 + (x1 - x0) * t_frac
                        sy = y0 + (y1 - y0) * t_frac
                        sz = z0 + (z1 - z0) * t_frac
                        interp_cur = (sx, sy, sz)
                        pre_bands[0].append((x0, y0, z0))
                        pre_bands[0].append(interp_cur)
                        post_bands[0].append(interp_cur)
                        post_bands[0].append((x1, y1, z1))

            for f, px, py, pz in proj:
                is_cur_exact = abs(f - cur_f) < 1e-3
                if is_cur_exact:
                    drew_cur = True
                vis_pts.append((px, py, pz, f, f in key_set, is_cur_exact, _fade_band(float(f))))

            if not drew_cur and interp_cur is not None:
                interp_pts.append(interp_cur)

        pre_arrs = tuple(om2.MPointArray(b) if b else None for b in pre_bands)
        post_arrs = tuple(om2.MPointArray(b) if b else None for b in post_bands)
        return pre_arrs, post_arrs, vis_pts, interp_pts

    def _build_screen_pack(
        self,
        vis_pts,
        interp_pts,
        cur_f,
        vp_mtx,
        vp_wf,
        vp_hf,
        proj_y,
        rx,
        ry,
        rz,
        ux,
        uy,
        uz,
        line_width,
        show_dots,
        show_key_x,
        show_key_labels,
    ):
        """Project visible points & prebuild immutable MPointArrays once per camera/data state."""
        m0, m1, m2, m3 = float(vp_mtx[0]), float(vp_mtx[1]), float(vp_mtx[2]), float(vp_mtx[3])
        m4, m5, m6, m7 = float(vp_mtx[4]), float(vp_mtx[5]), float(vp_mtx[6]), float(vp_mtx[7])
        m8, m9, m10, m11 = float(vp_mtx[8]), float(vp_mtx[9]), float(vp_mtx[10]), float(vp_mtx[11])
        m12, m13, m14, m15 = float(vp_mtx[12]), float(vp_mtx[13]), float(vp_mtx[14]), float(vp_mtx[15])
        inv_vp_proj = 2.0 / (vp_hf * proj_y)

        rv0, rv1, rv2, rv3, rv4, rv5 = (
            (rx * cx + ux * cy, ry * cx + uy * cy, rz * cx + uz * cy) for cx, cy in _RING_UNIT
        )
        d1x, d1y, d1z = rx + ux, ry + uy, rz + uz
        d2x, d2y, d2z = rx - ux, ry - uy, rz - uz

        dot_px = 2.2 + 0.30 * line_width
        key_x_px = 4.2 + 0.40 * line_width
        cur_box_px = 4.5 + 0.35 * line_width
        txt_off_x_px = 5.5 + 0.45 * line_width
        txt_off_y_px = -4.0

        use_sprite_dots = show_dots and (len(vis_pts) > _HIGH_DENSITY_DOT_THRESHOLD)

        pre_ring_bands = ([], [], [])
        post_ring_bands = ([], [], [])
        pre_dot_bands = ([], [], [])
        post_dot_bands = ([], [], [])
        all_dot_centers = []
        key_x_segs = []
        cur_box_segs = []
        raw_labels = []
        used_label_cells = set()

        for x, y, z, f, is_key, is_cur_exact, band in vis_pts:
            cw = x * m3 + y * m7 + z * m11 + m15
            if cw <= 1e-6:
                continue
            inv_w = 1.0 / cw
            cx_n = (x * m0 + y * m4 + z * m8 + m12) * inv_w
            cy_n = (x * m1 + y * m5 + z * m9 + m13) * inv_w
            if cx_n < -1.08 or cx_n > 1.08 or cy_n < -1.08 or cy_n > 1.08:
                continue
            px_w = cw * inv_vp_proj

            if is_cur_exact:
                rc = cur_box_px * px_w
                vrx, vry, vrz = rx * rc, ry * rc, rz * rc
                vux, vuy, vuz = ux * rc, uy * rc, uz * rc
                c0 = (x - vrx - vux, y - vry - vuy, z - vrz - vuz)
                c1 = (x + vrx - vux, y + vry - vuy, z + vrz - vuz)
                c2 = (x + vrx + vux, y + vry + vuy, z + vrz + vuz)
                c3 = (x - vrx + vux, y - vry + vuy, z - vrz + vuz)
                cur_box_segs.extend((c0, c1, c1, c2, c2, c3, c3, c0))

            if is_key and show_key_x:
                rk = key_x_px * px_w
                key_x_segs.extend((
                    (x - d1x * rk, y - d1y * rk, z - d1z * rk),
                    (x + d1x * rk, y + d1y * rk, z + d1z * rk),
                    (x - d2x * rk, y - d2y * rk, z - d2z * rk),
                    (x + d2x * rk, y + d2y * rk, z + d2z * rk),
                ))
            elif show_dots and not is_cur_exact:
                if use_sprite_dots:
                    (pre_dot_bands[band] if f <= cur_f else post_dot_bands[band]).append((x, y, z))
                    all_dot_centers.append((x, y, z))
                else:
                    rd = dot_px * px_w
                    p0 = (x + rv0[0] * rd, y + rv0[1] * rd, z + rv0[2] * rd)
                    p1 = (x + rv1[0] * rd, y + rv1[1] * rd, z + rv1[2] * rd)
                    p2 = (x + rv2[0] * rd, y + rv2[1] * rd, z + rv2[2] * rd)
                    p3 = (x + rv3[0] * rd, y + rv3[1] * rd, z + rv3[2] * rd)
                    p4 = (x + rv4[0] * rd, y + rv4[1] * rd, z + rv4[2] * rd)
                    p5 = (x + rv5[0] * rd, y + rv5[1] * rd, z + rv5[2] * rd)
                    (pre_ring_bands[band] if f <= cur_f else post_ring_bands[band]).extend(
                        (p0, p1, p1, p2, p2, p3, p3, p4, p4, p5, p5, p0)
                    )

            if is_key and show_key_labels:
                sx_px = int(((cx_n + 1.0) * 0.5 * vp_wf) // 26)
                sy_px = int(((cy_n + 1.0) * 0.5 * vp_hf) // 14)
                cell = (sx_px, sy_px)
                if cell not in used_label_cells:
                    used_label_cells.add(cell)
                    t_pos = om2.MPoint(
                        x + (rx * txt_off_x_px + ux * txt_off_y_px) * px_w,
                        y + (ry * txt_off_x_px + uy * txt_off_y_px) * px_w,
                        z + (rz * txt_off_x_px + uz * txt_off_y_px) * px_w,
                        1.0,
                    )
                    raw_labels.append((abs(float(f) - cur_f), t_pos, str(f)))

        for x, y, z in interp_pts:
            cw = x * m3 + y * m7 + z * m11 + m15
            if cw <= 1e-6:
                continue
            rc = cur_box_px * cw * inv_vp_proj
            vrx, vry, vrz = rx * rc, ry * rc, rz * rc
            vux, vuy, vuz = ux * rc, uy * rc, uz * rc
            c0 = (x - vrx - vux, y - vry - vuy, z - vrz - vuz)
            c1 = (x + vrx - vux, y + vry - vuy, z + vrz - vuz)
            c2 = (x + vrx + vux, y + vry + vuy, z + vrz + vuz)
            c3 = (x - vrx + vux, y - vry + vuy, z - vrz + vuz)
            cur_box_segs.extend((c0, c1, c1, c2, c2, c3, c3, c0))

        if len(raw_labels) > _MAX_VISIBLE_LABELS:
            raw_labels.sort(key=lambda item: item[0])
            raw_labels = raw_labels[:_MAX_VISIBLE_LABELS]
        label_items = [(t_pos, txt) for _, t_pos, txt in raw_labels]

        pre_ring_arrs = tuple(om2.MPointArray(s) if s else None for s in pre_ring_bands)
        post_ring_arrs = tuple(om2.MPointArray(s) if s else None for s in post_ring_bands)
        pre_dot_arrs = tuple(om2.MPointArray(s) if s else None for s in pre_dot_bands)
        post_dot_arrs = tuple(om2.MPointArray(s) if s else None for s in post_dot_bands)
        all_dot_centers_arr = om2.MPointArray(all_dot_centers) if all_dot_centers else None
        key_x_arr = om2.MPointArray(key_x_segs) if key_x_segs else None
        cur_box_arr = om2.MPointArray(cur_box_segs) if cur_box_segs else None

        return (
            use_sprite_dots,
            pre_ring_arrs,
            post_ring_arrs,
            pre_dot_arrs,
            post_dot_arrs,
            all_dot_centers_arr,
            key_x_arr,
            cur_box_arr,
            label_items,
        )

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

        try:
            _, _, vp_w, vp_h = frameContext.getViewportDimensions()
            vp_wf = max(float(vp_w), 1.0)
            vp_hf = max(float(vp_h), 1.0)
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
            cr = om2.MVector(view_inv[0], view_inv[1], view_inv[2]).normal()
            cu = om2.MVector(view_inv[4], view_inv[5], view_inv[6]).normal()
        except Exception:
            return

        # ------------------------------------------------------------------
        # World-space line & point cache (0 ms rebuild while orbiting!)
        # ------------------------------------------------------------------
        cache_key = None
        if cam_now is None:
            cache_key = (data.version, cur_f, fade_frames, alpha_fade, max_gap)
            if data.line_cache_key != cache_key:
                pre_arrs, post_arrs, vis_pts, interp_pts = self._build_global_lines(
                    data, cur_f, cur_i, fade_frames, alpha_fade, max_gap, None, cam_inv_cache
                )
                data.line_cache_key = cache_key
                data.cached_pre_lines = pre_arrs
                data.cached_post_lines = post_arrs
                data.cached_vis_pts = vis_pts
                data.cached_interp_pts = interp_pts
                data.screen_cache_key = None
            else:
                pre_arrs = data.cached_pre_lines
                post_arrs = data.cached_post_lines
                vis_pts = data.cached_vis_pts
                interp_pts = data.cached_interp_pts
        else:
            pre_arrs, post_arrs, vis_pts, interp_pts = self._build_global_lines(
                data, cur_f, cur_i, fade_frames, alpha_fade, max_gap, cam_now, cam_inv_cache
            )
            data.screen_cache_key = None

        # ------------------------------------------------------------------
        # Static-camera screen-geometry cache (0 ms Python loop during GE drag!)
        # ------------------------------------------------------------------
        screen_key = None
        if cam_now is None:
            vp_mtx_key = tuple(round(float(vp_mtx[i]), 5) for i in range(16))
            screen_key = (
                cache_key,
                vp_mtx_key,
                int(vp_w),
                int(vp_h),
                round(line_width, 2),
                show_dots,
                show_key_x,
                show_key_labels,
            )

        if screen_key is not None and data.screen_cache_key == screen_key:
            use_sprite_dots = data.cached_use_sprite_dots
            pre_ring_arrs = data.cached_pre_ring_arrs
            post_ring_arrs = data.cached_post_ring_arrs
            pre_dot_arrs = data.cached_pre_dot_arrs
            post_dot_arrs = data.cached_post_dot_arrs
            all_dot_centers_arr = data.cached_all_dot_centers_arr
            key_x_arr = data.cached_key_x_arr
            cur_box_arr = data.cached_cur_box_arr
            label_items = data.cached_label_items
        else:
            rx, ry, rz = float(cr.x), float(cr.y), float(cr.z)
            ux, uy, uz = float(cu.x), float(cu.y), float(cu.z)
            (
                use_sprite_dots,
                pre_ring_arrs,
                post_ring_arrs,
                pre_dot_arrs,
                post_dot_arrs,
                all_dot_centers_arr,
                key_x_arr,
                cur_box_arr,
                label_items,
            ) = self._build_screen_pack(
                vis_pts,
                interp_pts,
                cur_f,
                vp_mtx,
                vp_wf,
                vp_hf,
                proj_y,
                rx,
                ry,
                rz,
                ux,
                uy,
                uz,
                line_width,
                show_dots,
                show_key_x,
                show_key_labels,
            )
            data.screen_cache_key = screen_key
            data.cached_use_sprite_dots = use_sprite_dots
            data.cached_pre_ring_arrs = pre_ring_arrs
            data.cached_post_ring_arrs = post_ring_arrs
            data.cached_pre_dot_arrs = pre_dot_arrs
            data.cached_post_dot_arrs = post_dot_arrs
            data.cached_all_dot_centers_arr = all_dot_centers_arr
            data.cached_key_x_arr = key_x_arr
            data.cached_cur_box_arr = cur_box_arr
            data.cached_label_items = label_items

        dot_px = 2.2 + 0.30 * line_width

        # ------------------------------------------------------------------
        # Emit ~6-10 globally batched GPU draw calls across ALL trails!
        # ------------------------------------------------------------------
        non_sel = getattr(omr.MUIDrawManager, "kNonSelectable", 0)
        drawManager.beginDrawable(non_sel)
        if xray:
            drawManager.beginDrawInXray()

        try:
            line_alphas = (1.0, 0.65, 0.32)
            ring_alphas = (0.95, 0.62, 0.30)
            use_fade = fade_frames > 0 and alpha_fade

            drawManager.setLineWidth(line_width)
            for b_idx, arr in enumerate(pre_arrs):
                if arr is not None:
                    a = line_alphas[b_idx] if use_fade else 1.0
                    drawManager.setColor(om2.MColor((pre_rgb[0], pre_rgb[1], pre_rgb[2], a)))
                    drawManager.lineList(arr, False)
            for b_idx, arr in enumerate(post_arrs):
                if arr is not None:
                    a = line_alphas[b_idx] if use_fade else 1.0
                    drawManager.setColor(om2.MColor((post_rgb[0], post_rgb[1], post_rgb[2], a)))
                    drawManager.lineList(arr, False)

            if use_sprite_dots:
                outer_sz = dot_px * 2.1
                inner_sz = max(1.5, dot_px * 1.0)
                drawManager.setPointSize(outer_sz)
                for b_idx, arr in enumerate(pre_dot_arrs):
                    if arr is not None:
                        a = ring_alphas[b_idx] if use_fade else 0.95
                        drawManager.setColor(om2.MColor((pre_rgb[0], pre_rgb[1], pre_rgb[2], a)))
                        drawManager.points(arr, False)
                for b_idx, arr in enumerate(post_dot_arrs):
                    if arr is not None:
                        a = ring_alphas[b_idx] if use_fade else 0.95
                        drawManager.setColor(om2.MColor((post_rgb[0], post_rgb[1], post_rgb[2], a)))
                        drawManager.points(arr, False)
                if all_dot_centers_arr is not None:
                    drawManager.setPointSize(inner_sz)
                    drawManager.setColor(om2.MColor((0.18, 0.18, 0.18, 0.90)))
                    drawManager.points(all_dot_centers_arr, False)
            else:
                drawManager.setLineWidth(1.0)
                for b_idx, arr in enumerate(pre_ring_arrs):
                    if arr is not None:
                        a = ring_alphas[b_idx] if use_fade else 0.95
                        drawManager.setColor(om2.MColor((pre_rgb[0], pre_rgb[1], pre_rgb[2], a)))
                        drawManager.lineList(arr, False)
                for b_idx, arr in enumerate(post_ring_arrs):
                    if arr is not None:
                        a = ring_alphas[b_idx] if use_fade else 0.95
                        drawManager.setColor(om2.MColor((post_rgb[0], post_rgb[1], post_rgb[2], a)))
                        drawManager.lineList(arr, False)

            if key_x_arr is not None:
                drawManager.setLineWidth(max(1.2, line_width * 0.9))
                drawManager.setColor(om2.MColor((key_x_rgb[0], key_x_rgb[1], key_x_rgb[2], 1.0)))
                drawManager.lineList(key_x_arr, False)
            if cur_box_arr is not None:
                drawManager.setLineWidth(1.2)
                drawManager.setColor(om2.MColor((0.92, 0.92, 0.92, 0.95)))
                drawManager.lineList(cur_box_arr, False)

            if label_items and not data.interactive_drag:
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
