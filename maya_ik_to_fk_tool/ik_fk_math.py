# -*- coding: utf-8 -*-
"""
Pure-Python mathematical utilities for sparse IK-to-FK keyframe baking.

Includes:
- Cubic Hermite evaluation and least-squares tangent fitting
- Smoothness-aware tangent lock/break detection
- Curvature/extrema seed detection for dense (mocap/baked) source animation
- Adaptive Douglas-Peucker style keyframe refinement and redundant-key pruning
"""

from __future__ import annotations

import math
from typing import Callable, Dict, List, Sequence, Tuple


def hermite_basis(u: float) -> Tuple[float, float, float, float]:
    """Return cubic Hermite basis (h00, h01, h10, h11) for u in [0, 1]."""
    u2 = u * u
    u3 = u2 * u
    h00 = 2.0 * u3 - 3.0 * u2 + 1.0
    h01 = -2.0 * u3 + 3.0 * u2
    h10 = u3 - 2.0 * u2 + u
    h11 = u3 - u2
    return h00, h01, h10, h11


def eval_hermite(
    t: float,
    t0: float,
    t1: float,
    y0: float,
    y1: float,
    m0: float,
    m1: float,
) -> float:
    """Evaluate cubic Hermite spline on [t0, t1] with slopes m0, m1 (units/frame)."""
    h = t1 - t0
    if abs(h) < 1e-12:
        return y0
    u = (t - t0) / h
    h00, h01, h10, h11 = hermite_basis(u)
    return h00 * y0 + h01 * y1 + h10 * (h * m0) + h11 * (h * m1)


def fit_span_slopes(
    times: Sequence[float],
    values: Sequence[float],
    slope_limit_factor: float = 6.0,
) -> Tuple[float, float]:
    """
    Fit outgoing slope m0 at times[0] and incoming slope m1 at times[-1]
    in least-squares sense for a cubic Hermite span.

    Args:
        times: Strictly increasing sample times including endpoints [t0, ..., t1].
        values: Sample values corresponding to times.
        slope_limit_factor: Soft clamp factor relative to max finite diff to
            prevent wild overshoot on noisy or tiny spans.

    Returns:
        (m0, m1) slopes in value-units per frame.
    """
    n = len(times)
    if n < 2:
        return 0.0, 0.0

    t0 = float(times[0])
    t1 = float(times[-1])
    y0 = float(values[0])
    y1 = float(values[-1])
    h = t1 - t0
    if h <= 1e-9:
        return 0.0, 0.0

    secant = (y1 - y0) / h
    if n == 2:
        return secant, secant

    if n == 3:
        # Single interior point: quadratic through (t0, y0), (tm, ym), (t1, y1),
        # softly clamped to avoid extreme non-editable tangent spikes.
        tm = float(times[1])
        ym = float(values[1])
        dt0 = tm - t0
        dt1 = t1 - tm
        if dt0 <= 1e-9 or dt1 <= 1e-9:
            return secant, secant
        s0 = (ym - y0) / dt0
        s1 = (y1 - ym) / dt1
        m0 = s0 + (s0 - s1) * (dt0 / h)
        m1 = s1 + (s1 - s0) * (dt1 / h)
        max_local = max(abs(s0), abs(s1), abs(secant), 1e-4)
        limit = min(max_local * slope_limit_factor, 60.0)
        m0 = max(-limit, min(limit, m0))
        m1 = max(-limit, min(limit, m1))
        return m0, m1

    # Least squares for v0 = h*m0, v1 = h*m1 over interior points
    s_aa = 0.0
    s_ab = 0.0
    s_bb = 0.0
    s_ar = 0.0
    s_br = 0.0

    max_local_slope = abs(secant)
    for i in range(1, n):
        dt = float(times[i]) - float(times[i - 1])
        if dt > 1e-9:
            local_s = abs((float(values[i]) - float(values[i - 1])) / dt)
            if local_s > max_local_slope:
                max_local_slope = local_s

    for i in range(1, n - 1):
        u = (float(times[i]) - t0) / h
        h00, h01, h10, h11 = hermite_basis(u)
        r = float(values[i]) - (h00 * y0 + h01 * y1)
        s_aa += h10 * h10
        s_ab += h10 * h11
        s_bb += h11 * h11
        s_ar += h10 * r
        s_br += h11 * r

    det = s_aa * s_bb - s_ab * s_ab
    if abs(det) < 1e-12:
        return secant, secant

    v0 = (s_bb * s_ar - s_ab * s_br) / det
    v1 = (s_aa * s_br - s_ab * s_ar) / det
    m0 = v0 / h
    m1 = v1 / h

    # Clamp extreme overshoot so tangents remain well-behaved in Graph Editor
    limit = min(max(max_local_slope * slope_limit_factor, 1e-4), 60.0)
    m0 = max(-limit, min(limit, m0))
    m1 = max(-limit, min(limit, m1))
    return m0, m1


def fit_curve_tangents(
    all_times: Sequence[float],
    all_values: Sequence[float],
    key_indices: Sequence[int],
    unify_slope_tol: float = 0.15,
) -> List[Tuple[float, float, bool]]:
    """
    Fit (in_slope, out_slope, lock_tangents) for each key in key_indices.

    If incoming and outgoing slopes at an interior key agree closely (relative
    or absolute difference within unify_slope_tol), lock_tangents is True and
    both slopes are unified to their weighted average so Graph Editor handles
    stay clean and animator-friendly.
    """
    num_keys = len(key_indices)
    if num_keys == 0:
        return []
    if num_keys == 1:
        return [(0.0, 0.0, True)]

    span_out: List[float] = [0.0] * num_keys
    span_in: List[float] = [0.0] * num_keys

    for k in range(num_keys - 1):
        i0 = key_indices[k]
        i1 = key_indices[k + 1]
        m0, m1 = fit_span_slopes(all_times[i0 : i1 + 1], all_values[i0 : i1 + 1])
        span_out[k] = m0
        span_in[k + 1] = m1

    # Endpoints mirror their single active side
    span_in[0] = span_out[0]
    span_out[-1] = span_in[-1]

    result: List[Tuple[float, float, bool]] = []
    for k in range(num_keys):
        mi = span_in[k]
        mo = span_out[k]
        if k == 0 or k == num_keys - 1:
            result.append((mi, mo, True))
            continue

        scale = max(abs(mi), abs(mo), 1.0)
        if abs(mi - mo) <= max(unify_slope_tol, 0.06 * scale):
            avg = 0.5 * (mi + mo)
            result.append((avg, avg, True))
        else:
            result.append((mi, mo, False))
    return result


def evaluate_fitted_curve(
    all_times: Sequence[float],
    all_values: Sequence[float],
    key_indices: Sequence[int],
    tangents: Sequence[Tuple[float, float, bool]],
) -> List[float]:
    """Evaluate fitted piecewise cubic Hermite curve at every time in all_times."""
    n = len(all_times)
    if n == 0 or not key_indices:
        return []
    out = [0.0] * n
    num_keys = len(key_indices)

    if num_keys == 1:
        v = float(all_values[key_indices[0]])
        return [v] * n

    for k in range(num_keys - 1):
        i0 = key_indices[k]
        i1 = key_indices[k + 1]
        t0 = float(all_times[i0])
        t1 = float(all_times[i1])
        y0 = float(all_values[i0])
        y1 = float(all_values[i1])
        m0 = tangents[k][1]
        m1 = tangents[k + 1][0]
        for i in range(i0, i1 + 1):
            out[i] = eval_hermite(float(all_times[i]), t0, t1, y0, y1, m0, m1)
    return out


def detect_channel_seeds(
    all_times: Sequence[float],
    channels: Dict[str, Sequence[float]],
    angle_tol: float = 0.5,
    min_gap: int = 2,
) -> List[int]:
    """
    Detect sparse structural seed indices (endpoints + prominent extrema/corners)
    for dense (e.g. mocap or pre-baked) source animations.
    """
    n = len(all_times)
    if n <= 2:
        return list(range(n))

    seeds = {0, n - 1}
    scored: List[Tuple[float, int]] = []

    for values in channels.values():
        if len(values) != n:
            continue
        for i in range(1, n - 1):
            dt0 = float(all_times[i]) - float(all_times[i - 1])
            dt1 = float(all_times[i + 1]) - float(all_times[i])
            if dt0 <= 1e-9 or dt1 <= 1e-9:
                continue
            d0 = (float(values[i]) - float(values[i - 1])) / dt0
            d1 = (float(values[i + 1]) - float(values[i])) / dt1
            # Sign change (local extremum) or strong acceleration corner
            accel = abs(d1 - d0)
            is_extremum = (d0 * d1) < 0.0 and (abs(d0) > angle_tol * 0.2 or abs(d1) > angle_tol * 0.2)
            if is_extremum and accel > angle_tol * 0.5:
                scored.append((accel, i))

    # Greedily keep prominent extrema respecting min_gap
    scored.sort(key=lambda item: item[0], reverse=True)
    for _, idx in scored:
        if all(abs(idx - s) >= min_gap for s in seeds):
            seeds.add(idx)

    return sorted(seeds)


def refine_keyframes_adaptive(
    all_times: Sequence[float],
    channels: Dict[str, Sequence[float]],
    initial_key_indices: Sequence[int],
    channel_tols: Dict[str, float],
    max_extra_keys: int | None = None,
    external_error_fn: Callable[[Sequence[int], Dict[str, List[Tuple[float, float, bool]]]], Sequence[float]] | None = None,
    external_tol: float = 1.0,
) -> Tuple[List[int], Dict[str, List[Tuple[float, float, bool]]]]:
    """
    Adaptively refine a sparse keyframe set until both per-channel curve error
    and optional external 3D limb error are below tolerance.

    Never inserts frames inside spans that are already within tolerance.
    When a span exceeds tolerance, inserts ONLY the single worst-error frame
    inside that span (recursive subdivision / Douglas-Peucker style).

    Args:
        all_times: Sorted sample times.
        channels: Mapping channel_name -> sequence of values at all_times.
        initial_key_indices: Seed key indices (always includes 0 and len-1).
        channel_tols: Error tolerance per channel.
        max_extra_keys: Optional hard cap on added keys beyond initial_key_indices.
        external_error_fn: Optional callback (key_indices, tangents_by_chan) ->
            per-frame normalized error array (>= 0; > external_tol triggers split).
        external_tol: Threshold for external_error_fn.

    Returns:
        (final_key_indices, tangents_by_channel)
    """
    n = len(all_times)
    if n == 0:
        return [], {}
    if n == 1:
        keys = [0]
        tangs = {name: [(0.0, 0.0, True)] for name in channels}
        return keys, tangs

    key_set = set(int(i) for i in initial_key_indices if 0 <= int(i) < n)
    key_set.add(0)
    key_set.add(n - 1)
    initial_count = len(key_set)

    while True:
        keys = sorted(key_set)
        tangents_by_chan: Dict[str, List[Tuple[float, float, bool]]] = {}
        eval_by_chan: Dict[str, List[float]] = {}

        for name, vals in channels.items():
            tangs = fit_curve_tangents(all_times, vals, keys)
            tangents_by_chan[name] = tangs
            eval_by_chan[name] = evaluate_fitted_curve(all_times, vals, keys, tangs)

        # Normalized per-frame error from channels
        frame_err = [0.0] * n
        for name, vals in channels.items():
            tol = max(float(channel_tols.get(name, 0.5)), 1e-6)
            pred = eval_by_chan[name]
            for i in range(n):
                e = abs(float(vals[i]) - pred[i]) / tol
                if e > frame_err[i]:
                    frame_err[i] = e

        # Optional real 3D evaluation error (world pos + rot in Maya)
        if external_error_fn is not None:
            ext_errs = external_error_fn(keys, tangents_by_chan)
            inv_ext = 1.0 / max(float(external_tol), 1e-6)
            for i in range(min(n, len(ext_errs))):
                e = float(ext_errs[i]) * inv_ext
                if e > frame_err[i]:
                    frame_err[i] = e

        # For each span exceeding tolerance (> 1.0), find its single worst interior frame
        new_candidates: List[Tuple[float, int]] = []
        for k in range(len(keys) - 1):
            i0 = keys[k]
            i1 = keys[k + 1]
            if i1 - i0 <= 1:
                continue
            worst_err = 0.0
            worst_idx = -1
            for i in range(i0 + 1, i1):
                if frame_err[i] > worst_err:
                    worst_err = frame_err[i]
                    worst_idx = i
            if worst_err > 1.0 and worst_idx != -1:
                new_candidates.append((worst_err, worst_idx))

        if not new_candidates:
            return keys, tangents_by_chan

        # Respect optional cap on added frames
        if max_extra_keys is not None:
            remaining = (initial_count + max_extra_keys) - len(key_set)
            if remaining <= 0:
                return keys, tangents_by_chan
            new_candidates.sort(key=lambda item: item[0], reverse=True)
            new_candidates = new_candidates[:remaining]

        added = False
        for _, idx in new_candidates:
            if idx not in key_set:
                key_set.add(idx)
                added = True

        if not added:
            return keys, tangents_by_chan


def prune_redundant_keyframes(
    all_times: Sequence[float],
    channels: Dict[str, Sequence[float]],
    key_indices: Sequence[int],
    channel_tols: Dict[str, float],
    protected_indices: Sequence[int] | None = None,
    external_error_fn: Callable[[Sequence[int], Dict[str, List[Tuple[float, float, bool]]]], Sequence[float]] | None = None,
    external_tol: float = 1.0,
) -> Tuple[List[int], Dict[str, List[Tuple[float, float, bool]]]]:
    """
    Remove unnecessary interior keyframes that can be dropped without exceeding
    either channel tolerances or optional external 3D limb tolerances.
    Never removes endpoints or protected_indices.
    """
    n = len(all_times)
    keys = sorted(set(int(i) for i in key_indices if 0 <= int(i) < n))
    if len(keys) <= 2:
        tangs = {name: fit_curve_tangents(all_times, vals, keys) for name, vals in channels.items()}
        return keys, tangs

    protected = set(int(i) for i in (protected_indices or ()))
    protected.add(keys[0])
    protected.add(keys[-1])

    changed = True
    while changed and len(keys) > 2:
        changed = False
        idx_pos = 1
        while idx_pos < len(keys) - 1:
            candidate = keys[idx_pos]
            if candidate in protected:
                idx_pos += 1
                continue

            trial_keys = keys[:idx_pos] + keys[idx_pos + 1 :]
            # Fast 1D check using full tangent fitter (accounts for tangent unification & clamping)
            trial_tangs: Dict[str, List[Tuple[float, float, bool]]] = {}
            can_drop = True
            for name, vals in channels.items():
                tol = max(float(channel_tols.get(name, 0.5)), 1e-6)
                tangs = fit_curve_tangents(all_times, vals, trial_keys)
                trial_tangs[name] = tangs
                # Only need to evaluate across affected neighbor spans
                span_start = keys[max(0, idx_pos - 2)]
                span_end = keys[min(len(keys) - 1, idx_pos + 2)]
                pred = evaluate_fitted_curve(all_times, vals, trial_keys, tangs)
                for i in range(span_start, span_end + 1):
                    if abs(float(vals[i]) - pred[i]) > tol:
                        can_drop = False
                        break
                if not can_drop:
                    break

            # If 1D passes and 3D verifier is supplied, verify real 3D Maya error too!
            if can_drop and external_error_fn is not None:
                ext_errs = external_error_fn(trial_keys, trial_tangs)
                if any(float(e) > external_tol for e in ext_errs):
                    can_drop = False

            if can_drop:
                keys = trial_keys
                changed = True
            else:
                idx_pos += 1

    tangents_by_chan = {name: fit_curve_tangents(all_times, vals, keys) for name, vals in channels.items()}
    return keys, tangents_by_chan


def unwrap_angle_deg(angle: float, reference: float) -> float:
    """Shift angle by multiples of 360 deg to be closest to reference."""
    diff = (angle - reference + 180.0) % 360.0 - 180.0
    return reference + diff
