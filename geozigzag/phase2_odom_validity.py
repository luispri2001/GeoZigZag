"""Odometry validity analysis and temporal segmentation for Phase 2 surveys.

Pure numpy; no ROS imports. Works on already-extracted odometry arrays so it can be
unit-tested and reused. Nothing here uses motion commands as ground truth: validity
comes from (a) physically implausible kinematics of a source on its own,
(b) discontinuities/absence of data, and (c) cross-source consistency of displacement
and heading change over short windows (origin-independent, since each odometry has its
own origin).

Segments never bridge a discontinuity: independent intervals need an explicitly
validated spatial transform before they may be merged, which this module does not do.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

DEFAULT_PARAMS: dict[str, float] = {
    # Kinematic plausibility of a single source (configurable assumption for a ground
    # robot; deliberately well above commanded speeds so it flags only gross failures).
    "max_speed_mps": 1.5,
    "max_yaw_rate_deg_s": 180.0,
    "window_s": 1.0,
    "max_position_step_m": 0.5,       # single-sample jump (when dt is within bridge limit)
    # Data continuity.
    "max_bridge_gap_s": 5.0,          # longer gaps are hard boundaries, never bridged
    # Cross-source consistency over `window_s` windows.
    "consistency_speed_tol_mps": 0.3,
    "consistency_yaw_tol_deg": 15.0,
    "invalid_margin_s": 1.0,          # dilation around invalid grid cells
    "grid_step_s": 0.25,
    "min_segment_s": 10.0,
}


@dataclass
class Source:
    name: str
    t: np.ndarray        # seconds, strictly non-decreasing
    xy: np.ndarray       # (N, 2)
    yaw: np.ndarray      # radians, unwrapped internally


def _prepare(source: Source) -> Source:
    order = np.argsort(source.t, kind="stable")
    return Source(source.name, np.asarray(source.t, float)[order], np.asarray(source.xy, float)[order],
                  np.unwrap(np.asarray(source.yaw, float)[order]))


def windowed_motion(source: Source, grid: np.ndarray, window_s: float):
    """Speed (m/s) and |heading change| (deg) over [g-window, g] using samples at/before each grid time.

    NaN where the source has no sample close to both window ends.
    """
    t, xy, yaw = source.t, source.xy, source.yaw
    speed = np.full(grid.shape, np.nan)
    dyaw = np.full(grid.shape, np.nan)
    tol = 0.5 * window_s
    for k, g in enumerate(grid):
        i = np.searchsorted(t, g, side="right") - 1
        j = np.searchsorted(t, g - window_s, side="right") - 1
        if i < 0 or j < 0 or g - t[i] > tol or (g - window_s) - t[j] > tol:
            continue
        dt = t[i] - t[j]
        if dt < 0.5 * window_s:
            continue
        speed[k] = float(np.hypot(*(xy[i] - xy[j])) / dt)
        dyaw[k] = float(abs(np.degrees(yaw[i] - yaw[j])))
    return speed, dyaw


def _hard_boundaries(source: Source, params) -> list[dict[str, Any]]:
    out = []
    t, xy = source.t, source.xy
    dt = np.diff(t)
    step = np.hypot(*np.diff(xy, axis=0).T) if len(t) > 1 else np.array([])
    for k in np.where(dt > params["max_bridge_gap_s"])[0]:
        out.append({"t_s": float(t[k + 1]), "kind": "data_gap_not_bridged", "gap_s": float(dt[k]),
                    "position_step_m": float(step[k]), "gap_start_s": float(t[k])})
    for k in np.where((dt <= params["max_bridge_gap_s"]) & (step > params["max_position_step_m"] + 1.0 * np.maximum(dt, 0) * params["max_speed_mps"]))[0]:
        out.append({"t_s": float(t[k + 1]), "kind": "position_jump", "dt_s": float(dt[k]),
                    "position_step_m": float(step[k])})
    return sorted(out, key=lambda item: item["t_s"])


def analyze_sources(sources: list[Source], params: dict[str, float] | None = None, *, t_min=None, t_max=None):
    p = {**DEFAULT_PARAMS, **(params or {})}
    srcs = [_prepare(s) for s in sources]
    lo = min(s.t[0] for s in srcs) if t_min is None else t_min
    hi = max(s.t[-1] for s in srcs) if t_max is None else t_max
    grid = np.arange(lo, hi + 1e-9, p["grid_step_s"])
    motion = {s.name: windowed_motion(s, grid, p["window_s"]) for s in srcs}
    boundaries = {s.name: _hard_boundaries(s, p) for s in srcs}

    reasons: dict[str, list[set[str]]] = {s.name: [set() for _ in grid] for s in srcs}
    has_data = {s.name: np.zeros(grid.shape, bool) for s in srcs}
    for s in srcs:
        idx = np.searchsorted(s.t, grid, side="right") - 1
        near_prev = (idx >= 0) & (grid - s.t[np.clip(idx, 0, None)] <= p["max_bridge_gap_s"])
        nxt = np.clip(idx + 1, 0, len(s.t) - 1)
        near_next = ((idx == len(s.t) - 1) & (grid == s.t[-1])) | (
            (idx + 1 < len(s.t)) & (s.t[nxt] - grid <= p["max_bridge_gap_s"])
        )
        has_data[s.name] = (grid >= s.t[0]) & (grid <= s.t[-1]) & near_prev & near_next
        for k in np.where(~has_data[s.name])[0]:
            reasons[s.name][k].add("no_data")

    # (a) single-source kinematic plausibility
    for s in srcs:
        speed, dyaw = motion[s.name]
        for k in range(len(grid)):
            if speed[k] > p["max_speed_mps"]:
                reasons[s.name][k].add("implausible_speed")
            if dyaw[k] > p["max_yaw_rate_deg_s"] * p["window_s"]:
                reasons[s.name][k].add("implausible_yaw_rate")
        for b in boundaries[s.name]:
            if b["kind"] == "position_jump":
                lo_k = int(np.searchsorted(grid, b["t_s"] - p["window_s"]))
                hi_k = int(np.searchsorted(grid, b["t_s"] + p["window_s"]))
                for k in range(lo_k, min(hi_k, len(grid))):
                    reasons[s.name][k].add("position_jump")

    # (b) cross-source consistency with adjudication by a third source
    names = [s.name for s in srcs]
    for k in range(len(grid)):
        avail = [n for n in names if np.isfinite(motion[n][0][k]) and has_data[n][k]]
        if len(avail) < 2:
            continue

        def consistent(a, b):
            return (abs(motion[a][0][k] - motion[b][0][k]) <= p["consistency_speed_tol_mps"]
                    and abs(motion[a][1][k] - motion[b][1][k]) <= p["consistency_yaw_tol_deg"])

        agree = {n: [m for m in avail if m != n and consistent(n, m)] for n in avail}
        if all(len(agree[n]) == len(avail) - 1 for n in avail):
            continue
        if len(avail) == 2:
            for n in avail:
                reasons[n][k].add("inconsistent_unadjudicated")
        else:
            # majority: a source consistent with at least one other is kept only if it belongs
            # to the largest mutually-consistent group.
            best = max(avail, key=lambda n: len(agree[n]))
            group = {best, *agree[best]}
            if len(group) == 1:
                for n in avail:
                    reasons[n][k].add("inconsistent_unadjudicated")
            else:
                for n in avail:
                    if n not in group:
                        reasons[n][k].add("inconsistent_with_majority")

    dil = int(round(p["invalid_margin_s"] / p["grid_step_s"]))
    valid: dict[str, np.ndarray] = {}
    for n in names:
        # soft gaps (<= bridge limit) do not invalidate; "no_data" does
        bad = np.array([bool(r) for r in reasons[n]])
        grown = bad.copy()
        for shift in range(1, dil + 1):
            grown[shift:] |= bad[:-shift]
            grown[:-shift] |= bad[shift:]
        for k in np.where(grown & ~bad)[0]:
            reasons[n][k].add("margin")
        valid[n] = ~grown

    return {
        "params": p,
        "grid": grid,
        "motion": motion,
        "reasons": reasons,
        "valid": valid,
        "boundaries": boundaries,
        "sources": {s.name: s for s in srcs},
    }


def _runs(mask: np.ndarray, grid: np.ndarray, step: float):
    runs, start = [], None
    for k, flag in enumerate(mask):
        if flag and start is None:
            start = k
        if (not flag or k == len(mask) - 1) and start is not None:
            end = k if flag and k == len(mask) - 1 else k - 1
            runs.append((float(grid[start]), float(grid[end])))
            start = None
    return runs


def summarize(result, *, image_stamps_s: np.ndarray | None = None, t_origin: float = 0.0):
    grid, p = result["grid"], result["params"]
    out: dict[str, Any] = {"params": p, "t_origin_s": t_origin, "sources": {}, "segments": []}
    for n, valid in result["valid"].items():
        runs = _runs(valid, grid, p["grid_step_s"])
        invalid = []
        bad = ~valid
        for a, b in _runs(bad, grid, p["grid_step_s"]):
            ks = np.where((grid >= a) & (grid <= b))[0]
            tally: dict[str, int] = {}
            for k in ks:
                for r in result["reasons"][n][k]:
                    tally[r] = tally.get(r, 0) + 1
            invalid.append({"start_s": a - t_origin, "end_s": b - t_origin,
                            "reasons": dict(sorted(tally.items(), key=lambda kv: -kv[1]))})
        src = result["sources"][n]
        out["sources"][n] = {
            "sample_count": int(len(src.t)),
            "first_s": float(src.t[0] - t_origin), "last_s": float(src.t[-1] - t_origin),
            "valid_intervals_s": [[a - t_origin, b - t_origin] for a, b in runs],
            "invalid_intervals": invalid,
            "hard_boundaries": [{**b, "t_s": b["t_s"] - t_origin,
                                 **({"gap_start_s": b["gap_start_s"] - t_origin} if "gap_start_s" in b else {})}
                                for b in result["boundaries"][n]],
        }
    # common support: all sources valid; independent segments, split at any boundary of any source
    allvalid = np.logical_and.reduce(list(result["valid"].values()))
    cuts = sorted(b["t_s"] for bs in result["boundaries"].values() for b in bs)
    for a, b in _runs(allvalid, grid, p["grid_step_s"]):
        pieces, lo_t = [], a
        for c in cuts:
            if lo_t < c <= b:
                pieces.append((lo_t, c - p["grid_step_s"]))
                lo_t = c
        pieces.append((lo_t, b))
        for pa, pb in pieces:
            if pb - pa >= p["min_segment_s"]:
                seg = {"start_s": pa - t_origin, "end_s": pb - t_origin, "duration_s": pb - pa,
                       "start_abs_s": pa, "end_abs_s": pb}
                if image_stamps_s is not None:
                    seg["image_frames"] = int(((image_stamps_s >= pa) & (image_stamps_s <= pb)).sum())
                out["segments"].append(seg)
    out["segments"].sort(key=lambda s: s["start_s"])
    for i, seg in enumerate(out["segments"]):
        seg["segment_id"] = i
    return out
