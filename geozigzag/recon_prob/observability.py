"""Experimental, sensor-only endpoint intervals and conditional survival model.

One acquisition yields one signed frontier and at most one continuous soil
witness. A support proxy can exist without an identifiable terminal point.
"""
from dataclasses import dataclass
import math
import numpy as np
from .longitudinal import LongitudinalConfig, _longest_band, _novelty, init_belief


@dataclass(frozen=True)
class Endpoint:
    support: float | None
    estimate: float | None
    low: float
    high: float
    tail: float | None
    reason: str
    ground: float
    terminal: float
    conflict: bool
    recovered: bool

    @property
    def identified(self):
        return self.estimate is not None


def witnesses(series, cfg):
    """Use physical u throughout the interface and signed u internally."""
    d = series[0].direction
    history, seen = [], set()
    for e in series:
        if e.direction != d or d not in (-1, 1) or e.row_id != series[0].row_id or e.frame_id != "survey":
            raise ValueError("Mixed rows, directions or frames")
        if e.view_id in seen:
            continue
        seen.add(e.view_id)
        if (not np.isfinite([*e.pose_xy_yaw, e.u_vis_min, e.u_vis_max, e.incidence_rad]).all()
                or e.u_vis_min > e.u_vis_max):
            raise ValueError("Invalid acquisition geometry")
        lo, hi = sorted((d*e.u_vis_min, d*e.u_vis_max))
        def visible(data):
            a = d*np.asarray(data, dtype=float)
            return a[(a >= lo) & (a <= hi)]
        crop = visible(e.u_crop_pts)
        soil = visible(e.u_ground_pts)
        if not len(crop):
            continue
        edge = float(crop.max())
        weight = _novelty(e.pose_xy_yaw, history, cfg)
        band = None
        if (e.ground_plane_residual_m is not None and
                0 <= e.ground_plane_residual_m <= cfg.max_ground_residual_m and
                abs(math.remainder(e.incidence_rad, math.pi)) <= cfg.max_incidence_rad):
            band = _longest_band(soil[soil > edge+.25], cfg)
        start = None
        if band is not None:
            span = float(band[-1]-band[0])
            if (span >= cfg.min_confirmation_span_m and
                    (span >= cfg.open_span_m or hi-band[-1] >= cfg.visibility_guard_m)):
                start = float(band[0])
        history.append(dict(view_id=e.view_id, pose=e.pose_xy_yaw, crop=edge,
                            ground_start=start, weight=weight))
    return history


def compare(series, cfg=LongitudinalConfig(), *, interval_only=False):
    """Return L1 and L2, preserving the same support and independent vetoes."""
    if not series:
        raise ValueError("Supply at least one acquisition")
    d = series[0].direction
    history = witnesses(series, cfg)
    if not history:
        missing = Endpoint(None, None, -math.inf, math.inf, None, "no_crop", 0., 0., False, False)
        return missing if interval_only else (missing, missing)
    edge = max(v["crop"] for v in history)
    terminal = [v for v in history if edge-v["crop"] <= cfg.max_ground_gap_m]
    nt = sum(v["weight"] for v in terminal)
    ground = [v for v in terminal if v["ground_start"] is not None
              and edge < v["ground_start"] <= edge+cfg.max_width_m and v["weight"] > 0]
    ng = sum(v["weight"] for v in ground)
    disputed = [v for v in history if v["ground_start"] is not None
                and edge > v["ground_start"] + cfg.contradiction_margin_m and v["weight"] > 0]
    # One disputed witness can be superseded only by diverse, subsequent
    # positive crop AND contiguous soil. Multiple independent conflicts veto.
    recovered = (len(disputed) == 1 and sum(v["weight"] for v in ground
                 if v["view_id"] > disputed[0]["view_id"]) >= cfg.min_ground_views)
    conflict = bool(disputed) and not recovered
    reason = ("conflict" if conflict else "outside_grid" if not cfg.u_min <= edge <= cfg.u_max
              else "no_strip" if not ground else "ground_diversity" if ng < cfg.min_ground_views
              else "terminal_diversity" if nt < cfg.min_terminal_views else "identified")
    def result(low, high, point, tail, state):
        return Endpoint(d*edge, d*point if state == "identified" else None,
                        low if d == 1 else -high, high if d == 1 else -low,
                        tail, state, float(ng), float(nt), conflict, recovered)
    if conflict:
        # Keep the diagnostic extreme but do not use a disputed crop as a
        # certain bound or pretend its conditional distribution is usable.
        unknown = result(-math.inf, math.inf, None, None, reason)
        return unknown if interval_only else (unknown, unknown)
    lower = edge-cfg.crop_margin_m
    upper = max(v["ground_start"] for v in ground) if reason == "identified" else math.inf
    if reason == "identified" and upper-lower > cfg.max_width_m:
        reason, upper = "wide", math.inf
    interval = result(lower, upper, edge, None, reason)
    if interval_only:
        return interval
    # Condition once on the observed frontier. A crop is a lower constraint,
    # never an independent Gaussian measurement of an end. Use each retained
    # strip once. Gaps without a verified strip have unit likelihood.
    prior = init_belief(series[0].row_id, cfg, d)
    grid = prior.grid_signed_m
    mass, tail = prior.probabilities()
    mass[grid < lower] = 0.
    if not conflict:
        for v in ground:
            strength = cfg.max_neg_llr*(1-cfg.p_ground_fp)*v["weight"]
            delta = np.maximum(0., grid-v["ground_start"])
            mass *= np.exp(strength*np.expm1(-delta/cfg.gap_decay_m))
            if v["ground_start"] <= grid[-1]:
                tail *= math.exp(strength*math.expm1(-(grid[-1]-v["ground_start"])/cfg.gap_decay_m))
    total = mass.sum()+tail
    tail = float(tail/total)
    cdf = np.cumsum(mass/total)
    def quantile(p):
        return float(grid[np.searchsorted(cdf, p)]) if p < 1-tail else math.inf
    low, point, high = map(quantile, (.025, .5, .975))
    if reason == "identified":
        if tail > cfg.max_tail:
            reason = "open_tail"
        elif not math.isfinite(high) or high-low > cfg.max_width_m:
            reason = "wide"
    return interval, result(low, high, point, tail, reason)


def extract(args, basis):
    """Reuse the unchanged adapter's verified soil, retain sparse crop support."""
    from .longitudinal import RowEvidence
    from .obs_adapter import adapt, rotate
    angle = basis["angle_rad"]
    offsets = basis["offsets_m"]
    rec = adapt(**args, basis_rad=angle, offsets_m=offsets)
    local = np.asarray(args["local"], float)
    keep = ((local[:, 0] > 0) & (np.linalg.norm(local[:, :2], axis=1) < args.get("depth_limit_m", 15.))
            & (local[:, 2] >= .05) & (local[:, 2] <= .36))
    u, q = rotate(np.asarray(args["points"], float)[keep, :2], -angle).T
    p = rec.pose
    observations = []
    for r in rec.row_summaries:
        crop = u[abs(q-offsets[r.row_id]) < .18]
        observations.append(RowEvidence(
            r.row_id, rec.view_id, (p.x_m, p.y_m, p.yaw_rad), crop, r.u_ground_pts,
            min(r.u_vis_min_m, float(crop.min())) if len(crop) else r.u_vis_min_m,
            max(r.u_vis_max_m, float(crop.max())) if len(crop) else r.u_vis_max_m,
            incidence_rad=rec.incidence_yaw_offset_rad,
            ground_plane_residual_m=rec.ground_plane_residual_m,
            possible_occlusion_bins=r.possible_occlusion_bins))
    return observations
