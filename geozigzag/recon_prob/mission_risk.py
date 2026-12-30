"""Experimental Level-1 geometric risk for a supplied mission polyline.

All coordinates are metres in a fixed (u, q) field basis. The covariance order
is [heading (rad), q_0, ..., q_K-1], with row intercepts at u_ref_m.
No physical safety or calibration claim is made by this model.
"""
from dataclasses import dataclass
from math import erf, sqrt
from typing import Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class RiskGeometry:
    theta_rad: float
    u_ref_m: float
    row_y_m: np.ndarray
    cov_theta_y: np.ndarray
    end_grids_m: Tuple[np.ndarray, ...]
    end_probs: Tuple[np.ndarray, ...]
    end_tail_probs: np.ndarray
    start_grids_m: Optional[Tuple[np.ndarray, ...]] = None
    start_probs: Optional[Tuple[np.ndarray, ...]] = None
    start_tail_probs: Optional[np.ndarray] = None
    outer_omission_prob: float = 0.0


@dataclass(frozen=True)
class MissionGeometry:
    path_xy_m: np.ndarray
    segment_kinds: Tuple[str, ...]
    aisle_pairs: Tuple[Optional[int], ...]
    # Probability supplied by an independent evidence evaluator that the
    # actual path intersects unknown space. None means unavailable.
    unknown_exposure_prob: Optional[float] = None
    # Permitted centerline envelope, already inset for the effective radius.
    bounds_uv_m: Optional[Tuple[float, float, float, float]] = None
    open_headland_verified: bool = False


@dataclass(frozen=True)
class RiskConfig:
    body_radius_m: float = 0.278
    stem_radius_m: float = 0.018
    tracking_margin_m: float = 0.08
    geo_margin_m: float = 0.0
    clearance_m: float = 0.05
    min_coverage: float = 0.95
    # Hypothesis, not calibrated. Common Gaussian copula for endpoint ranks.
    endpoint_rho: float = 0.70
    alpha_plan: float = 0.05
    alpha_part: float = 0.02


@dataclass(frozen=True)
class MissionRiskReport:
    p_fail_joint_mc: float
    p_fail_analytical_sum: float
    per_aisle_fail_prob: Tuple[float, ...]
    per_row_early_turn_prob: Tuple[float, ...]
    hazard_prob_mc: dict
    mc_standard_error: float
    mc_interval_95: Tuple[float, float]
    cvar95_shortfall_m: float
    n_mc: int
    seed: int
    evidence_complete: bool
    conditional_geometry_mc: float


def _prob(x):
    x = float(x)
    if not np.isfinite(x) or not 0 <= x <= 1:
        raise ValueError("Probability must be finite and in [0, 1]")
    return x


def _normal_cdf(x):
    a = np.asarray(x, dtype=float)
    return np.array([0.5 * (1 + erf(float(v) / sqrt(2))) for v in a.flat]).reshape(a.shape)


def _negative_probability(mean, variance):
    if variance < 1e-20:
        return float(mean < 0)
    return float(_normal_cdf(-mean / sqrt(variance)))


def _endpoint_data(grids, probs, tails, k, descending=False):
    if grids is None or probs is None or tails is None:
        return None
    tails = np.asarray(tails, dtype=float)
    if len(grids) != k or len(probs) != k or tails.shape != (k,):
        raise ValueError("Endpoint arrays must have one entry per row")
    out = []
    for grid, p, tail in zip(grids, probs, tails):
        grid, p = np.asarray(grid, float), np.asarray(p, float)
        _prob(tail)
        if (grid.ndim != 1 or grid.size == 0 or p.shape != grid.shape
                or not np.all(np.isfinite(grid)) or not np.all(np.isfinite(p))
                or np.any(p < 0) or not np.isclose(p.sum() + tail, 1.0, atol=1e-8, rtol=0)):
            raise ValueError("Invalid endpoint distribution")
        if np.any(np.diff(grid) <= 0):
            raise ValueError("Endpoint grid must be increasing")
        out.append((grid, p, float(tail)))
    return out


def _validate(b, m, c):
    y = np.asarray(b.row_y_m, float)
    cov = np.asarray(b.cov_theta_y, float)
    path = np.asarray(m.path_xy_m, float)
    if y.ndim != 1 or y.size < 2 or not np.all(np.isfinite(y)) or np.any(np.diff(y) <= 0):
        raise ValueError("At least two strictly ordered finite rows required")
    if (cov.shape != (len(y)+1, len(y)+1) or not np.all(np.isfinite(cov))
            or not np.allclose(cov, cov.T, atol=1e-10)
            or np.linalg.eigvalsh(cov).min() < -1e-10):
        raise ValueError("Joint heading/row covariance must be symmetric PSD")
    if (path.ndim != 2 or path.shape[1] != 2 or len(path) < 2
            or not np.all(np.isfinite(path)) or len(m.segment_kinds) != len(path)-1
            or len(m.aisle_pairs) != len(path)-1):
        raise ValueError("Invalid path or segment metadata")
    if not np.isfinite(b.theta_rad) or abs(b.theta_rad) >= np.pi/3 or not np.isfinite(b.u_ref_m):
        raise ValueError("Invalid field heading or reference")
    for kind, j in zip(m.segment_kinds, m.aisle_pairs):
        if kind == "aisle":
            if not isinstance(j, (int, np.integer)) or not 0 <= j < len(y)-1:
                raise ValueError("Aisle segment needs adjacent row index")
        elif kind not in ("headland_start", "headland_end") or j is not None:
            raise ValueError("Invalid segment kind or headland aisle index")
    for v in (c.body_radius_m, c.stem_radius_m, c.tracking_margin_m, c.geo_margin_m, c.clearance_m):
        if not np.isfinite(v) or v < 0:
            raise ValueError("Margins must be finite and nonnegative")
    if not 0 <= c.endpoint_rho <= 1 or not 0 < c.min_coverage <= 1:
        raise ValueError("Invalid risk configuration")
    _prob(c.alpha_plan)
    _prob(c.alpha_part)
    _prob(b.outer_omission_prob)
    if m.unknown_exposure_prob is not None:
        _prob(m.unknown_exposure_prob)
    if m.bounds_uv_m is not None:
        bounds = np.asarray(m.bounds_uv_m, float)
        if (bounds.shape != (4,) or not np.all(np.isfinite(bounds))
                or bounds[0] > bounds[1] or bounds[2] > bounds[3]):
            raise ValueError("Invalid centerline bounds")
    ends = _endpoint_data(b.end_grids_m, b.end_probs, b.end_tail_probs, len(y))
    if ends is None:
        raise ValueError("Far endpoint distributions are required")
    starts = _endpoint_data(b.start_grids_m, b.start_probs, b.start_tail_probs, len(y), True)
    if starts is None and any(x is not None for x in
                              (b.start_grids_m, b.start_probs, b.start_tail_probs)):
        raise ValueError("Provide all near endpoint arrays or none")
    return y, cov, path, ends, starts


def _wall(y, theta, u_ref, point, row, side):
    # Signed perpendicular clearance and first-order Jacobian.
    u, q = point
    ct, st = np.cos(theta), np.sin(theta)
    val = side * (ct * (q-y[row]) - st * (u-u_ref))
    jac = np.zeros(len(y)+1)
    jac[0] = side * (-st * (q-y[row]) - ct * (u-u_ref))
    jac[row+1] = -side * ct
    return val, jac


def _intervals(path, kinds, pairs, k):
    by_aisle = [[] for _ in range(k-1)]
    for i, (kind, j) in enumerate(zip(kinds, pairs)):
        if kind == "aisle":
            by_aisle[j].append(tuple(sorted((path[i, 0], path[i+1, 0]))))
    for j in range(k-1):
        merged = []
        for lo, hi in sorted(by_aisle[j]):
            if merged and lo <= merged[-1][1] + 1e-10:
                merged[-1] = (merged[-1][0], max(hi, merged[-1][1]))
            else:
                merged.append((lo, hi))
        by_aisle[j] = merged
    return by_aisle


def _hull(points):
    # A linearized wall distance is affine in the path point. Only the
    # convex hull vertices can attain its minimum on a straight segment.
    points = sorted(set(map(tuple, points)))
    if len(points) <= 2:
        return points
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
    def half(seq):
        out = []
        for pt in seq:
            while len(out) >= 2 and cross(out[-2], out[-1], pt) <= 0:
                out.pop()
            out.append(pt)
        return out
    return half(points)[:-1] + half(reversed(points))[:-1]


def _cdf_event(data, predicate):
    grid, p, tail = data
    # Unknown tail location is treated as hazardous for any endpoint test.
    return float(p[predicate(grid)].sum() + tail)


def _sample_endpoint(data, uniforms, sign):
    grid, p, tail = data
    if sign < 0:
        # The open near tail is below the grid in numerical order.
        idx = np.searchsorted(tail + np.cumsum(p), uniforms, side="right")
        vals = np.full(len(idx), -np.inf)
        mask = (uniforms >= tail) & (idx < len(grid))
    else:
        idx = np.searchsorted(np.cumsum(p), uniforms, side="right")
        vals = np.full(len(idx), np.inf)
        mask = idx < len(grid)
    vals[mask] = grid[idx[mask]]
    return vals


def _wilson(hits, n):
    z = 1.959963984540054
    p = hits / n
    den = 1 + z*z/n
    center = (p + z*z/(2*n))/den
    half = z*sqrt(p*(1-p)/n + z*z/(4*n*n))/den
    return max(0., center-half), min(1., center+half)


def analytical_bound(belief, mission, *, config=RiskConfig()):
    """Marginal union bound without sampling or any claim of independence."""
    return _evaluate(belief, mission, config, 0, 0)


def evaluate_mission_risk(belief, mission, *, config=RiskConfig(), n_mc=800, seed=42):
    if not isinstance(n_mc, (int, np.integer)) or n_mc < 2:
        raise ValueError("At least two Monte Carlo draws required")
    return _evaluate(belief, mission, config, n_mc, seed)


def _evaluate(belief, mission, config, n_mc, seed):
    """Evaluate the supplied polyline, using a first-order joint Gaussian field.

    Headland segments are conservatively checked against every row's end.
    Unknown tails are hazardous. Missing near-end or unknown-space evidence
    makes the report incomplete and contributes unit risk.
    """
    y, cov, path, ends, starts = _validate(belief, mission, config)
    k = len(y)
    c = config
    radius = c.body_radius_m + c.stem_radius_m + c.tracking_margin_m + c.geo_margin_m + c.clearance_m
    rng = np.random.default_rng(seed)
    # Eigen decomposition supports singular but valid covariances.
    eig, vec = np.linalg.eigh(cov)
    perturb = rng.standard_normal((n_mc, k+1)) @ (vec * np.sqrt(np.maximum(eig, 0))).T
    # Linearized distances are used identically in analytic and MC models.
    hazards = {name: np.zeros(n_mc, dtype=bool) for name in
               ("aisle_intersection", "aisle_clearance", "narrow_aisle", "early_turn", "coverage",
                "boundary", "unknown", "omission")}
    severity = np.zeros(n_mc)
    aisle_p = np.zeros(k-1)
    aisle_samples = np.zeros((k-1, n_mc), dtype=bool)
    narrow_p = []
    for j in range(k-1):
        ct = np.cos(belief.theta_rad)
        mu = (y[j+1]-y[j])*ct - 2*radius
        jac = np.zeros(k+1)
        jac[0] = -(y[j+1]-y[j])*np.sin(belief.theta_rad)
        jac[j+1], jac[j+2] = -ct, ct
        narrow_p.append(_negative_probability(mu, float(jac @ cov @ jac)))
        hazards["narrow_aisle"] |= mu + perturb @ jac < 0
    for j in range(k-1):
        points = [path[t] for i, (kind, pair) in enumerate(zip(mission.segment_kinds, mission.aisle_pairs))
                  if kind == "aisle" and pair == j for t in (i, i+1)]
        for point in _hull(points):
            for row, side in ((j, 1), (j+1, -1)):
                val, jac = _wall(y, belief.theta_rad, belief.u_ref_m, point, row, side)
                mu = val-radius
                p = _negative_probability(mu, float(jac @ cov @ jac))
                aisle_p[j] = min(1., aisle_p[j]+p)
                gaps = mu + perturb @ jac
                aisle_samples[j] |= gaps < 0
                hazards["aisle_intersection"] |= gaps < -c.clearance_m
                severity = np.maximum(severity, -gaps)
    hazards["aisle_clearance"] = aisle_samples.any(axis=0)
    far_cut, near_cut = None, None
    far_idx = [i for i, kind in enumerate(mission.segment_kinds) if kind == "headland_end"]
    near_idx = [i for i, kind in enumerate(mission.segment_kinds) if kind == "headland_start"]
    if far_idx:
        far_cut = min(min(path[i, 0], path[i+1, 0]) for i in far_idx) - radius
    if near_idx:
        near_cut = max(max(path[i, 0], path[i+1, 0]) for i in near_idx) + radius
    # Correlated endpoint ranks, independent of transverse error. Rank coupling
    # is a sensitivity assumption, not an estimated posterior dependence.
    shared = rng.standard_normal((n_mc, 1))
    z = sqrt(c.endpoint_rho)*shared + sqrt(1-c.endpoint_rho)*rng.standard_normal((n_mc, k))
    uniforms = _normal_cdf(z)
    end_draws = np.column_stack([_sample_endpoint(ends[j], uniforms[:, j], 1) for j in range(k)])
    start_draws = None
    if starts is not None:
        # A longer row has an earlier start and a later end.
        start_draws = np.column_stack([_sample_endpoint(starts[j], 1-uniforms[:, j], -1)
                                       for j in range(k)])
    end_p = np.zeros(k)
    for j in range(k):
        if far_cut is not None:
            end_p[j] += _cdf_event(ends[j], lambda g: g > far_cut)
            hazards["early_turn"] |= end_draws[:, j] > far_cut
            severity = np.maximum(severity, end_draws[:, j]-far_cut)
        if near_cut is not None:
            if starts is None:
                end_p[j] = 1.
                hazards["early_turn"][:] = True
            else:
                end_p[j] = min(1., end_p[j]+_cdf_event(starts[j], lambda g: g < near_cut))
                hazards["early_turn"] |= start_draws[:, j] < near_cut
                severity = np.maximum(severity, near_cut-start_draws[:, j])
    intervals = _intervals(path, mission.segment_kinds, mission.aisle_pairs, k)
    for aisle in range(k-1):
        if start_draws is None:
            hazards["coverage"][:] = True
            break
        for j in (aisle, aisle+1):
            s, e = start_draws[:, j], end_draws[:, j]
            finite = np.isfinite(s) & np.isfinite(e) & (e > s)
            covered = np.zeros(n_mc)
            for lo, hi in intervals[aisle]:
                covered[finite] += np.maximum(0., np.minimum(e[finite], hi)-np.maximum(s[finite], lo))
            frac = np.zeros(n_mc)
            frac[finite] = covered[finite] / (e[finite]-s[finite])
            hazards["coverage"] |= frac < c.min_coverage
    conditional = float(np.logical_or.reduce(list(hazards.values())).mean()) if n_mc else None
    if mission.bounds_uv_m is None:
        hazards["boundary"][:] = mission.open_headland_verified is not True
    else:
        u0, u1, q0, q1 = mission.bounds_uv_m
        bad = np.any((path[:, 0] < u0) | (path[:, 0] > u1) |
                     (path[:, 1] < q0) | (path[:, 1] > q1))
        hazards["boundary"][:] = bad
    unknown = 1. if mission.unknown_exposure_prob is None else mission.unknown_exposure_prob
    hazards["unknown"] = rng.random(n_mc) < unknown
    hazards["omission"] = rng.random(n_mc) < belief.outer_omission_prob
    failed = np.logical_or.reduce(list(hazards.values()))
    # Integrate each row's coverage exactly over its uniform rank under
    # the specified opposite-rank coupling of near and far endpoints.
    # A union bound across rows remains valid for any between-row dependence.
    coverage_bound = 0.
    if starts is None:
        coverage_bound = 1.
    else:
        for aisle in range(k-1):
          for j in (aisle, aisle+1):
            sg, sp, st = starts[j]
            eg, ep, et = ends[j]
            cuts = np.unique(np.clip(np.r_[0., 1., 1.-(st+np.cumsum(sp)), 1.-st, np.cumsum(ep)], 0., 1.))
            weights = np.diff(cuts)
            ranks = (cuts[:-1] + cuts[1:]) / 2
            ss = _sample_endpoint(starts[j], 1-ranks, -1)
            ee = _sample_endpoint(ends[j], ranks, 1)
            valid = np.isfinite(ss) & np.isfinite(ee) & (ee > ss)
            frac = np.zeros(len(ranks))
            covered = np.zeros(len(ranks))
            for lo, hi in intervals[aisle]:
                covered[valid] += np.maximum(0., np.minimum(ee[valid], hi)-np.maximum(ss[valid], lo))
            frac[valid] = covered[valid] / (ee[valid]-ss[valid])
            coverage_bound += float(weights[frac < c.min_coverage].sum())
        coverage_bound = min(1., coverage_bound)
    boundary = float(mission.open_headland_verified is not True if mission.bounds_uv_m is None else bad)
    aisle_p = np.minimum(1., aisle_p + np.asarray(narrow_p))
    bound = min(1., float(aisle_p.sum() + end_p.sum() +
                           coverage_bound + boundary + unknown + belief.outer_omission_prob))
    if not n_mc:
        return bound
    p = float(failed.mean())
    # Infinite endpoint penetrations are unknown, not finite severity estimates.
    cvar = float("inf") if not np.all(np.isfinite(severity)) else float(np.sort(severity)[-max(1, int(np.ceil(.05*n_mc))):].mean())
    return MissionRiskReport(p, bound, tuple(aisle_p), tuple(end_p),
                             {k: float(v.mean()) for k, v in hazards.items()},
                             sqrt(p*(1-p)/n_mc), _wilson(int(failed.sum()), n_mc),
                             cvar, n_mc, seed,
                             starts is not None and mission.unknown_exposure_prob is not None
                             and (mission.bounds_uv_m is not None or mission.open_headland_verified is True), conditional)


def screen_mission(belief, mission, *, config=RiskConfig(), seed=42):
    """Escalate borderline diagnostic estimates with fresh independent draws.

    The reported Wilson intervals describe numerical precision only. The
    sequential screening procedure has no guaranteed simultaneous coverage.
    """
    report = evaluate_mission_risk(belief, mission, config=config, n_mc=1024, seed=seed)
    def overlaps(interval, threshold):
        return interval[0] <= threshold <= interval[1]
    if overlaps(report.mc_interval_95, config.alpha_plan) or any(
            overlaps(_wilson(round(p*report.n_mc), report.n_mc), config.alpha_part)
            for p in report.hazard_prob_mc.values()):
        report = evaluate_mission_risk(belief, mission, config=config, n_mc=4096, seed=seed+1)
    return report
