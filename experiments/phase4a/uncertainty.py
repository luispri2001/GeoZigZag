"""Conditional uncertainty diagnostics for archived Phase 3D views.

Fixed fit supplies angle and row association. Intervals describe conditional
view variation and omit common pose bias and association uncertainty.
"""
import argparse
import csv
import hashlib
import json
import math
import time
from pathlib import Path

import numpy as np
from experiments.phase3c.eval_phase3c import _enu_to_field, _world_spherical_origin
from geozigzag.geometry import ll_to_xy
from experiments.phase3d.endpoint_support import load_views, crop_indices


def balance(values, sides):
    """Equal weight to median observations from opposing sides."""
    values, sides = np.asarray(values), np.asarray(sides)
    if not len(values):
        return float("nan")
    left, right = values[sides == -1], values[sides == 1]
    if len(left) and len(right):
        return float((np.median(left) + np.median(right)) / 2)
    return float(np.median(values))


def bootstrap(values, sides, rng, draws=400):
    values, sides = np.asarray(values), np.asarray(sides)
    if len(values) < 2:
        return None
    samples = []
    for _ in range(draws):
        ix = rng.integers(0, len(values), len(values))
        samples.append(balance(values[ix], sides[ix]))
    return float(np.std(samples, ddof=1))


def block_bootstrap(values, sides, indices, rng, draws=400, block_size=3):
    """Resample chronological blocks of original views, retaining their members."""
    values, sides, indices = map(np.asarray, (values, sides, indices))
    groups = [np.flatnonzero(indices // block_size == k) for k in np.unique(indices // block_size)]
    if len(groups) < 2:
        return None
    samples = []
    for _ in range(draws):
        ix = np.concatenate([groups[k] for k in rng.integers(0, len(groups), len(groups))])
        samples.append(balance(values[ix], sides[ix]))
    return float(np.std(samples, ddof=1))


def regression_se(values, sides):
    """HC1 sandwich SE for intercept of q ~ 1 + viewing side."""
    y, x = np.asarray(values), np.asarray(sides)
    X = np.column_stack((np.ones(len(x)), x))
    if len(y) <= 2 or np.linalg.matrix_rank(X) < 2:
        return None
    inv = np.linalg.inv(X.T @ X)
    beta = inv @ X.T @ y
    residual = y - X @ beta
    cov = inv @ (X.T @ (X * residual[:, None] ** 2)) @ inv
    return float(np.sqrt(max(0., cov[0, 0] * len(y) / (len(y) - 2))))


def row_views(fit, views):
    theta = fit["angle_rad"]
    direction = np.array([math.cos(theta), math.sin(theta)])
    normal = np.array([-direction[1], direction[0]])
    offsets = np.asarray(fit["offsets_m"])
    out = [[] for _ in offsets]
    angles = []
    for vi, v in enumerate(views):
        p = np.asarray(v["points"])
        p = p[np.isfinite(p).all(axis=1) & (p[:, 2] >= .05) & (p[:, 2] <= .36), :2]
        if not len(p):
            continue
        q, u = p @ normal, p @ direction
        idx = np.argmin(abs(q[:, None] - offsets), axis=1)
        near = abs(q - offsets[idx]) <= .18
        slope_num = slope_den = 0.
        for r, offset in enumerate(offsets):
            mask = near & (idx == r)
            if mask.sum() < 3:
                continue
            qr, ur = q[mask], u[mask]
            pose_side = float(np.asarray(v["pose"][:2]) @ normal - offset)
            side = -1 if pose_side < -.18 else 1 if pose_side > .18 else 0
            out[r].append((vi, float(np.median(qr)), side,
                           float(ur.min()), float(ur.max()), len(qr)))
            du, dq = ur - ur.mean(), qr - qr.mean()
            slope_num += float(du @ dq)
            slope_den += float(du @ du)
        if slope_den > 1:
            angles.append((vi, float(theta + math.atan(slope_num / slope_den))))
    return out, angles


def true_coordinates(fit, decision, scene, scene_dir):
    """Evaluation-only true coordinates in the fitted survey frame."""
    anchor = decision["geographic_anchor"]
    origin = np.asarray(ll_to_xy(*anchor["origin_wgs84"], *_world_spherical_origin(scene_dir)))
    heading = math.radians(scene["heading_deg"])
    origin_field = _enu_to_field(origin.reshape(1, 2), heading)[0]
    psi = anchor["origin_yaw_enu_rad"] + fit["angle_rad"] - heading
    direction = np.array([math.cos(psi), math.sin(psi)])
    normal = np.array([-direction[1], direction[0]])
    points = np.column_stack((np.zeros(len(scene["offsets_m"])), scene["offsets_m"])) - origin_field
    q = points @ normal
    endpoints = []
    for offset in scene["offsets_m"]:
        p = np.array([[-scene["length_m"] / 2, offset], [scene["length_m"] / 2, offset]]) - origin_field
        endpoints.append(p @ direction)
    return q, np.asarray(endpoints), (heading - anchor["origin_yaw_enu_rad"] + math.pi / 2) % math.pi - math.pi / 2


def intervals(run, seed=41029):
    result = json.loads((run / "result.json").read_text())
    if result.get("frozen_source"):
        return [], [], []
    path = run / "studio_sessions" / result["session_id"] / "recon/decision.json"
    if not path.exists():
        return [], [], []
    decision, views = load_views(path)
    fit = decision.get("final_fit") or {}
    scene_dir = Path(result["scene_dir"])
    scene = json.loads((scene_dir / "scene.json").read_text())
    if not fit.get("offsets_m") or not decision.get("geographic_anchor") or len(fit["offsets_m"]) != len(scene["offsets_m"]):
        return [], [], []
    start = time.perf_counter()
    selected = crop_indices(views, decision["history"])
    chosen = [views[i] for i in selected]
    observations, angles = row_views(fit, chosen)
    elapsed = (time.perf_counter() - start) * 1000
    truth, end_truth, true_angle = true_coordinates(fit, decision, scene, scene_dir)
    theta = fit["angle_rad"]
    rng = np.random.default_rng(seed)
    common = dict(run=result.get("run_name", run.name), world=scene_dir.name.replace("scene_", "", 1),
                  seed=scene["seed"], n_views=len(views), n_selected=len(selected),
                  code=result.get("frozen_config_commit", "unknown"), decision_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    rows, counts, bounds = [], [], []
    for row, obs in enumerate(observations):
        if not obs:
            continue
        ids, vals, sides, lo, hi, npoints = map(np.asarray, zip(*obs))
        estimate = fit["offsets_m"][row]
        boot_start = time.perf_counter()
        bse = bootstrap(vals, sides, rng)
        boot_ms = (time.perf_counter() - boot_start) * 1000
        se = regression_se(vals, sides)
        mad = 1.4826 * float(np.median(abs(vals - np.median(vals))))
        heuristic = fit.get("uncertainty_m", [None] * len(observations))[row]
        block_start = time.perf_counter()
        block_se = block_bootstrap(vals, sides, np.asarray(selected)[ids], rng)
        block_ms = (time.perf_counter() - block_start) * 1000
        scales = {"operational_heuristic": heuristic, "view_mad": mad, "block_bootstrap_3": block_se,
                  "cluster_bootstrap": bse, "cluster_regression": se}
        for method, scale in scales.items():
            if scale is None:
                continue
            radius = float(1.96 * scale)
            rows.append(dict(**common, row=row, method=method, estimate_m=float(estimate),
                             truth_m=float(truth[row]), lower_m=float(estimate-radius), upper_m=float(estimate+radius),
                             covered=bool(abs(estimate-truth[row]) <= radius), width_m=2*radius,
                             error_m=float(estimate-truth[row]), runtime_ms=boot_ms if method == "cluster_bootstrap" else block_ms if method == "block_bootstrap_3" else elapsed,
                             unit="m", n_support=len(vals)))
        for fraction in (.25, .5, .75, 1.):
            n = max(1, math.ceil(len(selected) * fraction))
            mask = ids < n
            val = balance(vals[mask], sides[mask])
            counts.append(dict(**common, row=row, fraction=fraction, selected_prefix=n,
                               n_support=int(mask.sum()), estimate_m=val if math.isfinite(val) else None,
                               error_m=float(val-truth[row]) if math.isfinite(val) else None))
        for vi, val, side, lower, upper, n in obs:
            bounds.append(dict(**common, row=row, view=int(selected[vi]), side=side,
                               lower_observed_m=lower, upper_observed_m=upper,
                               true_start_m=float(end_truth[row, 0]), true_end_m=float(end_truth[row, 1]),
                               n_points=n, interpretation="observed_crop_extent_censored"))
    if angles:
        vals = np.array([a for _, a in angles])
        bse = bootstrap(vals, np.zeros(len(vals)), rng)
        if bse is not None:
            err = (theta - true_angle + math.pi / 2) % math.pi - math.pi / 2
            rad = 1.96 * bse
            rows.append(dict(**common, row=-1, method="angle_view_bootstrap_rad",
                             estimate_m=theta, truth_m=theta-err, lower_m=theta-rad, upper_m=theta+rad,
                             covered=bool(abs(err) <= rad), width_m=2*rad, error_m=err,
                             runtime_ms=elapsed, unit="rad", n_support=len(vals)))
    return rows, counts, bounds


def heldout(rows, level=.9, group="world"):
    """Leave-one-world-out max absolute error quantile, descriptive only."""
    source = [r for r in rows if r["method"] == "operational_heuristic"]
    by_world = {}
    for r in source:
        by_world.setdefault(r[group], []).append(abs(r["error_m"]))
    result = []
    for r in source:
        errors = sorted(max(v) for w, v in by_world.items() if w != r[group])
        rank = math.ceil((len(errors)+1)*level)
        if not errors or rank > len(errors):
            continue
        radius = errors[rank-1]
        result.append(dict(r, method=f"heldout_{group}_max_q90", lower_m=r["estimate_m"]-radius,
                           upper_m=r["estimate_m"]+radius, width_m=2*radius,
                           covered=abs(r["error_m"]) <= radius, n_calibration_groups=len(errors)))
    return result


def write_csv(path, rows):
    if not rows:
        raise ValueError(f"No records for {path}")
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, action="append", required=True, help="directory containing e2e")
    parser.add_argument("--output", type=Path, required=True, help="existing output directory")
    args = parser.parse_args()
    rows, counts, bounds = [], [], []
    for root in args.root:
        for path in sorted((root / "e2e").glob("*/result.json")):
            r, c, b = intervals(path.parent)
            rows.extend(r)
            counts.extend(c)
            bounds.extend(b)
    rows.extend(heldout(rows, group="world"))
    rows.extend(heldout(rows, group="seed"))
    for filename, records in (("uncertainty_intervals.csv", rows), ("uncertainty_view_counts.csv", counts),
                              ("uncertainty_bounds.csv", bounds)):
        write_csv(args.output / filename, records)


if __name__ == "__main__":
    main()
