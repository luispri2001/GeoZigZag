"""Offline paired navigation metrics. No ROS runtime or simulator is required.

Manifest example: {"D01_e03_margin_audit": {"A": "/runs/a", "B": "/runs/b",
"C": "/runs/c"}}. Run python3 -m experiments.phase3d.paired_metrics manifest.json.
Input directories contain result.json, navigation/waypoints.yaml and the
analysis/ output of diagnose.py. Distances use map coordinates registered to
the recorded world ENU frame. Rows are contiguous drive/row GPS edges.
Per-row errors use active-goal feedback and the matching /plan endpoint.
/received_global_plan is the controller's received reference, not a measured
local trajectory. Its base_link transform is approximated using an estimated
pose within 100 ms of its stamp. Missing associations stay missing.
Coverage is occupied half-edge bins, not a continuous swept-path guarantee.
Reference peaks are sampled path points, and their statistics are weighted by
associated odometry samples. Command smoothness uses received velocity commands.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml


def read_json(path):
    return json.loads(path.read_text())


def stream(path):
    with path.open() as f:
        rows = [json.loads(line) for line in f if line.strip()]
    times = np.array([r["receive_ns"] for r in rows], dtype=np.int64)
    if np.any(np.diff(times) < 0):
        raise ValueError(f"Non-monotonic receive timestamps in {path}")
    return rows, times


def latest(rows, times, stamp, max_age_ns=500_000_000):
    i = int(np.searchsorted(times, stamp, side="right")) - 1
    return rows[i] if i >= 0 and stamp - times[i] <= max_age_ns else None


def project_segments(point, route, indices):
    """Closest finite segment, signed line error, clamped distance and fraction."""
    indices = np.asarray(indices, dtype=int)
    if not len(indices):
        return None
    a = route[indices]
    d = route[indices + 1] - a
    norm = np.sum(d*d, axis=1)
    valid = norm > 1e-10
    if not np.any(valid):
        return None
    indices, a, d, norm = indices[valid], a[valid], d[valid], norm[valid]
    v = np.asarray(point) - a
    t = np.clip(np.sum(v*d, axis=1) / norm, 0, 1)
    dist = np.linalg.norm(v - t[:, None]*d, axis=1)
    k = int(dist.argmin())
    signed = (d[k, 0]*v[k, 1] - d[k, 1]*v[k, 0]) / math.sqrt(norm[k])
    return int(indices[k]), float(t[k]), float(signed), float(dist[k])


def reference_peaks(points, route, indices, labels, *, lateral=False):
    """Maximum finite-segment distance per agricultural row in this leg."""
    indices = np.asarray(indices, dtype=int)
    if not len(indices):
        return {}
    a = route[indices]
    d = route[indices + 1] - a
    norm = np.sum(d*d, axis=1)
    valid = norm > 1e-10
    if not np.any(valid):
        return {}
    indices, a, d, norm = indices[valid], a[valid], d[valid], norm[valid]
    v = np.asarray(points)[:, None, :] - a
    t = np.clip(np.sum(v*d, axis=2) / norm, 0, 1)
    distances = np.linalg.norm(v - t[:, :, None]*d, axis=2)
    nearest = np.argmin(distances, axis=1)
    if lateral:
        # Keep association by nearest finite edge. Project onto its normal
        # only afterwards, excluding purely longitudinal approach error.
        distances = abs(d[None, :, 0]*v[:, :, 1] - d[None, :, 1]*v[:, :, 0]) / np.sqrt(norm)
    result = {}
    for row in np.unique(labels[indices[nearest]]):
        if row >= 0:
            mask = labels[indices[nearest]] == row
            result[int(row)] = float(distances[np.arange(len(nearest))[mask], nearest[mask]].max())
    return result


def segments(waypoints, route):
    """Rows are contiguous drive/row edges; all other moving edges are headlands."""
    labels = []
    row = -1
    previous_row = False
    for i, (a, b) in enumerate(zip(waypoints, waypoints[1:])):
        is_row = all(w.get("phase") == "row" and w.get("action") == "drive" for w in (a, b))
        if is_row and not previous_row:
            row += 1
        labels.append(row if is_row else -1)
        previous_row = is_row
    return np.asarray(labels)


def stats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    return dict(n=len(a), rmse=float(np.sqrt(np.mean(a*a))), max_abs=float(np.max(abs(a)))) if len(a) else dict(n=0, rmse=None, max_abs=None)


def smoothness(rows):
    if len(rows) < 2:
        return dict(n=len(rows), duration_s=None, max_gap_s=None, angular_tv_per_s=None, angular_accel_rms=None)
    t = np.array([r["receive_ns"] for r in rows], dtype=np.int64)
    w = np.array([r["wz"] for r in rows], dtype=float)
    dt = np.diff(t) * 1e-9
    valid = dt > 0
    duration = float((t[-1] - t[0])*1e-9)
    dw = np.diff(w)[valid]
    return dict(n=len(rows), duration_s=duration, max_gap_s=float(dt.max()),
                angular_tv_per_s=float(np.sum(abs(dw))/duration) if duration > 0 else None,
                angular_accel_rms=float(np.sqrt(np.mean((dw/dt[valid])**2))) if np.any(valid) else None)


def identity(meta):
    keys = ("scenario_id", "stage", "rows", "length_m", "pitches_m", "heading_deg",
            "seed", "missing_fraction", "gaps", "spawn", "operator_edits")
    if any(k not in meta for k in keys):
        raise ValueError("Missing scenario identity fields")
    return {k: meta[k] for k in keys}


def load_run(run):
    meta = read_json(run / "result.json")
    analysis = run / "analysis"
    q = read_json(analysis / "quality.json")
    dispatch = read_json(analysis / "dispatch.json")
    start, end = dispatch["dispatch_ns"], dispatch["terminal_ns"]
    if not 0 < start < end:
        raise ValueError("Invalid dispatch interval")
    if "dispatch_ns" in meta and meta["dispatch_ns"] != start:
        raise ValueError("Dispatch mismatch")
    if meta.get("ground_truth_used_operationally", False) or meta.get("executor", "nav2_gps") != "nav2_gps":
        raise ValueError("Incompatible execution")
    if q.get("registration_max_m", 0) > .01:
        raise ValueError("Invalid map registration")
    w = yaml.safe_load((run / "navigation/waypoints.yaml").read_text())["waypoints"]
    enu = np.loadtxt(analysis / "gps_enu.csv", delimiter=",", skiprows=1, ndmin=2)
    if len(enu) != len(w) or not np.isfinite(enu).all():
        raise ValueError("Invalid GPS route")
    offset = np.asarray(q["offset_m"])
    route = enu + offset
    goals = dispatch["goals_map"]
    for i, g in enumerate(goals):
        ix = g["source_indices"][0]
        if g["goal_index"] != i or not 0 <= ix < len(route) or np.linalg.norm(route[ix] - [g["map_x"], g["map_y"]]) > .01:
            raise ValueError("GPS goal registration mismatch")
    truth = np.loadtxt(analysis / "truth.csv", delimiter=",", skiprows=1, ndmin=2)
    if len(truth) < 2 or not np.isfinite(truth).all() or np.any(np.diff(truth[:, 0]) <= 0):
        raise ValueError("Invalid truth timestamps")
    od, _ = stream(analysis / "global_odom.jsonl") if (analysis / "global_odom.jsonl").exists() else ([], [])
    plans, pt = stream(analysis / "plan.jsonl") if (analysis / "plan.jsonl").exists() else ([], np.array([]))
    local, lt = stream(analysis / "received_global_plan.jsonl") if (analysis / "received_global_plan.jsonl").exists() else ([], np.array([]))
    cmd, _ = stream(analysis / "wildboar_sim__cmd_vel.jsonl") if (analysis / "wildboar_sim__cmd_vel.jsonl").exists() else ([], [])
    return meta, q, dispatch, w, route, offset, truth, od, plans, pt, local, lt, cmd


def analyze(run):
    meta, q, dispatch, w, route, offset, truth, od, plans, pt, local, lt, cmd = load_run(run)
    labels = segments(w, route)
    goals = dispatch["goals_map"]
    goalxy = np.array([[g["map_x"], g["map_y"]] for g in goals])
    src = [g["source_indices"][0] for g in goals]
    bins = {int(i): dict(estimate=[], truth=[], localization=[], yaw=[], clearance=[],
                         local=[], local_plan=[], global_track=[], global_plan=[], global_xte=[], local_xte=[],
                         covered=set(), samples=0) for i in np.unique(labels) if i >= 0}
    plan_cache = {}
    transitions = dispatch.get("goal_transitions", [])
    transition_times = np.array([t["observed_ns"] for t in transitions], dtype=np.int64)
    if np.any(np.diff(transition_times) < 0):
        raise ValueError("Non-monotonic goal feedback")
    unmatched = truth_missing = 0
    start, end = dispatch["dispatch_ns"], dispatch["terminal_ns"]
    for o in od:
        if not start <= o["receive_ns"] <= end or o.get("frame") != "map" or o.get("child") != "base_link":
            unmatched += 1
            continue
        # A global plan remains active until replaced. Unlike the rolling local
        # reference it is not expected to be published at controller rate.
        pi = int(np.searchsorted(pt, o["receive_ns"], side="right")) - 1
        p = plans[pi] if pi >= 0 else None
        if p is None or p.get("frame") != "map" or len(p["path"]) < 2:
            unmatched += 1
            continue
        rev = pi
        if rev not in plan_cache:
            path = np.asarray(p["path"])[:, :2]
            hits = np.flatnonzero(np.linalg.norm(goalxy - path[-1], axis=1) <= .06)
            if len(hits) != 1 or hits[0] == 0:
                plan_cache[rev] = None
            else:
                k = int(hits[0])
                ix = np.arange(src[k-1], src[k])
                if not len(ix):
                    plan_cache[rev] = None
                else:
                    peak = reference_peaks(path, route, ix, labels)
                    plan_cache[rev] = (ix, peak, k, reference_peaks(path, route, ix, labels, lateral=True))
        match = plan_cache[rev]
        if match is None:
            unmatched += 1
            continue
        ix, peak, endpoint, cross = match
        # A published plan can outlive its action goal. Require observed action
        # feedback to agree with the endpoint before attributing a leg.
        ti = int(np.searchsorted(transition_times, o["receive_ns"], side="right")) - 1
        if ti < 0 or transitions[ti]["index"] != endpoint:
            unmatched += 1
            continue
        est = np.asarray(o["pose"][:2])
        proj = project_segments(est, route, ix)
        if proj is None or labels[proj[0]] < 0:
            unmatched += 1
            continue
        i, fraction, xte, _ = proj
        row = int(labels[i])
        b = bins[row]
        b["samples"] += 1
        b["covered"].add((i, min(1, int(fraction*2))))  # two bins per original GPS edge
        b["estimate"].append(xte)
        path = np.asarray(p["path"])[:, :2]
        tracking = project_segments(est, path, np.arange(len(path)-1))
        if tracking:
            b["global_track"].append(tracking[3])
        if row in peak:
            b["global_plan"].append(peak[row])
            b["global_xte"].append(cross[row])
        lr = latest(local, lt, o["receive_ns"])
        if lr and len(lr["path"]) >= 2 and lr["frame"] in ("map", "base_link"):
            lp = np.asarray(lr["path"])[:, :2]
            origin = est if lr["frame"] == "map" else np.zeros(2)
            v = project_segments(origin, lp, np.arange(len(lp)-1))
            if v:
                b["local"].append(v[3])
            # Transform a base_link reference at its message stamp using a
            # nearby estimated pose. Do not silently use a stale transform.
            if lr["frame"] == "base_link":
                ot = o["stamp_ns"]
                if abs(lr["stamp_ns"] - ot) <= 100_000_000:
                    c, s = math.cos(o["pose"][2]), math.sin(o["pose"][2])
                    lp = lp @ np.array([[c, s], [-s, c]]) + est
                else:
                    lp = None
            if lp is not None:
                peaks = reference_peaks(lp, route, ix, labels)
                if row in peaks:
                    b["local_plan"].append(peaks[row])
                    b["local_xte"].append(reference_peaks(lp, route, ix, labels, lateral=True)[row])
        t = o["stamp_ns"]
        j = int(np.searchsorted(truth[:, 0], t))
        candidates = truth[max(0, j-1):min(len(truth), j+1)]
        if not len(candidates):
            truth_missing += 1
            continue
        gt = min(candidates, key=lambda x: abs(x[0]-t))
        if abs(gt[0]-t) > 10_000_000:
            truth_missing += 1
            continue
        actual = gt[1:3] + offset
        tp = project_segments(actual, route, ix)
        if tp is None or labels[tp[0]] != row:
            truth_missing += 1
            continue
        b["truth"].append(tp[2])
        b["localization"].append(float(np.linalg.norm(actual-est)))
        b["yaw"].append(math.remainder(o["pose"][2]-gt[3], math.tau))
        b["clearance"].append(gt[4])
    rows = {}
    for i, b in bins.items():
        edges = int(np.sum(labels == i))
        rows[str(i)] = dict(samples=b["samples"], gps_edges=edges,
                            observed_edge_bin_fraction=len(b["covered"])/(2*edges),
                            estimate_xte_m=stats(b["estimate"]), truth_xte_m=stats(b["truth"]),
                            localization_m=stats(b["localization"]), yaw_error_rad=stats(b["yaw"]),
                            local_reference_distance_m=stats(b["local"]),
                            local_plan_peak_m=stats(b["local_plan"]),
                            global_track_distance_m=stats(b["global_track"]),
                            global_plan_peak_m=stats(b["global_plan"]),
                            global_lateral_peak_m=stats(b["global_xte"]),
                            local_lateral_peak_m=stats(b["local_xte"]),
                            min_gap_m=min(b["clearance"]) if b["clearance"] else None)
    issues = list(q.get("issues", []))
    if any(r["observed_edge_bin_fraction"] < 1 for r in rows.values()):
        issues.append("incomplete agricultural edge-bin coverage")
    if truth_missing:
        issues.append("unmatched truth samples")
    if unmatched:
        issues.append("unassigned estimates (includes headlands and unmatched plans)")
    if meta.get("status") != "MISSION_COMPLETE":
        issues.append("mission not complete")
    return dict(identity=identity(meta), status=meta.get("status"), duration_sim_s=(end-start)*1e-9,
                total_estimates=len(od), unassigned_estimates=unmatched, unmatched_truth=truth_missing,
                cmd_smoothness=smoothness(cmd), rows=rows, issues=issues), (route-offset, w)


def lock_arm(run, arm):
    """Verify the dispatched input and normalize only the intended variable."""
    nav = run / "navigation"
    meta = read_json(run / "result.json")
    capture = read_json(nav / "capture.json")
    config = yaml.safe_load((nav / "phase3c_nav2.yaml").read_text())
    planner = config["planner_server"]["ros__parameters"]["GridBased"]
    cost = planner["w_traversal_cost"]
    spacing = 1.8 if arm == "B" else 3.5
    expected_cost = 0.0 if arm == "C" else 2.0
    if cost != expected_cost or meta["spacing_m"] != spacing or capture["min_spacing_m"] != spacing:
        raise ValueError(f"{arm}: wrong spacing or traversal cost")
    if meta["frozen_config_commit"] != capture["commit"] or not meta["frozen_source"]:
        raise ValueError("Missing or inconsistent frozen source")
    for filename, digest in capture["sha256"].items():
        if hashlib.sha256((nav / filename).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Changed snapshot {filename}")
    gps = (nav / "waypoints.yaml").read_bytes()
    session = run / "studio_sessions" / meta["session_id"]
    result = read_json(session / "execution/execution_result.json")
    if result["min_spacing_m"] != spacing or any(
        (session / folder / "waypoints.yaml").read_bytes() != gps for folder in ("mission", "execution")
    ):
        raise ValueError("Dispatched mission differs from capture")
    planner["w_traversal_cost"] = 2.0
    return dict(gps_sha256=hashlib.sha256(gps).hexdigest(),
                normalized_config_sha256=hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest(),
                commit=capture["commit"], source=meta["frozen_source"])


def compare(manifest):
    output = {}
    for scenario, arms in manifest.items():
        if set(arms) != {"A", "B", "C"}:
            raise ValueError(f"{scenario}: require exactly A, B and C")
        if len({Path(p).resolve() for p in arms.values()}) != 3:
            raise ValueError(f"{scenario}: duplicate run directory")
        baseline = None
        output[scenario] = {}
        for arm in ("A", "B", "C"):
            run = Path(arms[arm])
            report, (route, w) = analyze(run)
            report["identity"]["lock"] = lock_arm(run, arm)
            if report["identity"]["scenario_id"] != scenario:
                raise ValueError(f"{scenario}/{arm}: scenario ID mismatch")
            if baseline is None:
                baseline = (report["identity"], route, w)
            else:
                ident, ref, rw = baseline
                if report["identity"] != ident or len(w) != len(rw) or not np.allclose(route, ref, atol=1e-6, rtol=0):
                    raise ValueError(f"{scenario}/{arm}: incompatible scenario, settings or GPS route")
                if [(x.get("phase"), x.get("action")) for x in w] != [(x.get("phase"), x.get("action")) for x in rw]:
                    raise ValueError(f"{scenario}/{arm}: incompatible route phases")
            output[scenario][arm] = report
    return output


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("manifest", type=Path, help="JSON scenario -> A/B/C -> run directory")
    p.add_argument("--output", type=Path)
    args = p.parse_args()
    result = json.dumps(compare(read_json(args.manifest)), indent=2, allow_nan=False) + "\n"
    if args.output:
        with args.output.open("x") as f:
            f.write(result)
    else:
        print(result, end="")
