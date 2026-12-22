"""Score a staged Phase 3A simulation trajectory against frozen A/B references.

Gazebo poses and plant centers are read only from the simulator evaluator output.
Controller estimates are read from their own CSV and are never used to define GT.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from ..execution.contacts import analyze_contacts
from .swept import se2_motion_bound, validate


def wrap(angle):
    return (np.asarray(angle) + math.pi) % (2 * math.pi) - math.pi


def field_transform(points, heading_deg=17.0):
    """Convert simulator ENU coordinates into nominal field-local coordinates."""
    p = np.asarray(points, dtype=float)
    c, s = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    return p @ np.array([[c, -s], [s, c]])


def pose_field(x, y, yaw, heading_deg=17.0):
    xy = field_transform(np.column_stack((x, y)), heading_deg)
    return np.column_stack((xy, wrap(np.asarray(yaw) - math.radians(heading_deg))))


def entry_pose(comparison):
    # The first command can be a large in-place turn. Its target yaw does
    # not define the frame in which the estimator started.
    if comparison.get("continuous") and "station" in comparison and "yaw" in comparison:
        return np.array([*comparison["station"], comparison["yaw"]],float)
    return np.asarray(comparison["poses"][0],float)


def _odom_to_field_poses(xy_yaw: np.ndarray, origin_pose: np.ndarray) -> np.ndarray:
    pts = np.asarray(xy_yaw, dtype=float)
    if len(pts) == 0:
        return np.empty((0, 3), dtype=float)
    c, s = math.cos(float(origin_pose[2])), math.sin(float(origin_pose[2]))
    fx = float(origin_pose[0]) + c * pts[:, 0] - s * pts[:, 1]
    fy = float(origin_pose[1]) + s * pts[:, 0] + c * pts[:, 1]
    fyaw = wrap(pts[:, 2] + float(origin_pose[2]))
    return np.column_stack((fx, fy, fyaw))


def route_errors(actual, route):
    """Closest ordered route-segment distance and heading, robust to sparse samples."""
    actual, route = np.asarray(actual, float), np.asarray(route, float)
    if actual.ndim != 2 or actual.shape[1] < 3 or len(actual) == 0:
        raise ValueError("actual must be a non-empty Nx3 pose array")
    if route.ndim != 2 or route.shape[1] < 3 or len(route) < 2:
        raise ValueError("route must contain at least two Nx3 poses")
    starts, delta = route[:-1, :2], np.diff(route[:, :2], axis=0)
    lengths2 = np.sum(delta * delta, axis=1)
    keep = lengths2 > 1e-10
    starts, delta, lengths2 = starts[keep], delta[keep], lengths2[keep]
    if len(starts) == 0:
        raise ValueError("route has no translational segment")
    unit = delta / np.sqrt(lengths2)[:, None]
    # Resolve ties in sequence order. This matters at corners and overlapping turns.
    along = np.empty(len(actual))
    lateral = np.empty(len(actual))
    heading_error = np.empty(len(actual))
    nearest = np.empty(len(actual), dtype=int)
    for i, pose in enumerate(actual):
        rel = pose[:2] - starts
        t = np.clip(np.sum(rel * delta, axis=1) / lengths2, 0.0, 1.0)
        projected = starts + t[:, None] * delta
        dist2 = np.sum((pose[:2] - projected) ** 2, axis=1)
        j = int(np.argmin(dist2))
        nearest[i] = j
        along[i] = t[j] * math.sqrt(lengths2[j])
        lateral[i] = unit[j, 0] * (pose[1] - projected[j, 1]) - unit[j, 1] * (pose[0] - projected[j, 0])
        heading_error[i] = float(wrap(pose[2] - math.atan2(unit[j, 1], unit[j, 0])))
    return dict(lateral_m=lateral, heading_rad=heading_error, segment_index=nearest)


def summarize(actual, errors, start_ns=None, end_ns=None):
    lat, hdg = errors["lateral_m"], errors["heading_rad"]
    abs_lat = np.abs(lat)
    distance = float(np.sum(np.linalg.norm(np.diff(actual[:, :2], axis=0), axis=1))) if len(actual) > 1 else 0.0
    dt = None if start_ns is None or end_ns is None else max(0.0, (end_ns - start_ns) * 1e-9)
    return dict(
        samples=int(len(actual)),
        path_length_m=distance,
        duration_s=dt,
        lateral_rmse_m=float(np.sqrt(np.mean(lat * lat))),
        lateral_mean_abs_m=float(np.mean(abs_lat)),
        lateral_p95_m=float(np.percentile(abs_lat, 95)),
        lateral_max_abs_m=float(np.max(abs_lat)),
        lateral_bias_m=float(np.mean(lat)),
        heading_rmse_deg=float(np.degrees(np.sqrt(np.mean(hdg * hdg)))),
        heading_max_abs_deg=float(np.degrees(np.max(np.abs(hdg)))),
        turns=int(np.count_nonzero(np.diff(errors["segment_index"]) > 0)),
    )


def read_numeric_csv(
    path: str | Path,
    required_columns: tuple[str, ...],
    *,
    allow_truncated_tail: bool = True,
) -> tuple[list[dict[str, float]], dict[str, int]]:
    """Read required numeric columns from CSV, tolerating at most one truncated tail row and skipping NaNs."""
    source = Path(path)
    if not source.is_file():
        raise ValueError(f"CSV does not exist: {source}")
    rows: list[dict[str, float]] = []
    truncated_tail = 0
    nonfinite_skipped = 0
    with source.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or not set(required_columns).issubset(reader.fieldnames):
            raise ValueError(f"CSV {source} must include columns {required_columns}")
        it = iter(reader)
        line = 1
        while True:
            line += 1
            try:
                raw = next(it)
            except StopIteration:
                break
            except csv.Error as exc:
                if allow_truncated_tail:
                    try:
                        nxt = next(it, None)
                    except csv.Error:
                        nxt = "MORE"
                    if nxt is None:
                        truncated_tail = 1
                        break
                raise ValueError(f"invalid CSV row {line} in {source}: {exc}") from exc
            try:
                if raw.get(None):
                    raise ValueError("unexpected extra columns")
                parsed: dict[str, float] = {}
                for col in required_columns:
                    val_str = raw.get(col)
                    if val_str is None or not str(val_str).strip():
                        raise ValueError(f"missing {col}")
                    parsed[col] = float(val_str)
                stamp_str = raw.get("stamp_ns")
                if stamp_str is not None and "stamp_ns" in required_columns:
                    parsed["stamp_ns_int"] = int(stamp_str)
            except (TypeError, ValueError, KeyError) as exc:
                if allow_truncated_tail:
                    try:
                        nxt = next(it, None)
                    except csv.Error:
                        nxt = "MORE"
                    if nxt is None:
                        truncated_tail = 1
                        break
                raise ValueError(f"invalid CSV row {line} in {source}: {exc}") from exc
            if not all(math.isfinite(parsed[c]) for c in required_columns):
                nonfinite_skipped += 1
                continue
            rows.append(parsed)
    if not rows:
        raise ValueError(f"empty or no finite rows in CSV: {source}")
    return rows, {"truncated_tail_rows": truncated_tail, "nonfinite_rows_skipped": nonfinite_skipped}


def read_csv(path):
    """Backwards-compatible CSV reader ignoring a single truncated trailing row."""
    source = Path(path)
    out: list[dict[str, str]] = []
    with source.open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise ValueError(f"empty CSV: {path}")
        it = iter(reader)
        while True:
            try:
                raw = next(it)
            except StopIteration:
                break
            except csv.Error:
                if next(it, None) is None:
                    break
                raise
            if any(raw.get(k) is None for k in reader.fieldnames):
                if next(it, None) is None:
                    break
                raise ValueError(f"truncated interior row in {path}")
            out.append(raw)
    if not out:
        raise ValueError(f"empty CSV: {path}")
    return out


def _contact_end_stamp_ns(contacts_path: Path, pose_end_ns: int, *, max_skew_ns: int = 500_000_000) -> int:
    """Allow bounded Gazebo shutdown flush skew (<=500 ms) between 200 Hz poses and 1 kHz contacts.

    ``pose_recorder.cc`` flushes every 100 rows (500 ms at 200 Hz) whereas
    ``contact_recorder.cc`` flushes per callback, so up to one 500 ms flush
    window can separate their final written rows on process shutdown.
    """
    if not contacts_path.is_file():
        return pose_end_ns
    with contacts_path.open("rb") as stream:
        stream.seek(0, 2)
        size = stream.tell()
        stream.seek(max(0, size - 8192))
        tail = stream.read().decode("utf-8", errors="replace").splitlines()
    for line in reversed(tail):
        parts = line.split(",")
        if len(parts) < 7:
            continue
        try:
            stamp = int(parts[0].strip())
            if all(math.isfinite(float(parts[i])) for i in (3, 4, 5)) and int(parts[6].strip()) > 0:
                if 0 < stamp - pose_end_ns <= max_skew_ns:
                    return stamp
                return pose_end_ns
        except ValueError:
            continue
    return pose_end_ns


def _downsample_poses(poses: np.ndarray, radius_m: float = 0.30, min_chord_m: float = 0.04) -> list[tuple[float, float, float]]:
    if len(poses) == 0:
        return []
    kept = [(float(poses[0, 0]), float(poses[0, 1]), float(poses[0, 2]))]
    for p in poses[1:-1]:
        prev = kept[-1]
        dtheta = float(wrap(float(p[2]) - prev[2]))
        if se2_motion_bound(float(p[0]) - prev[0], float(p[1]) - prev[1], dtheta, radius_m) >= min_chord_m:
            kept.append((float(p[0]), float(p[1]), float(p[2])))
    if len(poses) > 1:
        last = (float(poses[-1, 0]), float(poses[-1, 1]), float(poses[-1, 2]))
        if kept[-1] != last:
            kept.append(last)
    return kept


def _compute_rotation_drifts(
    events: list[dict[str, Any]],
    times: np.ndarray,
    truth: np.ndarray,
    estimate_t: np.ndarray,
    estimate: np.ndarray,
    b_origin: np.ndarray,
    t1: int,
) -> list[dict[str, Any]]:
    drifts: list[dict[str, Any]] = []
    terminal_events = {
        "mission_stop_requested",
        "mission_complete",
        "mission_failed",
        "stop_unverified",
        "stop_verified",
    }
    for idx, ev in enumerate(events):
        if ev.get("event") != "waypoint_started" or ev.get("action") != "rotate":
            continue
        seq = int(ev["waypoint_sequence"])
        t_start = int(ev["sim_stamp_ns"])
        t_end = int(t1)
        reached = False
        end_ev: dict[str, Any] | None = None
        for nxt in events[idx + 1 :]:
            nev = nxt.get("event")
            if nev == "waypoint_reached" and int(nxt.get("waypoint_sequence", -1)) == seq:
                t_end = int(nxt["sim_stamp_ns"])
                reached = True
                end_ev = nxt
                break
            if nev == "waypoint_started" and int(nxt.get("waypoint_sequence", -1)) != seq:
                t_end = int(nxt["sim_stamp_ns"])
                end_ev = nxt
                break
            if nev in terminal_events:
                t_end = int(nxt["sim_stamp_ns"])
                end_ev = nxt
                break
        t_hi = max(t_start, t_end)

        p0_phys = np.array([
            float(np.interp(t_start, times, truth[:, 0])),
            float(np.interp(t_start, times, truth[:, 1])),
        ])
        p1_phys = np.array([
            float(np.interp(t_hi, times, truth[:, 0])),
            float(np.interp(t_hi, times, truth[:, 1])),
        ])
        mask_phys = (times >= t_start) & (times <= t_hi)
        pts_phys = np.vstack([p0_phys[None, :], truth[mask_phys, :2], p1_phys[None, :]])
        max_phys = float(np.max(np.linalg.norm(pts_phys - p0_phys[None, :], axis=1)))

        if isinstance(ev.get("actual_pose"), dict):
            ap = ev["actual_pose"]
            p0_est = _odom_to_field_poses(
                np.array([[float(ap["x_m"]), float(ap["y_m"]), float(ap.get("yaw_rad", 0.0))]]),
                b_origin,
            )[0, :2]
        else:
            p0_est = np.array([
                float(np.interp(t_start, estimate_t, estimate[:, 0])),
                float(np.interp(t_start, estimate_t, estimate[:, 1])),
            ])
        est_list = [p0_est[None, :]]
        mask_est = (estimate_t >= t_start) & (estimate_t <= t_hi)
        if np.any(mask_est):
            est_list.append(estimate[mask_est, :2])
        if end_ev is not None and isinstance(end_ev.get("actual_pose"), dict):
            eap = end_ev["actual_pose"]
            p_end_est = _odom_to_field_poses(
                np.array([[float(eap["x_m"]), float(eap["y_m"]), float(eap.get("yaw_rad", 0.0))]]),
                b_origin,
            )[0, :2]
            est_list.append(p_end_est[None, :])
        pts_est = np.vstack(est_list)
        max_est = float(np.max(np.linalg.norm(pts_est - p0_est[None, :], axis=1)))

        drifts.append({
            "waypoint_sequence": seq,
            "phase": ev.get("phase"),
            "reached": reached,
            "start_stamp_ns": t_start,
            "end_stamp_ns": t_hi,
            "duration_s": max(0.0, (t_hi - t_start) * 1e-9),
            "max_physical_drift_m": max_phys,
            "max_estimated_drift_m": max_est,
        })
    return drifts


def _phase_slice_summary(
    times: np.ndarray,
    truth: np.ndarray,
    route: np.ndarray,
    t_lo: int,
    t_hi: int,
) -> dict[str, Any] | None:
    sel = (times >= t_lo) & (times <= t_hi)
    sub = truth[sel]
    sub_t = times[sel]
    if len(sub) < 2 or len(route) < 2:
        return None
    deltas = np.diff(route[:, :2], axis=0)
    if not np.any(np.sum(deltas * deltas, axis=1) > 1e-10):
        dist = float(np.sum(np.linalg.norm(np.diff(sub[:, :2], axis=0), axis=1)))
        return {
            "samples": int(len(sub)),
            "path_length_m": dist,
            "duration_s": max(0.0, (int(sub_t[-1]) - int(sub_t[0])) * 1e-9),
        }
    errs = route_errors(sub, route)
    return summarize(sub, errs, int(sub_t[0]), int(sub_t[-1]))


def score(
    run: str | Path,
    runs_root: str | Path | None = None,
    output: str | Path | None = None,
    heading_deg: float | None = None,
    robot_radius_m: float = 0.30,
    *,
    comparison_path: str | Path | None = None,
    a_path: str | Path | None = None,
) -> dict[str, Any]:
    run = Path(run)
    runs_root_path = Path(runs_root) if runs_root is not None else None
    if output is None:
        raise ValueError("output directory is required")
    output = Path(output)

    gt = json.loads((run / "world/ground_truth.json").read_text(encoding="utf-8"))
    if heading_deg is None:
        heading_deg = float(gt["field"]["heading_deg"])
    else:
        heading_deg = float(heading_deg)

    comp_file = (
        Path(comparison_path)
        if comparison_path is not None
        else (runs_root_path / "score01/comparison.json" if runs_root_path is not None else None)
    )
    if comp_file is None or not comp_file.is_file():
        raise ValueError(f"comparison.json not found: {comp_file}")
    comparison = json.loads(comp_file.read_text(encoding="utf-8"))
    b = np.asarray(comparison["poses"], float)
    if b.ndim != 2 or len(b) < 2:
        raise ValueError("comparison.json does not contain a planned B trajectory")
    mission_path = run / "mission.json"
    mission_data = json.loads(mission_path.read_text(encoding="utf-8")) if mission_path.is_file() else None
    mission_wps = (mission_data.get("waypoints") or []) if isinstance(mission_data, dict) else []
    continuous_run = bool(comparison.get("continuous"))
    field_mask = np.ones(len(b), dtype=bool)
    t_split: int | None = None
    if continuous_run:
        if len(mission_wps) != len(b):
            raise ValueError("continuous route poses and mission waypoints must align")
        field_mask = np.array([w.get("phase") not in {"approach", "entry_connector"}
                               for w in mission_wps], dtype=bool)
        if int(np.count_nonzero(field_mask)) < 2:
            raise ValueError("continuous mission has fewer than two field B waypoints")
        first_field_seq = int(mission_wps[int(np.flatnonzero(field_mask)[0])]["sequence"])

    a_file = (
        Path(a_path)
        if a_path is not None
        else (runs_root_path / "A01.json" if runs_root_path is not None else None)
    )
    a_raw = json.loads(a_file.read_text(encoding="utf-8")) if (a_file is not None and a_file.is_file()) else None
    a_planned = bool(
        isinstance(a_raw, dict)
        and a_raw.get("status") == "PLANNED"
        and isinstance(a_raw.get("mission_candidate"), dict)
        and a_raw["mission_candidate"].get("waypoints")
    )
    if a_planned:
        a = np.array(
            [[w["x_m"], w["y_m"], w["yaw_rad"]] for w in a_raw["mission_candidate"]["waypoints"]],
            dtype=float,
        )
    else:
        a = np.empty((0, 3), dtype=float)

    events = [json.loads(s) for s in (run / "events.jsonl").read_text(encoding="utf-8").splitlines() if s.strip()]
    starts = [e for e in events if e["event"] == "mission_start"]
    ends = [e for e in events if e["event"] in ("mission_complete", "mission_failed", "stop_unverified")]
    if len(starts) != 1 or not ends:
        raise ValueError("expected one mission_start and a terminal mission event")
    t0, t1 = int(starts[0]["sim_stamp_ns"]), int(ends[-1]["sim_stamp_ns"])
    field_entered = True
    if continuous_run:
        field_start_events = [e for e in events if e.get("event") == "waypoint_started"
                              and int(e.get("waypoint_sequence", -1)) == first_field_seq]
        field_entered = bool(field_start_events)
        if not field_entered and ends[-1]["event"] == "mission_complete":
            raise ValueError("Completed mission missing field start")
        t_split = int(field_start_events[0]["sim_stamp_ns"]) if field_entered else t1
        if not t0 <= t_split <= t1:
            raise ValueError("continuous field split is outside mission time")

    pose_rows, pose_csv_health = read_numeric_csv(
        run / "world/poses.csv",
        ("stamp_ns", "bx", "by", "bqx", "bqy", "bqz", "bqw"),
        allow_truncated_tail=True,
    )
    pose_rows.sort(key=lambda r: int(r["stamp_ns_int"]))
    truth_stamps = np.array([int(r["stamp_ns_int"]) for r in pose_rows], dtype=np.int64)
    truth_enu = np.array(
        [
            [
                r["bx"],
                r["by"],
                math.atan2(
                    2.0 * (r["bqw"] * r["bqz"] + r["bqx"] * r["bqy"]),
                    1.0 - 2.0 * (r["bqy"] ** 2 + r["bqz"] ** 2),
                ),
            ]
            for r in pose_rows
        ],
        dtype=float,
    )
    sel = (truth_stamps >= t0) & (truth_stamps <= t1)
    truth = pose_field(truth_enu[sel, 0], truth_enu[sel, 1], truth_enu[sel, 2], heading_deg)
    times = truth_stamps[sel]
    if len(truth) < 2:
        raise ValueError("fewer than two ground-truth samples during mission")

    # The estimate frame starts at the first B pose with its planned yaw. No GT values enter this transform.
    est_rows, est_csv_health = read_numeric_csv(
        run / "estimate.csv",
        ("stamp_ns", "x", "y", "yaw"),
        allow_truncated_tail=True,
    )
    est_rows.sort(key=lambda r: int(r["stamp_ns_int"]))
    est_t = np.array([int(r["stamp_ns_int"]) for r in est_rows], dtype=np.int64)
    est_local = np.array([[r["x"], r["y"], r["yaw"]] for r in est_rows], dtype=float)
    est_abs = _odom_to_field_poses(est_local, entry_pose(comparison))
    good = (est_t >= t0) & (est_t <= t1)
    estimate = est_abs[good]
    estimate_t = est_t[good]
    if len(estimate) < 2:
        raise ValueError("fewer than two estimate samples during mission")

    # Keep whole-mission metrics and plots for the approach, while pairwise
    # A/B/C/Estimate scores use only the reconstructed field mission.
    full_errors = route_errors(truth, b)
    full_est_errors = route_errors(estimate, b)
    full_b_vs_c = summarize(truth, full_errors, t0, t1)
    full_est_vs_b = summarize(estimate, full_est_errors, int(estimate_t[0]), int(estimate_t[-1]))
    b_field = b[field_mask]
    if continuous_run and comparison.get("field_poses") is not None:
        field_reference = np.asarray(comparison["field_poses"], dtype=float)
        if field_reference.ndim != 2 or field_reference.shape[1] < 3 or len(field_reference) != len(b_field):
            raise ValueError("continuous original B poses do not align with field mission waypoints")
        b_field = field_reference
    if continuous_run and field_entered:
        assert t_split is not None
        field_time_mask = times >= t_split
        estimate_field_mask = estimate_t >= t_split
        metric_truth, metric_times = truth[field_time_mask], times[field_time_mask]
        metric_estimate, metric_estimate_t = estimate[estimate_field_mask], estimate_t[estimate_field_mask]
        if len(metric_truth) < 2 or len(metric_estimate) < 2:
            raise ValueError("continuous run has insufficient samples after entry into B")
    else:
        metric_truth, metric_times = truth, times
        metric_estimate, metric_estimate_t = estimate, estimate_t
    metric_b = b_field
    errors = route_errors(metric_truth, metric_b)
    est_errors = route_errors(metric_estimate, metric_b)
    b_vs_c = summarize(metric_truth, errors, int(metric_times[0]), int(metric_times[-1]))
    est_vs_b = summarize(metric_estimate, est_errors, int(metric_estimate_t[0]), int(metric_estimate_t[-1]))

    if a_planned and len(a) >= 2:
        ab_errors = route_errors(metric_b, a)
        a_vs_b: dict[str, Any] | None = {
            **summarize(metric_b, ab_errors),
            "lanes": comparison.get("field_lanes", comparison.get("lanes", [])),
            "length_delta_m": comparison.get("field_length_delta_m", comparison.get("length_delta_m")),
        }
        ac_errors = route_errors(metric_truth, a)
        a_vs_c: dict[str, Any] | None = summarize(metric_truth, ac_errors, int(metric_times[0]), int(metric_times[-1]))
    else:
        a_vs_b = None
        a_vs_c = None

    # Time-aligned Estimate vs C localization metrics
    truth_x_at_est = np.interp(metric_estimate_t, metric_times, metric_truth[:, 0])
    truth_y_at_est = np.interp(metric_estimate_t, metric_times, metric_truth[:, 1])
    truth_yaw_unwrapped = np.unwrap(metric_truth[:, 2])
    truth_yaw_at_est = np.interp(metric_estimate_t, metric_times, truth_yaw_unwrapped)
    loc_xy_err_m = np.hypot(metric_estimate[:, 0] - truth_x_at_est, metric_estimate[:, 1] - truth_y_at_est)
    loc_yaw_err_rad = wrap(metric_estimate[:, 2] - truth_yaw_at_est)
    loc_yaw_err_deg = np.degrees(loc_yaw_err_rad)
    estimate_vs_c = {
        "samples": int(len(metric_estimate_t)),
        "xy_rmse_m": float(np.sqrt(np.mean(loc_xy_err_m ** 2))),
        "xy_mean_m": float(np.mean(loc_xy_err_m)),
        "xy_p95_m": float(np.percentile(loc_xy_err_m, 95)),
        "xy_max_abs_m": float(np.max(loc_xy_err_m)),
        "yaw_rmse_deg": float(np.degrees(np.sqrt(np.mean(loc_yaw_err_rad ** 2)))),
        "yaw_max_abs_deg": float(np.max(np.abs(loc_yaw_err_deg))),
        "start_xy_error_m": float(loc_xy_err_m[0]),
        "end_xy_error_m": float(loc_xy_err_m[-1]),
        "xy_drift_delta_m": float(loc_xy_err_m[-1] - loc_xy_err_m[0]),
        "start_yaw_error_deg": float(loc_yaw_err_deg[0]),
        "end_yaw_error_deg": float(loc_yaw_err_deg[-1]),
    }

    waypoints_total = len(mission_wps) if mission_wps else int(len(b))
    reached_seqs = sorted({int(e["waypoint_sequence"]) for e in events if e.get("event") == "waypoint_reached"})
    waypoints_completed = len(reached_seqs)
    status = str(ends[-1]["event"])
    stop_reason = ends[-1].get("stop_reason")

    plants_list = gt["plants"]
    plants = np.array([p["field_xy_m"] for p in plants_list], float)
    radii = np.array([p["stem_collision"]["radius_m"] for p in plants_list], float)
    scales = np.array([float(p.get("scale", 0.25)) for p in plants_list], float)
    plant_ids = {p["plant_id"] for p in plants_list}

    # Clearance is center-to-stem surface minus a conservative circular robot envelope.
    dists = np.linalg.norm(truth[:, None, :2] - plants[None, :, :], axis=2) - radii[None, :]
    nearest_stem_surface = np.min(dists, axis=1)
    min_sample_idx = int(np.argmin(nearest_stem_surface))
    min_plant_idx = int(np.argmin(dists[min_sample_idx]))
    clearance = nearest_stem_surface - robot_radius_m

    bounds = [[float(c["field_m"][0]), float(c["field_m"][1])] for c in gt["field"]["corners"]]
    obstacles = [(p["plant_id"], float(p["field_xy_m"][0]), float(p["field_xy_m"][1]), float(p["stem_collision"]["radius_m"])) for p in plants_list]
    hull = [
        (robot_radius_m * math.cos(ang) / math.cos(math.pi / 32), robot_radius_m * math.sin(ang) / math.cos(math.pi / 32))
        for ang in np.arange(32) * math.tau / 32
    ]
    downsampled_c = _downsample_poses(truth, radius_m=robot_radius_m, min_chord_m=0.04)
    sweep_c_raw = validate(downsampled_c, hull, bounds, obstacles, margin=0.0, step=0.02)
    sweep_c = {
        **sweep_c_raw,
        "hull_radius_m": float(robot_radius_m),
        "downsampled_pose_count": len(downsampled_c),
        "step_m": 0.02,
    }

    contacts_path = run / "world" / "contacts.csv"
    contact_report = analyze_contacts(
        contacts_path,
        plant_ids=plant_ids,
        allow_truncated_tail=True,
        end_stamp_ns=_contact_end_stamp_ns(contacts_path, int(truth_stamps[-1])),
    )
    contacts_summary = {
        "raw_contact_rows": contact_report["raw_contact_rows"],
        "ground_wheel_rows_filtered": contact_report["ground_wheel_rows_filtered"],
        "crop_contact_rows": contact_report["crop_contact_rows"],
        "crop_contact_points": contact_report["crop_contact_points"],
        "distinct_plants_affected": contact_report["distinct_plants_affected"],
        "plant_episode_count": contact_report["plant_episode_count"],
        "crop_pair_episode_count": contact_report["crop_pair_episode_count"],
        "other_collision_episode_count": contact_report["other_collision_episode_count"],
        "truncated_tail_rows": contact_report["truncated_tail_rows"],
        "other_models_affected": contact_report["other_models_affected"],
        "plant_episodes": contact_report["plant_episodes"],
    }

    # Crop span and execution progress coverage
    crop_lo = float(np.min(plants[:, 0]))
    crop_hi = float(np.max(plants[:, 0]))
    crop_span = max(1e-9, crop_hi - crop_lo)
    b_lo, b_hi = float(np.min(metric_b[:, 0])), float(np.max(metric_b[:, 0]))
    c_lo, c_hi = float(np.min(metric_truth[:, 0])), float(np.max(metric_truth[:, 0]))
    b_overlap = max(0.0, min(crop_hi, b_hi) - max(crop_lo, b_lo))
    c_overlap = max(0.0, min(crop_hi, c_hi) - max(crop_lo, c_lo))
    b_route_len = float(np.sum(np.linalg.norm(np.diff(metric_b[:, :2], axis=0), axis=1)))
    coverage_metrics = {
        "b_full_crop_span": bool(comparison.get("field_full_crop_span", comparison.get("full_crop_span", False))),
        "true_crop_x_span_m": [crop_lo, crop_hi],
        "b_x_span_m": [b_lo, b_hi],
        "c_x_span_m": [c_lo, c_hi],
        "b_longitudinal_coverage_fraction": float(min(1.0, b_overlap / crop_span)),
        "c_longitudinal_coverage_fraction": float(min(1.0, c_overlap / crop_span)),
        "c_waypoint_completion_fraction": float(waypoints_completed / waypoints_total) if waypoints_total > 0 else 0.0,
        "c_path_progress_fraction": float(min(1.0, b_vs_c["path_length_m"] / b_route_len)) if b_route_len > 1e-9 else 0.0,
    }

    rotation_drifts = _compute_rotation_drifts(events, times, truth, estimate_t, estimate, entry_pose(comparison), t1)

    # Separate approach vs field metrics using the same phase split as pairwise scores.
    approach_phases = {"entry_connector", "approach"}
    approach_wps = [w for w in mission_wps if w.get("phase") in approach_phases]
    field_wps = [w for w in mission_wps if w.get("phase") not in approach_phases]
    approach_metrics: dict[str, Any] | None = None
    field_metrics: dict[str, Any] | None = None
    if approach_wps:
        field_seqs = {int(w["sequence"]) for w in field_wps}
        app_seqs = {int(w["sequence"]) for w in approach_wps}
        field_starts = [int(e["sim_stamp_ns"]) for e in events if e.get("event") == "waypoint_started" and int(e.get("waypoint_sequence", -1)) in field_seqs]
        app_ends = [int(e["sim_stamp_ns"]) for e in events if e.get("event") == "waypoint_reached" and int(e.get("waypoint_sequence", -1)) in app_seqs]
        phase_split = min(field_starts) if field_starts else (max(app_ends) if app_ends else t1)
        app_route = _odom_to_field_poses(
            np.array([[float(w["x_m"]), float(w["y_m"]), float(w["yaw_rad"])] for w in approach_wps], float),
            entry_pose(comparison),
        )
        fld_route = (
            _odom_to_field_poses(
                np.array([[float(w["x_m"]), float(w["y_m"]), float(w["yaw_rad"])] for w in field_wps], float),
                entry_pose(comparison),
            )
            if len(field_wps) >= 2
            else b
        )
        approach_metrics = _phase_slice_summary(times, truth, app_route, t0, phase_split)
        if phase_split < t1:
            field_metrics = _phase_slice_summary(times, truth, fld_route, phase_split, t1)
    else:
        field_metrics = b_vs_c

    contact_xy_field = np.empty((0, 2), dtype=float)
    if contact_report["plant_episodes"]:
        enu_pts = np.array([ep["sample_mean_position_m"][:2] for ep in contact_report["plant_episodes"]], dtype=float)
        contact_xy_field = field_transform(enu_pts, heading_deg)

    b_min_clear = (comparison.get("sweep") or {}).get("minimum_clearance_m")
    result = dict(
        evidence="simulated",
        run=run.name,
        heading_deg=heading_deg,
        mission_status=status,
        stop_reason=stop_reason,
        completed=status == "mission_complete",
        waypoints_completed=waypoints_completed,
        waypoints_total=waypoints_total,
        mission_start_ns=t0,
        mission_end_ns=t1,
        csv_health={"poses_csv": pose_csv_health, "estimate_csv": est_csv_health},
        a_vs_b=a_vs_b,
        b_vs_c=b_vs_c,
        a_vs_c=a_vs_c,
        estimate_vs_c=estimate_vs_c,
        ground_truth=b_vs_c,
        sensor_estimate=est_vs_b,
        full_route_metrics=(dict(
            a_vs_b=({**summarize(b, route_errors(b, a)),
                     "lanes": comparison.get("lanes", []),
                     "length_delta_m": comparison.get("length_delta_m")}
                    if a_planned and len(a) >= 2 else None),
            b_vs_c=full_b_vs_c,
            a_vs_c=(summarize(truth, route_errors(truth, a), t0, t1)
                    if a_planned and len(a) >= 2 else None),
            estimate_vs_b=full_est_vs_b,
        ) if continuous_run else None),
        coverage=coverage_metrics,
        rotation_drifts_m=rotation_drifts,
        approach_metrics=approach_metrics,
        field_metrics=field_metrics,
        references=dict(
            A_status=a_raw.get("status") if isinstance(a_raw, dict) else None,
            A_waypoints=int(len(a)),
            B_waypoints=int(len(metric_b)),
            A_B_reference_lanes=comparison.get("field_lanes", comparison.get("lanes", [])),
            B_minimum_planned_clearance_m=b_min_clear,
        ),
        plant_clearance=dict(
            minimum_center_to_stem_surface_m=float(np.min(nearest_stem_surface)),
            robot_envelope_radius_m=float(robot_radius_m),
            minimum_after_robot_envelope_m=float(np.min(clearance)),
            below_envelope_samples=int(np.count_nonzero(clearance < 0)),
            nearest_plant_id=str(plants_list[min_plant_idx]["plant_id"]),
        ),
        sweep_c=sweep_c,
        contacts=contacts_summary,
        contact_records=int(contact_report["crop_contact_rows"]),
        limitations=[
            "Plant contacts are a simulated stem/canopy proxy; rows are physics observations, not measured crop yield loss.",
            "The circular robot envelope and 32-gon swept hull are conservative screening envelopes.",
        ],
    )
    if not field_entered:
        result["approach_localization"] = result["estimate_vs_c"]
        for key in ("b_vs_c","a_vs_c","estimate_vs_c","ground_truth","sensor_estimate","field_metrics"):
            result[key] = None
        coverage_metrics.update(c_longitudinal_coverage_fraction=0., c_path_progress_fraction=0.)
    result["field_entered"] = field_entered
    output.mkdir(parents=True, exist_ok=True)
    (output / "trajectory_metrics.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    plot(
        output / "trajectory.png",
        a=a,
        b=b,
        truth=truth,
        times_s=(times - t0) * 1e-9,
        estimate=estimate,
        estimate_times_s=(metric_estimate_t - t0) * 1e-9,
        errors=full_errors,
        loc_xy_mm=loc_xy_err_m * 1000.0,
        loc_yaw_deg=loc_yaw_err_deg,
        plants=plants,
        stem_radii=radii,
        plant_scales=scales,
        bounds=bounds,
        contact_xy=contact_xy_field,
        svg_path=output / "trajectory.svg",
        title=f"Phase 3A Trajectory Evaluation ({run.name}, status={status})",
    )
    return result


def plot(
    path: str | Path,
    a: np.ndarray,
    b: np.ndarray,
    truth: np.ndarray,
    errors: dict[str, np.ndarray],
    plants: np.ndarray,
    *,
    times_s: np.ndarray | None = None,
    estimate: np.ndarray | None = None,
    estimate_times_s: np.ndarray | None = None,
    loc_xy_mm: np.ndarray | None = None,
    loc_yaw_deg: np.ndarray | None = None,
    stem_radii: np.ndarray | None = None,
    plant_scales: np.ndarray | None = None,
    bounds: list[list[float]] | None = None,
    contact_xy: np.ndarray | None = None,
    svg_path: str | Path | None = None,
    title: str = "Phase 3A staged simulation trajectory",
) -> None:
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.collections import PatchCollection
    from matplotlib.lines import Line2D
    from matplotlib.patches import Circle
    import matplotlib.pyplot as plt

    path = Path(path)
    if svg_path is None:
        svg_path = path.with_suffix(".svg")

    fig = plt.figure(figsize=(14.5, 6.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1.0], height_ratios=[1.0, 1.0], hspace=0.34, wspace=0.24)
    ax = fig.add_subplot(gs[:, 0])
    err_ax = fig.add_subplot(gs[0, 1])
    loc_ax = fig.add_subplot(gs[1, 1])

    if bounds is not None and len(bounds) >= 3:
        bpoly = np.vstack([np.asarray(bounds, float), np.asarray(bounds[0], float)])
        ax.plot(bpoly[:, 0], bpoly[:, 1], "-", color="#334155", lw=1.2, alpha=0.85, label="Field boundary")

    if len(plants):
        c_radii = 0.85 * (plant_scales if plant_scales is not None else np.full(len(plants), 0.25))
        s_radii = np.maximum(stem_radii if stem_radii is not None else np.full(len(plants), 0.02), 0.032)
        canopy_patches = [Circle((float(px), float(py)), float(cr)) for (px, py), cr in zip(plants, c_radii)]
        stem_patches = [Circle((float(px), float(py)), float(sr)) for (px, py), sr in zip(plants, s_radii)]
        ax.add_collection(PatchCollection(canopy_patches, facecolor="#22c55e", edgecolor="none", alpha=0.14, zorder=1))
        ax.add_collection(PatchCollection(stem_patches, facecolor="#166534", edgecolor="#14532d", linewidths=0.4, alpha=0.88, zorder=2))

    if len(a) >= 2:
        ax.plot(a[:, 0], a[:, 1], "--", color="#6b7280", lw=1.3, zorder=3, label="A reference")
    ax.plot(b[:, 0], b[:, 1], ":", color="#2563eb", lw=1.8, zorder=4, label="B blind mission")
    ax.plot(truth[:, 0], truth[:, 1], "-", color="#dc2626", lw=2.0, zorder=6, label="C Gazebo ground truth")
    ax.scatter([truth[0, 0]], [truth[0, 1]], s=36, marker="o", color="#dc2626", zorder=7)
    ax.scatter([truth[-1, 0]], [truth[-1, 1]], s=44, marker="^", color="#991b1b", zorder=7)
    if estimate is not None and len(estimate):
        ax.plot(estimate[:, 0], estimate[:, 1], "-", color="#f59e0b", lw=1.25, alpha=0.9, zorder=5, label="Estimate (GNSS/IMU)")
    if contact_xy is not None and len(contact_xy):
        ax.scatter(contact_xy[:, 0], contact_xy[:, 1], s=75, marker="X", color="#000000", linewidths=0.8, zorder=9,
                   label=f"Plant contacts ({len(contact_xy)})")

    handles, labels = ax.get_legend_handles_labels()
    if len(plants):
        plant_handle = Line2D([0], [0], marker="o", color="w", label=f"Maize plants (n={len(plants)})",
                              markerfacecolor="#166534", markeredgecolor="#86efac", markeredgewidth=2.5, markersize=6.5)
        handles.insert(1 if bounds is not None else 0, plant_handle)
        labels.insert(1 if bounds is not None else 0, plant_handle.get_label())

    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("Field x (m)")
    ax.set_ylabel("Field y (m)")
    ax.set_title("Top-down field-local trajectory & plant clearance")
    ax.grid(alpha=0.25)
    ax.legend(handles, labels, fontsize=8, loc="best", framealpha=0.9)

    t_axis = times_s if times_s is not None and len(times_s) == len(errors["lateral_m"]) else np.arange(len(errors["lateral_m"]))
    t_label = "Mission time (s)" if times_s is not None else "Ground-truth sample index"
    err_ax.plot(t_axis, errors["lateral_m"], color="#dc2626", lw=1.4, label="C vs B lateral error")
    err_ax.axhline(0.03, color="#111827", ls="--", lw=1.0, label="±0.03 m controller bound")
    err_ax.axhline(-0.03, color="#111827", ls="--", lw=1.0)
    err_ax.axhline(0.0, color="#9ca3af", ls=":", lw=0.8)
    err_ax.set_xlabel(t_label)
    err_ax.set_ylabel("Signed lateral error (m)")
    err_ax.set_title("Cross-track tracking error (C vs B)")
    err_ax.grid(alpha=0.25)
    err_ax.legend(fontsize=8, loc="best")

    if estimate_times_s is not None and loc_xy_mm is not None and loc_yaw_deg is not None and len(estimate_times_s):
        l1 = loc_ax.plot(estimate_times_s, loc_xy_mm, color="#d97706", lw=1.4, label="XY error (mm)")
        loc_ax.set_xlabel("Mission time (s)")
        loc_ax.set_ylabel("XY error (mm)", color="#b45309")
        loc_ax.tick_params(axis="y", labelcolor="#b45309")
        loc_ax.grid(alpha=0.25)
        yaw_ax = loc_ax.twinx()
        l2 = yaw_ax.plot(estimate_times_s, loc_yaw_deg, color="#7c3aed", lw=1.1, alpha=0.85, label="Yaw error (deg)")
        yaw_ax.axhline(0.0, color="#c4b5fd", ls=":", lw=0.8)
        yaw_ax.set_ylabel("Yaw error (deg)", color="#6d28d9")
        yaw_ax.tick_params(axis="y", labelcolor="#6d28d9")
        lines = l1 + l2
        loc_ax.legend(lines, [ln.get_label() for ln in lines], fontsize=8, loc="best")
        loc_ax.set_title("Localization error (Estimate vs C)")
    else:
        loc_ax.text(0.5, 0.5, "Localization alignment unavailable", ha="center", va="center", transform=loc_ax.transAxes)
        loc_ax.set_axis_off()

    fig.suptitle(title, fontsize=11.5, fontweight="bold")
    fig.subplots_adjust(left=0.06, right=0.93, bottom=0.10, top=0.90, wspace=0.25, hspace=0.38)
    fig.savefig(path, dpi=160)
    if svg_path is not None:
        fig.savefig(Path(svg_path))
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    p.add_argument("runs_root", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--heading-deg", type=float, default=None)
    p.add_argument("--robot-radius-m", type=float, default=0.30)
    p.add_argument("--comparison-path", type=Path, default=None)
    p.add_argument("--a-path", type=Path, default=None)
    args = p.parse_args(argv)
    res = score(
        args.run,
        args.runs_root,
        args.output,
        heading_deg=args.heading_deg,
        robot_radius_m=args.robot_radius_m,
        comparison_path=args.comparison_path,
        a_path=args.a_path,
    )
    summary_out = {k: v for k, v in res.items() if k != "contacts"}
    summary_out["contacts_summary"] = {k: v for k, v in res["contacts"].items() if k != "plant_episodes"}
    print(json.dumps(summary_out, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
