"""Offline evaluation, ablation scoring, and visualization for Phase 3B E2E runs.

Strictly offline: reads simulator ground truth (``scene.json``, ``ground_truth.json``,
``world/poses.csv``, ``world/contacts.csv``) ONLY after execution to score sensor-only
reconnaissance, multiperspective reconstruction, variable-pitch planning, and execution.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import shutil
import subprocess as sp
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import numpy as np


ROBOT_RADIUS_M = 0.30


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def _load_poses_csv(path: Path) -> np.ndarray:
    """Return Nx7 array [t_s, x_enu, y_enu, z_enu, roll, pitch, yaw]."""
    rows = []
    with path.open("r", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            try:
                if "bx" in row:
                    t_s = float(row["stamp_ns"]) * 1e-9
                    roll, pitch, yaw = _quat_to_rpy(
                        float(row["bqx"]), float(row["bqy"]), float(row["bqz"]), float(row["bqw"]),
                    )
                    vals = [t_s, float(row["bx"]), float(row["by"]), float(row["bz"]), roll, pitch, yaw]
                else:
                    t_key = "sim_time_s" if "sim_time_s" in row else next(iter(row.keys()))
                    vals = [
                        float(row[t_key]),
                        float(row["x_m"]),
                        float(row["y_m"]),
                        float(row["z_m"]),
                        float(row["roll_rad"]),
                        float(row["pitch_rad"]),
                        float(row["yaw_rad"]),
                    ]
                if all(math.isfinite(v) for v in vals):
                    rows.append(vals)
            except (TypeError, ValueError, KeyError):
                # Tolerate a partially flushed final line on Gazebo shutdown.
                continue
    if not rows:
        return np.empty((0, 7), dtype=float)
    return np.asarray(rows, dtype=float)


def _enu_to_field(xy_enu: np.ndarray, heading_rad: float) -> np.ndarray:
    c, s = math.cos(-heading_rad), math.sin(-heading_rad)
    rot = np.array([[c, -s], [s, c]], dtype=float)
    return xy_enu @ rot.T


def _pose_at_time(poses: np.ndarray, target_t: float) -> np.ndarray:
    idx = int(np.argmin(np.abs(poses[:, 0] - target_t)))
    return poses[idx]


def _score_single_fit(
    fit_dict: dict[str, Any] | None,
    *,
    offsets_override: list[float] | None,
    true_offsets: list[float],
    true_heading_rad: float,
    origin_pose_field: tuple[float, float, float],
) -> dict[str, Any]:
    """Compare one sensor-frame row fit against true field offsets (offline GT eval only)."""
    if not fit_dict or not fit_dict.get("offsets_m"):
        return {
            "available": False,
            "detected_rows": 0,
            "true_rows": len(true_offsets),
            "row_count_match": False,
        }
    offsets_raw = list(offsets_override) if offsets_override is not None else list(fit_dict["offsets_m"])
    if not offsets_raw:
        return {
            "available": False,
            "detected_rows": 0,
            "true_rows": len(true_offsets),
            "row_count_match": False,
        }
    theta_survey = float(fit_dict["angle_rad"])
    ox, oy, oyaw = origin_pose_field
    # Row direction in field frame: oyaw + theta_survey. True row direction is 0 (mod pi).
    theta_field = _wrap(oyaw + theta_survey)
    if abs(theta_field) > math.pi / 2:
        theta_field = _wrap(theta_field + math.pi)
    heading_err_deg = math.degrees(abs(theta_field))

    # Transform each reconstructed row line from survey frame -> field frame, and evaluate
    # its lateral y-intercept at the field longitudinal midpoint x_field = 0.
    d_s = np.array([math.cos(theta_survey), math.sin(theta_survey)])
    n_s = np.array([-d_s[1], d_s[0]])
    co, so = math.cos(oyaw), math.sin(oyaw)
    r_fo = np.array([[co, -so], [so, co]])
    d_f = r_fo @ d_s
    n_f = r_fo @ n_s
    if d_f[0] < 0:
        d_f = -d_f
        n_f = -n_f

    est_y_at_mid: list[float] = []
    for off in sorted(float(v) for v in offsets_raw):
        pt_s = off * n_s
        pt_f = np.array([ox, oy]) + r_fo @ pt_s
        # Line pt_f + t * d_f intersects x_field = 0 at t = -pt_f[0] / d_f[0].
        t_mid = -pt_f[0] / max(1e-6, d_f[0])
        y_mid = float(pt_f[1] + t_mid * d_f[1])
        est_y_at_mid.append(y_mid)
    est_y_at_mid.sort()

    true_sorted = sorted(float(v) for v in true_offsets)
    # Match reconstructed rows to true rows greedily by distance.
    used_est: set[int] = set()
    matched_errs: list[float] = []
    matched_pairs: list[tuple[float, float]] = []
    for ty in true_sorted:
        best_i = None
        best_d = math.inf
        for i, ey in enumerate(est_y_at_mid):
            if i in used_est:
                continue
            d = abs(ey - ty)
            if d < best_d:
                best_d = d
                best_i = i
        if best_i is not None and best_d <= 0.45:
            used_est.add(best_i)
            matched_errs.append(best_d)
            matched_pairs.append((ty, est_y_at_mid[best_i]))

    true_pitches = [b - a for a, b in zip(true_sorted, true_sorted[1:])]
    est_pitches = [b - a for a, b in zip(est_y_at_mid, est_y_at_mid[1:])]
    pitch_errs: list[float] = []
    lane_errs: list[float] = []
    if len(est_y_at_mid) == len(true_sorted):
        pitch_errs = [abs(ep - tp) for ep, tp in zip(est_pitches, true_pitches)]
        true_lanes = [0.5 * (a + b) for a, b in zip(true_sorted, true_sorted[1:])]
        est_lanes = [0.5 * (a + b) for a, b in zip(est_y_at_mid, est_y_at_mid[1:])]
        lane_errs = [abs(el - tl) for el, tl in zip(est_lanes, true_lanes)]

    return {
        "available": True,
        "reliable": bool(fit_dict.get("reliable", False)),
        "detected_rows": len(est_y_at_mid),
        "true_rows": len(true_sorted),
        "matched_rows": len(matched_errs),
        "row_count_match": len(est_y_at_mid) == len(true_sorted),
        "heading_error_deg": round(heading_err_deg, 3),
        "est_y_field_m": [round(v, 4) for v in est_y_at_mid],
        "true_y_field_m": [round(v, 4) for v in true_sorted],
        "per_row_abs_err_m": [round(v, 4) for v in matched_errs],
        "mean_row_err_m": round(float(np.mean(matched_errs)), 4) if matched_errs else None,
        "max_row_err_m": round(float(np.max(matched_errs)), 4) if matched_errs else None,
        "est_pitches_m": [round(v, 4) for v in est_pitches],
        "true_pitches_m": [round(v, 4) for v in true_pitches],
        "per_aisle_pitch_err_m": [round(v, 4) for v in pitch_errs],
        "mean_pitch_err_m": round(float(np.mean(pitch_errs)), 4) if pitch_errs else None,
        "max_pitch_err_m": round(float(np.max(pitch_errs)), 4) if pitch_errs else None,
        "per_aisle_lane_center_err_m": [round(v, 4) for v in lane_errs],
        "mean_lane_center_err_m": round(float(np.mean(lane_errs)), 4) if lane_errs else None,
        "max_lane_center_err_m": round(float(np.max(lane_errs)), 4) if lane_errs else None,
    }


def _score_contacts(contacts_path: Path) -> dict[str, Any]:
    if not contacts_path.is_file():
        return {"available": False, "crop_contact_events": 0, "distinct_plants": []}
    events = 0
    plants: set[str] = set()
    with contacts_path.open("r", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            c1 = (row.get("collision1") or row.get("model1") or "").strip()
            c2 = (row.get("collision2") or row.get("model2") or "").strip()
            pair = f"{c1} {c2}"
            if "plant_" in pair:
                events += 1
                for tok in (c1, c2):
                    if "plant_" in tok:
                        plants.add(tok.split("::")[0])
    return {
        "available": True,
        "crop_contact_events": events,
        "distinct_plant_count": len(plants),
        "distinct_plants": sorted(plants),
    }


def _load_events_summary(events_path: Path, mission_path: Path) -> dict[str, Any]:
    if not events_path.is_file():
        return {"available": False}
    total_wps = 0
    if mission_path.is_file():
        total_wps = len(json.loads(mission_path.read_text()).get("waypoints", []))
    completed = 0
    final_status = None
    stop_reason = None
    t_first = None
    t_last = None
    with events_path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            ev = json.loads(line)
            ts = ev.get("sim_time_s")
            if ts is None and isinstance(ev.get("sim_stamp_ns"), (int, float)):
                ts = float(ev["sim_stamp_ns"]) * 1e-9
            if isinstance(ts, (int, float)):
                if t_first is None:
                    t_first = float(ts)
                t_last = float(ts)
            kind = ev.get("event") or ev.get("type") or ""
            if kind in {"waypoint_reached", "waypoint_completed"}:
                idx_val = ev.get("waypoint_sequence", ev.get("waypoint_index", completed))
                completed = max(completed, int(idx_val) + 1)
            if isinstance(ev.get("completed_waypoint_count"), int):
                completed = max(completed, int(ev["completed_waypoint_count"]))
            if "mission_complete" in kind or ev.get("status") == "MISSION_COMPLETE":
                final_status = "MISSION_COMPLETE"
            if kind in {"abort", "safety_stop", "mission_aborted", "abort_triggered"} or ev.get("abort_reason"):
                stop_reason = ev.get("reason") or ev.get("abort_reason") or kind
                if final_status is None:
                    final_status = "SAFETY_STOP"
    return {
        "available": True,
        "waypoints_completed": completed,
        "waypoints_total": total_wps,
        "completion_fraction": round(completed / total_wps, 4) if total_wps else 0.0,
        "final_status": final_status or ("MISSION_COMPLETE" if total_wps and completed >= total_wps else "INCOMPLETE"),
        "stop_reason": stop_reason,
        "t_start_s": t_first,
        "t_end_s": t_last,
        "duration_sim_s": round(t_last - t_first, 2) if (t_first is not None and t_last is not None) else None,
    }


def evaluate_run(run_dir: Path, scene_dir: Path) -> dict[str, Any]:
    """Run full offline evaluation and generate comparison & trajectory plots."""
    run_dir = Path(run_dir).resolve()
    scene_dir = Path(scene_dir).resolve()
    scene = json.loads((scene_dir / "scene.json").read_text())
    gt = json.loads((scene_dir / "ground_truth.json").read_text())
    true_offsets = [float(v) for v in scene["offsets_m"]]
    heading_rad = math.radians(float(scene["heading_deg"]))
    length_m = float(scene["length_m"])
    half_len = length_m / 2.0

    poses_enu = _load_poses_csv(run_dir / "world/poses.csv")
    if len(poses_enu) == 0:
        raise RuntimeError(f"Empty poses.csv in {run_dir / 'world/poses.csv'}")
    xy_field_all = _enu_to_field(poses_enu[:, 1:3], heading_rad)
    yaw_field_all = np.array([_wrap(y - heading_rad) for y in poses_enu[:, 6]])

    decision_path = run_dir / "survey/decision.json"
    decision = json.loads(decision_path.read_text()) if decision_path.is_file() else {}
    history = decision.get("history", [])
    t0_survey = float(history[0]["stamp_s"]) if history else float(poses_enu[0, 0])
    t1_survey = float(history[-1]["stamp_s"]) if history else float(poses_enu[0, 0])

    # True initial pose of View 0 in field frame (offline evaluation ONLY!).
    p0 = _pose_at_time(poses_enu, t0_survey)
    p0_f_xy = _enu_to_field(p0[1:3][None, :], heading_rad)[0]
    p0_f_yaw = _wrap(float(p0[6]) - heading_rad)
    origin_pose_field = (float(p0_f_xy[0]), float(p0_f_xy[1]), float(p0_f_yaw))

    single_score = _score_single_fit(
        decision.get("single_view_fit"),
        offsets_override=None,
        true_offsets=true_offsets,
        true_heading_rad=heading_rad,
        origin_pose_field=origin_pose_field,
    )
    final_fit = decision.get("final_fit") or {}
    unilateral_score = _score_single_fit(
        final_fit,
        offsets_override=final_fit.get("unilateral_offsets_m"),
        true_offsets=true_offsets,
        true_heading_rad=heading_rad,
        origin_pose_field=origin_pose_field,
    )
    bilateral_score = _score_single_fit(
        final_fit,
        offsets_override=None,
        true_offsets=true_offsets,
        true_heading_rad=heading_rad,
        origin_pose_field=origin_pose_field,
    )
    improvement_mm = None
    if single_score.get("mean_row_err_m") is not None and bilateral_score.get("mean_row_err_m") is not None:
        improvement_mm = round((single_score["mean_row_err_m"] - bilateral_score["mean_row_err_m"]) * 1000.0, 2)

    recon_ablation = {
        "survey_status": decision.get("status"),
        "survey_reason": decision.get("reason"),
        "observations": decision.get("observations", 0),
        "travel_m": decision.get("travel_m", 0.0),
        "elapsed_wall_s": decision.get("elapsed_wall_s", 0.0),
        "bilateral_rows": int(sum(bool(b) for b in final_fit.get("bilateral", []))),
        "mean_bilateral_shift_m": (
            round(float(np.mean(final_fit["bilateral_shifts_m"])), 4)
            if final_fit.get("bilateral_shifts_m") else 0.0
        ),
        "single_view": single_score,
        "unilateral_pooled": unilateral_score,
        "multiperspective_bilateral": bilateral_score,
        "row_err_improvement_vs_single_mm": improvement_mm,
    }

    # Mission execution & per-aisle scoring
    events_summary = _load_events_summary(run_dir / "events.jsonl", run_dir / "mission.json")
    contacts = _score_contacts(run_dir / "world/contacts.csv")

    exec_mask = poses_enu[:, 0] >= (events_summary.get("t_start_s") or (t1_survey + 0.5))
    if np.count_nonzero(exec_mask) < 5:
        exec_xy = np.empty((0, 2), dtype=float)
        exec_poses = np.empty((0, 7), dtype=float)
    else:
        exec_xy = xy_field_all[exec_mask]
        exec_poses = poses_enu[exec_mask]

    plants_xy = np.array([[p["x_m"], p["y_m"]] for p in gt["plants"]], dtype=float)
    plants_r = np.array([float(p["radius_m"]) for p in gt["plants"]], dtype=float)

    # Planned path in field frame (mapped using true live pose at mission start for offline display).
    plan_path = run_dir / "mission_plan.json"
    plan = json.loads(plan_path.read_text()) if plan_path.is_file() else {}
    planned_xy_field = np.empty((0, 2), dtype=float)
    if plan.get("waypoints_survey"):
        co, so = math.cos(p0_f_yaw), math.sin(p0_f_yaw)
        r_fo = np.array([[co, -so], [so, co]])
        pts = np.array([[w["x_survey_m"], w["y_survey_m"]] for w in plan["waypoints_survey"]], dtype=float)
        planned_xy_field = pts @ r_fo.T + np.array([p0_f_xy[0], p0_f_xy[1]])

    per_aisle: list[dict[str, Any]] = []
    min_overall_clearance = math.inf
    if len(exec_xy):
        # Compute minimum physical stem clearance over entire execution trajectory.
        for start_i in range(0, len(exec_xy), 512):
            chunk = exec_xy[start_i:start_i + 512]
            dmat = np.hypot(
                chunk[:, None, 0] - plants_xy[None, :, 0],
                chunk[:, None, 1] - plants_xy[None, :, 1],
            ) - (ROBOT_RADIUS_M + plants_r[None, :])
            min_overall_clearance = min(min_overall_clearance, float(np.min(dmat)))

    for idx, (r0, r1) in enumerate(zip(true_offsets, true_offsets[1:])):
        true_w = r1 - r0
        true_c = 0.5 * (r0 + r1)
        planned_w = None
        planned_c = None
        if bilateral_score.get("row_count_match"):
            ey = bilateral_score["est_y_field_m"]
            planned_w = ey[idx + 1] - ey[idx]
            planned_c = 0.5 * (ey[idx] + ey[idx + 1])

        in_aisle = np.zeros(len(exec_xy), dtype=bool)
        if len(exec_xy):
            in_aisle = (
                (exec_xy[:, 0] >= -half_len)
                & (exec_xy[:, 0] <= half_len)
                & (exec_xy[:, 1] >= r0)
                & (exec_xy[:, 1] <= r1)
            )
        aisle_pts = exec_xy[in_aisle]
        if len(aisle_pts) >= 3:
            lat_errs = np.abs(aisle_pts[:, 1] - true_c)
            rmse = float(np.sqrt(np.mean(lat_errs ** 2)))
            max_err = float(np.max(lat_errs))
            cov_span = float(np.max(aisle_pts[:, 0]) - np.min(aisle_pts[:, 0]))
            cov_frac = min(1.0, cov_span / max(1e-6, length_m))
            dmat = np.hypot(
                aisle_pts[:, None, 0] - plants_xy[None, :, 0],
                aisle_pts[:, None, 1] - plants_xy[None, :, 1],
            ) - (ROBOT_RADIUS_M + plants_r[None, :])
            aisle_min_clr = float(np.min(dmat))
        else:
            rmse = max_err = aisle_min_clr = None
            cov_frac = 0.0

        per_aisle.append({
            "aisle_index": idx,
            "true_width_m": round(true_w, 4),
            "reconstructed_width_m": round(planned_w, 4) if planned_w is not None else None,
            "width_err_m": round(abs(planned_w - true_w), 4) if planned_w is not None else None,
            "true_center_y_m": round(true_c, 4),
            "reconstructed_center_y_m": round(planned_c, 4) if planned_c is not None else None,
            "center_err_m": round(abs(planned_c - true_c), 4) if planned_c is not None else None,
            "actual_centering_rmse_m": round(rmse, 4) if rmse is not None else None,
            "actual_centering_max_err_m": round(max_err, 4) if max_err is not None else None,
            "actual_min_stem_clearance_m": round(aisle_min_clr, 4) if aisle_min_clr is not None else None,
            "longitudinal_coverage_frac": round(cov_frac, 3),
            "samples": int(len(aisle_pts)),
        })

    terrain_dynamics = {
        "terrain_level": scene.get("terrain", {}).get("level", "T0"),
        "max_abs_roll_deg": round(float(np.degrees(np.max(np.abs(poses_enu[:, 4])))), 3),
        "max_abs_pitch_deg": round(float(np.degrees(np.max(np.abs(poses_enu[:, 5])))), 3),
        "z_range_m": round(float(np.ptp(poses_enu[:, 3])), 4),
    }

    eval_out = {
        "scene": {
            "stage": scene["stage"],
            "seed": scene["seed"],
            "rows": scene["rows"],
            "length_m": length_m,
            "true_pitches_m": [round(b - a, 4) for a, b in zip(true_offsets, true_offsets[1:])],
            "heading_deg": scene["heading_deg"],
            "terrain_level": terrain_dynamics["terrain_level"],
            "emerged_plants": scene["emerged"],
            "missing_plants": scene["missing"],
        },
        "recon_ablation": recon_ablation,
        "execution": {
            "events": events_summary,
            "contacts": contacts,
            "min_overall_stem_clearance_m": (
                round(min_overall_clearance, 4) if math.isfinite(min_overall_clearance) else None
            ),
            "per_aisle": per_aisle,
            "mean_aisle_coverage_frac": (
                round(float(np.mean([a["longitudinal_coverage_frac"] for a in per_aisle])), 3)
                if per_aisle else 0.0
            ),
        },
        "terrain_dynamics": terrain_dynamics,
    }
    eval_dir = run_dir / "eval"
    eval_dir.mkdir(exist_ok=True)
    (eval_dir / "evaluation.json").write_text(json.dumps(eval_out, indent=2, allow_nan=False) + "\n")

    # Generate plots
    _plot_recon_compare(
        eval_dir / "recon_compare.png",
        scene=scene,
        plants_xy=plants_xy,
        survey_xy=xy_field_all[poses_enu[:, 0] <= t1_survey + 0.5],
        single_score=single_score,
        unilateral_score=unilateral_score,
        bilateral_score=bilateral_score,
        eval_out=eval_out,
    )
    _plot_trajectory(
        eval_dir / "trajectory.png",
        scene=scene,
        plants_xy=plants_xy,
        plants_r=plants_r,
        survey_xy=xy_field_all[poses_enu[:, 0] <= t1_survey + 0.5],
        planned_xy=planned_xy_field,
        exec_xy=exec_xy,
        eval_out=eval_out,
    )
    return eval_out


def _plot_recon_compare(
    out_path: Path,
    *,
    scene: dict[str, Any],
    plants_xy: np.ndarray,
    survey_xy: np.ndarray,
    single_score: dict[str, Any],
    unilateral_score: dict[str, Any],
    bilateral_score: dict[str, Any],
    eval_out: dict[str, Any],
) -> None:
    half = float(scene["length_m"]) / 2.0
    true_offsets = [float(v) for v in scene["offsets_m"]]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.5), dpi=130)

    ax1.scatter(plants_xy[:, 0], plants_xy[:, 1], s=14, c="#2e7d32", alpha=0.75, label="True maize stems (eval GT)")
    for i, ty in enumerate(true_offsets):
        ax1.plot([-half, half], [ty, ty], color="#1b5e20", lw=1.2, ls=":", alpha=0.8,
                 label="True row centerline" if i == 0 else None)
    if single_score.get("available"):
        for i, sy in enumerate(single_score["est_y_field_m"]):
            ax1.plot([-half, half], [sy, sy], color="#f57c00", lw=2.0, ls="--", alpha=0.9,
                     label=f"Single-view (View 0, err={single_score.get('mean_row_err_m') or 0:.3f}m)" if i == 0 else None)
    if bilateral_score.get("available"):
        for i, by in enumerate(bilateral_score["est_y_field_m"]):
            ax1.plot([-half, half], [by, by], color="#0277bd", lw=2.4, ls="-", alpha=0.95,
                     label=f"Multiperspective bilateral (err={bilateral_score.get('mean_row_err_m') or 0:.3f}m)" if i == 0 else None)
    if len(survey_xy):
        ax1.plot(survey_xy[:, 0], survey_xy[:, 1], color="#6a1b9a", lw=2.0, label="Adaptive recon sweep")
        ax1.scatter([survey_xy[0, 0]], [survey_xy[0, 1]], s=55, c="#6a1b9a", marker="o", zorder=5)
    ax1.set_aspect("equal", adjustable="box")
    ax1.set_xlabel("Field x (m)")
    ax1.set_ylabel("Field y (m)")
    ax1.set_title(
        f"Reconnaissance & Multiperspective Fit ({scene['stage']}, {eval_out['terrain_dynamics']['terrain_level']})\n"
        f"True pitches={eval_out['scene']['true_pitches_m']} m | obs={eval_out['recon_ablation']['observations']} | "
        f"travel={eval_out['recon_ablation']['travel_m']:.2f} m"
    )
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc="best", fontsize=8)

    # Bar chart comparing single-view vs unilateral pooled vs multiperspective bilateral error
    labels = ["Single-View\n(View 0)", "Multipersp.\nUnilateral", "Multipersp.\nBilateral"]
    row_errs_cm = [
        (s.get("mean_row_err_m") or 0.0) * 100.0 if s.get("mean_row_err_m") is not None else np.nan
        for s in (single_score, unilateral_score, bilateral_score)
    ]
    pitch_errs_cm = [
        (s.get("mean_pitch_err_m") or 0.0) * 100.0 if s.get("mean_pitch_err_m") is not None else np.nan
        for s in (single_score, unilateral_score, bilateral_score)
    ]
    x = np.arange(len(labels))
    w = 0.34
    bars1 = ax2.bar(x - w / 2, np.nan_to_num(row_errs_cm, nan=0.0), w, color=["#fb8c00", "#8e24aa", "#0288d1"], label="Mean row offset error (cm)")
    bars2 = ax2.bar(x + w / 2, np.nan_to_num(pitch_errs_cm, nan=0.0), w, color=["#ffcc80", "#ce93d8", "#81d4fa"], label="Mean aisle pitch error (cm)")
    y_top = max([1.0, *[v for v in (*row_errs_cm, *pitch_errs_cm) if not math.isnan(v)]])
    ax2.set_ylim(0.0, y_top * 1.22)
    for bars, vals in ((bars1, row_errs_cm), (bars2, pitch_errs_cm)):
        for bar, val in zip(bars, vals):
            txt = "N/A" if math.isnan(val) else f"{val:.1f}"
            ax2.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + y_top * 0.025, txt, ha="center", va="bottom", fontsize=8.5)
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels)
    ax2.set_ylabel("Error (cm)")
    ax2.set_title("Objective B: Single-View vs Multiperspective Bilateral Ablation")
    ax2.grid(True, axis="y", alpha=0.25)
    ax2.legend(fontsize=8.5)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def _plot_trajectory(
    out_path: Path,
    *,
    scene: dict[str, Any],
    plants_xy: np.ndarray,
    plants_r: np.ndarray,
    survey_xy: np.ndarray,
    planned_xy: np.ndarray,
    exec_xy: np.ndarray,
    eval_out: dict[str, Any],
) -> None:
    half = float(scene["length_m"]) / 2.0
    true_offsets = [float(v) for v in scene["offsets_m"]]
    fig, ax = plt.subplots(figsize=(11.5, 6.2), dpi=130)

    # Ideal A centerlines from GT (evaluation only)
    for i, (r0, r1) in enumerate(zip(true_offsets, true_offsets[1:])):
        cy = 0.5 * (r0 + r1)
        ax.plot([-half, half], [cy, cy], color="#9e9e9e", lw=2.2, ls=":", label="A: Ideal GT aisle centerline" if i == 0 else None)
        ax.text(half + 0.15, cy, f"Aisle {i}: {r1-r0:.2f}m", va="center", fontsize=8.5, color="#424242")

    ax.scatter(plants_xy[:, 0], plants_xy[:, 1], s=18, c="#2e7d32", alpha=0.8, label="Physical maize stems")
    if len(survey_xy):
        ax.plot(survey_xy[:, 0], survey_xy[:, 1], color="#8e24aa", lw=1.8, alpha=0.85, label="Reconnaissance sweep")
    if len(planned_xy):
        ax.plot(planned_xy[:, 0], planned_xy[:, 1], color="#0288d1", lw=2.0, ls="--", alpha=0.9, label="B: Sensor-only variable-pitch plan")
    if len(exec_xy):
        ax.plot(exec_xy[:, 0], exec_xy[:, 1], color="#d32f2f", lw=2.2, alpha=0.95, label="C: Executed physical trajectory")
        ax.scatter([exec_xy[0, 0]], [exec_xy[0, 1]], s=60, c="#0288d1", marker="^", zorder=6)
        ax.scatter([exec_xy[-1, 0]], [exec_xy[-1, 1]], s=70, c="#d32f2f", marker="X", zorder=6)

    ev = eval_out["execution"]
    ev_s = ev["events"]
    contacts = ev["contacts"]
    td = eval_out["terrain_dynamics"]
    clr_str = f"{ev['min_overall_stem_clearance_m']*100:.1f} cm" if ev["min_overall_stem_clearance_m"] is not None else "N/A"
    ax.set_title(
        f"A vs B vs C — {scene['stage']} | {td['terrain_level']} | pitches={eval_out['scene']['true_pitches_m']} m\n"
        f"Status={ev_s.get('final_status', 'N/A')} ({ev_s.get('waypoints_completed', 0)}/{ev_s.get('waypoints_total', 0)} WPs) | "
        f"Contacts={contacts['crop_contact_events']} | Min stem clearance={clr_str} | "
        f"Max roll/pitch={td['max_abs_roll_deg']:.2f}°/{td['max_abs_pitch_deg']:.2f}°"
    )
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("Field x (m)")
    ax.set_ylabel("Field y (m)")
    ax.grid(True, alpha=0.25)
    ax.legend(loc="upper left", fontsize=8.5)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def render_e2e_videos(run_dir: Path, scene_dir: Path, *, fps: int = 10) -> dict[str, str]:
    """Render top-down animated MP4 and side-by-side combined MP4 with pov.mp4."""
    run_dir = Path(run_dir).resolve()
    scene_dir = Path(scene_dir).resolve()
    scene = json.loads((scene_dir / "scene.json").read_text())
    gt = json.loads((scene_dir / "ground_truth.json").read_text())
    heading_rad = math.radians(float(scene["heading_deg"]))
    poses_enu = _load_poses_csv(run_dir / "world/poses.csv")
    if len(poses_enu) < 2:
        return {}
    xy_f = _enu_to_field(poses_enu[:, 1:3], heading_rad)
    yaw_f = np.array([_wrap(y - heading_rad) for y in poses_enu[:, 6]])
    t_s = poses_enu[:, 0]
    plants_xy = np.array([[p["x_m"], p["y_m"]] for p in gt["plants"]], dtype=float)
    true_offsets = [float(v) for v in scene["offsets_m"]]
    half = float(scene["length_m"]) / 2.0

    # Sample at ~10 fps sim-time (capped to 250 frames so rendering takes ~5 s).
    n_frames = min(260, max(40, int((t_s[-1] - t_s[0]) * 1.5)))
    sample_ts = np.linspace(t_s[0], t_s[-1], n_frames)
    idxs = np.searchsorted(t_s, sample_ts).clip(0, len(t_s) - 1)

    tmp_dir = run_dir / "eval/topdown_frames"
    if tmp_dir.exists():
        shutil.rmtree(tmp_dir)
    tmp_dir.mkdir(parents=True)

    xmin = min(float(np.min(xy_f[:, 0])), -half - 2.0) - 0.8
    xmax = max(float(np.max(xy_f[:, 0])), half + 2.0) + 0.8
    ymin = min(float(np.min(xy_f[:, 1])), min(true_offsets) - 1.5) - 0.8
    ymax = max(float(np.max(xy_f[:, 1])), max(true_offsets) + 1.5) + 0.8

    fig, ax = plt.subplots(figsize=(6.4, 4.8), dpi=100)
    for k, idx in enumerate(idxs):
        ax.clear()
        for r0, r1 in zip(true_offsets, true_offsets[1:]):
            ax.plot([-half, half], [0.5 * (r0 + r1)] * 2, color="#bdbdbd", ls=":", lw=1.4)
        ax.scatter(plants_xy[:, 0], plants_xy[:, 1], s=14, c="#2e7d32", alpha=0.8)
        ax.plot(xy_f[:idx + 1, 0], xy_f[:idx + 1, 1], color="#d32f2f", lw=1.8)
        rx, ry, ryaw = xy_f[idx, 0], xy_f[idx, 1], yaw_f[idx]
        ax.add_patch(Circle((rx, ry), ROBOT_RADIUS_M, fc="#ff5252", ec="#b71c1c", alpha=0.55, zorder=5))
        ax.arrow(rx, ry, 0.45 * math.cos(ryaw), 0.45 * math.sin(ryaw),
                 head_width=0.14, color="#b71c1c", zorder=6)
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(f"{scene['stage']} | {scene.get('terrain', {}).get('level', 'T0')} | t={t_s[idx]:.1f}s")
        ax.grid(True, alpha=0.2)
        fig.tight_layout()
        fig.savefig(tmp_dir / f"f_{k:04d}.png")
    plt.close(fig)

    out_top = run_dir / "topdown.mp4"
    sp.run([
        "ffmpeg", "-y", "-framerate", str(fps), "-i", str(tmp_dir / "f_%04d.png"),
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out_top),
    ], check=True, stdout=sp.DEVNULL, stderr=sp.DEVNULL)
    shutil.rmtree(tmp_dir)
    out: dict[str, str] = {"topdown": str(out_top)}

    pov = run_dir / "pov.mp4"
    if pov.is_file():
        out_comb = run_dir / "combined.mp4"
        sp.run([
            "ffmpeg", "-y", "-i", str(pov), "-i", str(out_top),
            "-filter_complex", "[0:v]scale=640:480[v0];[1:v]scale=640:480[v1];[v0][v1]hstack=inputs=2[v]",
            "-map", "[v]", "-shortest", "-c:v", "libx264", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(out_comb),
        ], check=True, stdout=sp.DEVNULL, stderr=sp.DEVNULL)
        out["combined"] = str(out_comb)
    return out
