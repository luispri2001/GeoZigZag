"""3-layer separated evaluation, safety-margin profiling, and failure taxonomy for Phase 3D.

Strictly separates metrics into:
  1. Reconstruction (row count, bilateral coverage, lateral/pitch/length/bearing accuracy)
  2. GPS mission generation & export (WGS84 waypoint accuracy vs GT aisles, wall clearance, 4 formats)
  3. Nav2 physical tracking & safety (goals completed, per-aisle RMSE, clearance vs 0.30 m disk
     AND vs 0.26 m actual wheel half-width, phase/location-classified physical contacts)

Ground truth (poses.csv, contacts.csv, ground_truth.json) is strictly offline evaluation-only.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

from experiments.phase3c.eval_phase3c import (
    _enu_to_field,
    _load_poses_csv,
    _plot_gps_and_field,
    _world_spherical_origin,
    render_synchronized_videos,
)
from geozigzag.geometry import ll_to_xy, normalize_angle


PLANNING_DISK_RADIUS_M = 0.30
WILDBOAR_HALF_WIDTH_M = 0.26


def _analyze_contacts_detailed(
    contacts_csv: Path,
    heading_rad: float,
    half_len: float,
    exec_start_sim_s: float | None,
    planned_far_x_m: float | None,
) -> dict[str, Any]:
    if not contacts_csv.is_file():
        return {
            "available": False,
            "crop_contact_events": 0,
            "crop_contact_rows": 0,
            "recon_crop_events": 0,
            "exec_crop_events": 0,
            "total_rows": 0,
            "contact_locations": [],
            "dominant_location_class": "NONE",
        }
    total = 0
    crop_rows = 0
    events = 0
    recon_events = 0
    exec_events = 0
    in_contact = False
    c_mod, s_mod = math.cos(heading_rad), math.sin(heading_rad)
    locations: list[dict[str, Any]] = []
    class_counts: dict[str, int] = {}

    with contacts_csv.open(encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        for r in reader:
            total += 1
            c1 = (r.get("collision1") or "").lower()
            c2 = (r.get("collision2") or "").lower()
            pair = f"{c1} {c2}"
            is_crop = any(tok in pair for tok in ("maize", "stalk", "crop", "stem", "plant")) and "soil" not in pair
            if is_crop:
                crop_rows += 1
                if not in_contact:
                    events += 1
                    in_contact = True
                    try:
                        t_s = float(r["stamp_ns"]) * 1e-9
                        ex, ey = float(r["x"]), float(r["y"])
                        fx = c_mod * ex + s_mod * ey
                        fy = -s_mod * ex + c_mod * ey
                    except (KeyError, ValueError, TypeError):
                        t_s, fx, fy = 0.0, 0.0, 0.0
                    phase = "recon" if (exec_start_sim_s is not None and t_s < exec_start_sim_s) else "exec"
                    if phase == "recon":
                        recon_events += 1
                    else:
                        exec_events += 1
                    # Classify geometric location of contact
                    if planned_far_x_m is not None and planned_far_x_m < half_len - 1.0 and abs(fx - planned_far_x_m) <= 1.2:
                        loc_cls = "TRUNCATED_SPAN_TURN"
                    elif fx < -half_len + 0.65 or fx > half_len - 0.65:
                        loc_cls = "HEADLAND_ENTRY_EXIT"
                    else:
                        loc_cls = "AISLE_LATERAL"
                    class_counts[loc_cls] = class_counts.get(loc_cls, 0) + 1
                    if len(locations) < 40:
                        locations.append({
                            "t_s": round(t_s, 3),
                            "phase": phase,
                            "field_x_m": round(fx, 3),
                            "field_y_m": round(fy, 3),
                            "location_class": loc_cls,
                            "pair": pair[:120],
                        })
            else:
                in_contact = False

    dominant = max(class_counts, key=class_counts.get) if class_counts else "NONE"
    return {
        "available": True,
        "crop_contact_events": events,
        "crop_contact_rows": crop_rows,
        "recon_crop_events": recon_events,
        "exec_crop_events": exec_events,
        "total_rows": total,
        "location_breakdown": class_counts,
        "dominant_location_class": dominant,
        "contact_locations": locations,
    }


def _plot_aisle_margin_profile(
    out_path: Path,
    *,
    run_name: str,
    scene: dict[str, Any],
    true_offsets: list[float],
    plants_xy: np.ndarray,
    exec_xy: np.ndarray,
    wp_field: np.ndarray,
) -> None:
    n_aisles = max(1, len(true_offsets) - 1)
    half_len = float(scene["length_m"]) / 2.0
    fig, axes = plt.subplots(n_aisles, 1, figsize=(11.0, max(3.0, 2.3 * n_aisles)), dpi=125, sharex=True)
    if n_aisles == 1:
        axes = [axes]

    for i, (r0, r1) in enumerate(zip(true_offsets, true_offsets[1:])):
        ax = axes[i]
        cy = 0.5 * (r0 + r1)
        width_m = r1 - r0
        nom_disk_clr = 0.5 * width_m - PLANNING_DISK_RADIUS_M
        ax.axhline(0.0, color="#6b7280", ls=":", lw=1.2, label="True aisle center" if i == 0 else None)
        ax.axhline(nom_disk_clr * 100.0, color="#dc2626", ls="--", lw=1.0, alpha=0.8, label="±(0.30 m disk margin)" if i == 0 else None)
        ax.axhline(-nom_disk_clr * 100.0, color="#dc2626", ls="--", lw=1.0, alpha=0.8)
        ax.axhspan(-nom_disk_clr * 100.0, nom_disk_clr * 100.0, color="#dcfce7", alpha=0.35)

        # Planned GPS waypoints inside aisle
        if len(wp_field):
            m_wp = (wp_field[:, 0] >= -half_len) & (wp_field[:, 0] <= half_len) & (wp_field[:, 1] >= r0) & (wp_field[:, 1] <= r1)
            if np.any(m_wp):
                sub_wp = wp_field[m_wp]
                order = np.argsort(sub_wp[:, 0])
                ax.plot(sub_wp[order, 0], (sub_wp[order, 1] - cy) * 100.0, color="#0284c7", lw=1.8, ls="--",
                        label="Exported GPS WPs" if i == 0 else None)

        # Physical trajectory inside aisle
        if len(exec_xy):
            m_ex = (exec_xy[:, 0] >= -half_len) & (exec_xy[:, 0] <= half_len) & (exec_xy[:, 1] >= r0) & (exec_xy[:, 1] <= r1)
            if np.any(m_ex):
                sub_ex = exec_xy[m_ex]
                errs_cm = (sub_ex[:, 1] - cy) * 100.0
                d_stems = np.min(
                    np.hypot(sub_ex[:, 0:1] - plants_xy[:, 0:1].T, sub_ex[:, 1:2] - plants_xy[:, 1:2].T),
                    axis=1,
                )
                min_disk_cm = (float(np.min(d_stems)) - PLANNING_DISK_RADIUS_M) * 100.0
                min_wheel_cm = (float(np.min(d_stems)) - WILDBOAR_HALF_WIDTH_M) * 100.0
                rmse_cm = float(np.sqrt(np.mean(errs_cm ** 2)))
                ax.plot(sub_ex[:, 0], errs_cm, color="#b91c1c", lw=2.0, label="Nav2 physical track" if i == 0 else None)
                ax.set_title(
                    f"Aisle {i + 1} (width={width_m:.2f} m, nom. 0.30m-disk clr={nom_disk_clr*100:.1f} cm) | "
                    f"RMSE={rmse_cm:.1f} cm | Min disk clr={min_disk_cm:+.1f} cm (wheel clr={min_wheel_cm:+.1f} cm)",
                    fontsize=9.5,
                )
            else:
                ax.set_title(f"Aisle {i + 1} (width={width_m:.2f} m) — NOT VISITED", fontsize=9.5)
        ax.set_ylabel("Lat. err (cm)", fontsize=8.5)
        ax.grid(True, alpha=0.25)
        if i == 0:
            ax.legend(loc="upper right", fontsize=8, ncol=4)

    axes[-1].set_xlabel("Field longitudinal x (m)")
    fig.suptitle(f"{run_name} — Per-Aisle Lateral Tracking & Safety-Margin Profile (heading={scene['heading_deg']}°)", fontsize=11)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def evaluate_phase3d_run(
    run_dir: Path,
    scene_dir: Path,
    session_dir: Path,
    *,
    exec_start_sim_s: float | None = None,
    operator_edits: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Produce strictly separated 3-layer metrics, failure taxonomy, and margin plots."""
    run_dir = Path(run_dir).resolve()
    scene_dir = Path(scene_dir).resolve()
    session_dir = Path(session_dir).resolve()
    eval_dir = run_dir / "eval"
    eval_dir.mkdir(parents=True, exist_ok=True)

    scene = json.loads((scene_dir / "scene.json").read_text(encoding="utf-8"))
    gt = json.loads((scene_dir / "ground_truth.json").read_text(encoding="utf-8"))
    world_lat0, world_lon0 = _world_spherical_origin(scene_dir)
    heading_rad = math.radians(float(scene["heading_deg"]))
    true_offsets = sorted(float(v) for v in scene["offsets_m"])
    true_pitches = [round(b - a, 4) for a, b in zip(true_offsets, true_offsets[1:])]
    true_aisle_ys = [0.5 * (a + b) for a, b in zip(true_offsets, true_offsets[1:])]
    true_length_m = float(scene["length_m"])
    half_len = true_length_m / 2.0
    plants_xy = np.asarray([[float(p["x_m"]), float(p["y_m"])] for p in gt["plants"]], dtype=float)

    decision_path = session_dir / "recon" / "decision.json"
    mission_path = session_dir / "mission" / "mission.json"
    yaml_path = session_dir / "mission" / "waypoints.yaml"
    exec_res_path = session_dir / "execution" / "execution_result.json"

    decision = json.loads(decision_path.read_text(encoding="utf-8")) if decision_path.is_file() else {}
    mission = json.loads(mission_path.read_text(encoding="utf-8")) if mission_path.is_file() else {}
    exec_res = json.loads(exec_res_path.read_text(encoding="utf-8")) if exec_res_path.is_file() else {}
    yaml_wps = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))["waypoints"] if yaml_path.is_file() else []

    # ------------------------------------------------------------------
    # LAYER 1: RECONSTRUCTION METRICS (strictly pre-edit detected geometry!)
    # ------------------------------------------------------------------
    geo = mission.get("geometry") or {}
    detected_geo = geo.get("detected") or geo
    recon_rows_field: list[np.ndarray] = []
    recon_row_ys: list[float] = []
    recon_lengths_m: list[float] = []
    for row in detected_geo.get("rows") or []:
        pts = [ll_to_xy(p[0], p[1], world_lat0, world_lon0) for p in row["endpoints_wgs84"]]
        pts_f = _enu_to_field(np.asarray(pts, dtype=float), heading_rad)
        recon_rows_field.append(pts_f)
        recon_row_ys.append(float(np.mean(pts_f[:, 1])))
        recon_lengths_m.append(float(math.dist(pts_f[0], pts_f[1])))
    recon_row_ys.sort()

    final_fit = decision.get("final_fit") or {}
    # Fallback when mission planning did not occur (e.g. recon abstained): count from final_fit
    detected_row_count = len(recon_row_ys) if recon_row_ys else len(final_fit.get("offsets_m") or [])
    row_count_match = detected_row_count == len(true_offsets)
    row_errs_m = [abs(a - b) for a, b in zip(recon_row_ys, true_offsets)] if (row_count_match and recon_row_ys) else []
    recon_pitches = [round(b - a, 4) for a, b in zip(recon_row_ys, recon_row_ys[1:])] if recon_row_ys else [
        round(b - a, 4) for a, b in zip(sorted(final_fit.get("offsets_m") or []), sorted(final_fit.get("offsets_m") or [])[1:])
    ]
    pitch_errs_m = [abs(a - b) for a, b in zip(recon_pitches, true_pitches)] if len(recon_pitches) == len(true_pitches) else []

    det_length_m: float | None = None
    if detected_geo.get("row_length_m") is not None:
        det_length_m = round(float(detected_geo["row_length_m"]), 3)
    elif recon_lengths_m:
        det_length_m = round(float(np.median(recon_lengths_m)), 3)
    elif final_fit.get("spans_m"):
        spans = final_fit["spans_m"]
        s0 = float(np.median([sp[0] for sp in spans]))
        s1 = float(np.percentile([sp[1] for sp in spans], 75))
        det_length_m = round(max(0.0, s1 - s0), 3)

    length_ratio = round(det_length_m / true_length_m, 4) if (det_length_m is not None and true_length_m > 0) else None
    length_err_m = round(det_length_m - true_length_m, 3) if det_length_m is not None else None

    recon_bearing_err_deg: float | None = None
    if detected_geo.get("row_psi_enu_rad") is not None:
        raw_diff = normalize_angle(float(detected_geo["row_psi_enu_rad"]) - heading_rad)
        if raw_diff > math.pi / 2:
            raw_diff -= math.pi
        elif raw_diff < -math.pi / 2:
            raw_diff += math.pi
        recon_bearing_err_deg = round(math.degrees(raw_diff), 3)

    bilateral_flags = [bool(b) for b in (final_fit.get("bilateral") or [])]
    recon_metrics = {
        "status": str(decision.get("status") or "missing"),
        "reason": str(decision.get("reason") or ""),
        "reliable": bool(final_fit.get("reliable", False)),
        "observations": int(decision.get("observations") or 0),
        "travel_m": round(float(decision.get("travel_m") or 0.0), 3),
        "elapsed_wall_s": round(float(decision.get("elapsed_wall_s") or 0.0), 2),
        "true_rows": len(true_offsets),
        "detected_rows": detected_row_count,
        "row_count_match": row_count_match,
        "bilateral_rows": sum(1 for f in bilateral_flags if f),
        "bilateral_fraction": round(sum(1 for f in bilateral_flags if f) / max(1, len(bilateral_flags)), 3) if bilateral_flags else 0.0,
        "recon_pitches_m": recon_pitches,
        "mean_row_err_m": round(float(np.mean(row_errs_m)), 4) if row_errs_m else None,
        "max_row_err_m": round(float(np.max(row_errs_m)), 4) if row_errs_m else None,
        "mean_pitch_err_m": round(float(np.mean(pitch_errs_m)), 4) if pitch_errs_m else None,
        "max_pitch_err_m": round(float(np.max(pitch_errs_m)), 4) if pitch_errs_m else None,
        "bearing_err_deg": recon_bearing_err_deg,
        "detected_row_length_m": det_length_m,
        "true_row_length_m": true_length_m,
        "length_error_m": length_err_m,
        "length_observed_fraction": length_ratio,
        "range_truncated": bool(length_ratio is not None and length_ratio < 0.80),
    }

    # ------------------------------------------------------------------
    # LAYER 2: GPS MISSION GENERATION & EXPORT METRICS
    # ------------------------------------------------------------------
    wp_enu = np.asarray(
        [ll_to_xy(w["latitude"], w["longitude"], world_lat0, world_lon0) for w in yaml_wps],
        dtype=float,
    ) if yaml_wps else np.empty((0, 2), dtype=float)
    wp_field = _enu_to_field(wp_enu, heading_rad) if len(wp_enu) else np.empty((0, 2), dtype=float)

    gps_row_wp_aisle_errs: list[float] = []
    for idx, w in enumerate(yaml_wps):
        if w.get("phase") == "row" and -half_len <= wp_field[idx, 0] <= half_len:
            y_wp = float(wp_field[idx, 1])
            gps_row_wp_aisle_errs.append(min(abs(y_wp - ay) for ay in true_aisle_ys))

    planned_far_x_m = float(np.max(wp_field[:, 0])) if len(wp_field) else None
    planned_near_x_m = float(np.min(wp_field[:, 0])) if len(wp_field) else None
    exports_present = [
        fn for fn in ("waypoints.yaml", "waypoints.csv", "route.geojson", "mission.waypoints")
        if (session_dir / "mission" / fn).is_file()
    ]
    cov = mission.get("coverage") or {}
    cov_metrics = cov.get("metrics") or {}
    gps_metrics = {
        "planned": bool(mission and yaml_wps),
        "operator_edits_applied": bool(operator_edits),
        "operator_edits": operator_edits or {},
        "planned_aisles": int(cov.get("rows") or 0),
        "waypoint_count": len(yaml_wps),
        "route_length_m": round(float(cov.get("distance_m") or 0.0), 3),
        "start_corner": mission.get("start_corner"),
        "planned_min_wall_clearance_m": (
            round(float(cov_metrics["minimum_wall_clearance_m"]), 4)
            if cov_metrics.get("minimum_wall_clearance_m") is not None
            else None
        ),
        "gps_row_wp_rmse_vs_gt_aisle_m": (
            round(float(np.sqrt(np.mean(np.square(gps_row_wp_aisle_errs)))), 4)
            if gps_row_wp_aisle_errs
            else None
        ),
        "gps_row_wp_max_err_m": (
            round(float(np.max(gps_row_wp_aisle_errs)), 4)
            if gps_row_wp_aisle_errs
            else None
        ),
        "planned_near_x_m": round(planned_near_x_m, 3) if planned_near_x_m is not None else None,
        "planned_far_x_m": round(planned_far_x_m, 3) if planned_far_x_m is not None else None,
        "export_files_present": exports_present,
        "all_4_exports_valid": len(exports_present) == 4,
    }

    # ------------------------------------------------------------------
    # LAYER 3: NAV2 PHYSICAL EXECUTION & SAFETY-MARGIN METRICS
    # ------------------------------------------------------------------
    poses = _load_poses_csv(run_dir / "world" / "poses.csv")
    xy_field_all = _enu_to_field(poses[:, 1:3], heading_rad) if len(poses) else np.empty((0, 2), dtype=float)
    if exec_res.get("dispatch_ns"):
        exec_start_sim_s = exec_res["dispatch_ns"] * 1e-9
    elif exec_start_sim_s is None and decision.get("history"):
        exec_start_sim_s = float(decision["history"][-1].get("stamp_s", 0.0)) + 0.5
    if len(poses) and exec_start_sim_s is not None:
        recon_mask = poses[:, 0] <= exec_start_sim_s
        exec_mask = poses[:, 0] >= exec_start_sim_s
        if exec_res.get("terminal_ns"):
            exec_mask &= poses[:, 0] <= exec_res["terminal_ns"] * 1e-9
        if not exec_res or exec_res.get("accepted") is False:
            exec_mask[:] = False
    else:
        recon_mask = np.zeros(len(poses), dtype=bool)
        exec_mask = np.ones(len(poses), dtype=bool)

    recon_xy = xy_field_all[recon_mask]
    exec_xy = xy_field_all[exec_mask]

    per_aisle: list[dict[str, Any]] = []
    for i, (r0, r1) in enumerate(zip(true_offsets, true_offsets[1:])):
        cy = 0.5 * (r0 + r1)
        width_m = r1 - r0
        nom_disk_clr = 0.5 * width_m - PLANNING_DISK_RADIUS_M
        in_aisle = exec_xy[
            (exec_xy[:, 0] >= -half_len)
            & (exec_xy[:, 0] <= half_len)
            & (exec_xy[:, 1] >= r0)
            & (exec_xy[:, 1] <= r1)
        ] if len(exec_xy) else np.empty((0, 2), dtype=float)
        if len(in_aisle) >= 3:
            errs = in_aisle[:, 1] - cy
            rmse = float(np.sqrt(np.mean(errs ** 2)))
            max_abs = float(np.max(np.abs(errs)))
            span_cov = float((np.max(in_aisle[:, 0]) - np.min(in_aisle[:, 0])) / max(0.1, true_length_m))
            d_stems = np.min(
                np.hypot(in_aisle[:, 0:1] - plants_xy[:, 0:1].T, in_aisle[:, 1:2] - plants_xy[:, 1:2].T),
                axis=1,
            )
            min_disk_clr = float(np.min(d_stems) - PLANNING_DISK_RADIUS_M)
            min_wheel_clr = float(np.min(d_stems) - WILDBOAR_HALF_WIDTH_M)
            visited = span_cov >= 0.80
        else:
            rmse = max_abs = min_disk_clr = min_wheel_clr = None
            span_cov = 0.0
            visited = False
        per_aisle.append({
            "aisle_index": i,
            "true_width_m": round(width_m, 4),
            "nominal_disk_clearance_m": round(nom_disk_clr, 4),
            "visited": visited,
            "coverage_fraction": round(min(1.0, span_cov), 4),
            "tracking_rmse_m": round(rmse, 4) if rmse is not None else None,
            "max_lateral_err_m": round(max_abs, 4) if max_abs is not None else None,
            "min_disk_clearance_m": round(min_disk_clr, 4) if min_disk_clr is not None else None,
            "min_wheel_clearance_m": round(min_wheel_clr, 4) if min_wheel_clr is not None else None,
        })

    min_overall_disk_clr: float | None = None
    min_overall_wheel_clr: float | None = None
    if len(exec_xy) and len(plants_xy):
        step = max(1, len(exec_xy) // 2000)
        sub = exec_xy[::step]
        d_all = np.min(
            np.hypot(sub[:, 0:1] - plants_xy[:, 0:1].T, sub[:, 1:2] - plants_xy[:, 1:2].T),
            axis=1,
        )
        min_d = float(np.min(d_all))
        min_overall_disk_clr = round(min_d - PLANNING_DISK_RADIUS_M, 4)
        min_overall_wheel_clr = round(min_d - WILDBOAR_HALF_WIDTH_M, 4)

    contacts = _analyze_contacts_detailed(
        run_dir / "world" / "contacts.csv",
        heading_rad,
        half_len,
        exec_start_sim_s,
        planned_far_x_m,
    )

    # Pure Nav2 tracking error vs the exported GPS waypoints (isolates controller/planner from recon!)
    nav2_vs_gps_errs: list[float] = []
    if len(exec_xy) and len(wp_field):
        in_crop_exec = exec_xy[(exec_xy[:, 0] >= -half_len) & (exec_xy[:, 0] <= half_len)]
        in_crop_wp = wp_field[(wp_field[:, 0] >= -half_len) & (wp_field[:, 0] <= half_len)]
        if len(in_crop_exec) and len(in_crop_wp):
            step_e = max(1, len(in_crop_exec) // 1000)
            sub_e = in_crop_exec[::step_e]
            d_wp = np.min(
                np.hypot(sub_e[:, 0:1] - in_crop_wp[:, 0:1].T, sub_e[:, 1:2] - in_crop_wp[:, 1:2].T),
                axis=1,
            )
            nav2_vs_gps_errs = d_wp.tolist()

    nav2_metrics = {
        "status": str(exec_res.get("status") or "NOT_RUN"),
        "reason": str(exec_res.get("reason") or ""),
        "executor": str(exec_res.get("executor") or "nav2_gps"),
        "nav2_goals_completed": int(exec_res.get("completed_goals") or 0),
        "nav2_goals_total": int(exec_res.get("nav2_goal_count") or 0),
        "elapsed_wall_s": round(float(exec_res.get("elapsed_wall_s") or 0.0), 2),
        "aisles_visited": sum(1 for a in per_aisle if a["visited"]),
        "aisles_total": len(per_aisle),
        "mean_aisle_rmse_m": (
            round(float(np.mean([a["tracking_rmse_m"] for a in per_aisle if a["tracking_rmse_m"] is not None])), 4)
            if any(a["tracking_rmse_m"] is not None for a in per_aisle)
            else None
        ),
        "max_aisle_lateral_err_m": (
            round(float(np.max([a["max_lateral_err_m"] for a in per_aisle if a["max_lateral_err_m"] is not None])), 4)
            if any(a["max_lateral_err_m"] is not None for a in per_aisle)
            else None
        ),
        "nav2_vs_gps_wp_rmse_m": (
            round(float(np.sqrt(np.mean(np.square(nav2_vs_gps_errs)))), 4)
            if nav2_vs_gps_errs
            else None
        ),
        "min_overall_disk_clearance_m": min_overall_disk_clr,
        "min_overall_wheel_clearance_m": min_overall_wheel_clr,
        "contacts": contacts,
        "per_aisle": per_aisle,
    }

    # ------------------------------------------------------------------
    # AUTOMATIC FAILURE & SAFETY-MARGIN TAXONOMY
    # ------------------------------------------------------------------
    recon_st = recon_metrics["status"]
    nav2_st = nav2_metrics["status"]
    crop_events = int(contacts["crop_contact_events"])
    if recon_st != "provisional_geometry" or not recon_metrics["reliable"]:
        if "budget" in recon_metrics["reason"].lower() or recon_metrics["travel_m"] >= 12.5 or recon_metrics["observations"] >= 43:
            outcome_class = "RECON_BUDGET_EXHAUSTED"
            failure_category = "RECONNAISSANCE"
            note = f"Recon hit frozen budget ({recon_metrics['observations']} views, {recon_metrics['travel_m']} m): {recon_metrics['reason']}"
        else:
            outcome_class = "RECON_ABSTAINED"
            failure_category = "RECONNAISSANCE"
            note = f"Recon did not achieve reliable bilateral geometry ({recon_st}): {recon_metrics['reason']}"
    elif decision.get("geographic_anchor") is None:
        outcome_class = "RECON_MISSING_GNSS_ANCHOR"
        failure_category = "RECON_GEOREF_RACE"
        note = (
            "Recon achieved provisional_geometry on wheel_imu fallback (View-0 GNSS lock race), "
            "leaving geographic_anchor=None; Studio failed closed without inventing WGS84 coordinates."
        )
    elif not gps_metrics["planned"]:
        outcome_class = "GPS_PLAN_REJECTED"
        failure_category = "GPS_PLANNING"
        note = "Recon succeeded with WGS84 anchor, but original geographic coverage planner rejected mission."
    elif crop_events > 0:
        dom = contacts["dominant_location_class"]
        if dom == "TRUNCATED_SPAN_TURN" or (recon_metrics["range_truncated"] and not operator_edits):
            outcome_class = "FAIL_SENSOR_RANGE_TRUNCATION_COLLISION"
            failure_category = "SENSOR_LONGITUDINAL_RANGE"
            note = f"Blind recon truncated {true_length_m:.1f} m rows to {det_length_m} m; far headland turn collided inside crop ({crop_events} events)."
        elif dom == "HEADLAND_ENTRY_EXIT":
            outcome_class = "FAIL_HEADLAND_CONTACT"
            failure_category = "NAV2_EXECUTION"
            note = f"Physical crop contact near row entry/exit ({crop_events} events)."
        else:
            outcome_class = "FAIL_AISLE_LATERAL_CONTACT"
            failure_category = "NAV2_TRACKING"
            note = f"Physical crop contact inside aisle during Nav2 tracking ({crop_events} events)."
    elif nav2_st != "MISSION_COMPLETE":
        outcome_class = "FAIL_NAV2_INCOMPLETE"
        failure_category = "NAV2_EXECUTION"
        note = f"Nav2 finished with {nav2_st} ({nav2_metrics['nav2_goals_completed']}/{nav2_metrics['nav2_goals_total']}): {nav2_metrics['reason']}"
    elif recon_metrics["range_truncated"] and not operator_edits:
        outcome_class = "PASS_PARTIAL_SPAN_TRUNCATED"
        failure_category = "SENSOR_LONGITUDINAL_RANGE"
        note = f"Zero collisions, but blind recon only observed {det_length_m}/{true_length_m} m ({length_ratio*100:.0f}%)."
    elif not row_count_match or nav2_metrics["aisles_visited"] < nav2_metrics["aisles_total"]:
        outcome_class = "FAIL_INCOMPLETE_COVERAGE"
        failure_category = "RECONNAISSANCE" if not row_count_match else "NAV2_EXECUTION"
        note = f"Rows {detected_row_count}/{len(true_offsets)}, aisles visited {nav2_metrics['aisles_visited']}/{nav2_metrics['aisles_total']}."
    elif min_overall_disk_clr is not None and min_overall_disk_clr < 0.0:
        outcome_class = "PASS_TIGHT_DISK_MARGIN"
        failure_category = "NAV2_TRACKING_MARGIN"
        note = (
            f"MISSION_COMPLETE with 0 physical contacts (wheel clr {min_overall_wheel_clr*100:+.1f} cm), "
            f"but dipped below conservative 0.30 m planning disk ({min_overall_disk_clr*100:+.1f} cm)."
        )
    elif min_overall_disk_clr is not None and min_overall_disk_clr < 0.05:
        outcome_class = "PASS_LOW_MARGIN_WARN"
        failure_category = "NONE"
        note = f"MISSION_COMPLETE with 0 contacts, low disk clearance margin ({min_overall_disk_clr*100:+.1f} cm)."
    else:
        outcome_class = "PASS_FULL"
        failure_category = "NONE"
        note = "Full E2E success with comfortable clearance and 0 contacts."

    # ------------------------------------------------------------------
    # PLOTS: 1) Dual WGS84 + Offline GT, 2) Per-aisle lateral & clearance margin profile
    # ------------------------------------------------------------------
    plot_gps = eval_dir / "gps_and_trajectory.png"
    _plot_gps_and_field(
        plot_gps,
        scene=scene,
        plants_xy=plants_xy,
        true_offsets=true_offsets,
        recon_rows_field=recon_rows_field,
        wp_field=wp_field,
        recon_xy=recon_xy,
        exec_xy=exec_xy,
        geo=geo,
        yaml_wps=yaml_wps,
        exec_trace_wgs84=exec_res.get("trace_wgs84") or [],
        status=outcome_class,
        contacts=contacts,
        min_overall_clr=min_overall_disk_clr,
        gps_aisle_rmse=gps_metrics["gps_row_wp_rmse_vs_gt_aisle_m"],
    )
    plot_margins = eval_dir / "aisle_margins.png"
    _plot_aisle_margin_profile(
        plot_margins,
        run_name=run_dir.name,
        scene=scene,
        true_offsets=true_offsets,
        plants_xy=plants_xy,
        exec_xy=exec_xy,
        wp_field=wp_field,
    )

    eval_out = {
        "scene": {
            "stage": scene["stage"],
            "rows": int(scene["rows"]),
            "length_m": true_length_m,
            "heading_deg": float(scene["heading_deg"]),
            "true_pitches_m": true_pitches,
            "world_spherical_origin_wgs84": [world_lat0, world_lon0],
        },
        "reconstruction": recon_metrics,
        "gps_generation": gps_metrics,
        "nav2_tracking": nav2_metrics,
        "classification": {
            "outcome_class": outcome_class,
            "failure_category": failure_category,
            "note": note,
        },
        "plots": {
            "gps_and_trajectory": str(plot_gps),
            "aisle_margins": str(plot_margins),
        },
    }
    (eval_dir / "evaluation.json").write_text(json.dumps(eval_out, indent=2) + "\n", encoding="utf-8")
    return eval_out
