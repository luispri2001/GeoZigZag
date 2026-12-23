"""Offline evaluation, GPS coordinate verification, plots, and frame-synchronized videos for Phase 3C.

Ground truth (world/poses.csv, world/contacts.csv, scene/ground_truth.json) is strictly
read here AFTER the run finishes — never operationally.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import shutil
import subprocess as sp
from typing import Any
from xml.etree import ElementTree as ET

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
import yaml

from geozigzag.geometry import ll_to_xy, normalize_angle


ROBOT_RADIUS_M = 0.30


def _world_spherical_origin(scene_dir: Path) -> tuple[float, float]:
    tree = ET.parse(scene_dir / "field.world")
    sc = tree.find(".//spherical_coordinates")
    if sc is None:
        return 42.6, -5.57
    return float(sc.findtext("latitude_deg", "42.6")), float(sc.findtext("longitude_deg", "-5.57"))


def _load_poses_csv(path: Path) -> np.ndarray:
    """Return Nx7 array [t_s, bx, by, bz, roll, pitch, yaw] from poses.csv."""
    if not path.is_file():
        return np.empty((0, 7), dtype=float)
    rows: list[list[float]] = []
    with path.open(encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        for r in reader:
            try:
                t_s = float(r["stamp_ns"]) * 1e-9
                bx, by, bz = float(r["bx"]), float(r["by"]), float(r["bz"])
                qx, qy, qz, qw = float(r["bqx"]), float(r["bqy"]), float(r["bqz"]), float(r["bqw"])
            except (KeyError, ValueError, TypeError):
                continue
            sinr = 2.0 * (qw * qx + qy * qz)
            cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
            roll = math.atan2(sinr, cosr)
            sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
            pitch = math.asin(sinp)
            siny = 2.0 * (qw * qz + qx * qy)
            cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
            yaw = math.atan2(siny, cosy)
            rows.append([t_s, bx, by, bz, roll, pitch, yaw])
    return np.asarray(rows, dtype=float) if rows else np.empty((0, 7), dtype=float)


def _enu_to_field(xy_enu: np.ndarray, heading_rad: float) -> np.ndarray:
    if len(xy_enu) == 0:
        return np.empty((0, 2), dtype=float)
    c, s = math.cos(heading_rad), math.sin(heading_rad)
    fx = c * xy_enu[:, 0] + s * xy_enu[:, 1]
    fy = -s * xy_enu[:, 0] + c * xy_enu[:, 1]
    return np.column_stack((fx, fy))


def _load_crop_contacts(contacts_csv: Path) -> dict[str, Any]:
    if not contacts_csv.is_file():
        return {"available": False, "crop_contact_events": 0, "crop_contact_rows": 0, "total_rows": 0}
    total = 0
    crop_rows = 0
    events = 0
    in_contact = False
    with contacts_csv.open(encoding="utf-8") as fh:
        for line in fh:
            s = line.strip()
            if not s or s.startswith("stamp") or s.startswith("sim_time"):
                continue
            total += 1
            low = s.lower()
            is_crop = ("maize" in low or "stalk" in low or "crop" in low or "stem" in low or "plant" in low) and "soil" not in low
            if is_crop:
                crop_rows += 1
                if not in_contact:
                    events += 1
                    in_contact = True
            else:
                in_contact = False
    return {
        "available": True,
        "crop_contact_events": events,
        "crop_contact_rows": crop_rows,
        "total_rows": total,
    }


def _stem_clearance(path, centers, radii):
    """Minimum signed gap from the swept robot disk to finite stem cylinders."""
    starts = path[:-1] if len(path) > 1 else path
    legs = np.diff(path, axis=0) if len(path) > 1 else np.zeros_like(path)
    length = np.hypot(*legs.T)
    unit = legs / np.where(length > 0, length, 1)[:, None]
    gap = math.inf
    for center, radius in zip(centers, radii, strict=True):
        delta = center - starts
        along = np.clip(np.sum(delta * unit, axis=1), 0, length)
        distance = np.hypot(*(delta - along[:, None] * unit).T)
        gap = min(gap, float(distance.min()) - radius - ROBOT_RADIUS_M)
    return float(gap)


def evaluate_phase3c_run(
    run_dir: Path,
    scene_dir: Path,
    session_dir: Path,
    *,
    exec_start_sim_s: float | None = None,
) -> dict[str, Any]:
    """Evaluate GPS coordinate accuracy, reconstructed vs GT geometry, and Nav2 physical execution."""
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
    half_len = float(scene["length_m"]) / 2.0
    plants_xy = np.asarray([[float(p["x_m"]), float(p["y_m"])] for p in gt["plants"]], dtype=float)

    radii = np.array([float(p["radius_m"]) for p in gt["plants"]])
    decision_path = session_dir / "recon" / "decision.json"
    mission_path = session_dir / "mission" / "mission.json"
    yaml_path = session_dir / "mission" / "waypoints.yaml"
    exec_res_path = session_dir / "execution" / "execution_result.json"

    decision = json.loads(decision_path.read_text(encoding="utf-8")) if decision_path.is_file() else {}
    mission = json.loads(mission_path.read_text(encoding="utf-8")) if mission_path.is_file() else {}
    exec_res = json.loads(exec_res_path.read_text(encoding="utf-8")) if exec_res_path.is_file() else {}
    yaml_wps = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))["waypoints"] if yaml_path.is_file() else []

    # 1. GPS Reconstruction & Waypoint Coordinate Validation against offline GT
    geo = mission.get("geometry") or {}
    recon_rows_field: list[np.ndarray] = []
    recon_row_ys: list[float] = []
    for row in geo.get("rows") or []:
        pts = [ll_to_xy(p[0], p[1], world_lat0, world_lon0) for p in row["endpoints_wgs84"]]
        pts_f = _enu_to_field(np.asarray(pts, dtype=float), heading_rad)
        recon_rows_field.append(pts_f)
        recon_row_ys.append(float(np.mean(pts_f[:, 1])))
    recon_row_ys.sort()

    row_count_match = len(recon_row_ys) == len(true_offsets)
    row_errs_m = (
        [abs(a - b) for a, b in zip(recon_row_ys, true_offsets)]
        if row_count_match
        else []
    )
    recon_pitches = [round(b - a, 4) for a, b in zip(recon_row_ys, recon_row_ys[1:])]
    pitch_errs_m = (
        [abs(a - b) for a, b in zip(recon_pitches, true_pitches)]
        if len(recon_pitches) == len(true_pitches)
        else []
    )

    # Bearing error of GPS rows vs true field heading
    gps_bearing_err_deg: float | None = None
    if geo.get("row_psi_enu_rad") is not None:
        raw_diff = normalize_angle(float(geo["row_psi_enu_rad"]) - heading_rad)
        # Rows are undirected lines modulo pi
        if raw_diff > math.pi / 2:
            raw_diff -= math.pi
        elif raw_diff < -math.pi / 2:
            raw_diff += math.pi
        gps_bearing_err_deg = round(math.degrees(raw_diff), 3)

    # Convert exported WGS84 YAML waypoints into Gazebo ENU & Field frame to check aisle correspondence!
    wp_enu = np.asarray(
        [ll_to_xy(w["latitude"], w["longitude"], world_lat0, world_lon0) for w in yaml_wps],
        dtype=float,
    ) if yaml_wps else np.empty((0, 2), dtype=float)
    wp_field = _enu_to_field(wp_enu, heading_rad) if len(wp_enu) else np.empty((0, 2), dtype=float)

    gps_row_wp_aisle_errs: list[float] = []
    for idx, w in enumerate(yaml_wps):
        if w.get("phase") == "row" and -half_len <= wp_field[idx, 0] <= half_len:
            y_wp = float(wp_field[idx, 1])
            nearest = min(abs(y_wp - ay) for ay in true_aisle_ys)
            gps_row_wp_aisle_errs.append(nearest)

    # 2. Physical execution trajectory from Gazebo poses.csv (offline GT)
    poses = _load_poses_csv(run_dir / "world" / "poses.csv")
    xy_field_all = _enu_to_field(poses[:, 1:3], heading_rad) if len(poses) else np.empty((0, 2), dtype=float)

    # Split recon vs Nav2 execution phases using exec_start_sim_s (or last recon observation stamp)
    if exec_start_sim_s is None and decision.get("history"):
        exec_start_sim_s = float(decision["history"][-1].get("stamp_s", 0.0)) + 0.5
    if len(poses) and exec_start_sim_s is not None:
        recon_mask = poses[:, 0] <= exec_start_sim_s
        exec_mask = poses[:, 0] >= exec_start_sim_s
    else:
        recon_mask = np.zeros(len(poses), dtype=bool)
        exec_mask = np.ones(len(poses), dtype=bool)

    recon_xy = xy_field_all[recon_mask]
    exec_xy = xy_field_all[exec_mask]

    # Per-aisle physical execution evaluation (centering RMSE, coverage, min stem clearance)
    per_aisle: list[dict[str, Any]] = []
    for i, (r0, r1) in enumerate(zip(true_offsets, true_offsets[1:])):
        cy = 0.5 * (r0 + r1)
        width_m = r1 - r0
        mask = (
            (exec_xy[:, 0] >= -half_len)
            & (exec_xy[:, 0] <= half_len)
            & (exec_xy[:, 1] >= r0)
            & (exec_xy[:, 1] <= r1)
        )
        in_aisle = exec_xy[mask]
        if len(in_aisle) >= 3:
            errs = in_aisle[:, 1] - cy
            rmse = float(np.sqrt(np.mean(errs ** 2)))
            max_abs = float(np.max(np.abs(errs)))
            span_cov = float((np.max(in_aisle[:, 0]) - np.min(in_aisle[:, 0])) / max(0.1, 2.0 * half_len))
            # Never connect disjoint visits with an artificial segment.
            indices = np.flatnonzero(mask)
            visits = np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1)
            min_clr = min(_stem_clearance(exec_xy[v], plants_xy, radii) for v in visits)
            visited = span_cov >= 0.80
        else:
            rmse = max_abs = min_clr = None
            span_cov = 0.0
            visited = False
        per_aisle.append(
            {
                "aisle_index": i,
                "true_width_m": round(width_m, 4),
                "visited": visited,
                "coverage_fraction": round(min(1.0, span_cov), 4),
                "centering_rmse_m": round(rmse, 4) if rmse is not None else None,
                "max_lateral_err_m": round(max_abs, 4) if max_abs is not None else None,
                "min_stem_clearance_m": round(min_clr, 4) if min_clr is not None else None,
            }
        )

    min_overall_clr: float | None = None
    if len(exec_xy) and len(plants_xy):
        min_overall_clr = round(_stem_clearance(exec_xy, plants_xy, radii), 4)

    contacts = _load_crop_contacts(run_dir / "world" / "contacts.csv")

    # 3. Plot dual figure: (left) Geographic WGS84 map view, (right) Field-frame A vs B vs C
    plot_path = eval_dir / "gps_and_trajectory.png"
    _plot_gps_and_field(
        plot_path,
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
        status=str(exec_res.get("status") or "UNKNOWN"),
        contacts=contacts,
        min_overall_clr=min_overall_clr,
        gps_aisle_rmse=(
            float(np.sqrt(np.mean(np.square(gps_row_wp_aisle_errs))))
            if gps_row_wp_aisle_errs
            else None
        ),
    )

    eval_out = {
        "scene": {
            "stage": scene["stage"],
            "rows": int(scene["rows"]),
            "length_m": float(scene["length_m"]),
            "heading_deg": float(scene["heading_deg"]),
            "true_pitches_m": true_pitches,
            "world_spherical_origin_wgs84": [world_lat0, world_lon0],
        },
        "recon_gps": {
            "observations": int(decision.get("observations") or 0),
            "travel_m": round(float(decision.get("travel_m") or 0.0), 3),
            "elapsed_wall_s": round(float(decision.get("elapsed_wall_s") or 0.0), 2),
            "detected_rows": len(recon_row_ys),
            "row_count_match": row_count_match,
            "recon_pitches_m": recon_pitches,
            "mean_row_err_m": round(float(np.mean(row_errs_m)), 4) if row_errs_m else None,
            "max_row_err_m": round(float(np.max(row_errs_m)), 4) if row_errs_m else None,
            "mean_pitch_err_m": round(float(np.mean(pitch_errs_m)), 4) if pitch_errs_m else None,
            "gps_bearing_err_deg": gps_bearing_err_deg,
            "gps_waypoint_count": len(yaml_wps),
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
            "export_files_present": [
                fn for fn in ("waypoints.yaml", "waypoints.csv", "route.geojson", "mission.waypoints")
                if (session_dir / "mission" / fn).is_file()
            ],
        },
        "execution_nav2": {
            "status": exec_res.get("status", "UNKNOWN"),
            "reason": exec_res.get("reason", ""),
            "executor": exec_res.get("executor", "nav2_gps"),
            "nav2_goals_completed": int(exec_res.get("completed_goals") or 0),
            "nav2_goals_total": int(exec_res.get("nav2_goal_count") or 0),
            "elapsed_wall_s": round(float(exec_res.get("elapsed_wall_s") or 0.0), 2),
            "aisles_visited": sum(1 for a in per_aisle if a["visited"]),
            "aisles_total": len(per_aisle),
            "mean_aisle_rmse_m": (
                round(
                    float(np.mean([a["centering_rmse_m"] for a in per_aisle if a["centering_rmse_m"] is not None])),
                    4,
                )
                if any(a["centering_rmse_m"] is not None for a in per_aisle)
                else None
            ),
            "clearance_model": "swept_disk_r0.30_minus_stem_radius_v2",
            "min_overall_stem_clearance_m": min_overall_clr,
            "contacts": contacts,
            "per_aisle": per_aisle,
        },
        "plot": str(plot_path),
    }
    (eval_dir / "evaluation.json").write_text(json.dumps(eval_out, indent=2) + "\n", encoding="utf-8")
    return eval_out


def _plot_gps_and_field(
    out_path: Path,
    *,
    scene: dict[str, Any],
    plants_xy: np.ndarray,
    true_offsets: list[float],
    recon_rows_field: list[np.ndarray],
    wp_field: np.ndarray,
    recon_xy: np.ndarray,
    exec_xy: np.ndarray,
    geo: dict[str, Any],
    yaml_wps: list[dict[str, Any]],
    exec_trace_wgs84: list[list[float]],
    status: str,
    contacts: dict[str, Any],
    min_overall_clr: float | None,
    gps_aisle_rmse: float | None,
) -> None:
    fig, (ax_geo, ax_f) = plt.subplots(1, 2, figsize=(14.5, 6.2), dpi=130)

    # Left: Pure WGS84 Geographic Mission (exact coordinates exported by GeoZigZag Studio)
    for row in geo.get("rows") or []:
        pts = row["endpoints_wgs84"]
        ax_geo.plot([pts[0][1], pts[1][1]], [pts[0][0], pts[1][0]], color="#15803d", lw=3.0,
                    label="Reconstructed crop rows (WGS84)" if row["row_index"] == 0 else None)
    views = geo.get("views_wgs84") or []
    if views:
        ax_geo.plot([p[1] for p in views], [p[0] for p in views], color="#7c3aed", lw=1.6, ls=":", marker="o", ms=3,
                    label="Reconnaissance sweep (GNSS)")
    if yaml_wps:
        ax_geo.plot([w["longitude"] for w in yaml_wps], [w["latitude"] for w in yaml_wps],
                    color="#0284c7", lw=2.0, ls="--", label=f"GeoZigZag GPS mission ({len(yaml_wps)} WPs)")
        ax_geo.scatter([yaml_wps[0]["longitude"]], [yaml_wps[0]["latitude"]], s=65, c="#10b981", zorder=6, label="WP 1 (Start)")
    if exec_trace_wgs84:
        ax_geo.plot([p[1] for p in exec_trace_wgs84], [p[0] for p in exec_trace_wgs84],
                    color="#dc2626", lw=2.2, alpha=0.9, label="Nav2 executed GNSS trace")
    ax_geo.set_title("GeoZigZag WGS84 Geographic Mission & Live GNSS Trace")
    ax_geo.set_xlabel("Longitude (°)")
    ax_geo.set_ylabel("Latitude (°)")
    ax_geo.ticklabel_format(useOffset=False, style="plain")
    ax_geo.tick_params(axis="x", labelrotation=22, labelsize=8)
    ax_geo.tick_params(axis="y", labelsize=8)
    ax_geo.grid(True, alpha=0.25)
    ax_geo.legend(loc="best", fontsize=8)

    # Right: Field-frame offline GT verification (A vs B vs C)
    half = float(scene["length_m"]) / 2.0
    for i, (r0, r1) in enumerate(zip(true_offsets, true_offsets[1:])):
        cy = 0.5 * (r0 + r1)
        ax_f.plot([-half, half], [cy, cy], color="#9ca3af", lw=2.0, ls=":",
                  label="A: Ideal GT aisle centerline" if i == 0 else None)
        ax_f.text(half + 0.15, cy, f"A{i+1}: {r1 - r0:.2f}m", va="center", fontsize=8, color="#374151")
    ax_f.scatter(plants_xy[:, 0], plants_xy[:, 1], s=14, c="#2e7d32", alpha=0.75, label="Physical maize stems (GT)")
    for idx, seg in enumerate(recon_rows_field):
        ax_f.plot(seg[:, 0], seg[:, 1], color="#16a34a", lw=2.2, alpha=0.85,
                  label="Reconstructed rows (from WGS84)" if idx == 0 else None)
    if len(recon_xy):
        ax_f.plot(recon_xy[:, 0], recon_xy[:, 1], color="#7c3aed", lw=1.6, alpha=0.8, label="Reconnaissance path (GT)")
    if len(wp_field):
        ax_f.plot(wp_field[:, 0], wp_field[:, 1], color="#0284c7", lw=2.0, ls="--",
                  label="B: Exported WGS84 waypoints")
    if len(exec_xy):
        ax_f.plot(exec_xy[:, 0], exec_xy[:, 1], color="#dc2626", lw=2.2, label="C: Nav2 physical trajectory (GT)")
    clr_s = f"{min_overall_clr * 100:.1f} cm" if min_overall_clr is not None else "N/A"
    gps_s = f"{gps_aisle_rmse * 100:.1f} cm" if gps_aisle_rmse is not None else "N/A"
    ax_f.set_title(
        f"Offline GT Verification — {scene['stage']} | Status={status}\n"
        f"GPS-to-GT aisle RMSE={gps_s} | Contacts={contacts['crop_contact_events']} | Min clearance={clr_s}"
    )
    ax_f.set_xlabel("Field along-row x (m)")
    ax_f.set_ylabel("Field cross-row y (m)")
    ax_f.set_aspect("equal", adjustable="box")
    ax_f.grid(True, alpha=0.25)
    ax_f.legend(loc="upper left", fontsize=8)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def render_synchronized_videos(
    run_dir: Path,
    scene_dir: Path,
    session_dir: Path,
    *,
    exec_start_sim_s: float | None = None,
    fps: float = 10.0,
) -> dict[str, Any]:
    """Render 1-to-1 sim-time frame-synchronized topdown.mp4 and combined.mp4 matching pov.mp4."""
    run_dir = Path(run_dir).resolve()
    scene_dir = Path(scene_dir).resolve()
    session_dir = Path(session_dir).resolve()
    pov_mp4 = run_dir / "pov.mp4"
    ts_file = run_dir / "pov.timestamps_ns"
    poses = _load_poses_csv(run_dir / "world" / "poses.csv")
    if not pov_mp4.is_file() or not ts_file.is_file() or len(poses) < 2:
        return {"synchronized": False, "reason": "Missing pov.mp4, pov.timestamps_ns, or poses.csv"}

    pov_ts_ns = [int(line.strip()) for line in ts_file.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not pov_ts_ns:
        return {"synchronized": False, "reason": "Empty pov.timestamps_ns"}
    pov_ts_s = np.asarray(pov_ts_ns, dtype=np.float64) * 1e-9

    scene = json.loads((scene_dir / "scene.json").read_text(encoding="utf-8"))
    gt = json.loads((scene_dir / "ground_truth.json").read_text(encoding="utf-8"))
    world_lat0, world_lon0 = _world_spherical_origin(scene_dir)
    heading_rad = math.radians(float(scene["heading_deg"]))
    true_offsets = sorted(float(v) for v in scene["offsets_m"])
    half_len = float(scene["length_m"]) / 2.0
    plants_xy = np.asarray([[float(p["x_m"]), float(p["y_m"])] for p in gt["plants"]], dtype=float)

    yaml_path = session_dir / "mission" / "waypoints.yaml"
    wp_field = np.empty((0, 2), dtype=float)
    if yaml_path.is_file():
        wps = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))["waypoints"]
        if wps:
            wp_enu = np.asarray([ll_to_xy(w["latitude"], w["longitude"], world_lat0, world_lon0) for w in wps], dtype=float)
            wp_field = _enu_to_field(wp_enu, heading_rad)

    t_pose = poses[:, 0]
    xy_f = _enu_to_field(poses[:, 1:3], heading_rad)
    yaw_f = np.asarray([normalize_angle(y - heading_rad) for y in poses[:, 6]], dtype=float)

    # Map every single POV frame timestamp to its nearest pose in poses.csv!
    idxs = np.searchsorted(t_pose, pov_ts_s).clip(0, len(t_pose) - 1)
    prev_idxs = np.maximum(0, idxs - 1)
    choose_prev = np.abs(t_pose[prev_idxs] - pov_ts_s) < np.abs(t_pose[idxs] - pov_ts_s)
    matched_idxs = np.where(choose_prev, prev_idxs, idxs)
    max_sync_err_ms = float(np.max(np.abs(t_pose[matched_idxs] - pov_ts_s)) * 1000.0)

    # Canvas geometry (640x480 crisp top-down map)
    W, H = 640, 480
    pad_top, pad_bot, pad_lr = 44, 24, 26
    xmin = min(float(np.min(xy_f[:, 0])), -half_len - 2.4) - 0.6
    xmax = max(float(np.max(xy_f[:, 0])), half_len + 2.4) + 0.6
    ymin = min(float(np.min(xy_f[:, 1])), min(true_offsets) - 1.5) - 0.6
    ymax = max(float(np.max(xy_f[:, 1])), max(true_offsets) + 1.5) + 0.6
    scale = min((W - 2 * pad_lr) / max(0.1, xmax - xmin), (H - pad_top - pad_bot) / max(0.1, ymax - ymin))
    cx_w = 0.5 * (xmin + xmax)
    cy_w = 0.5 * (ymin + ymax)
    cx_px = W / 2.0
    cy_px = pad_top + (H - pad_top - pad_bot) / 2.0

    def to_px(x: float, y: float) -> tuple[int, int]:
        u = int(round(cx_px + (x - cx_w) * scale))
        v = int(round(cy_px - (y - cy_w) * scale))
        return u, v

    # Static base canvas: grid, ideal aisles, maize stems, GPS mission polyline
    base = np.full((H, W, 3), 248, dtype=np.uint8)
    for gx in range(int(math.floor(xmin)), int(math.ceil(xmax)) + 1):
        p0, p1 = to_px(gx, ymin), to_px(gx, ymax)
        cv2.line(base, p0, p1, (232, 236, 240), 1)
    for gy in range(int(math.floor(ymin)), int(math.ceil(ymax)) + 1):
        p0, p1 = to_px(xmin, gy), to_px(xmax, gy)
        cv2.line(base, p0, p1, (232, 236, 240), 1)
    for r0, r1 in zip(true_offsets, true_offsets[1:]):
        cy = 0.5 * (r0 + r1)
        cv2.line(base, to_px(-half_len, cy), to_px(half_len, cy), (195, 195, 195), 1, cv2.LINE_AA)
    for px, py in plants_xy:
        cv2.circle(base, to_px(px, py), 3, (46, 125, 50), -1, cv2.LINE_AA)

    wp_pts_px = np.asarray([to_px(x, y) for x, y in wp_field], dtype=np.int32) if len(wp_field) else None
    traj_px = [to_px(x, y) for x, y in xy_f]
    robot_r_px = max(5, int(round(ROBOT_RADIUS_M * scale)))

    out_top = run_dir / "topdown.mp4"
    ff = sp.Popen(
        [
            "ffmpeg", "-y", "-loglevel", "error",
            "-f", "rawvideo", "-vcodec", "rawvideo",
            "-s", f"{W}x{H}", "-pix_fmt", "bgr24",
            "-r", f"{fps:.2f}", "-i", "-",
            "-c:v", "libx264", "-preset", "veryfast", "-crf", "24",
            "-pix_fmt", "yuv420p", "-movflags", "+faststart",
            str(out_top),
        ],
        stdin=sp.PIPE,
        stdout=sp.DEVNULL,
        stderr=sp.PIPE,
    )
    assert ff.stdin is not None
    try:
        for k, m_idx in enumerate(matched_idxs):
            frame = base.copy()
            t_cur = float(pov_ts_s[k])
            in_exec = exec_start_sim_s is not None and t_cur >= exec_start_sim_s
            if wp_pts_px is not None and in_exec:
                cv2.polylines(frame, [wp_pts_px], False, (209, 136, 2), 2, cv2.LINE_AA)
            # Draw trajectory split cleanly by phase (purple recon, red Nav2 GPS execution)
            if m_idx >= 1:
                if exec_start_sim_s is not None:
                    split_idx = int(np.searchsorted(t_pose, exec_start_sim_s))
                    r_end = min(int(m_idx), split_idx)
                    if r_end >= 1:
                        pts_r = np.asarray(traj_px[: r_end + 1 : max(1, r_end // 400)], dtype=np.int32)
                        cv2.polylines(frame, [pts_r], False, (170, 36, 142), 2, cv2.LINE_AA)
                    if m_idx > split_idx:
                        pts_e = np.asarray(traj_px[split_idx : m_idx + 1 : max(1, (m_idx - split_idx) // 500)], dtype=np.int32)
                        cv2.polylines(frame, [pts_e], False, (47, 47, 211), 2, cv2.LINE_AA)
                else:
                    pts_a = np.asarray(traj_px[: m_idx + 1 : max(1, m_idx // 500)], dtype=np.int32)
                    cv2.polylines(frame, [pts_a], False, (47, 47, 211), 2, cv2.LINE_AA)

            # Robot circle + heading arrow
            rx, ry = xy_f[m_idx, 0], xy_f[m_idx, 1]
            ryaw = yaw_f[m_idx]
            rc = to_px(rx, ry)
            r_color = (47, 47, 211) if in_exec else (170, 36, 142)
            cv2.circle(frame, rc, robot_r_px, r_color, 2, cv2.LINE_AA)
            tip = to_px(rx + 0.55 * math.cos(ryaw), ry + 0.55 * math.sin(ryaw))
            cv2.arrowedLine(frame, rc, tip, r_color, 2, cv2.LINE_AA, tipLength=0.32)

            # Top header bar matching POV sim timestamp
            cv2.rectangle(frame, (0, 0), (W, 34), (24, 34, 48), -1)
            phase_label = "PHASE 2: NAV2 GPS EXECUTION" if in_exec else "PHASE 1: AUTO RECONNAISSANCE"
            phase_col = (120, 235, 165) if in_exec else (235, 195, 120)
            cv2.putText(frame, f"{run_dir.name} | {phase_label}", (10, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, phase_col, 1, cv2.LINE_AA)
            cv2.putText(frame, f"sim t={t_cur:6.2f}s", (W - 145, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1, cv2.LINE_AA)
            ff.stdin.write(frame.tobytes())
    finally:
        ff.stdin.close()
        ff.wait(timeout=30)

    out_comb = run_dir / "combined.mp4"
    sp.run(
        [
            "ffmpeg", "-y", "-loglevel", "error",
            "-i", str(pov_mp4), "-i", str(out_top),
            "-filter_complex", "[0:v]scale=640:480[v0];[1:v]scale=640:480[v1];[v0][v1]hstack=inputs=2[v]",
            "-map", "[v]", "-c:v", "libx264", "-preset", "veryfast", "-crf", "24",
            "-pix_fmt", "yuv420p", "-movflags", "+faststart",
            str(out_comb),
        ],
        check=True,
    )

    def _probe_frames_dur(mp4: Path) -> tuple[int, float]:
        out = sp.check_output(
            [
                "ffprobe", "-v", "error", "-select_streams", "v:0",
                "-count_packets", "-show_entries", "stream=nb_read_packets,duration",
                "-of", "json", str(mp4),
            ],
            text=True,
        )
        st = json.loads(out)["streams"][0]
        return int(st.get("nb_read_packets") or 0), float(st.get("duration") or 0.0)

    pov_n, pov_d = _probe_frames_dur(pov_mp4)
    top_n, top_d = _probe_frames_dur(out_top)
    comb_n, comb_d = _probe_frames_dur(out_comb)
    sync = {
        "synchronized": abs(pov_n - top_n) <= 1 and abs(pov_d - top_d) <= 0.15,
        "pov_frames": pov_n,
        "topdown_frames": top_n,
        "combined_frames": comb_n,
        "pov_duration_s": round(pov_d, 3),
        "topdown_duration_s": round(top_d, 3),
        "combined_duration_s": round(comb_d, 3),
        "max_pose_timestamp_delta_ms": round(max_sync_err_ms, 2),
        "topdown": str(out_top),
        "combined": str(out_comb),
    }
    (run_dir / "eval" / "video_sync.json").write_text(json.dumps(sync, indent=2) + "\n", encoding="utf-8")
    return sync
