"""Top-down (cenital) field reconstruction and RGB-D visual diagnostics."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def _load_observation_points(observations_jsonl: Path | None, max_points: int = 6000) -> list[tuple[float, float]]:
    if observations_jsonl is None or not observations_jsonl.is_file():
        return []
    pts: list[tuple[float, float]] = []
    for line in observations_jsonl.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        for p in row.get("points_odom_xyz_m", []):
            pts.append((float(p[0]), float(p[1])))
    if len(pts) > max_points:
        step = max(1, math.ceil(len(pts) / max_points))
        pts = pts[::step]
    return pts


def _format_parameter_summary(field_result: dict[str, Any], frame_processing: dict[str, Any]) -> str:
    status = field_result.get("status", "UNKNOWN")
    counts = frame_processing.get("counts", {})
    lines = [
        f"Status: {status}",
        f"RGB-D paired: {counts.get('paired_frames', 0)} | TF ok: {counts.get('tf_resolved_frames', 0)} | Line obs: {counts.get('observations', 0)}",
        f"Seg mode: {frame_processing.get('segmentation_mode', 'hsv')} | Frame: {frame_processing.get('odom_frame', 'odom')}",
    ]
    mission = field_result.get("mission_candidate") or field_result.get("experimental_mission_candidate")
    geom = field_result.get("geometry_model")
    if status not in ("PLANNED", "EXPERIMENTAL_PLANNED") or not geom:
        reason = field_result.get("reason") or "No valid field geometry"
        lines.append(f"Reason: {reason[:120]}")
        families = field_result.get("diagnostics", {}).get("orientation_families", [])
        if families:
            fam_str = ", ".join(f"{f['angle_deg']:.1f}° ({f['wall_count']}w/{f['observation_count']}obs)" for f in families[:3])
            lines.append(f"Orientation families: {fam_str}")
        return "\n".join(lines)

    params = geom["parameters_by_status"]
    det = params.get("detected", {})
    cfg = params.get("configured", {})

    lines.append("")
    prov = geom.get("wall_provenance")
    is_provisional = prov == "provisional_from_completed_parameters"
    header = "PROVISIONAL COMPLETED GEOMETRY:" if is_provisional else "DETECTED (from RGB-D + TF):"
    lines.append(header)
    if is_provisional:
        dir_unc = geom.get("row_direction_uncertainty_deg")
        unc_txt = f" ± {dir_unc:.2f}°" if dir_unc is not None else ""
        dir_prov = geom.get("row_direction_status", "completed")
        lines.append(f"  row_direction: {geom['row_direction_deg']:.2f}°{unc_txt} ({dir_prov})")
        sp_prov = (
            (mission or {}).get("parameter_summary", {})
            .get("parameters", {})
            .get("row_spacing_m", {})
            .get("final_provenance", "completed")
        )
        lines.append(f"  row_spacing: {geom['row_spacing_m']:.3f} m ({sp_prov})")
    else:
        if "row_direction_deg" in det:
            unc = det["row_direction_deg"].get("uncertainty")
            unc_txt = f" ± {unc:.2f}°" if unc is not None else ""
            lines.append(f"  row_direction: {det['row_direction_deg']['value']:.2f}°{unc_txt}")
        elif "row_direction_deg" in geom:
            lines.append(f"  row_direction: {geom['row_direction_deg']:.2f}°")
        if "row_spacing_m" in det:
            unc = det["row_spacing_m"].get("uncertainty", 0.0)
            lines.append(f"  row_spacing: {det['row_spacing_m']['value']:.3f} m (±{unc:.3f} m)")
        elif "row_spacing_m" in geom:
            lines.append(f"  row_spacing: {geom['row_spacing_m']:.3f} m (assumed/completed)")
    lines.append(f"  walls: {geom['wall_count']} @ offsets {[round(w['offset_m'], 3) for w in geom['walls']]}")
    lines.append(f"  endpoints_all_observed: {geom['endpoints_all_observed']}")

    lines.append("INFERRED:")
    lines.append(f"  lanes: {geom['lane_count']} @ offsets {[round(v, 3) for v in geom['lane_offsets_m']]}")
    ext = geom["common_longitudinal_extent_m"]
    lines.append(f"  common_s_extent: [{ext[0]:.2f}, {ext[1]:.2f}] m (span {ext[1] - ext[0]:.2f} m)")

    lines.append("CONFIGURED:")
    if "row_direction_deg" in cfg:
        lines.append(f"  row_direction: {cfg['row_direction_deg']['value']:.2f}° (configured)")
    lines.append(
        f"  clearance={cfg['clearance_m']['value']} m, headland={cfg['headland_m']['value']} m, "
        f"step={cfg['point_spacing_m']['value']} m"
    )
    if mission:
        lines.append(
            f"MISSION ({mission.get('validation_status', 'offline')}): {mission['waypoint_count']} wps, "
            f"len={mission['route_length_m']:.2f} m, min_clr={mission['minimum_wall_clearance_m']:.3f} m"
        )
    return "\n".join(lines)


def render_topdown_reconstruction(
    *,
    out_dir: Path,
    frame_processing: dict[str, Any],
    field_result: dict[str, Any],
    observations_jsonl: Path | None = None,
    odom_poses: list[dict[str, float]] | None = None,
    odom_comparison_series: dict[str, Any] | None = None,
    out_stem: str = "topdown_reconstruction",
    banner_text: str | None = None,
) -> dict[str, str]:
    """Render cenital PNG and SVG plots of trajectory, RGB-D observations, walls, and mission."""
    out_dir.mkdir(parents=True, exist_ok=True)
    obs_pts = _load_observation_points(observations_jsonl)

    fig, ax = plt.subplots(figsize=(11, 8.5), dpi=150)

    # 1. Projected RGB-D line observation points
    if obs_pts:
        xs = [p[0] for p in obs_pts]
        ys = [p[1] for p in obs_pts]
        ax.scatter(xs, ys, s=5, color="#f59e0b", alpha=0.40, label=f"RGB-D line points ({len(obs_pts)} shown)")
    else:
        for rec in frame_processing.get("observation_records", []):
            for ext in rec.get("endpoint_extrema", []):
                pt = ext.get("point_odom_xy")
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    obs_pts.append((float(pt[0]), float(pt[1])))
        if obs_pts:
            ax.scatter([p[0] for p in obs_pts], [p[1] for p in obs_pts], s=10, color="#f59e0b", alpha=0.5, label="RGB-D extrema")

    # 2. Robot trajectories
    if odom_poses:
        tx = [p["x_m"] for p in odom_poses]
        ty = [p["y_m"] for p in odom_poses]
        ax.plot(tx, ty, color="#1d4ed8", linewidth=2.0, label="Primary odom trajectory")
        ax.scatter([tx[0]], [ty[0]], color="#1d4ed8", marker="o", s=55, zorder=5, label="Odom start")
        ax.scatter([tx[-1]], [ty[-1]], color="#1d4ed8", marker="X", s=65, zorder=5, label="Odom end")
    if odom_comparison_series and odom_poses:
        x0, y0, yaw0 = odom_poses[0]["x_m"], odom_poses[0]["y_m"], odom_poses[0]["yaw_rad"]
        c0, s0 = math.cos(yaw0), math.sin(yaw0)
        aligned_streams = odom_comparison_series.get("aligned_streams", {})
        for key, color, label in (
            ("wheel_odom", "#16a34a", "Wheel odom (t0-aligned)"),
            ("zed_odom", "#dc2626", "ZED VIO (base_link, t0-aligned)"),
        ):
            pts = aligned_streams.get(key, [])
            if pts:
                ax.plot(
                    [x0 + c0 * p["x_m"] - s0 * p["y_m"] for p in pts],
                    [y0 + s0 * p["x_m"] + c0 * p["y_m"] for p in pts],
                    color=color, linestyle=":", linewidth=1.3, alpha=0.85, label=label,
                )

    # 2b. Unvalidated raw candidate crop walls when planning used completed/provisional walls
    diag_cands = field_result.get("diagnostics", {}).get("detected_candidate_walls") or []
    for idx, cw in enumerate(diag_cands):
        ends = cw.get("endpoints_xy_odom_m")
        if ends and len(ends) == 2:
            ax.plot(
                [ends[0][0], ends[1][0]],
                [ends[0][1], ends[1][1]],
                color="#78716c",
                linestyle=":",
                linewidth=1.5,
                alpha=0.8,
                label="Raw candidate wall clusters (unvalidated)" if idx == 0 else None,
            )

    # 3. Reconstructed (or provisional planning) walls, lanes, and GeoZigZag mission
    geom = field_result.get("geometry_model")
    if geom:
        is_provisional_walls = geom.get("wall_provenance") == "provisional_from_completed_parameters"
        emitted_wall_labels: set[str] = set()
        for w in geom.get("walls", []):
            (x0, y0), (x1, y1) = w["endpoints_xy_odom_m"]
            statuses = w.get("endpoint_status", ["inferred", "inferred"])
            all_obs = statuses == ["observed", "observed"]
            if is_provisional_walls:
                wall_label = "Provisional crop walls (completed parameters)"
            else:
                wall_label = (
                    "Reconstructed wall (observed ends)"
                    if all_obs
                    else "Reconstructed wall (inferred ends)"
                )
            if wall_label in emitted_wall_labels:
                plot_label = None
            else:
                emitted_wall_labels.add(wall_label)
                plot_label = wall_label
            ax.plot(
                [x0, x1], [y0, y1],
                color="#b91c1c" if not is_provisional_walls else "#c2410c",
                linestyle="-" if all_obs else "--",
                linewidth=2.3,
                label=plot_label,
            )
            for (ex, ey), st in (((x0, y0), statuses[0]), ((x1, y1), statuses[1])):
                if st == "observed":
                    ax.scatter([ex], [ey], color="#b91c1c", marker="o", s=45, zorder=6)
                else:
                    ax.scatter([ex], [ey], facecolors="none", edgecolors="#b91c1c" if not is_provisional_walls else "#c2410c", marker="D", s=45, zorder=6)
            mx, my = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            ax.annotate(f"W{w['wall_index']} ({w['offset_m']:.2f}m)", (mx, my), fontsize=8, color="#7f1d1d", xytext=(4, 4), textcoords="offset points")

        for obs_idx, obs in enumerate(geom.get("excluded_obstacle_structures") or []):
            ends = obs.get("endpoints_xy_odom_m") or []
            if len(ends) == 2:
                (ox0, oy0), (ox1, oy1) = ends
                ax.plot(
                    [ox0, ox1], [oy0, oy1],
                    color="#d97706",
                    linestyle="--",
                    linewidth=2.5,
                    zorder=6,
                    label="Excluded obstacle structure (kept for clearance)" if obs_idx == 0 else None,
                )
                ax.scatter([ox0, ox1], [oy0, oy1], color="#b45309", marker="x", s=55, linewidths=2.0, zorder=7)
                omx, omy = (ox0 + ox1) / 2.0, (oy0 + oy1) / 2.0
                ax.annotate(
                    f"OBS{obs_idx} ({float(obs.get('offset_m', 0.0)):.2f}m)",
                    (omx, omy),
                    fontsize=8,
                    fontweight="bold",
                    color="#92400e",
                    xytext=(4, -10),
                    textcoords="offset points",
                )

    mission = field_result.get("mission_candidate") or field_result.get("experimental_mission_candidate")
    if mission:
        for idx, path in enumerate(mission.get("row_paths_odom_m", [])):
            if len(path) >= 2:
                ax.plot(
                    [p[0] for p in path], [p[1] for p in path],
                    color="#0284c7", linestyle="-.", linewidth=1.8,
                    label="Inferred/completed navigation lanes" if idx == 0 else None,
                )
        wps = mission.get("waypoints", [])
        if wps:
            wx = [w["x_m"] for w in wps]
            wy = [w["y_m"] for w in wps]
            ax.plot(wx, wy, color="#15803d", linewidth=2.2, label=f"GeoZigZag route ({len(wps)} wps)", zorder=7)
            ax.scatter(wx, wy, color="#15803d", s=22, zorder=8)
            ax.scatter([wx[0]], [wy[0]], color="#22c55e", edgecolor="#052e16", s=70, zorder=9, label="Mission start")

    coord_frame = str(frame_processing.get("odom_frame", "odom"))
    if coord_frame == "local_enu":
        ax.set_title("GeoZigZag Phase 2 — Top-Down (Cenital) Georeferenced ENU Reconstruction & Route", fontsize=12, fontweight="bold")
        ax.set_xlabel("Local ENU East (m)")
        ax.set_ylabel("Local ENU North (m)")
    else:
        ax.set_title("GeoZigZag Phase 2 — Top-Down (Cenital) Metric Reconstruction & Route", fontsize=12, fontweight="bold")
        ax.set_xlabel(f"Local {coord_frame} X (m)")
        ax.set_ylabel(f"Local {coord_frame} Y (m)")
    ax.axis("equal")
    ax.grid(True, alpha=0.3)
    handles, labels = ax.get_legend_handles_labels()
    if handles:
        ax.legend(loc="upper right", fontsize=8, framealpha=0.9)

    if banner_text:
        fig.text(
            0.5, 0.985, banner_text,
            ha="center", va="top", fontsize=9.5, fontweight="bold", color="#7f1d1d",
            bbox={"boxstyle": "round,pad=0.35", "facecolor": "#fef2f2", "edgecolor": "#dc2626"},
        )

    summary_text = _format_parameter_summary(field_result, frame_processing)
    fig.text(
        0.02, 0.015, summary_text,
        ha="left", va="bottom", fontsize=8, family="monospace",
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "#f8fafc", "edgecolor": "#94a3b8"},
    )
    fig.tight_layout(rect=(0, 0.22, 1, 0.94 if banner_text else 1))

    png_path = out_dir / f"{out_stem}.png"
    svg_path = out_dir / f"{out_stem}.svg"
    fig.savefig(png_path)
    fig.savefig(svg_path, format="svg")
    plt.close(fig)
    return {"topdown_png": str(png_path), "topdown_svg": str(svg_path)}


def render_sample_rgbd_panels(
    *,
    bag_path: Path,
    out_png: Path,
    rgb_topic: str,
    depth_topic: str,
    segmentation_mode: str = "height_band",
    odom_frame: str = "odom",
    sync_tolerance_ns: int = 0,
    hsv_bounds: tuple[int, int, int, int] = (5, 35, 80, 40),
    height_band: tuple[float, float] = (0.15, 1.80),
    depth_range: tuple[float, float] = (0.25, 6.0),
    rgb_info_topic: str = "/wildboar2/zed/rgb/color/rect/camera_info",
    tf_topic: str = "/tf",
    tf_static_topic: str = "/tf_static",
    max_panels: int = 3,
    target_stamps_ns: list[int] | None = None,
) -> str | None:
    """Render start/mid/end RGB+mask and colorized depth panels with O(1) image RAM."""
    import bisect
    import rosbag2_py
    from rclpy.duration import Duration
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from rosidl_runtime_py.utilities import get_message
    from scipy.spatial.transform import Rotation
    from tf2_ros import Buffer

    resolved = bag_path.expanduser().resolve(strict=True)
    storage_uri = resolved.parent if resolved.is_file() else resolved

    def _open_reader():
        rdr = rosbag2_py.SequentialReader()
        rdr.open(
            rosbag2_py.StorageOptions(uri=str(storage_uri), storage_id="sqlite3"),
            rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
        )
        return rdr

    reader = _open_reader()
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    from .survey_images import raw_rgb, select_rgb
    rgb_topic = select_rgb(types, rgb_topic)
    if rgb_topic not in types or depth_topic not in types:
        return None

    needed = {t for t in (rgb_topic, depth_topic, rgb_info_topic, tf_topic, tf_static_topic) if t in types}
    classes = {t: get_message(types[t]) for t in needed}

    tol_ns = max(0, int(sync_tolerance_ns))
    # Determine the <= max_panels target timestamps without retaining Image payloads in RAM.
    if not target_stamps_ns:
        reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(
            t for t in (rgb_topic, depth_topic) if t in types
        )))
        rgb_stamps: list[int] = []
        depth_stamps: list[int] = []
        while reader.has_next():
            topic, raw, _ = reader.read_next()
            if topic not in (rgb_topic, depth_topic):
                continue
            msg = deserialize_message(raw, classes[topic])
            t = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if topic == rgb_topic:
                rgb_stamps.append(t)
            else:
                depth_stamps.append(t)
        rgb_stamps.sort()
        depth_stamps.sort()
        paired_stamps: list[tuple[int, int]] = []
        for t_rgb in rgb_stamps:
            if not depth_stamps:
                break
            pos = bisect.bisect_left(depth_stamps, t_rgb)
            cands = [depth_stamps[p] for p in (pos - 1, pos) if 0 <= p < len(depth_stamps)]
            best_t = min(cands, key=lambda val: (abs(val - t_rgb), val))
            if abs(best_t - t_rgb) <= tol_ns:
                paired_stamps.append((t_rgb, best_t))
        if not paired_stamps:
            return None
        indices = sorted({0, len(paired_stamps) // 2, len(paired_stamps) - 1})[:max_panels]
        selected_pairs = [(idx, paired_stamps[idx][0], paired_stamps[idx][1]) for idx in indices]
        reader = _open_reader()
        target_rgb_set = {t_rgb for _, t_rgb, _ in selected_pairs}
        target_depth_set = {t_d for _, _, t_d in selected_pairs}
        selected_targets: list[tuple[int, int]] = []
        target_stamp_list: list[int] = []
    else:
        ordered = sorted({int(s) for s in target_stamps_ns})
        if not ordered:
            return None
        indices = sorted({0, len(ordered) // 2, len(ordered) - 1})[:max_panels]
        selected_pairs = []
        selected_targets = [(idx, ordered[idx]) for idx in indices]
        target_rgb_set = {t_target for _, t_target in selected_targets}
        target_depth_set = set()
        target_stamp_list = sorted(target_rgb_set)

    # Rendering needs calibration and TF in addition to the selected image streams.
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(needed)))

    tf_buffer = Buffer(cache_time=Duration(seconds=3600.0))
    static_tf_deferred: list[Any] = []
    dynamic_tf_edges: set[tuple[str, str]] = set()
    preferred_dynamic_edges = {
        ("zed_camera_center", "zed_left_camera_frame"),
        ("zed_camera_center", "zed_right_camera_frame"),
    }
    rgb_selected: dict[int, Any] = {}
    depth_selected: dict[int, Any] = {}
    rgb_matches: dict[int, tuple[int, int, Any]] = {}
    depth_matches: dict[int, tuple[int, int, Any]] = {}
    info_by_ns: dict[int, Any] = {}

    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic not in classes:
            continue
        msg = deserialize_message(raw, classes[topic])
        if topic == tf_static_topic:
            for tr in msg.transforms:
                static_tf_deferred.append(tr)
        elif topic == tf_topic:
            for tr in msg.transforms:
                tf_buffer.set_transform(tr, "viz")
                dynamic_tf_edges.add((str(tr.header.frame_id), str(tr.child_frame_id)))
        elif topic == rgb_info_topic:
            t = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if not info_by_ns or t in target_rgb_set or any(abs(t - tt) <= tol_ns for tt in target_stamp_list):
                info_by_ns[t] = msg
        elif topic == rgb_topic:
            t = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if not target_stamps_ns:
                if t in target_rgb_set:
                    rgb_selected[t] = msg
            else:
                for t_target in target_stamp_list:
                    delta = abs(t - t_target)
                    if delta <= tol_ns:
                        prev = rgb_matches.get(t_target)
                        if prev is None or (delta, t) < (prev[0], prev[1]):
                            rgb_matches[t_target] = (delta, t, msg)
        elif topic == depth_topic:
            t = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if not target_stamps_ns:
                if t in target_depth_set:
                    depth_selected[t] = msg
            else:
                for t_target in target_stamp_list:
                    delta = abs(t - t_target)
                    if delta <= tol_ns:
                        prev = depth_matches.get(t_target)
                        if prev is None or (delta, t) < (prev[0], prev[1]):
                            depth_matches[t_target] = (delta, t, msg)

    for tr in static_tf_deferred:
        edge = (str(tr.header.frame_id), str(tr.child_frame_id))
        if edge in dynamic_tf_edges and edge in preferred_dynamic_edges:
            continue
        tf_buffer.set_transform_static(tr, "viz")

    if not target_stamps_ns:
        pairs = [
            (idx, t_rgb, rgb_selected[t_rgb], depth_selected[t_d])
            for idx, t_rgb, t_d in selected_pairs
            if t_rgb in rgb_selected and t_d in depth_selected
        ]
    else:
        pairs = []
        for idx, t_target in selected_targets:
            r_hit = rgb_matches.get(t_target)
            d_hit = depth_matches.get(t_target)
            if r_hit is None or d_hit is None:
                continue
            _, t_rgb, r_msg = r_hit
            _, t_d, d_msg = d_hit
            if abs(t_rgb - t_d) <= tol_ns:
                pairs.append((idx, t_rgb, r_msg, d_msg))
    if not pairs:
        return None

    rows = []
    info_stamps = sorted(info_by_ns)
    for idx, t, r_msg, d_msg in pairs:
        r_msg = raw_rgb(r_msg)
        enc = str(r_msg.encoding).lower()
        if enc in ("rgb8", "bgr8"):
            raw_img = np.frombuffer(r_msg.data, dtype=np.uint8).reshape(r_msg.height, r_msg.step)[:, :r_msg.width * 3].reshape(r_msg.height, r_msg.width, 3)
            rgb = raw_img.copy() if enc == "rgb8" else cv2.cvtColor(raw_img, cv2.COLOR_BGR2RGB)
        elif enc in ("bgra8", "rgba8"):
            raw_img = np.frombuffer(r_msg.data, dtype=np.uint8).reshape(r_msg.height, r_msg.step)[:, :r_msg.width * 4].reshape(r_msg.height, r_msg.width, 4)
            rgb = cv2.cvtColor(raw_img, cv2.COLOR_BGRA2RGB if enc == "bgra8" else cv2.COLOR_RGBA2RGB)
        else:
            continue

        d_enc = str(d_msg.encoding)
        if d_enc == "32FC1":
            dtype = np.dtype(">f4" if d_msg.is_bigendian else "<f4")
            depth = np.asarray(np.frombuffer(d_msg.data, dtype=dtype).reshape(d_msg.height, d_msg.step // 4)[:, :d_msg.width], dtype=np.float64)
        elif d_enc == "16UC1":
            dtype = np.dtype(">u2" if d_msg.is_bigendian else "<u2")
            depth = np.asarray(np.frombuffer(d_msg.data, dtype=dtype).reshape(d_msg.height, d_msg.step // 2)[:, :d_msg.width], dtype=np.float64) * 0.001
        else:
            continue

        mask = np.zeros(depth.shape, dtype=bool)
        if segmentation_mode in ("hsv", "hsv_and_height", "hsv_or_height"):
            h_lo, h_hi, s_min, v_min = hsv_bounds
            hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
            hsv_mask = (hsv[:, :, 0] >= h_lo) & (hsv[:, :, 0] <= h_hi) & (hsv[:, :, 1] >= s_min) & (hsv[:, :, 2] >= v_min)
            mask = hsv_mask
        else:
            hsv_mask = mask

        panel_label = f"Pair #{idx} ({segmentation_mode})"
        tf_error_text: str | None = None
        if segmentation_mode != "hsv":
            if not info_stamps:
                tf_error_text = f"CameraInfo unavailable for {segmentation_mode}"
                if segmentation_mode == "hsv_or_height":
                    mask = hsv_mask
                    panel_label = f"Pair #{idx} ({segmentation_mode} info unavailable, HSV fallback)"
                else:
                    mask = np.zeros(depth.shape, dtype=bool)
                    panel_label = f"Pair #{idx} ({segmentation_mode} info unavailable)"
            else:
                pos = bisect.bisect_left(info_stamps, t)
                cand_t = min([info_stamps[p] for p in (pos - 1, pos) if 0 <= p < len(info_stamps)], key=lambda x: abs(x - t))
                info_msg = info_by_ns[cand_t]
                try:
                    tr = tf_buffer.lookup_transform(odom_frame, r_msg.header.frame_id, Time(nanoseconds=t), timeout=Duration(nanoseconds=0))
                except Exception as exc:
                    err_line = str(exc).splitlines()[0].strip() if str(exc) else type(exc).__name__
                    tf_error_text = f"TF lookup failed: {err_line}"
                    if segmentation_mode == "hsv_or_height":
                        mask = hsv_mask
                        panel_label = f"Pair #{idx} ({segmentation_mode} TF unavailable, HSV fallback)"
                    else:
                        mask = np.zeros(depth.shape, dtype=bool)
                        panel_label = f"Pair #{idx} ({segmentation_mode} TF unavailable)"
                else:
                    fx, fy, cx, cy = float(info_msg.k[0]), float(info_msg.k[4]), float(info_msg.k[2]), float(info_msg.k[5])
                    if fx <= 0.0 or fy <= 0.0:
                        tf_error_text = f"Invalid CameraInfo intrinsics for {segmentation_mode}"
                        mask = hsv_mask if segmentation_mode == "hsv_or_height" else np.zeros(depth.shape, dtype=bool)
                        suffix = "info invalid, HSV fallback" if segmentation_mode == "hsv_or_height" else "info invalid"
                        panel_label = f"Pair #{idx} ({segmentation_mode} {suffix})"
                    else:
                        valid_d = np.isfinite(depth) & (depth > depth_range[0]) & (depth < depth_range[1])
                        v_idx, u_idx = np.where(valid_d)
                        z_val = depth[v_idx, u_idx]
                        cam_pts = np.column_stack(((u_idx - cx) * z_val / fx, (v_idx - cy) * z_val / fy, z_val))
                        q = tr.transform.rotation
                        rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                        trans = np.array([tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z])
                        odom_pts = cam_pts @ rot.T + trans
                        h_ok = (odom_pts[:, 2] >= height_band[0]) & (odom_pts[:, 2] <= height_band[1])
                        h_mask = np.zeros(depth.shape, dtype=bool)
                        h_mask[v_idx[h_ok], u_idx[h_ok]] = True
                        if segmentation_mode == "height_band":
                            mask = h_mask
                        elif segmentation_mode == "hsv_and_height":
                            mask = hsv_mask & h_mask
                        elif segmentation_mode == "hsv_or_height":
                            mask = hsv_mask | h_mask

        overlay = rgb.copy()
        overlay[mask] = (0.65 * overlay[mask] + 0.35 * np.array([20, 220, 40])).astype(np.uint8)
        cv2.putText(overlay, panel_label, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        if tf_error_text:
            cv2.putText(overlay, tf_error_text[:72], (12, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 80, 80), 2, cv2.LINE_AA)

        valid_disp = np.isfinite(depth) & (depth > 0.0)
        disp = np.zeros(depth.shape, dtype=np.uint8)
        if valid_disp.any():
            disp[valid_disp] = np.clip((depth[valid_disp] - 0.25) / 6.0 * 255.0, 0, 255).astype(np.uint8)
        depth_rgb = cv2.cvtColor(cv2.applyColorMap(disp, cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB)
        rows.append(np.concatenate((overlay, depth_rgb), axis=1))

    if not rows:
        return None
    canvas = np.concatenate(rows, axis=0)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_png), cv2.cvtColor(canvas, cv2.COLOR_RGB2BGR))
    return str(out_png)
