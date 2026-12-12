"""Reusable geometry-to-mission building blocks for the Phase 2 MVP."""

from __future__ import annotations

import argparse
from copy import deepcopy
import json
import math
import os
import shlex
import shutil
import statistics
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .phase2_contracts import (
    PARAMETER_STATUSES,
    _db3_for_bag,
    _log_tail,
    _overlay_command,
    _run_capture,
    _run_logged,
    _start_logged,
    _stop_process,
    _topic_environment,
    db3_for_bag,
    parameter_record,
    sha256_file,
    write_json_new,
)
from .phase2_bag_integrity import (
    assert_file_identity,
    assert_sqlite_reader_file,
    sha256_file_verified,
    validate_sha256,
)
from .phase2_execution import (
    _assert_loopback_port_free,
    _execute_gazebo,
    _observed_wall_segments,
    _point_to_segment_distance,
    _pose_xy_yaw,
    _ros_nodes,
    _run_interactive_controller,
    _segment_to_segment_distance,
    _wait_for_gazebo,
    _wait_for_node,
    _wrap_angle,
    build_entry_connection,
    build_execution_mission,
    runtime_rotation_anchor,
)


def _axial_error_deg(angle: float, reference: float) -> float:
    return abs((float(angle) - reference + 90.0) % 180.0 - 90.0)


def _percentile(values: list[float], percentile: float) -> float:
    ordered = sorted(float(value) for value in values)
    if not ordered:
        raise ValueError("Cannot calculate a percentile from an empty sample.")
    position = (len(ordered) - 1) * percentile
    low, high = math.floor(position), math.ceil(position)
    if low == high:
        return ordered[low]
    return ordered[low] + (ordered[high] - ordered[low]) * (position - low)


def _point_projection(point: list[float] | tuple[float, ...], axis: tuple[float, float]) -> float:
    return float(point[0]) * axis[0] + float(point[1]) * axis[1]


def derive_pilot_geometry(
    frame_processing: dict[str, Any],
    *,
    row_direction_deg: float,
    orientation_tolerance_deg: float,
    offset_cluster_gap_m: float,
    minimum_observations_per_wall: int,
    maximum_pilot_distance_m: float,
    support_margin_m: float,
    endpoint_group_gap_m: float = 0.10,
) -> dict[str, Any]:
    """Extract the reviewed MVP's start and spacing from an RGB-D frame ledger.

    The configured axis is used only to select one observation family. Wall
    offsets, adjacent spacing, physical start evidence and common support are
    computed from the recorded observations.
    """
    numeric = {
        "row_direction_deg": row_direction_deg,
        "orientation_tolerance_deg": orientation_tolerance_deg,
        "offset_cluster_gap_m": offset_cluster_gap_m,
        "maximum_pilot_distance_m": maximum_pilot_distance_m,
        "support_margin_m": support_margin_m,
        "endpoint_group_gap_m": endpoint_group_gap_m,
    }
    for label, value in numeric.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
            raise ValueError(f"{label} must be a finite number.")
    if not 0.0 <= orientation_tolerance_deg < 90.0:
        raise ValueError("orientation_tolerance_deg must be in [0, 90).")
    if offset_cluster_gap_m <= 0 or maximum_pilot_distance_m <= 0:
        raise ValueError("Offset cluster gap and maximum pilot distance must be positive.")
    if minimum_observations_per_wall < 2:
        raise ValueError("minimum_observations_per_wall must be at least two.")
    records = frame_processing.get("observation_records")
    if not isinstance(records, list):
        raise ValueError("frame_processing.observation_records must be a list.")
    selected = []
    for record in records:
        try:
            direction = float(record["direction_deg_local_odom"])
            offset = float(record["normal_offset_local_odom_m"])
        except (KeyError, TypeError, ValueError):
            continue
        if not math.isfinite(direction) or not math.isfinite(offset):
            continue
        if _axial_error_deg(direction, row_direction_deg) <= orientation_tolerance_deg:
            selected.append(record)
    if len(selected) < minimum_observations_per_wall * 2:
        raise ValueError("Too few line observations near the configured row axis.")

    # Bounded-width clustering: a cluster may only grow while its total width stays
    # within offset_cluster_gap_m. Single-linkage chaining would otherwise merge two
    # distinct walls through a chain of intermediate observations and inflate spacing.
    ordered = sorted(
        selected, key=lambda record: float(record["normal_offset_local_odom_m"])
    )
    clusters: list[list[dict[str, Any]]] = []
    for record in ordered:
        offset = float(record["normal_offset_local_odom_m"])
        if not clusters:
            clusters.append([record])
            continue
        lowest = float(clusters[-1][0]["normal_offset_local_odom_m"])
        if offset - lowest <= offset_cluster_gap_m:
            clusters[-1].append(record)
        else:
            clusters.append([record])
    selected_clusters = [
        cluster for cluster in clusters if len(cluster) >= minimum_observations_per_wall
    ]
    if len(selected_clusters) < 2:
        raise ValueError("Need at least two repeated wall-offset modes to estimate spacing.")

    theta = math.radians(row_direction_deg)
    along = (math.sin(theta), math.cos(theta))
    normal = (math.cos(theta), -math.sin(theta))
    wall_modes = []
    mode_records: list[list[dict[str, Any]]] = []
    for cluster in selected_clusters:
        center = statistics.median(
            float(record["normal_offset_local_odom_m"]) for record in cluster
        )
        records_for_mode = cluster
        longitudinal = []
        for record in records_for_mode:
            for endpoint in record.get("endpoint_extrema", []):
                point = endpoint.get("point_odom_xy")
                if isinstance(point, (list, tuple)) and len(point) >= 2:
                    longitudinal.append(_point_projection(point, along))
        if len(longitudinal) < minimum_observations_per_wall:
            continue
        wall_modes.append({
            "mode_index": len(wall_modes),
            "offset_m": float(center),
            "line_observation_count": len(records_for_mode),
            "robust_observed_s_interval_m": [
                _percentile(longitudinal, 0.01), _percentile(longitudinal, 0.99)
            ],
            "observed_s_sample_count": len(longitudinal),
            "median_observed_direction_deg": statistics.median(
                float(record["direction_deg_local_odom"]) for record in records_for_mode
            ),
            "unique_frame_count": len({int(record["frame_index"]) for record in records_for_mode}),
        })
        mode_records.append(records_for_mode)
    if len(wall_modes) < 2:
        raise ValueError("Robust support filtering left fewer than two wall modes.")
    wall_modes.sort(key=lambda mode: mode["offset_m"])

    spacing_samples = [
        second["offset_m"] - first["offset_m"]
        for first, second in zip(wall_modes, wall_modes[1:])
    ]
    spacing_m = statistics.mean(spacing_samples)
    if not math.isfinite(spacing_m) or spacing_m <= 0.1:
        raise ValueError("Measured wall spacing is not usable.")

    endpoint_samples = []
    for record in selected:
        for item in record.get("endpoint_classifications", []):
            if not (
                item.get("endpoint_class") == "physical_endpoint"
                and item.get("status") == "observed"
                and item.get("visibility") == "visible"
            ):
                continue
            point = item.get("odom_xyz_m")
            if not isinstance(point, (list, tuple)) or len(point) < 2:
                continue
            station = _point_projection(point, along)
            offset = _point_projection(point, normal)
            nearest = min(wall_modes, key=lambda mode: abs(offset - mode["offset_m"]))
            if abs(offset - nearest["offset_m"]) > offset_cluster_gap_m:
                continue
            uncertainty = item.get("uncertainty_1sigma_m")
            if isinstance(uncertainty, bool) or not isinstance(uncertainty, (int, float)):
                continue
            if not math.isfinite(float(uncertainty)) or uncertainty < 0:
                continue
            endpoint_samples.append({
                "observation_id": record.get("observation_id"),
                "frame_index": int(record["frame_index"]),
                "timestamp_ns": int(record["timestamp_ns"]),
                "which": item.get("which"),
                "endpoint_class": item["endpoint_class"],
                "status": item["status"],
                "visibility": item["visibility"],
                "reasons": list(item.get("reasons", [])),
                "uncertainty_1sigma_m": float(uncertainty),
                "point_xy_odom_m": [float(point[0]), float(point[1])],
                "s_m": station,
                "offset_m": offset,
                "wall_mode_index": nearest["mode_index"],
            })
    endpoint_samples.sort(key=lambda sample: sample["s_m"])
    endpoint_groups: list[list[dict[str, Any]]] = []
    for sample in endpoint_samples:
        if not endpoint_groups or sample["s_m"] - endpoint_groups[-1][-1]["s_m"] > endpoint_group_gap_m:
            endpoint_groups.append([sample])
        else:
            endpoint_groups[-1].append(sample)
    repeated = [
        group for group in endpoint_groups
        if len({item["timestamp_ns"] for item in group}) >= 3
    ]
    if not repeated:
        raise ValueError("No repeated visible physical endpoint supports a pilot start.")
    start_group = max(repeated, key=lambda group: len({item["timestamp_ns"] for item in group}))
    start_s = statistics.median(item["s_m"] for item in start_group)
    start_mad = statistics.median(abs(item["s_m"] - start_s) for item in start_group)
    start_sigma = statistics.median(item["uncertainty_1sigma_m"] for item in start_group)
    support_low = max(mode["robust_observed_s_interval_m"][0] for mode in wall_modes)
    support_high = min(mode["robust_observed_s_interval_m"][1] for mode in wall_modes)
    if not support_low <= start_s <= support_high:
        raise ValueError("Repeated physical endpoint is outside common observed wall support.")
    pilot_distance = min(maximum_pilot_distance_m, support_high - start_s - support_margin_m)
    if pilot_distance < 0.5:
        raise ValueError("Insufficient common observed support for a bounded pilot.")

    lane_offsets = [
        (first["offset_m"] + second["offset_m"]) / 2.0
        for first, second in zip(wall_modes, wall_modes[1:])
    ]
    if not lane_offsets:
        raise ValueError("No navigation-lane centerline can be inferred.")
    provenance = {
        "row_start_s_m": parameter_record(
            float(start_s), "detected", "RGB-D endpoint evidence transformed into local odom",
            method="median of repeated visible physical_endpoint observations",
            uncertainty=float(start_sigma),
        ),
        "row_spacing_m": parameter_record(
            float(spacing_m), "detected", "RGB-D line offsets transformed into local odom",
            method="mean adjacent offset differences",
            uncertainty=math.sqrt(sum((value - spacing_m) ** 2 for value in spacing_samples) / len(spacing_samples)),
        ),
        "row_direction_deg": parameter_record(
            float(row_direction_deg), "configured", "configuration.reconstruction.row_direction_deg",
            method="selects one axial family; not inferred by this pilot estimator",
        ),
        "lane_offsets_m": parameter_record(
            [float(value) for value in lane_offsets], "inferred", "adjacent observed wall-offset midpoints",
        ),
        "pilot_distance_m": parameter_record(
            float(pilot_distance), "inferred", "minimum of configured maximum and common RGB-D support",
        ),
    }
    return {
        "selected_observation_count": len(selected),
        "median_observed_heading_deg": statistics.median(
            float(record["direction_deg_local_odom"]) for record in selected
        ),
        "wall_modes": wall_modes,
        "spacing_samples_m": spacing_samples,
        "row_spacing_m": float(spacing_m),
        "spacing_residual_rms_m": math.sqrt(
            sum((value - spacing_m) ** 2 for value in spacing_samples) / len(spacing_samples)
        ),
        "row_start_s_m": float(start_s),
        "start_offset_m": statistics.median(item["offset_m"] for item in start_group),
        "start_mad_m": float(start_mad),
        "start_uncertainty_median_1sigma_m": float(start_sigma),
        "start_view_count": len({item["timestamp_ns"] for item in start_group}),
        "start_evidence": start_group,
        "common_observed_support_s_m": [float(support_low), float(support_high)],
        "common_observed_support_length_m": float(support_high - support_low),
        "pilot_distance_m": float(pilot_distance),
        "lane_offsets_m": [float(value) for value in lane_offsets],
        "provenance": provenance,
    }


def compare_regression_mission(
    route_waypoints: list[dict[str, Any]], reference_mission: dict[str, Any]
) -> dict[str, Any]:
    """Compare a fresh planner route with the preserved attempt-019 mission."""
    reference = reference_mission.get("waypoints")
    if not isinstance(reference, list):
        raise ValueError("Regression reference mission has no waypoints.")
    if len(route_waypoints) != len(reference):
        return {
            "waypoint_count_matches": False,
            "candidate_waypoint_count": len(route_waypoints),
            "reference_waypoint_count": len(reference),
            "differing_sequences": [],
            "max_position_delta_m": None,
        }
    differences = []
    max_delta = 0.0
    for candidate, prior in zip(route_waypoints, reference):
        delta = math.dist(
            (float(candidate["x_m"]), float(candidate["y_m"])),
            (float(prior["x_m"]), float(prior["y_m"])),
        )
        max_delta = max(max_delta, delta)
        if delta > 1e-8:
            differences.append({"sequence": int(candidate["sequence"]), "position_delta_m": delta})
    return {
        "waypoint_count_matches": True,
        "candidate_waypoint_count": len(route_waypoints),
        "reference_waypoint_count": len(reference),
        "differing_sequences": differences,
        "max_position_delta_m": max_delta,
        "reference_only_used_for_comparison": True,
    }


def _reconstruction_environment(env: dict[str, str], config: dict[str, Any]) -> None:
    """Propagate optional reconstruction/segmentation settings to the RGB-D adapter."""
    # The adapter repeatedly fits small matrices. Set the child environment before
    # NumPy/SciPy/OpenCV load their native runtimes to avoid oversubscribing the host.
    for name in (
        "OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
        "NUMEXPR_NUM_THREADS", "OPENCV_NUM_THREADS",
    ):
        env[name] = "1"
    recon = config.get("reconstruction", {})
    source = config.get("source", {})
    if recon.get("coordinate_frame"):
        env["GEOZIGZAG_ODOM_FRAME"] = str(recon["coordinate_frame"])
    if recon.get("tf_cache_seconds") is not None:
        env["GEOZIGZAG_TF_CACHE_SECONDS"] = str(recon["tf_cache_seconds"])
    if recon.get("rgbd_sync_tolerance_ns") is not None:
        env["GEOZIGZAG_RGBD_SYNC_TOLERANCE_NS"] = str(int(recon["rgbd_sync_tolerance_ns"]))
    if recon.get("camera_info_tolerance_ns") is not None:
        env["GEOZIGZAG_CAMERA_INFO_TOLERANCE_NS"] = str(int(recon["camera_info_tolerance_ns"]))
    if recon.get("max_attitude_tilt_deg") is not None:
        env["GEOZIGZAG_MAX_ATTITUDE_TILT_DEG"] = str(float(recon["max_attitude_tilt_deg"]))
    window = recon.get("time_window_ns")
    if window:
        env["GEOZIGZAG_TIME_WINDOW_NS"] = f"{int(window[0])},{int(window[1])}"
    seg = recon.get("segmentation", {})
    if isinstance(seg, dict):
        if seg.get("mode"):
            env["GEOZIGZAG_SEGMENTATION_MODE"] = str(seg["mode"])
        if seg.get("hsv_h_low") is not None:
            env["GEOZIGZAG_HSV_H_LOW"] = str(int(seg["hsv_h_low"]))
        if seg.get("hsv_h_high") is not None:
            env["GEOZIGZAG_HSV_H_HIGH"] = str(int(seg["hsv_h_high"]))
        if seg.get("hsv_s_min") is not None:
            env["GEOZIGZAG_HSV_S_MIN"] = str(int(seg["hsv_s_min"]))
        if seg.get("hsv_v_min") is not None:
            env["GEOZIGZAG_HSV_V_MIN"] = str(int(seg["hsv_v_min"]))
        if seg.get("height_z_min_m") is not None:
            env["GEOZIGZAG_HEIGHT_BAND_Z_MIN_M"] = str(float(seg["height_z_min_m"]))
        if seg.get("height_z_max_m") is not None:
            env["GEOZIGZAG_HEIGHT_BAND_Z_MAX_M"] = str(float(seg["height_z_max_m"]))
        if seg.get("depth_min_m") is not None:
            env["GEOZIGZAG_DEPTH_RANGE_MIN_M"] = str(float(seg["depth_min_m"]))
        if seg.get("depth_max_m") is not None:
            env["GEOZIGZAG_DEPTH_RANGE_MAX_M"] = str(float(seg["depth_max_m"]))
        if seg.get("max_points_per_frame") is not None:
            env["GEOZIGZAG_MAX_SEGMENTATION_POINTS"] = str(int(seg["max_points_per_frame"]))
    if source.get("label"):
        env["GEOZIGZAG_SOURCE_LABEL"] = str(source["label"])
    if source.get("classification"):
        env["GEOZIGZAG_SOURCE_CLASSIFICATION"] = str(source["classification"])


def _summarize_source_reconstruction(
    source_key: str,
    topic: str,
    odom_source: str,
    frame_d: dict[str, Any],
    geom_res: dict[str, Any],
    primary_geom: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Summarize RGB-D frame/geometry output for cross-odometry comparison."""
    counts = frame_d.get("counts", {})
    summary: dict[str, Any] = {
        "source_key": source_key,
        "topic": topic,
        "odom_source": odom_source,
        "available": True,
        "geometry_status": geom_res.get("status"),
        "reason": geom_res.get("reason"),
        "paired_frames": int(counts.get("paired_frames", 0)),
        "tf_resolved_frames": int(counts.get("tf_resolved_frames", 0)),
        "tf_unavailable_frames": int(counts.get("tf_unavailable_frames", 0)),
        "observations": int(counts.get("observations", 0)),
        "observed_line_points": int(counts.get("observed_line_points", 0)),
        "endpoint_class_counts": dict(frame_d.get("endpoint_class_counts", {})),
    }
    gm = geom_res.get("geometry_model")
    if isinstance(gm, dict):
        walls = gm.get("walls", [])
        lengths = [float(w["length_m"]) for w in walls if "length_m" in w]
        rmses = [float(w["line_rmse_m"]) for w in walls if "line_rmse_m" in w]
        ep_sum = gm.get("endpoint_evidence_summary", {})
        common_ext = gm.get("common_longitudinal_extent_m", [0.0, 0.0])
        common_span = float(common_ext[1] - common_ext[0])
        mean_rmse = statistics.mean(rmses) if rmses else None
        summary.update({
            "row_direction_deg": float(gm["row_direction_deg"]),
            "row_direction_uncertainty_deg": gm.get("row_direction_uncertainty_deg"),
            "wall_count": int(gm["wall_count"]),
            "lane_count": int(gm["lane_count"]),
            "row_spacing_m": float(gm["row_spacing_m"]),
            "spacing_residual_rms_m": float(gm["spacing_residual_rms_m"]),
            "wall_lengths_m": lengths,
            "mean_wall_length_m": statistics.mean(lengths) if lengths else None,
            "mean_line_rmse_m": mean_rmse,
            "observed_endpoints": ep_sum.get("observed_endpoints", 0),
            "inferred_endpoints": ep_sum.get("inferred_endpoints", 0),
            "common_span_m": common_span,
        })
        if primary_geom is not None and "row_direction_deg" in primary_geom:
            prim_rmse = primary_geom.get("mean_line_rmse_m")
            summary["deltas_vs_primary"] = {
                "orientation_delta_deg": _axial_error_deg(float(gm["row_direction_deg"]), float(primary_geom["row_direction_deg"])),
                "wall_count_delta": int(gm["wall_count"]) - int(primary_geom["wall_count"]),
                "row_spacing_delta_m": float(gm["row_spacing_m"]) - float(primary_geom["row_spacing_m"]),
                "common_span_delta_m": common_span - float(primary_geom.get("common_span_m", 0.0)),
                "mean_line_rmse_delta_m": (
                    (mean_rmse - prim_rmse)
                    if (mean_rmse is not None and prim_rmse is not None)
                    else None
                ),
            }
    return summary


def _poses_in_observation_frame(
    native_poses: list[dict[str, Any]],
    frame_data: dict[str, Any],
    *,
    expected_odom_topic: str | None = None,
    expected_odom_source: str | None = None,
) -> list[dict[str, Any]]:
    """Map native `odom_source` base_link poses into `frame_data`'s observation coordinate frame."""
    from .phase2_gnss_trajectory import extract_native_to_observation_se2

    native_to_obs = extract_native_to_observation_se2(
        frame_data,
        expected_odom_topic=expected_odom_topic,
        expected_odom_source=expected_odom_source,
    )
    if native_to_obs is None:
        return [dict(pose) for pose in native_poses]
    alpha, ax, ay = native_to_obs
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [
        {
            **pose,
            "x_m": ca * float(pose["x_m"]) - sa * float(pose["y_m"]) + ax,
            "y_m": sa * float(pose["x_m"]) + ca * float(pose["y_m"]) + ay,
            "yaw_rad": _wrap_angle(float(pose.get("yaw_rad", 0.0)) + alpha),
        }
        for pose in native_poses
    ]


def _run_odom_reconstruction_comparison(
    *,
    root: Path,
    run_dir: Path,
    odom_dir: Path,
    config: dict[str, Any],
    base_env: dict[str, str],
    odom_report: dict[str, Any],
    odom_series: dict[str, Any],
    primary_frame_data: dict[str, Any],
    primary_geom_result: dict[str, Any],
    gnss_assisted_entry: dict[str, Any] | None = None,
    gnss_assisted_by_source: dict[str, Any] | None = None,
) -> tuple[dict[str, Any], Path]:
    """Re-project RGB-D walls per odometry source and compare reconstructed geometries."""
    from .phase2_field_planner import estimate_field_geometry

    topics = config.get("topics", {})
    primary_topic = str(topics.get("odom", "/wildboar2/odom"))
    odom_cmp_cfg = config.get("odometry_comparison", {})
    max_gap_ns = int(odom_cmp_cfg.get("odom_interp_max_gap_ns", 100_000_000))

    primary_summary = _summarize_source_reconstruction(
        "primary_odom",
        primary_topic,
        str(primary_frame_data.get("odom_source", "tf")),
        primary_frame_data,
        primary_geom_result,
    )
    sources_out: dict[str, Any] = {"primary_odom": primary_summary}

    for src_key, topic_key, default_topic in (
        ("wheel_odom", "wheel_odom", "/wildboar2/wheel/odometry"),
        ("zed_odom", "zed_odom", "/wildboar2/zed/odom"),
    ):
        topic = str(topics.get(topic_key, default_topic))
        stream_info = odom_report.get("streams", {}).get(src_key, {})
        if not stream_info.get("available"):
            sources_out[src_key] = {
                "source_key": src_key,
                "topic": topic,
                "available": False,
                "geometry_status": "STREAM_UNAVAILABLE",
            }
            continue
        sub_out = odom_dir / "reconstructions" / src_key
        sub_env = dict(base_env)
        sub_env["GEOZIGZAG_RECONSTRUCTION_OUT"] = str(sub_out)
        sub_env["GEOZIGZAG_TOPIC_ODOM"] = topic
        sub_env["GEOZIGZAG_ODOM_SOURCE"] = "odom_topic"
        sub_env["GEOZIGZAG_ODOM_INTERP_MAX_GAP_NS"] = str(max_gap_ns)
        sub_env["GEOZIGZAG_RUN_PRELIMINARY_ESTIMATOR"] = "0"
        log_path = run_dir / "logs" / f"reconstruction_{src_key}.log"
        try:
            _run_logged(
                [sys.executable, str(root / "scripts" / "phase2" / "reconstruct_rgbd_bag.py")],
                log_path,
                env=sub_env,
                cwd=root,
                timeout_s=3600.0,
            )
            sub_frame_data = json.loads((sub_out / "frame_processing.json").read_text(encoding="utf-8"))
            native_poses = odom_series.get("base_streams", {}).get(src_key, [])
            if not native_poses and odom_series.get("stream_provenance", {}).get(src_key, {}).get("base_conversion_valid", True):
                native_poses = odom_series["raw_streams"].get(topic, [])
            sub_poses = _poses_in_observation_frame(
                native_poses,
                sub_frame_data,
                expected_odom_topic=topic,
                expected_odom_source="odom_topic",
            )
            sub_geom = estimate_field_geometry(
                sub_frame_data,
                config=config,
                observations_jsonl=sub_out / "observations.jsonl",
                odom_poses=sub_poses,
            )
            sources_out[src_key] = _summarize_source_reconstruction(
                src_key,
                topic,
                "odom_topic",
                sub_frame_data,
                sub_geom,
                primary_geom=primary_summary,
            )
        except Exception as exc:
            sources_out[src_key] = {
                "source_key": src_key,
                "topic": topic,
                "odom_source": "odom_topic",
                "available": True,
                "geometry_status": "RECONSTRUCTION_FAILED",
                "error": f"{type(exc).__name__}: {exc}",
            }

    if gnss_assisted_entry is not None:
        sources_out["gnss_assisted"] = gnss_assisted_entry

    comparison = {
        "odom_interp_max_gap_ns": max_gap_ns,
        "sources": sources_out,
        **({"gnss_assisted_by_source": gnss_assisted_by_source} if gnss_assisted_by_source is not None else {}),
    }
    out_path = odom_dir / "odom_reconstruction_comparison.json"
    write_json_new(out_path, comparison)
    return comparison, out_path


def _run_field_survey_stages(
    *,
    run_dir: Path,
    source_bag: Path,
    source_db3_sha256: str | None,
    config: dict[str, Any],
    frame_data: dict[str, Any],
    reconstruction_dir: Path,
    stages: dict[str, Any],
    root: Path | None = None,
    base_env: dict[str, str] | None = None,
    skip_odom_recon_compare: bool = False,
    manifest_out: dict[str, Any] | None = None,
) -> str:
    """Run odometry comparison, GNSS quality/ENU alignment, GeoZigZag planning, and visualizations."""
    from .phase2_field_planner import estimate_field_geometry, plan_mission_from_geometry
    from .phase2_field_report import generate_field_evaluation_report
    from .phase2_georef import (
        enrich_parameter_summary_with_geography,
        georeference_geometry_model,
        plan_geographic_mission_from_geometry,
    )
    from .phase2_gnss_quality import analyze_bag_gnss_quality
    from .phase2_gnss_trajectory import (
        audit_existing_map_odom_tf,
        build_geographic_reference,
        evaluate_gnss_assisted_localization,
        render_gnss_trajectory_plot,
        resolve_antenna_lever_arm_from_bag,
        transform_frame_data_and_observations_to_enu,
    )
    from .phase2_source_selection import select_localization_source_by_evidence
    from .phase2_odom_compare import compare_odometry_streams, render_odometry_comparison_plot
    from .phase2_parameter_completion import (
        build_parameter_summary,
        complete_parameters_and_plan_experimental_mission,
    )
    from .phase2_visualization import render_sample_rgbd_panels, render_topdown_reconstruction

    topics = config.get("topics", {})
    odom_dir = run_dir / "odometry"
    odom_dir.mkdir(parents=True, exist_ok=True)
    raw_window = config.get("reconstruction", {}).get("time_window_ns")
    time_window_ns = (int(raw_window[0]), int(raw_window[1])) if raw_window else None
    gnss_cfg = dict(config.get("gnss") or {})
    odom_report, odom_series = compare_odometry_streams(
        source_bag,
        primary_topic=str(topics.get("odom", "/wildboar2/odom")),
        wheel_topic=str(topics.get("wheel_odom", "/wildboar2/wheel/odometry")),
        zed_topic=str(topics.get("zed_odom", "/wildboar2/zed/odom")),
        tf_topic=str(topics.get("tf", "/tf")),
        tf_static_topic=str(topics.get("tf_static", "/tf_static")),
        base_frame=str(gnss_cfg.get("base_frame", "base_link")),
        time_window_ns=time_window_ns,
    )
    odom_json_path = odom_dir / "odometry_comparison.json"
    odom_png_path = odom_dir / "odometry_comparison.png"
    write_json_new(odom_json_path, odom_report)
    render_odometry_comparison_plot(odom_report, odom_series, odom_png_path)
    stages["odometry_comparison"] = {
        "status": "PASS",
        "json": str(odom_json_path),
        "plot": str(odom_png_path),
        "streams": {k: v.get("count", 0) for k, v in odom_report["streams"].items()},
        "primary_vs_tf_max_residual": odom_report["primary_odom_vs_tf_consistency"].get("max_abs_pose_residual"),
    }

    primary_topic = str(topics.get("odom", "/wildboar2/odom"))
    base_streams = odom_series["base_streams"] if "base_streams" in odom_series else {
        "primary_odom": odom_series["raw_streams"].get(primary_topic, []),
        "wheel_odom": odom_series["raw_streams"].get(str(topics.get("wheel_odom", "/wildboar2/wheel/odometry")), []),
        "zed_odom": odom_series["raw_streams"].get(str(topics.get("zed_odom", "/wildboar2/zed/odom")), []),
    }
    primary_raw_poses = odom_series["raw_streams"].get(primary_topic, [])
    obs_jsonl = reconstruction_dir / "observations.jsonl"
    local_primary_geom = estimate_field_geometry(
        frame_data,
        config=config,
        observations_jsonl=obs_jsonl,
        odom_poses=primary_raw_poses,
    )

    # GNSS ingestion, quality assessment & ENU localization alignment
    all_stamps = [
        int(p["timestamp_ns"])
        for poses in base_streams.values()
        for p in (poses or [])
    ]
    ref_time_range = (min(all_stamps), max(all_stamps)) if len(all_stamps) >= 2 else None
    gnss_dir = run_dir / "gnss"
    gnss_dir.mkdir(parents=True, exist_ok=True)
    gnss_quality_report, gnss_epochs = analyze_bag_gnss_quality(
        source_bag,
        config=config,
        time_window_ns=time_window_ns,
        reference_time_range_ns=ref_time_range,
    )
    gnss_quality_path = gnss_dir / "gnss_quality.json"
    write_json_new(gnss_quality_path, gnss_quality_report)
    stages["gnss_quality"] = {
        "status": "PASS" if gnss_quality_report["has_usable_fixes"] else "NO_USABLE_GNSS",
        "json": str(gnss_quality_path),
        "dominant_usable_tier": gnss_quality_report.get("dominant_usable_tier"),
        "accepted_epochs": gnss_quality_report["counts"]["accepted_epochs"],
        "rejected_epochs": gnss_quality_report["counts"]["rejected_epochs"],
        "availability_fraction": gnss_quality_report.get("availability_fraction"),
    }

    lever_arm = resolve_antenna_lever_arm_from_bag(
        source_bag,
        base_frame=str(gnss_cfg.get("base_frame", "base_link")),
        gnss_frame=str(gnss_cfg.get("antenna_frame", "ublox_rtk_link")),
        tf_static_topic=str(topics.get("tf_static", "/tf_static")),
        override_xyz_m=gnss_cfg.get("antenna_lever_arm_xyz_m"),
    )
    map_odom_audit = audit_existing_map_odom_tf(
        source_bag,
        tf_topic=str(topics.get("tf", "/tf")),
        tf_static_topic=str(topics.get("tf_static", "/tf_static")),
    )
    gnss_localization, enu_poses_by_source = evaluate_gnss_assisted_localization(
        gnss_quality_report=gnss_quality_report,
        gnss_epochs=gnss_epochs,
        odom_streams_base=base_streams,
        lever_arm=lever_arm,
        map_odom_audit=map_odom_audit,
        config=config,
    )
    gnss_loc_path = gnss_dir / "gnss_localization.json"
    planning_dir = run_dir / "planning"
    planning_dir.mkdir(parents=True, exist_ok=True)
    geom_path = planning_dir / "field_geometry.json"

    # Run per-source local comparison BEFORE GNSS ENU transformations so EKF/Wheel/ZED local results stay pure
    odom_recon_comparison = None
    if (
        config.get("odometry_comparison", {}).get("reconstruct_all_sources", False)
        and not skip_odom_recon_compare
        and root is not None
        and base_env is not None
    ):
        odom_recon_comparison, odom_recon_path = _run_odom_reconstruction_comparison(
            root=root,
            run_dir=run_dir,
            odom_dir=odom_dir,
            config=config,
            base_env=base_env,
            odom_report=odom_report,
            odom_series=odom_series,
            primary_frame_data=frame_data,
            primary_geom_result=local_primary_geom,
        )
        stages["odometry_comparison"]["reconstruction_comparison"] = str(odom_recon_path)

    active_frame_data = frame_data
    active_obs_jsonl = obs_jsonl
    active_poses = primary_raw_poses
    geom_result = local_primary_geom

    per_src_alignments = gnss_localization.get("per_source_alignments") or {}
    any_gnss_aligned = any(v.get("valid") for v in per_src_alignments.values())
    gnss_used = False
    geo_ref = gnss_localization.get("geographic_reference") or {"valid": False, "datum": "WGS84", "reason": "no_usable_gnss"}
    selected_src: str | None = None

    if any_gnss_aligned and gnss_localization.get("origin_wgs84") is not None:
        topic_by_src = {
            "primary_odom": primary_topic,
            "wheel_odom": str(topics.get("wheel_odom", "/wildboar2/wheel/odometry")),
            "zed_odom": str(topics.get("zed_odom", "/wildboar2/zed/odom")),
        }
        enu_frame_data_by_source: dict[str, dict[str, Any]] = {}
        enu_obs_path_by_source: dict[str, Path] = {}
        enu_poses_aligned_by_source: dict[str, list[dict[str, Any]]] = {}
        enu_geom_by_source: dict[str, dict[str, Any]] = {}
        transform_stats_by_source: dict[str, dict[str, Any]] = {}
        by_src_enu: dict[str, Any] = {}

        for s_key in ("primary_odom", "wheel_odom", "zed_odom"):
            s_align = per_src_alignments.get(s_key, {})
            if not s_align.get("valid"):
                by_src_enu[s_key] = {"valid": False, "reason": s_align.get("reason")}
                continue
            s_fd: dict[str, Any] | None = None
            s_obs: Path | None = None
            if s_key == "primary_odom":
                s_fd, s_obs = frame_data, obs_jsonl
            else:
                s_dir = odom_dir / "reconstructions" / s_key
                if (
                    not ((s_dir / "frame_processing.json").is_file() and (s_dir / "observations.jsonl").is_file())
                    and not skip_odom_recon_compare
                    and root is not None
                    and base_env is not None
                ):
                    sub_env = dict(base_env)
                    sub_env["GEOZIGZAG_RECONSTRUCTION_OUT"] = str(s_dir)
                    sub_env["GEOZIGZAG_TOPIC_ODOM"] = topic_by_src[s_key]
                    sub_env["GEOZIGZAG_ODOM_SOURCE"] = "odom_topic"
                    sub_env["GEOZIGZAG_ODOM_INTERP_MAX_GAP_NS"] = str(
                        int(config.get("odometry_comparison", {}).get("odom_interp_max_gap_ns", 100_000_000))
                    )
                    sub_env["GEOZIGZAG_RUN_PRELIMINARY_ESTIMATOR"] = "0"
                    try:
                        _run_logged(
                            [sys.executable, str(root / "scripts" / "phase2" / "reconstruct_rgbd_bag.py")],
                            run_dir / "logs" / f"reconstruction_{s_key}.log",
                            env=sub_env,
                            cwd=root,
                            timeout_s=3600.0,
                        )
                    except Exception as exc:
                        by_src_enu[s_key] = {"valid": False, "reason": f"reconstruction_failed:{type(exc).__name__}: {exc}"}
                        continue
                if (s_dir / "frame_processing.json").is_file() and (s_dir / "observations.jsonl").is_file():
                    s_fd = json.loads((s_dir / "frame_processing.json").read_text(encoding="utf-8"))
                    s_obs = s_dir / "observations.jsonl"
            if s_fd is None or s_obs is None:
                by_src_enu[s_key] = {"valid": False, "reason": "local_reconstruction_unavailable"}
                continue
            try:
                s_enu_fd, s_enu_obs, s_enu_poses, s_stats = transform_frame_data_and_observations_to_enu(
                    s_fd,
                    observations_jsonl=s_obs,
                    odom_poses=base_streams.get(s_key, []),
                    alignment_result={**s_align, "enu_poses": enu_poses_by_source.get(s_key, [])},
                    out_dir=gnss_dir / f"enu_reconstruction_{s_key}",
                    config=config,
                    expected_odom_topic=topic_by_src.get(s_key),
                )
            except Exception as exc:
                by_src_enu[s_key] = {"valid": False, "reason": f"enu_transform_failed:{type(exc).__name__}: {exc}"}
                continue
            s_enu_geom = estimate_field_geometry(
                s_enu_fd, config=config, observations_jsonl=s_enu_obs, odom_poses=s_enu_poses
            )
            enu_frame_data_by_source[s_key] = s_enu_fd
            enu_obs_path_by_source[s_key] = s_enu_obs
            enu_poses_aligned_by_source[s_key] = s_enu_poses
            enu_geom_by_source[s_key] = s_enu_geom
            transform_stats_by_source[s_key] = s_stats
            by_src_enu[s_key] = _summarize_source_reconstruction(
                f"{s_key}_gnss", f"{s_key}+gnss_enu", s_align["mode"], s_enu_fd, s_enu_geom
            )

        arbitration_report = select_localization_source_by_evidence(
            gnss_localization=gnss_localization,
            gnss_quality_report=gnss_quality_report,
            odom_report=odom_report,
            enu_frame_data_by_source=enu_frame_data_by_source,
            enu_geom_by_source=enu_geom_by_source,
            transform_stats_by_source=transform_stats_by_source,
            config=config,
        )
        gnss_localization["source_arbitration"] = arbitration_report
        arb_selected = arbitration_report["selected_odom_source"]

        if arb_selected is not None and arb_selected in enu_frame_data_by_source:
            selected_src = arb_selected
            gnss_used = True
            sel_align = per_src_alignments[selected_src]
            gnss_localization["gnss_used"] = True
            gnss_localization["selected_odom_source"] = selected_src
            gnss_localization["selected_strategy"] = str(sel_align["mode"])
            gnss_localization["fallback_reason"] = None
            geo_ref = build_geographic_reference(
                selected_odom_source=selected_src,
                alignment_info=sel_align,
                origin_wgs84=gnss_localization["origin_wgs84"],
                gnss_quality_report=gnss_quality_report,
                lever_arm=lever_arm,
            )
            gnss_localization["geographic_reference"] = geo_ref

            enu_dir = gnss_dir / "enu_reconstruction"
            enu_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(gnss_dir / f"enu_reconstruction_{selected_src}" / "frame_processing.json", enu_dir / "frame_processing.json")
            shutil.copy2(gnss_dir / f"enu_reconstruction_{selected_src}" / "observations.jsonl", enu_dir / "observations.jsonl")

            active_frame_data = enu_frame_data_by_source[selected_src]
            active_obs_jsonl = enu_dir / "observations.jsonl"
            active_poses = enu_poses_aligned_by_source[selected_src]
            transform_stats = transform_stats_by_source[selected_src]
            write_json_new(gnss_dir / "enu_trajectory.json", {
                "coordinate_frame": "local_enu",
                "source_odom": selected_src,
                "origin_wgs84": geo_ref["origin_wgs84"],
                "transform_stats": transform_stats,
                "poses": active_poses,
            })
            geom_result = deepcopy(enu_geom_by_source[selected_src])
            if geom_result.get("geometry_model"):
                geom_result["geometry_model"] = georeference_geometry_model(geom_result["geometry_model"], geo_ref)

            if odom_recon_comparison is not None:
                gnss_summary = _summarize_source_reconstruction(
                    "gnss_assisted",
                    f"{selected_src}+gnss_enu",
                    gnss_localization["selected_strategy"],
                    active_frame_data,
                    geom_result,
                    primary_geom=odom_recon_comparison["sources"].get("primary_odom"),
                )
                gnss_summary["gnss_used"] = True
                gnss_summary["localization_strategy"] = gnss_localization["selected_strategy"]
                odom_recon_comparison["sources"]["gnss_assisted"] = gnss_summary
                by_src_enu[selected_src] = gnss_summary
        else:
            gnss_used = False
            selected_src = None
            gnss_localization["gnss_used"] = False
            gnss_localization["selected_odom_source"] = None
            gnss_localization["selected_strategy"] = "abstained_no_credible_source"
            gnss_localization["arbitration_abstained"] = True
            gnss_localization["fallback_reason"] = arbitration_report["selection_reason"]
            geo_ref = {"valid": False, "datum": "WGS84", "reason": arbitration_report["selection_reason"]}
            gnss_localization["geographic_reference"] = geo_ref
            best_ranked_key = next(
                (k for k in arbitration_report.get("ranking", []) if k in enu_geom_by_source),
                None,
            )
            best_partial = (
                enu_geom_by_source[best_ranked_key].get("partial_estimates")
                if best_ranked_key is not None
                else None
            ) or local_primary_geom.get("partial_estimates")
            geom_result = {
                "status": "ABSTAINED_INSUFFICIENT_LOCALIZATION_CONFIDENCE",
                "reason": arbitration_report["selection_reason"],
                "diagnostics": {"source_arbitration": arbitration_report},
                "parameters_by_status": {
                    "detected": {},
                    "inferred": {},
                    "configured": local_primary_geom.get("parameters_by_status", {}).get("configured", {}),
                },
                "partial_estimates": best_partial,
            }

        if odom_recon_comparison is not None:
            odom_recon_comparison["gnss_assisted_by_source"] = by_src_enu
            odom_recon_comparison["source_arbitration"] = arbitration_report
            (odom_dir / "odom_reconstruction_comparison.json").write_text(
                json.dumps(odom_recon_comparison, indent=2, sort_keys=True, allow_nan=False) + "\n",
                encoding="utf-8",
            )

    write_json_new(gnss_loc_path, gnss_localization)
    gnss_png_path: str | None = None
    if gnss_epochs:
        gnss_png_path = render_gnss_trajectory_plot(
            out_png=gnss_dir / "gnss_trajectory_comparison.png",
            gnss_quality_report=gnss_quality_report,
            gnss_epochs=gnss_epochs,
            gnss_localization=gnss_localization,
            enu_poses_by_source=enu_poses_by_source,
        )

    arb_status = (gnss_localization.get("source_arbitration") or {}).get("status")
    stages["gnss_localization"] = {
        "status": "PASS" if gnss_used else ("ABSTAINED_NO_CREDIBLE_SOURCE" if arb_status == "ABSTAINED_NO_CREDIBLE_LOCALIZATION_SOURCE" else "LOCAL_FALLBACK"),
        "json": str(gnss_loc_path),
        "gnss_used": gnss_used,
        "selected_strategy": gnss_localization.get("selected_strategy"),
        "selected_odom_source": gnss_localization.get("selected_odom_source"),
        "source_arbitration_status": arb_status,
        "fallback_reason": gnss_localization.get("fallback_reason"),
        **({"plot": gnss_png_path} if gnss_png_path else {}),
    }
    if manifest_out is not None:
        manifest_out["gnss_used"] = gnss_used
        manifest_out["localization_strategy"] = str(gnss_localization.get("selected_strategy", "local_odom_only"))
        manifest_out["selected_odom_source"] = gnss_localization.get("selected_odom_source")
        manifest_out["source_arbitration_status"] = arb_status
        manifest_out["geographic_reference"] = geo_ref

    if geom_result.get("geometry_model"):
        write_json_new(geom_path, geom_result["geometry_model"])

    if geom_result["status"] == "GEOMETRY_READY":
        field_result = plan_mission_from_geometry(
            geom_result["geometry_model"],
            config=config,
        )
    else:
        field_result = geom_result

    if field_result["status"] == "PLANNED":
        req_path = planning_dir / "planner_request.json"
        resp_path = planning_dir / "planner_response.json"
        mission_path = planning_dir / "mission_candidate.json"
        if gnss_used and geo_ref.get("valid"):
            geo_plan = plan_geographic_mission_from_geometry(geom_result["geometry_model"], field_result, geo_ref)
            if geo_plan["status"] == "GEOGRAPHIC_PLANNED":
                write_json_new(planning_dir / "geographic_planner_request.json", geo_plan["geographic_planner_request"])
                write_json_new(planning_dir / "geographic_planner_response.json", geo_plan["geographic_planner_response"])
                field_result["mission_candidate"].update(geo_plan["mission_geographic_fields"])
                field_result["geographic_planner_request"] = geo_plan["geographic_planner_request"]
                field_result["geographic_planner_response"] = geo_plan["geographic_planner_response"]
            else:
                field_result["mission_candidate"]["geographic_planning_status"] = geo_plan
        write_json_new(req_path, field_result["planner_request"])
        write_json_new(resp_path, field_result["planner_response"])
        write_json_new(mission_path, field_result["mission_candidate"])
        stages["planner"] = {
            "status": "PASS",
            "field_geometry": str(geom_path),
            "planner_request": str(req_path),
            "planner_response": str(resp_path),
            **({"geographic_planner_request": str(planning_dir / "geographic_planner_request.json")} if (planning_dir / "geographic_planner_request.json").is_file() else {}),
            "waypoint_count": field_result["mission_candidate"]["waypoint_count"],
            "route_length_m": field_result["mission_candidate"]["route_length_m"],
            "minimum_wall_clearance_m": field_result["mission_candidate"]["minimum_wall_clearance_m"],
            "endpoints_all_observed": field_result["geometry_model"]["endpoints_all_observed"],
        }
        stages["mission_export"] = {
            "status": "PASS_PLAN_ONLY",
            "candidate": str(mission_path),
            "execution_authorized": False,
        }
        final_status = "PLAN_READY_EXECUTION_DISABLED"
    else:
        abstain_path = planning_dir / "abstention_report.json"
        write_json_new(abstain_path, field_result)
        planner_stage = {
            "status": "ABSTAINED",
            "abstention_status": field_result["status"],
            "reason": field_result.get("reason"),
            "report": str(abstain_path),
        }
        if geom_path.exists():
            planner_stage["field_geometry"] = str(geom_path)
        stages["planner"] = planner_stage
        stages["mission_export"] = {
            "status": "ABSTAINED",
            "execution_authorized": False,
        }
        final_status = str(field_result["status"])

    param_summary = build_parameter_summary(
        geom_result,
        active_frame_data,
        config,
        odom_poses=active_poses,
        observations_jsonl=active_obs_jsonl,
        complete_missing=False,
    )
    param_summary = enrich_parameter_summary_with_geography(
        param_summary,
        geo_ref if gnss_used else {"valid": False, "datum": "WGS84", "reason": gnss_localization.get("fallback_reason")},
        geom_result.get("geometry_model"),
    )
    param_summary_path = planning_dir / "parameter_summary.json"
    write_json_new(param_summary_path, param_summary)
    stages["planner"]["parameter_summary"] = str(param_summary_path)

    viz_dir = run_dir / "visualizations"
    if config.get("planning", {}).get("complete_experimental_mission", False):
        exp_res = complete_parameters_and_plan_experimental_mission(
            geom_result,
            active_frame_data,
            config,
            odom_poses=active_poses,
            observations_jsonl=active_obs_jsonl,
        )
        exp_comp = enrich_parameter_summary_with_geography(
            exp_res["parameter_completion"],
            geo_ref if gnss_used else {"valid": False, "datum": "WGS84", "reason": gnss_localization.get("fallback_reason")},
            exp_res.get("geometry_model"),
        )
        exp_res["parameter_completion"] = exp_comp
        exp_comp_path = planning_dir / "experimental_parameter_completion.json"
        write_json_new(exp_comp_path, exp_comp)
        exp_stage: dict[str, Any] = {
            "status": exp_res["status"],
            "validation_status": exp_res["validation_status"],
            "execution_authorized": False,
            "parameter_completion": str(exp_comp_path),
            "mandatory_parameter_counts": exp_comp["mandatory_parameter_counts"],
            "assumed_parameter_count": len(exp_comp["assumed_parameters"]),
        }
        if exp_res["status"] in ("PLANNED", "EXPERIMENTAL_PLANNED"):
            if gnss_used and geo_ref.get("valid"):
                exp_res["geometry_model"] = georeference_geometry_model(exp_res["geometry_model"], geo_ref)
                exp_geo = plan_geographic_mission_from_geometry(exp_res["geometry_model"], exp_res, geo_ref)
                if exp_geo["status"] == "GEOGRAPHIC_PLANNED":
                    write_json_new(planning_dir / "experimental_geographic_planner_request.json", exp_geo["geographic_planner_request"])
                    write_json_new(planning_dir / "experimental_geographic_planner_response.json", exp_geo["geographic_planner_response"])
                    exp_res["mission_candidate"].update(exp_geo["mission_geographic_fields"])
                    exp_res["mission_candidate"]["parameter_summary"] = exp_comp
                exp_res["mission_candidate"]["gnss_used"] = True
                exp_res["mission_candidate"]["localization_strategy"] = gnss_localization.get("selected_strategy")
            exp_req = planning_dir / "experimental_planner_request.json"
            exp_resp = planning_dir / "experimental_planner_response.json"
            exp_cand = planning_dir / "experimental_mission_candidate.json"
            write_json_new(exp_req, exp_res["planner_request"])
            write_json_new(exp_resp, exp_res["planner_response"])
            write_json_new(exp_cand, exp_res["mission_candidate"])
            banner = (
                "UNVALIDATED EXPERIMENTAL PROPOSAL — OFFLINE EVALUATION ONLY"
                if exp_res["validation_status"] != "validated_offline_proposal"
                else "OFFLINE SURVEY PROPOSAL — EXECUTION DISABLED"
            )
            exp_viz = render_topdown_reconstruction(
                out_dir=viz_dir,
                frame_processing=active_frame_data,
                field_result=exp_res,
                observations_jsonl=active_obs_jsonl,
                odom_poses=active_poses,
                odom_comparison_series=None if gnss_used else odom_series,
                out_stem="topdown_experimental_mission",
                banner_text=banner,
            )
            exp_stage.update({
                "planner_request": str(exp_req),
                "planner_response": str(exp_resp),
                "mission_candidate": str(exp_cand),
                "waypoint_count": exp_res["mission_candidate"]["waypoint_count"],
                "route_length_m": exp_res["mission_candidate"]["route_length_m"],
                "minimum_wall_clearance_m": exp_res["mission_candidate"]["minimum_wall_clearance_m"],
                **exp_viz,
            })

            active_exp_key = selected_src or "primary_odom"
            exp_sources: dict[str, Any] = {
                active_exp_key: {
                    "topic": topic_by_src.get(active_exp_key, primary_topic) if any_gnss_aligned and gnss_localization.get("origin_wgs84") is not None else primary_topic,
                    "status": exp_res["status"],
                    "validation_status": exp_res["validation_status"],
                    "automatic_geometry_status": exp_res["automatic_geometry_status"],
                    "mandatory_parameter_counts": exp_comp["mandatory_parameter_counts"],
                    "parameters": {
                        k: {
                            "automatic_estimate": v["automatic_estimate"],
                            "automatic_provenance": v["automatic_provenance"],
                            "final_value": v["final_value"],
                            "final_provenance": v["final_provenance"],
                        }
                        for k, v in exp_comp["parameters"].items()
                        if v["mandatory"]
                    },
                    "waypoint_count": exp_res["mission_candidate"]["waypoint_count"],
                    "route_length_m": exp_res["mission_candidate"]["route_length_m"],
                    "minimum_wall_clearance_m": exp_res["mission_candidate"]["minimum_wall_clearance_m"],
                    "topdown_png": exp_viz["topdown_png"],
                }
            }
            t0_ns = odom_report.get("alignment", {}).get("common_t0_ns")
            primary_ref = None
            if primary_raw_poses:
                primary_ref = next(
                    (p for p in primary_raw_poses if t0_ns is None or p["timestamp_ns"] >= t0_ns),
                    primary_raw_poses[0],
                )
            for src_key, topic_key, default_topic in (
                ("primary_odom", "odom", "/wildboar2/odom"),
                ("wheel_odom", "wheel_odom", "/wildboar2/wheel/odometry"),
                ("zed_odom", "zed_odom", "/wildboar2/zed/odom"),
            ):
                if src_key == active_exp_key:
                    continue
                if src_key == "primary_odom":
                    sub_fd = frame_data
                    sub_obs = obs_jsonl
                    sub_topic = primary_topic
                    sub_poses = primary_raw_poses
                else:
                    src_dir = odom_dir / "reconstructions" / src_key
                    fp_file = src_dir / "frame_processing.json"
                    if not fp_file.is_file():
                        continue
                    sub_fd = json.loads(fp_file.read_text(encoding="utf-8"))
                    sub_obs = src_dir / "observations.jsonl"
                    sub_topic = str(topics.get(topic_key, default_topic))
                    base_pts = odom_series.get("base_streams", {}).get(src_key, [])
                    aligned_pts = odom_series.get("aligned_streams", {}).get(src_key, [])
                    if base_pts:
                        sub_poses = _poses_in_observation_frame(
                            base_pts,
                            sub_fd,
                            expected_odom_topic=sub_topic,
                            expected_odom_source="odom_topic",
                        )
                    elif aligned_pts and primary_ref is not None:
                        x0 = float(primary_ref["x_m"])
                        y0 = float(primary_ref["y_m"])
                        yaw0 = float(primary_ref["yaw_rad"])
                        c0, s0 = math.cos(yaw0), math.sin(yaw0)
                        sub_poses = [
                            {
                                "x_m": x0 + c0 * float(p["x_m"]) - s0 * float(p["y_m"]),
                                "y_m": y0 + s0 * float(p["x_m"]) + c0 * float(p["y_m"]),
                                "yaw_rad": yaw0 + float(p["yaw_rad"]),
                            }
                            for p in aligned_pts
                        ]
                    else:
                        sub_poses = [
                            {"x_m": float(rec["transform_translation_odom"][0]), "y_m": float(rec["transform_translation_odom"][1]), "yaw_rad": 0.0}
                            for rec in sub_fd.get("frame_records", [])
                            if isinstance(rec.get("transform_translation_odom"), (list, tuple))
                            and len(rec["transform_translation_odom"]) >= 2
                        ] or odom_series.get("raw_streams", {}).get(sub_topic, [])
                sub_geom = estimate_field_geometry(
                    sub_fd,
                    config=config,
                    observations_jsonl=sub_obs,
                    odom_poses=sub_poses,
                )
                sub_exp = complete_parameters_and_plan_experimental_mission(
                    sub_geom,
                    sub_fd,
                    config,
                    odom_poses=sub_poses,
                    observations_jsonl=sub_obs,
                )
                sub_entry: dict[str, Any] = {
                    "topic": sub_topic,
                    "status": sub_exp["status"],
                    "validation_status": sub_exp["validation_status"],
                    "automatic_geometry_status": sub_exp["automatic_geometry_status"],
                    "mandatory_parameter_counts": sub_exp["parameter_completion"]["mandatory_parameter_counts"],
                    "assumed_parameters": sub_exp["parameter_completion"]["assumed_parameters"],
                    "parameters": {
                        k: {
                            "automatic_estimate": v["automatic_estimate"],
                            "automatic_provenance": v["automatic_provenance"],
                            "final_value": v["final_value"],
                            "final_provenance": v["final_provenance"],
                        }
                        for k, v in sub_exp["parameter_completion"]["parameters"].items()
                        if v["mandatory"]
                    },
                }
                if sub_exp["status"] in ("PLANNED", "EXPERIMENTAL_PLANNED"):
                    sub_viz = render_topdown_reconstruction(
                        out_dir=viz_dir,
                        frame_processing=sub_fd,
                        field_result=sub_exp,
                        observations_jsonl=sub_obs,
                        odom_poses=sub_poses,
                        out_stem=f"topdown_experimental_{src_key}",
                        banner_text=f"UNVALIDATED EXPERIMENTAL PROPOSAL ({src_key}) — OFFLINE ONLY",
                    )
                    sub_entry.update({
                        "waypoint_count": sub_exp["mission_candidate"]["waypoint_count"],
                        "route_length_m": sub_exp["mission_candidate"]["route_length_m"],
                        "minimum_wall_clearance_m": sub_exp["mission_candidate"]["minimum_wall_clearance_m"],
                        **sub_viz,
                    })
                exp_sources[src_key] = sub_entry
            exp_cmp_path = odom_dir / "experimental_mission_comparison.json"
            write_json_new(exp_cmp_path, {"sources": exp_sources})
            exp_stage["experimental_mission_comparison"] = str(exp_cmp_path)
        stages["experimental_mission"] = exp_stage

    viz_paths = render_topdown_reconstruction(
        out_dir=viz_dir,
        frame_processing=active_frame_data,
        field_result=field_result,
        observations_jsonl=active_obs_jsonl,
        odom_poses=active_poses,
        odom_comparison_series=None if gnss_used else odom_series,
    )
    seg_cfg = config.get("reconstruction", {}).get("segmentation", {})
    resolved_stamps = [
        int(rec["stamp_ns"])
        for rec in frame_data.get("frame_records", [])
        if "stamp_ns" in rec and rec.get("status") is None
    ]
    panel_path = render_sample_rgbd_panels(
        bag_path=source_bag,
        out_png=viz_dir / "sample_rgbd_panels.png",
        rgb_topic=str(topics.get("rgb", "/wildboar2/zed/rgb/color/rect/image")),
        depth_topic=str(topics.get("depth", "/wildboar2/zed/depth/depth_registered")),
        rgb_info_topic=str(topics.get("rgb_info", "/wildboar2/zed/rgb/color/rect/camera_info")),
        tf_topic=str(topics.get("tf", "/tf")),
        tf_static_topic=str(topics.get("tf_static", "/tf_static")),
        segmentation_mode=str(seg_cfg.get("mode", "height_band")),
        odom_frame=str(config.get("reconstruction", {}).get("coordinate_frame", "odom")),
        sync_tolerance_ns=int(config.get("reconstruction", {}).get("rgbd_sync_tolerance_ns", 0)),
        hsv_bounds=(
            int(seg_cfg.get("hsv_h_low", 5)),
            int(seg_cfg.get("hsv_h_high", 35)),
            int(seg_cfg.get("hsv_s_min", 80)),
            int(seg_cfg.get("hsv_v_min", 40)),
        ),
        height_band=(
            float(seg_cfg.get("height_z_min_m", 0.15)),
            float(seg_cfg.get("height_z_max_m", 1.80)),
        ),
        depth_range=(
            float(seg_cfg.get("depth_min_m", 0.25)),
            float(seg_cfg.get("depth_max_m", 6.0)),
        ),
        target_stamps_ns=resolved_stamps or None,
    )
    stages["visualization"] = {
        "status": "PASS",
        **viz_paths,
        **({"gnss_trajectory_png": gnss_png_path} if gnss_png_path else {}),
        "sample_rgbd_panels": panel_path,
    }
    viz_report_paths = {
        **viz_paths,
        "sample_rgbd_panels": panel_path,
        "odometry_png": str(odom_png_path),
        **({"gnss_trajectory_png": gnss_png_path} if gnss_png_path else {}),
    }
    report_path = generate_field_evaluation_report(
        run_dir=run_dir,
        source_bag=source_bag,
        source_db3_sha256=source_db3_sha256,
        frame_data=active_frame_data,
        odom_report=odom_report,
        field_result=field_result,
        viz_paths=viz_report_paths,
        odom_recon_comparison=odom_recon_comparison,
        gnss_quality=gnss_quality_report,
        gnss_localization=gnss_localization,
    )
    stages["report"] = {
        "status": "PASS",
        "markdown": str(report_path),
    }
    return final_status


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Run the GeoZigZag Phase 2 rosbag-to-mission pipeline."
    )
    parser.add_argument(
        "--config", type=Path,
        default=Path(__file__).resolve().parents[1] / "configs/phase2_wildboar2_survey.json",
    )
    parser.add_argument(
        "--out", type=Path,
        help="New output directory. By default, a UTC timestamped directory is created under experiment.output_root.",
    )
    parser.add_argument(
        "--bag", type=Path,
        help="Override source rosbag directory or .db3 file without editing the configuration file.",
    )
    parser.add_argument(
        "--row-direction-deg",
        help="Override reconstruction.row_direction_deg (number in [0, 180) or 'auto').",
    )
    parser.add_argument(
        "--segmentation-mode",
        choices=("hsv", "height_band", "hsv_and_height", "hsv_or_height"),
        help="Override reconstruction.segmentation.mode.",
    )
    parser.add_argument(
        "--skip-odom-recon-compare", action="store_true",
        help="Skip multi-odometry RGB-D re-projection comparison in field_survey mode.",
    )
    parser.add_argument(
        "--time-window-ns",
        help="Optional header timestamp interval 'start_ns,end_ns' for independent segmented reconstruction.",
    )
    parser.add_argument(
        "--complete-experimental-mission", action="store_true",
        help="Complete unavailable parameters provisionally and export an unvalidated offline experimental mission proposal.",
    )
    parser.add_argument(
        "--gnss-mode",
        choices=("auto", "require", "disable"),
        help="Override gnss.mode ('auto' uses GNSS when valid and falls back to local odom, 'require' fails if GNSS unusable, 'disable' forces local odom).",
    )
    parser.add_argument(
        "--execute", action="store_true",
        help="Build an isolated Gazebo overlay, run disarmed preflight, then wait for the controller ARM handshake.",
    )
    args = parser.parse_args(argv)
    config_path = args.config.expanduser().resolve(strict=True)
    config = json.loads(config_path.read_text(encoding="utf-8"))
    if args.bag is not None:
        config.setdefault("source", {})["rosbag"] = str(args.bag.expanduser())
        config["source"].pop("expected_db3_sha256", None)
    if args.row_direction_deg is not None:
        raw_dir = str(args.row_direction_deg).strip().lower()
        config.setdefault("reconstruction", {})["row_direction_deg"] = (
            "auto" if raw_dir == "auto" else float(args.row_direction_deg)
        )
    if args.segmentation_mode is not None:
        config.setdefault("reconstruction", {}).setdefault("segmentation", {})["mode"] = args.segmentation_mode
    if args.time_window_ns is not None:
        parts = [int(v.strip()) for v in str(args.time_window_ns).split(",")]
        if len(parts) != 2 or parts[0] >= parts[1]:
            raise ValueError("--time-window-ns must be 'start_ns,end_ns' with start_ns < end_ns.")
        config.setdefault("reconstruction", {})["time_window_ns"] = parts
    if args.complete_experimental_mission:
        config.setdefault("planning", {})["complete_experimental_mission"] = True
    if args.gnss_mode is not None:
        config.setdefault("gnss", {})["mode"] = str(args.gnss_mode)

    pipeline_mode = str(config.get("experiment", {}).get("pipeline_mode", "nominal_pilot"))
    execution_cfg = config.get("execution", {})
    root = Path(__file__).resolve().parents[1]
    output_root = Path(config["experiment"].get(
        "output_root",
        Path.home() / ".local/share/geozigzag/phase2/artifacts/GZP2-P2-PIPELINE-MVP-001",
    )).expanduser()
    run_name = datetime.now(timezone.utc).strftime("run-%Y%m%dT%H%M%S.%fZ")
    run_dir = args.out.expanduser().resolve() if args.out else (output_root / run_name).resolve()
    run_dir.mkdir(parents=True, exist_ok=False)
    logs_dir = run_dir / "logs"
    logs_dir.mkdir()
    configuration_copy = run_dir / "configuration.json"
    configuration_copy.write_text(
        json.dumps(config, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8"
    )
    manifest_path = run_dir / "manifest.json"
    config_sha = sha256_file(config_path)
    stages: dict[str, Any] = {}
    source_db3_identity: dict[str, int] | None = None
    db3_path: Path | None = None
    manifest: dict[str, Any] = {
        "task_id": config["experiment"]["task_id"],
        "pipeline_mode": pipeline_mode,
        "run_directory": str(run_dir),
        "configuration": str(config_path),
        "configuration_sha256": config_sha,
        "configuration_snapshot": str(configuration_copy),
        "git": {},
        "ground_truth_used_as_reconstruction_or_planner_input": False,
        "physical_robot_accessed": False,
        "gnss_used": False,
        "localization_strategy": "local_odom_only",
        "geographic_reference": {"valid": False, "datum": "WGS84", "reason": "not_evaluated"},
        "stages": stages,
        "status": "RUNNING",
        "command": shlex.join(sys.argv),
    }
    try:
        if args.execute and (
            execution_cfg.get("enabled") is False
            or execution_cfg.get("mode") == "offline_survey_only"
            or config.get("source", {}).get("kind") == "real_robot"
            or pipeline_mode == "field_survey"
        ):
            raise ValueError("Robot execution (--execute) is disabled for real-robot / offline survey configurations.")

        git_head = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=root, text=True, capture_output=True, check=False
        )
        git_branch = subprocess.run(
            ["git", "branch", "--show-current"], cwd=root, text=True, capture_output=True, check=False
        )
        manifest["git"] = {
            "head": git_head.stdout.strip() if git_head.returncode == 0 else None,
            "branch": git_branch.stdout.strip() if git_branch.returncode == 0 else None,
        }
        source_bag = Path(config["source"]["rosbag"]).expanduser().resolve(strict=True)
        db3_path = _db3_for_bag(source_bag)
        storage_dir = source_bag.parent if source_bag.is_file() else source_bag
        assert_sqlite_reader_file(storage_dir, db3_path)
        source_db3_sha, source_db3_identity = sha256_file_verified(db3_path)
        expected_db3_sha = config["source"].get("expected_db3_sha256")
        if expected_db3_sha:
            expected_db3_sha = validate_sha256(expected_db3_sha, name="configured rosbag SHA-256")
        if expected_db3_sha and source_db3_sha != expected_db3_sha:
            raise ValueError(
                f"Source rosbag SHA-256 mismatch: expected {expected_db3_sha}, got {source_db3_sha}."
            )
        manifest["source"] = {
            "rosbag": str(source_bag),
            "db3": str(db3_path),
            "db3_sha256": source_db3_sha,
            "coordinate_frame": config["reconstruction"].get("coordinate_frame", "odom"),
            "units": "m",
        }

        env = dict(os.environ)
        env["COLCON_TRACE"] = env.get("COLCON_TRACE", "")
        env["PYTHONPATH"] = str(root) + (":" + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
        if execution_cfg.get("ros_domain_id") is not None:
            env["ROS_DOMAIN_ID"] = str(execution_cfg["ros_domain_id"])
            env["ROS_LOCALHOST_ONLY"] = "1"
        if execution_cfg.get("gazebo_master_uri"):
            env["GAZEBO_MASTER_URI"] = str(execution_cfg["gazebo_master_uri"])
            env["ROS_MASTER_URI"] = str(execution_cfg["gazebo_master_uri"])
        _topic_environment(env, config["topics"])
        _reconstruction_environment(env, config)

        reconstruction_dir = run_dir / "reconstruction"
        env["GEOZIGZAG_SOURCE_BAG"] = str(source_bag)
        env["GEOZIGZAG_VERIFIED_BAG_SHA256"] = source_db3_sha
        env["GEOZIGZAG_VERIFIED_BAG_IDENTITY"] = json.dumps(source_db3_identity, sort_keys=True)
        env["GEOZIGZAG_RECONSTRUCTION_OUT"] = str(reconstruction_dir)
        if expected_db3_sha:
            env["GEOZIGZAG_EXPECTED_BAG_SHA256"] = str(expected_db3_sha)
        if config.get("source", {}).get("bag_gate"):
            env["GEOZIGZAG_BAG_GATE"] = str(Path(config["source"]["bag_gate"]).expanduser().resolve())
        if pipeline_mode == "field_survey":
            env.setdefault("GEOZIGZAG_RUN_PRELIMINARY_ESTIMATOR", "0")
        print("[phase2] Replaying RGB-D, odometry, and recorded TF from the configured rosbag.", flush=True)
        reconstruct = _run_logged(
            [sys.executable, str(root / "scripts" / "phase2" / "reconstruct_rgbd_bag.py")],
            logs_dir / "reconstruction.log",
            env=env,
            cwd=root,
            timeout_s=3600.0,
        )
        frame_path = reconstruction_dir / "frame_processing.json"
        reconstruction_result_path = reconstruction_dir / "reconstruction_preliminary.json"
        if not frame_path.is_file() or not reconstruction_result_path.is_file():
            raise RuntimeError("RGB-D adapter completed without its frame ledger and reconstruction output.")
        frame_data = json.loads(frame_path.read_text(encoding="utf-8"))
        obs_count = int(frame_data.get("counts", {}).get("observations", 0))
        if obs_count <= 0 and pipeline_mode != "field_survey":
            raise ValueError("RGB-D bag replay produced no valid line observations.")
        stages["reconstruction"] = {
            "status": "PASS",
            "return_code": reconstruct.returncode,
            "frame_processing": str(frame_path),
            "frame_processing_sha256": sha256_file(frame_path),
            "reconstruction_preliminary": str(reconstruction_result_path),
            "observation_count": obs_count,
        }

        if pipeline_mode == "field_survey":
            manifest["status"] = _run_field_survey_stages(
                run_dir=run_dir,
                source_bag=source_bag,
                source_db3_sha256=source_db3_sha,
                config=config,
                frame_data=frame_data,
                reconstruction_dir=reconstruction_dir,
                stages=stages,
                root=root,
                base_env=env,
                skip_odom_recon_compare=args.skip_odom_recon_compare,
                manifest_out=manifest,
            )
            manifest["execution_result"] = {
                "status": "disabled",
                "reason": "offline field-survey pipeline does not publish commands or access physical hardware",
            }
        else:
            planning_dir = run_dir / "planning"
            build_route = _run_logged(
                [
                    sys.executable, str(root / "scripts" / "phase2" / "build_phase2_route.py"),
                    "--config", str(configuration_copy),
                    "--task-id", str(config["experiment"]["task_id"]),
                    "--frame-processing", str(frame_path),
                    "--bag-db3", str(db3_path), "--out", str(planning_dir),
                ],
                logs_dir / "planning.log",
                env=env,
                cwd=root,
                timeout_s=300.0,
            )
            model_path = planning_dir / "pilot_geometry_assumed_axis.json"
            route_path = planning_dir / "route_with_entry_candidate.json"
            model = json.loads(model_path.read_text(encoding="utf-8"))
            route = json.loads(route_path.read_text(encoding="utf-8"))
            stages["planner"] = {
                "status": "PASS",
                "return_code": build_route.returncode,
                "model": str(model_path),
                "planner_request": str(planning_dir / "planner_request.json"),
                "planner_response": str(planning_dir / "planner_response.json"),
                "route_candidate": str(route_path),
                "waypoint_count": len(route.get("waypoints", [])),
                "route_length_m": route.get("route_length_m"),
                "minimum_observed_wall_clearance_m": route.get("minimum_wall_clearance_m"),
            }

            reference_config = config.get("regression_reference")
            if reference_config:
                reference_path = Path(reference_config["mission"]).expanduser().resolve(strict=True)
                reference_sha = sha256_file(reference_path)
                if reference_sha != reference_config.get("mission_sha256"):
                    raise ValueError(f"Attempt-019 reference mission hash mismatch: {reference_path}")
                reference_data = json.loads(reference_path.read_text(encoding="utf-8"))
                comparison = compare_regression_mission(route["waypoints"], reference_data)
                comparison["reference_path"] = str(reference_path)
                comparison["reference_sha256"] = reference_sha
                expected_differences = reference_config.get("expected_changed_waypoint_sequences")
                actual_differences = [item["sequence"] for item in comparison["differing_sequences"]]
                comparison["expected_changed_waypoint_sequences"] = expected_differences
                comparison["expected_difference_set_matches"] = (
                    expected_differences is None or actual_differences == expected_differences
                )
                write_json_new(planning_dir / "regression_comparison.json", comparison)
                stages["regression_reference"] = {
                    "status": "PASS" if comparison["expected_difference_set_matches"] else "FAIL",
                    "comparison": str(planning_dir / "regression_comparison.json"),
                    **comparison,
                }
                if not comparison["expected_difference_set_matches"]:
                    raise ValueError(
                        "Fresh route differs from the frozen attempt-019 reference at an unexpected waypoint."
                    )

            candidate_mission = build_execution_mission(route, model, config)
            candidate_path = planning_dir / "mission_candidate.json"
            write_json_new(candidate_path, candidate_mission)
            stages["mission_export"] = {
                "status": "PASS_PLAN_ONLY" if not args.execute else "CANDIDATE_READY",
                "candidate": str(candidate_path),
                "execution_authorized": False,
                "rotation_anchor_policy": candidate_mission["rotation_anchor_policy"],
            }

            if args.execute:
                assert_file_identity(db3_path, source_db3_identity, stage="before execution")
                assert_sqlite_reader_file(storage_dir, db3_path)
                execution_result = _execute_gazebo(
                    root=root,
                    run_dir=run_dir,
                    config=config,
                    env=env,
                    route_data=route,
                    geometry_model=model,
                    stages=stages,
                )
                manifest["execution_result"] = execution_result
                evaluation_status = execution_result.get("evaluation", {}).get("status", "FAIL")
                manifest["status"] = evaluation_status
            else:
                manifest["status"] = "PLAN_READY_EXECUTION_DISABLED"
                manifest["execution_result"] = {
                    "status": "not_run",
                    "reason": "--execute was not supplied; mission candidate remains disarmed",
                }
    except BaseException as error:
        manifest["status"] = "FAILED"
        manifest["error"] = {"type": type(error).__name__, "message": str(error)}
        stages.setdefault("failure", {"status": "FAIL", "stage": "pipeline", "message": str(error)})
        print(f"[phase2] Pipeline stopped safely: {type(error).__name__}: {error}", file=sys.stderr, flush=True)
    finally:
        if db3_path is not None and source_db3_identity is not None:
            try:
                assert_file_identity(db3_path, source_db3_identity, stage="before final manifest")
                assert_sqlite_reader_file(storage_dir, db3_path)
            except (OSError, RuntimeError) as integrity_error:
                manifest["status"] = "FAILED"
                manifest["error"] = {
                    "type": type(integrity_error).__name__,
                    "message": str(integrity_error),
                }
                stages["source_integrity"] = {
                    "status": "FAIL",
                    "stage": "final_manifest",
                    "message": str(integrity_error),
                }
        manifest["stages"] = stages
        manifest["ground_truth_used_as_reconstruction_or_planner_input"] = False
        manifest["simulator_ground_truth_loaded_by_pipeline"] = False
        write_json_new(manifest_path, manifest)

    print(json.dumps({
        "status": manifest["status"],
        "run_directory": str(run_dir),
        "manifest": str(manifest_path),
        "source_db3_sha256": manifest.get("source", {}).get("db3_sha256"),
        "stages": {name: value.get("status") for name, value in stages.items()},
    }, indent=2, sort_keys=True))
    return 0 if manifest["status"] in {"PLAN_READY_EXECUTION_DISABLED", "PASS"} or manifest["status"].startswith("ABSTAINED_") else 2


if __name__ == "__main__":
    raise SystemExit(main())
