"""Data-driven field geometry estimation and GeoZigZag planner integration."""

from __future__ import annotations

import json
import math
import statistics
from pathlib import Path
from typing import Any

from shapely.geometry import LineString

from .field_survey.estimator import (
    _axial_difference_deg,
    _classified_endpoint_claim,
    _intersect_interval_sets,
    _merge_intervals,
    _point_coverage_intervals,
)
from .field_survey.geography import point_from_row_coordinates, row_basis
from .field_survey.models import EndpointEvidence, PlannerSettings
from .geometry import ll_to_xy, xy_to_ll
from .phase2_pipeline import parameter_record
from .robot import RobotProfile
from .robot_coverage import coverage_request

NEUTRAL_ORIGIN_WGS84 = (42.6, -5.57)


def _point_projection(point: list[float] | tuple[float, ...], axis: tuple[float, float]) -> float:
    return float(point[0]) * axis[0] + float(point[1]) * axis[1]


def _percentile(values: list[float], percentile: float) -> float:
    ordered = sorted(float(v) for v in values)
    if not ordered:
        raise ValueError("Cannot compute percentile of empty sample.")
    pos = (len(ordered) - 1) * percentile
    lo, hi = math.floor(pos), math.ceil(pos)
    if lo == hi:
        return ordered[lo]
    return ordered[lo] + (ordered[hi] - ordered[lo]) * (pos - lo)


def _load_observations_points(observations_jsonl: Path | None) -> dict[str, list[tuple[float, float, float]]]:
    if observations_jsonl is None or not observations_jsonl.is_file():
        return {}
    result: dict[str, list[tuple[float, float, float]]] = {}
    for line in observations_jsonl.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        result[str(row["observation_id"])] = [
            (float(p[0]), float(p[1]), float(p[2]))
            for p in row.get("points_odom_xyz_m", [])
        ]
    return result


def _discover_orientation_families(
    records: list[dict[str, Any]],
    *,
    orientation_tolerance_deg: float,
    offset_cluster_gap_m: float,
    minimum_observations_per_wall: int,
    min_wall_span_m: float,
) -> list[dict[str, Any]]:
    """Find distinct parallel-wall orientation families without presupposing direction or count."""
    if not records:
        return []

    def _cluster_for_angle(angle_deg: float) -> dict[str, Any] | None:
        members = [
            r for r in records
            if _axial_difference_deg(float(r["direction_deg_local_odom"]), angle_deg) <= orientation_tolerance_deg
        ]
        if len(members) < minimum_observations_per_wall * 2:
            return None
        _, normal = row_basis(angle_deg)
        along, _ = row_basis(angle_deg)
        with_offset = []
        for r in members:
            extrema = r.get("endpoint_extrema", [])
            pts = [e.get("point_odom_xy") for e in extrema if isinstance(e.get("point_odom_xy"), (list, tuple))]
            if pts:
                off = statistics.median(_point_projection(p, normal) for p in pts)
            else:
                off = float(r["normal_offset_local_odom_m"])
            with_offset.append((off, r))
        with_offset.sort(key=lambda item: item[0])
        clusters: list[list[tuple[float, dict[str, Any]]]] = []
        for item in with_offset:
            if not clusters or item[0] - clusters[-1][0][0] > offset_cluster_gap_m:
                clusters.append([item])
            else:
                clusters[-1].append(item)
        valid_clusters = []
        for grp in clusters:
            if len(grp) < minimum_observations_per_wall:
                continue
            s_vals = [
                _point_projection(e["point_odom_xy"], along)
                for _, r in grp
                for e in r.get("endpoint_extrema", [])
                if isinstance(e.get("point_odom_xy"), (list, tuple))
            ]
            span = (max(s_vals) - min(s_vals)) if s_vals else 0.0
            if span >= min_wall_span_m:
                valid_clusters.append((grp, span))
        if len(valid_clusters) < 2:
            return None
        total_obs = sum(len(grp) for grp, _ in valid_clusters)
        total_span = sum(span for _, span in valid_clusters)
        spread = math.sqrt(
            sum(
                _axial_difference_deg(float(r["direction_deg_local_odom"]), angle_deg) ** 2
                for grp, _ in valid_clusters
                for _, r in grp
            )
            / total_obs
        )
        return {
            "angle_deg": angle_deg % 180.0,
            "wall_count": len(valid_clusters),
            "observation_count": total_obs,
            "total_wall_span_m": total_span,
            "angular_spread_deg": spread,
            "score": (len(valid_clusters), total_obs, total_span, -spread),
        }

    # Coarse 1 deg scan over [0, 180)
    candidates = []
    for deg in range(180):
        res = _cluster_for_angle(float(deg))
        if res is not None:
            candidates.append(res)
    if not candidates:
        return []

    # Group coarse candidates into distinct orientation peaks
    candidates.sort(key=lambda item: item["score"], reverse=True)
    families: list[dict[str, Any]] = []
    for cand in candidates:
        if any(_axial_difference_deg(cand["angle_deg"], f["angle_deg"]) <= orientation_tolerance_deg * 2.0 for f in families):
            continue
        # Refine peak at 0.1 deg resolution
        best = cand
        for delta in range(-10, 11):
            refined = _cluster_for_angle((cand["angle_deg"] + delta * 0.1) % 180.0)
            if refined is not None and refined["score"] > best["score"]:
                best = refined
        families.append(best)
    families.sort(key=lambda item: item["score"], reverse=True)
    return families


def _build_evidence_objects(record: dict[str, Any]) -> list[EndpointEvidence]:
    items: list[EndpointEvidence] = []
    obs_id = str(record.get("observation_id", ""))
    ts = int(record.get("timestamp_ns", 0))
    for item in record.get("endpoint_classifications", []):
        if item.get("endpoint_class") != "physical_endpoint":
            continue
        try:
            items.append(
                EndpointEvidence(
                    endpoint_class=str(item["endpoint_class"]),
                    status=str(item["status"]),
                    uncertainty_1sigma_m=float(item["uncertainty_1sigma_m"]),
                    source_observation_id=obs_id,
                    timestamp_ns=ts,
                    pixel_uv=tuple(int(v) for v in item["pixel_uv"]),
                    depth_m=float(item["depth_m"]),
                    odom_xyz_m=tuple(float(v) for v in item["odom_xyz_m"]),
                    tf_lookup_stamp_ns=int(item["tf_lookup_stamp_ns"]),
                    camera_info_stamp_ns=int(item["camera_info_stamp_ns"]),
                    visibility=str(item["visibility"]),
                    boundary_pair=dict(item["boundary_pair"]),
                    image_border_clearance_px=min(
                        int(item["pixel_uv"][0]),
                        int(item["pixel_uv"][1]),
                        int(item["boundary_pair"]["image_width_px"]) - 1 - int(item["pixel_uv"][0]),
                        int(item["boundary_pair"]["image_height_px"]) - 1 - int(item["pixel_uv"][1]),
                    ),
                    which=str(item["which"]),
                    camera_odom_xyz_m=tuple(float(v) for v in item["camera_odom_xyz_m"]) if item.get("camera_odom_xyz_m") else None,
                    outside_odom_xyz_m=tuple(float(v) for v in item["outside_odom_xyz_m"]) if item.get("outside_odom_xyz_m") else None,
                    mask_source=item.get("mask_source"),
                    inside_is_target=item.get("inside_is_target"),
                    outside_is_target=item.get("outside_is_target"),
                )
            )
        except Exception:
            continue
    return items


def estimate_field_and_plan(
    frame_processing: dict[str, Any],
    *,
    config: dict[str, Any],
    observations_jsonl: Path | None = None,
    odom_poses: list[dict[str, float]] | None = None,
) -> dict[str, Any]:
    """Reconstruct crop walls from RGB-D observations and call GeoZigZag planner.

    Distinguishes ``detected``, ``inferred``, and ``configured`` parameters and
    abstains cleanly when field evidence is insufficient or ambiguous.
    """
    recon_cfg = config.get("reconstruction", {})
    planner_cfg = config.get("planner", {})

    raw_records = frame_processing.get("observation_records", [])
    obs_points_map = _load_observations_points(observations_jsonl)

    orientation_tol = float(recon_cfg.get("orientation_tolerance_deg", 5.0))
    offset_gap = float(recon_cfg.get("offset_cluster_gap_m", 0.30))
    min_obs_wall = int(recon_cfg.get("minimum_observations_per_wall", 10))
    min_wall_span_m = float(recon_cfg.get("minimum_wall_span_m", 0.8))
    min_common_span_m = float(recon_cfg.get("minimum_common_span_m", 0.8))
    equal_spacing_tol_m = float(recon_cfg.get("equal_spacing_tolerance_m", 0.25))
    min_survey_travel_m = float(recon_cfg.get("minimum_survey_travel_m", 0.5))
    endpoint_cand_tol_m = float(recon_cfg.get("endpoint_candidate_tolerance_m", 0.15))
    endpoint_cons_tol_m = float(recon_cfg.get("endpoint_group_gap_m", 0.10))
    max_unobserved_gap_m = float(recon_cfg.get("max_unobserved_gap_m", 0.75))

    # Compute robot travel from odom poses if supplied
    survey_travel_m = None
    if odom_poses and len(odom_poses) >= 2:
        survey_travel_m = sum(
            math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"])
            for a, b in zip(odom_poses, odom_poses[1:])
        )

    base_diagnostics = {
        "total_line_observations": len(raw_records),
        "survey_travel_m": survey_travel_m,
        "minimum_survey_travel_m": min_survey_travel_m,
    }

    if survey_travel_m is not None and survey_travel_m < min_survey_travel_m:
        return {
            "status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
            "reason": (
                f"Robot survey travel ({survey_travel_m:.4f} m) is below the minimum "
                f"{min_survey_travel_m:.2f} m required to observe field rows."
            ),
            "diagnostics": base_diagnostics,
            "parameters_by_status": {"detected": {}, "inferred": {}, "configured": {}},
        }

    configured_axis = recon_cfg.get("row_direction_deg")
    axis_is_auto = configured_axis is None or str(configured_axis).strip().lower() == "auto"

    families = _discover_orientation_families(
        raw_records,
        orientation_tolerance_deg=orientation_tol,
        offset_cluster_gap_m=offset_gap,
        minimum_observations_per_wall=min_obs_wall,
        min_wall_span_m=min_wall_span_m,
    )
    base_diagnostics["orientation_families"] = families

    if axis_is_auto:
        if not families:
            return {
                "status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
                "reason": "No parallel multi-wall orientation family met minimum observation and span thresholds.",
                "diagnostics": base_diagnostics,
                "parameters_by_status": {"detected": {}, "inferred": {}, "configured": {}},
            }
        if len(families) >= 2:
            top, second = families[0], families[1]
            if second["wall_count"] >= top["wall_count"] and second["observation_count"] >= 0.90 * top["observation_count"]:
                return {
                    "status": "ABSTAINED_ORIENTATION_AMBIGUOUS",
                    "reason": (
                        f"Competing orientation families at {top['angle_deg']:.1f} deg "
                        f"({top['observation_count']} obs) and {second['angle_deg']:.1f} deg "
                        f"({second['observation_count']} obs) are within ambiguity margin."
                    ),
                    "diagnostics": base_diagnostics,
                    "parameters_by_status": {"detected": {}, "inferred": {}, "configured": {}},
                }
        row_direction_deg = float(families[0]["angle_deg"])
        direction_spread_deg = float(families[0]["angular_spread_deg"])
        direction_status = "detected"
    else:
        row_direction_deg = float(configured_axis) % 180.0
        direction_spread_deg = None
        direction_status = "configured"

    # Filter observations belonging to the selected orientation
    selected = [
        r for r in raw_records
        if _axial_difference_deg(float(r["direction_deg_local_odom"]), row_direction_deg) <= orientation_tol
    ]
    if len(selected) < min_obs_wall * 2:
        return {
            "status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
            "reason": f"Only {len(selected)} observations match row direction {row_direction_deg:.2f} deg.",
            "diagnostics": base_diagnostics,
            "parameters_by_status": {"detected": {}, "inferred": {}, "configured": {}},
        }

    along, normal = row_basis(row_direction_deg)

    # Recompute exact normal offsets from full points (or endpoint extrema) along selected axis
    enriched = []
    for r in selected:
        obs_id = str(r["observation_id"])
        pts = obs_points_map.get(obs_id)
        if not pts:
            pts = [
                (float(e["point_odom_xy"][0]), float(e["point_odom_xy"][1]), 0.0)
                for e in r.get("endpoint_extrema", [])
                if isinstance(e.get("point_odom_xy"), (list, tuple))
            ]
        if not pts:
            continue
        offsets = [_point_projection(p, normal) for p in pts]
        alongs = [_point_projection(p, along) for p in pts]
        enriched.append({
            "record": r,
            "points": pts,
            "offset_m": statistics.median(offsets),
            "s_min": min(alongs),
            "s_max": max(alongs),
        })

    # Bounded-width offset clustering (no single-linkage chaining)
    enriched.sort(key=lambda item: item["offset_m"])
    clusters: list[list[dict[str, Any]]] = []
    for item in enriched:
        if not clusters or item["offset_m"] - clusters[-1][0]["offset_m"] > offset_gap:
            clusters.append([item])
        else:
            clusters[-1].append(item)

    # Filter valid wall modes
    walls: list[dict[str, Any]] = []
    for grp in clusters:
        if len(grp) < min_obs_wall:
            continue
        all_pts = [p for item in grp for p in item["points"]]
        all_s = [_point_projection(p, along) for p in all_pts]
        all_n = [_point_projection(p, normal) for p in all_pts]
        s_lo, s_hi = _percentile(all_s, 0.01), _percentile(all_s, 0.99)
        if s_hi - s_lo < min_wall_span_m:
            continue
        offset_med = statistics.median(all_n)
        coverage = _merge_intervals(
            _point_coverage_intervals(all_pts, along, max_unobserved_gap_m),
            max_unobserved_gap_m,
        )
        evidence_items = [
            ev
            for item in grp
            for ev in _build_evidence_objects(item["record"])
        ]
        start_claim = _classified_endpoint_claim(
            evidence_items, along, normal, offset_med, min(all_s), -1.0,
            endpoint_cand_tol_m, endpoint_cons_tol_m,
        ) if evidence_items else None
        end_claim = _classified_endpoint_claim(
            evidence_items, along, normal, offset_med, max(all_s), 1.0,
            endpoint_cand_tol_m, endpoint_cons_tol_m,
        ) if evidence_items else None

        start_s = float(start_claim["s_m"]) if start_claim else float(s_lo)
        end_s = float(end_claim["s_m"]) if end_claim else float(s_hi)
        start_status = "observed" if start_claim else "inferred"
        end_status = "observed" if end_claim else "inferred"
        start_sigma = float(start_claim["sigma_m"]) if start_claim else endpoint_cand_tol_m
        end_sigma = float(end_claim["sigma_m"]) if end_claim else endpoint_cand_tol_m
        start_xy = list(point_from_row_coordinates(start_s, offset_med, row_direction_deg))
        end_xy = list(point_from_row_coordinates(end_s, offset_med, row_direction_deg))
        residuals = [abs(_point_projection(p, normal) - offset_med) for p in all_pts]
        rmse = math.sqrt(sum(v * v for v in residuals) / len(residuals))
        walls.append({
            "wall_index": len(walls),
            "offset_m": float(offset_med),
            "s_interval_m": [start_s, end_s],
            "robust_s_interval_m": [float(s_lo), float(s_hi)],
            "endpoints_xy_odom_m": [start_xy, end_xy],
            "endpoint_status": [start_status, end_status],
            "endpoint_uncertainty_1sigma_m": [start_sigma, end_sigma],
            "observation_count": len(grp),
            "unique_frame_count": len({int(item["record"]["frame_index"]) for item in grp}),
            "line_rmse_m": float(rmse),
            "observed_coverage_intervals_m": [list(iv) for iv in coverage],
        })

    if len(walls) < 2:
        return {
            "status": "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY",
            "reason": f"Found only {len(walls)} valid parallel wall(s); need at least 2 walls to form 1 navigation lane.",
            "diagnostics": {**base_diagnostics, "candidate_walls": walls},
            "parameters_by_status": {"detected": {}, "inferred": {}, "configured": {}},
        }

    walls.sort(key=lambda w: w["offset_m"])
    for idx, w in enumerate(walls):
        w["wall_index"] = idx

    # Refine direction from wall cluster medians if auto
    spacings = [b["offset_m"] - a["offset_m"] for a, b in zip(walls, walls[1:])]
    row_spacing_m = statistics.mean(spacings)
    spacing_rms = math.sqrt(sum((s - row_spacing_m) ** 2 for s in spacings) / len(spacings))
    if len(spacings) >= 2 and max(abs(s - row_spacing_m) for s in spacings) > equal_spacing_tol_m:
        return {
            "status": "ABSTAINED_SPACING_INCONSISTENT",
            "reason": (
                f"Detected wall spacings {spacings} deviate beyond {equal_spacing_tol_m:.2f} m "
                "equal-spacing tolerance."
            ),
            "diagnostics": {**base_diagnostics, "walls": walls, "spacings_m": spacings},
            "parameters_by_status": {"detected": {}, "inferred": {}, "configured": {}},
        }

    common_lo = max(w["s_interval_m"][0] for w in walls)
    common_hi = min(w["s_interval_m"][1] for w in walls)
    common_span = common_hi - common_lo
    if common_span < min_common_span_m:
        return {
            "status": "ABSTAINED_INSUFFICIENT_COMMON_SUPPORT",
            "reason": f"Common observed span across walls is {common_span:.3f} m < {min_common_span_m:.2f} m.",
            "diagnostics": {**base_diagnostics, "walls": walls, "common_span_m": common_span},
            "parameters_by_status": {"detected": {}, "inferred": {}, "configured": {}},
        }

    lane_offsets = [(a["offset_m"] + b["offset_m"]) / 2.0 for a, b in zip(walls, walls[1:])]
    lane_count = len(lane_offsets)
    clearance_m = float(planner_cfg.get("clearance_m", 0.30))
    headland_m = float(planner_cfg.get("headland_m", 0.50))
    lateral_margin_m = float(planner_cfg.get("lateral_field_margin_m", 0.75))
    point_spacing_m = float(planner_cfg.get("point_spacing_m", 0.50))
    wheelbase_m = float(planner_cfg.get("wheelbase_m", 1.0))
    max_steering_deg = float(planner_cfg.get("max_steering_deg", 35.0))
    robot_kind = str(planner_cfg.get("robot_kind", "differential"))
    start_corner = str(planner_cfg.get("start_corner", "se"))

    # Check lateral clearance of every lane to adjacent walls
    min_half_lane = min(spacings) / 2.0
    if min_half_lane <= clearance_m + 1e-6:
        return {
            "status": "ABSTAINED_CLEARANCE_UNSAFE",
            "reason": f"Half row spacing ({min_half_lane:.3f} m) does not exceed robot clearance ({clearance_m:.3f} m).",
            "diagnostics": {**base_diagnostics, "walls": walls, "spacings_m": spacings},
            "parameters_by_status": {"detected": {}, "inferred": {}, "configured": {}},
        }

    # Build GeoZigZag planner payload in neutral local-metric WGS84 bridge.
    # Mirror field_survey.payload.build_planner_payload margins so headland turns
    # clear every crop wall buffer by at least clearance_m + turn_clearance_margin_m.
    turn_clearance_margin_m = float(planner_cfg.get("turn_clearance_margin_m", 0.1))
    furthest_wall_start = min(w["s_interval_m"][0] for w in walls)
    furthest_wall_end = max(w["s_interval_m"][1] for w in walls)
    base_end_margin = headland_m + 2.0 * clearance_m + turn_clearance_margin_m
    start_margin = base_end_margin + max(0.0, common_lo - furthest_wall_start)
    end_margin = base_end_margin + max(0.0, furthest_wall_end - common_hi)
    side_margin = max(lateral_margin_m, clearance_m + headland_m)
    field_s_lo = common_lo - start_margin
    field_s_hi = common_hi + end_margin
    field_n_lo = walls[0]["offset_m"] - side_margin
    field_n_hi = walls[-1]["offset_m"] + side_margin

    def to_geo(s_val: float, n_val: float) -> list[float]:
        xy = point_from_row_coordinates(s_val, n_val, row_direction_deg)
        return list(xy_to_ll(xy[0], xy[1], *NEUTRAL_ORIGIN_WGS84))

    anchor_s = (common_lo + common_hi) / 2.0
    row_anchor_xy = point_from_row_coordinates(anchor_s, lane_offsets[0], row_direction_deg)
    crop_walls_geo = [
        [list(xy_to_ll(w["endpoints_xy_odom_m"][0][0], w["endpoints_xy_odom_m"][0][1], *NEUTRAL_ORIGIN_WGS84)),
         list(xy_to_ll(w["endpoints_xy_odom_m"][1][0], w["endpoints_xy_odom_m"][1][1], *NEUTRAL_ORIGIN_WGS84))]
        for w in walls
    ]

    planner_request = {
        "vertices": [
            to_geo(field_s_lo, field_n_lo),
            to_geo(field_s_hi, field_n_lo),
            to_geo(field_s_hi, field_n_hi),
            to_geo(field_s_lo, field_n_hi),
        ],
        "row_spacing_m": float(row_spacing_m),
        "point_spacing_m": point_spacing_m,
        "row_direction_deg": float(row_direction_deg),
        "start_corner": start_corner,
        "row_anchor": list(xy_to_ll(row_anchor_xy[0], row_anchor_xy[1], *NEUTRAL_ORIGIN_WGS84)),
        "lane_count": int(lane_count),
        "crop_walls": crop_walls_geo,
        "robot": {
            "kind": robot_kind,
            "clearance_m": clearance_m,
            "headland_m": headland_m,
            "wheelbase_m": wheelbase_m,
            "max_steering_deg": max_steering_deg,
        },
    }

    try:
        planner_response = coverage_request(planner_request)
    except ValueError as exc:
        return {
            "status": "ABSTAINED_PLANNER_INFEASIBLE",
            "reason": str(exc),
            "geometry_model": {
                "status": "PLANNER_INFEASIBLE",
                "coordinate_frame": frame_processing.get("odom_frame", "odom"),
                "units": "m",
                "row_direction_deg": float(row_direction_deg),
                "row_direction_status": direction_status,
                "row_spacing_m": float(row_spacing_m),
                "spacing_residual_rms_m": float(spacing_rms),
                "wall_count": len(walls),
                "lane_count": int(lane_count),
                "lane_offsets_m": [float(v) for v in lane_offsets],
                "common_longitudinal_extent_m": [float(common_lo), float(common_hi)],
                "row_anchor_xy_odom_m": [float(row_anchor_xy[0]), float(row_anchor_xy[1])],
                "walls": walls,
                "endpoints_all_observed": all(w["endpoint_status"] == ["observed", "observed"] for w in walls),
                "diagnostics": base_diagnostics,
            },
            "planner_request": planner_request,
            "diagnostics": base_diagnostics,
            "parameters_by_status": {"detected": {}, "inferred": {}, "configured": {}},
        }
    raw_waypoints = planner_response.get("waypoints", [])
    waypoints_odom: list[dict[str, Any]] = []
    for idx, wp in enumerate(raw_waypoints):
        x_m, y_m = ll_to_xy(float(wp["latitude"]), float(wp["longitude"]), *NEUTRAL_ORIGIN_WGS84)
        waypoints_odom.append({
            "sequence": idx,
            "x_m": float(x_m),
            "y_m": float(y_m),
            "action": str(wp.get("action", "drive")),
            "phase": str(wp.get("phase", "row")),
        })
    # Populate heading yaw_rad from consecutive waypoints
    for idx, wp in enumerate(waypoints_odom):
        if idx + 1 < len(waypoints_odom):
            dx = waypoints_odom[idx + 1]["x_m"] - wp["x_m"]
            dy = waypoints_odom[idx + 1]["y_m"] - wp["y_m"]
            wp["yaw_rad"] = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-9 else (waypoints_odom[idx - 1]["yaw_rad"] if idx > 0 else 0.0)
        elif idx > 0:
            wp["yaw_rad"] = waypoints_odom[idx - 1]["yaw_rad"]
        else:
            wp["yaw_rad"] = 0.0

    row_paths_odom = [
        [list(ll_to_xy(float(pt[0]), float(pt[1]), *NEUTRAL_ORIGIN_WGS84)) for pt in path]
        for path in planner_response.get("row_paths", [])
    ]

    route_line = LineString([(wp["x_m"], wp["y_m"]) for wp in waypoints_odom]) if len(waypoints_odom) >= 2 else None
    wall_lines = [LineString(w["endpoints_xy_odom_m"]) for w in walls]
    wall_clearances = [float(route_line.distance(wl)) for wl in wall_lines] if route_line else []
    min_clearance = min(wall_clearances) if wall_clearances else None
    route_length_m = sum(
        math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"])
        for a, b in zip(waypoints_odom, waypoints_odom[1:])
    )

    all_endpoints_observed = all(w["endpoint_status"] == ["observed", "observed"] for w in walls)

    detected_params = {
        "row_spacing_m": parameter_record(
            float(row_spacing_m), "detected", "RGB-D wall cluster normal offsets in local odom",
            method="bounded-width clustering + adjacent differences", uncertainty=float(spacing_rms),
        ),
        "wall_offsets_m": parameter_record(
            [float(w["offset_m"]) for w in walls], "detected", "RGB-D wall cluster medians in local odom",
            method="bounded-width offset clustering",
        ),
        "wall_count": parameter_record(
            len(walls), "detected", "repeated parallel RGB-D wall clusters",
        ),
    }
    if direction_status == "detected":
        detected_params["row_direction_deg"] = parameter_record(
            float(row_direction_deg), "detected", "data-driven parallel wall orientation consensus",
            method="angular consensus over RGB-D line segments", uncertainty=float(direction_spread_deg or 0.0),
        )
    observed_ends = [
        {"wall_index": w["wall_index"], "which": side, "s_m": w["s_interval_m"][pos], "sigma_m": w["endpoint_uncertainty_1sigma_m"][pos]}
        for w in walls
        for pos, side in ((0, "start"), (1, "end"))
        if w["endpoint_status"][pos] == "observed"
    ]
    if observed_ends:
        detected_params["observed_wall_endpoints"] = {
            "value": observed_ends,
            "status": "detected",
            "source": "repeated multi-view RGB-D terminal depth+mask evidence",
        }

    inferred_params = {
        "lane_count": parameter_record(
            int(lane_count), "inferred", "derived as detected wall_count - 1",
        ),
        "lane_offsets_m": parameter_record(
            [float(v) for v in lane_offsets], "inferred", "midpoints between adjacent detected wall offsets",
        ),
        "common_longitudinal_extent_m": parameter_record(
            [float(common_lo), float(common_hi)], "inferred" if not all_endpoints_observed else "detected",
            "intersection of observed/inferred wall extents",
        ),
        "row_anchor_xy_odom_m": parameter_record(
            [float(row_anchor_xy[0]), float(row_anchor_xy[1])], "inferred",
            "midpoint of first inferred navigation lane over common longitudinal extent",
        ),
    }
    inferred_ends = [
        {"wall_index": w["wall_index"], "which": side, "s_m": w["s_interval_m"][pos], "sigma_m": w["endpoint_uncertainty_1sigma_m"][pos]}
        for w in walls
        for pos, side in ((0, "start"), (1, "end"))
        if w["endpoint_status"][pos] != "observed"
    ]
    if inferred_ends:
        inferred_params["inferred_wall_endpoints"] = {
            "value": inferred_ends,
            "status": "inferred",
            "source": "robust 1st-99th percentile of observed RGB-D point coverage along wall",
        }

    configured_params = {
        "clearance_m": parameter_record(clearance_m, "configured", "configuration.planner.clearance_m"),
        "headland_m": parameter_record(headland_m, "configured", "configuration.planner.headland_m"),
        "point_spacing_m": parameter_record(point_spacing_m, "configured", "configuration.planner.point_spacing_m"),
        "lateral_field_margin_m": parameter_record(lateral_margin_m, "configured", "configuration.planner.lateral_field_margin_m"),
        "robot_kind": parameter_record(robot_kind, "configured", "configuration.planner.robot_kind"),
        "wheelbase_m": parameter_record(wheelbase_m, "configured", "configuration.planner.wheelbase_m"),
        "max_steering_deg": parameter_record(max_steering_deg, "configured", "configuration.planner.max_steering_deg"),
        "start_corner": parameter_record(start_corner, "configured", "configuration.planner.start_corner"),
    }
    if direction_status == "configured":
        configured_params["row_direction_deg"] = parameter_record(
            float(row_direction_deg), "configured", "configuration.reconstruction.row_direction_deg",
        )

    geometry_model = {
        "status": "GEOMETRY_READY_ALL_ENDPOINTS_OBSERVED" if all_endpoints_observed else "PROVISIONAL_GEOMETRY_WITH_INFERRED_EXTENTS",
        "coordinate_frame": frame_processing.get("odom_frame", "odom"),
        "units": "m",
        "row_direction_deg": float(row_direction_deg),
        "row_direction_status": direction_status,
        "row_spacing_m": float(row_spacing_m),
        "spacing_residual_rms_m": float(spacing_rms),
        "wall_count": len(walls),
        "lane_count": int(lane_count),
        "lane_offsets_m": [float(v) for v in lane_offsets],
        "common_longitudinal_extent_m": [float(common_lo), float(common_hi)],
        "row_anchor_xy_odom_m": [float(row_anchor_xy[0]), float(row_anchor_xy[1])],
        "walls": walls,
        "endpoints_all_observed": all_endpoints_observed,
        "parameters_by_status": {
            "detected": detected_params,
            "inferred": inferred_params,
            "configured": configured_params,
        },
        "diagnostics": base_diagnostics,
    }

    mission_candidate = {
        "status": "provisional_offline_mission_not_execution_authorized",
        "frame_id": frame_processing.get("odom_frame", "odom"),
        "units": {"position": "m", "yaw": "rad"},
        "physical_robot_accessed": False,
        "execution_authorized": False,
        "endpoints_all_observed": all_endpoints_observed,
        "row_count": len(row_paths_odom),
        "waypoint_count": len(waypoints_odom),
        "route_length_m": float(route_length_m),
        "minimum_wall_clearance_m": min_clearance,
        "wall_clearances_m": wall_clearances,
        "row_paths_odom_m": row_paths_odom,
        "waypoints": waypoints_odom,
        "parameters_by_status": geometry_model["parameters_by_status"],
        "planner_provenance": {
            "planner": "geozigzag.robot_coverage.coverage_request",
            "neutral_origin_wgs84": list(NEUTRAL_ORIGIN_WGS84),
            "gnss_used": False,
        },
    }

    return {
        "status": "PLANNED",
        "geometry_model": geometry_model,
        "planner_request": planner_request,
        "planner_response": planner_response,
        "mission_candidate": mission_candidate,
    }
