"""Georeferenced geometry and WGS84 GeoZigZag mission planning helpers for Phase 2."""

from __future__ import annotations

from copy import deepcopy
import math
from typing import Any

from .field_survey.geography import enu_to_wgs84
from .robot_coverage import coverage_request


def _valid_geo_ref(geographic_reference: dict[str, Any] | None) -> tuple[float, float] | None:
    if not isinstance(geographic_reference, dict) or not geographic_reference.get("valid"):
        return None
    origin = geographic_reference.get("origin_wgs84")
    if (
        not isinstance(origin, (list, tuple))
        or len(origin) != 2
        or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in origin)
    ):
        return None
    return float(origin[0]), float(origin[1])


def georeference_geometry_model(
    geometry_model: dict[str, Any],
    geographic_reference: dict[str, Any] | None,
) -> dict[str, Any]:
    """Attach WGS84 geographic coordinates and alignment metadata to an ENU `geometry_model`."""
    out = deepcopy(geometry_model)
    origin = _valid_geo_ref(geographic_reference)
    if origin is None:
        out["geographic_alignment"] = {
            "valid": False,
            "datum": "WGS84",
            "reason": (geographic_reference or {}).get("reason", "no_valid_geographic_reference"),
        }
        return out

    assert geographic_reference is not None
    out["geographic_reference"] = deepcopy(geographic_reference)
    out["geographic_alignment"] = {
        "valid": True,
        "datum": "WGS84",
        "local_frame": "local_enu",
        "origin_wgs84": [origin[0], origin[1]],
        "localization_strategy": geographic_reference.get("localization_strategy"),
        "selected_odom_source": geographic_reference.get("selected_odom_source"),
        "yaw_uncertainty_deg": geographic_reference.get("yaw_uncertainty_deg"),
        "translation_uncertainty_m": geographic_reference.get("translation_uncertainty_m"),
        "alignment_rmse_m": geographic_reference.get("alignment_rmse_m"),
    }

    local_dir_deg = float(out["row_direction_deg"]) % 180.0
    local_dir_unc = out.get("row_direction_uncertainty_deg")
    align_yaw_unc = geographic_reference.get("yaw_uncertainty_deg")
    if local_dir_unc is not None and align_yaw_unc is not None:
        geo_dir_unc = math.hypot(float(local_dir_unc), float(align_yaw_unc))
    elif align_yaw_unc is not None:
        geo_dir_unc = float(align_yaw_unc)
    else:
        geo_dir_unc = local_dir_unc

    out["row_direction_geographic_deg"] = local_dir_deg
    out["row_direction_geographic_uncertainty_deg"] = float(geo_dir_unc) if geo_dir_unc is not None else None

    anchor_xy = out.get("row_anchor_xy_odom_m")
    if isinstance(anchor_xy, (list, tuple)) and len(anchor_xy) >= 2:
        lat_a, lon_a = enu_to_wgs84((float(anchor_xy[0]), float(anchor_xy[1])), origin)
        out["row_anchor_wgs84"] = [float(lat_a), float(lon_a)]

    row_endpoints_wgs84: list[dict[str, Any]] = []
    for wall in out.get("walls", []):
        ends_xy = wall.get("endpoints_xy_odom_m") or []
        if len(ends_xy) == 2:
            lat0, lon0 = enu_to_wgs84((float(ends_xy[0][0]), float(ends_xy[0][1])), origin)
            lat1, lon1 = enu_to_wgs84((float(ends_xy[1][0]), float(ends_xy[1][1])), origin)
            wall["endpoints_wgs84"] = [[float(lat0), float(lon0)], [float(lat1), float(lon1)]]
            statuses = list(wall.get("endpoint_status", ["inferred", "inferred"]))
            uncs = list(wall.get("endpoint_uncertainty_1sigma_m", [None, None]))
            row_endpoints_wgs84.append({
                "wall_index": wall.get("wall_index"),
                "start_wgs84": [float(lat0), float(lon0)],
                "end_wgs84": [float(lat1), float(lon1)],
                "start_status": statuses[0] if len(statuses) > 0 else "inferred",
                "end_status": statuses[1] if len(statuses) > 1 else "inferred",
                "start_uncertainty_1sigma_m": uncs[0] if len(uncs) > 0 else None,
                "end_uncertainty_1sigma_m": uncs[1] if len(uncs) > 1 else None,
                "length_m": wall.get("length_m"),
            })
    out["row_endpoints_wgs84"] = row_endpoints_wgs84

    excluded_obstacles_wgs84: list[dict[str, Any]] = []
    for obs in out.get("excluded_obstacle_structures") or []:
        ends_xy = obs.get("endpoints_xy_odom_m") or []
        if len(ends_xy) == 2:
            lat0, lon0 = enu_to_wgs84((float(ends_xy[0][0]), float(ends_xy[0][1])), origin)
            lat1, lon1 = enu_to_wgs84((float(ends_xy[1][0]), float(ends_xy[1][1])), origin)
            obs["endpoints_wgs84"] = [[float(lat0), float(lon0)], [float(lat1), float(lon1)]]
            excluded_obstacles_wgs84.append({
                "wall_index": obs.get("wall_index"),
                "offset_m": obs.get("offset_m"),
                "length_m": obs.get("length_m"),
                "exclusion_reason": obs.get("exclusion_reason"),
                "obstacle_type": obs.get("obstacle_type", "excluded_parallel_structure"),
                "endpoints_wgs84": obs["endpoints_wgs84"],
            })
    out["excluded_obstacle_structures_wgs84"] = excluded_obstacles_wgs84

    out["headland_observability"] = {
        "observable_from_perception": False,
        "status": "missing_not_measured",
        "note": "Phase 2 RGB-D perceives crop walls only; free headland depth beyond row ends is not verified.",
    }
    return out


def plan_geographic_mission_from_geometry(
    geometry_model: dict[str, Any],
    local_plan_result: dict[str, Any],
    geographic_reference: dict[str, Any] | None,
) -> dict[str, Any]:
    """Plan a WGS84 geographic GeoZigZag mission reusing `geozigzag.robot_coverage.coverage_request`."""
    origin = _valid_geo_ref(geographic_reference)
    if origin is None:
        return {
            "status": "GEOGRAPHIC_UNAVAILABLE",
            "reason": (geographic_reference or {}).get("reason", "no_valid_geographic_reference"),
        }
    req_xy = local_plan_result.get("planner_request")
    if not isinstance(req_xy, dict) or not req_xy.get("vertices_xy"):
        return {
            "status": "GEOGRAPHIC_UNAVAILABLE",
            "reason": "missing_local_planner_request",
        }

    vertices_wgs84 = [list(enu_to_wgs84((float(p[0]), float(p[1])), origin)) for p in req_xy["vertices_xy"]]
    row_anchor_xy = req_xy.get("row_anchor_xy")
    row_anchor_wgs84 = (
        list(enu_to_wgs84((float(row_anchor_xy[0]), float(row_anchor_xy[1])), origin))
        if isinstance(row_anchor_xy, (list, tuple)) and len(row_anchor_xy) >= 2
        else None
    )
    crop_walls_wgs84 = [
        [list(enu_to_wgs84((float(pt[0]), float(pt[1])), origin)) for pt in wall]
        for wall in (req_xy.get("crop_walls_xy") or [])
    ]

    geo_request: dict[str, Any] = {
        "vertices": vertices_wgs84,
        "row_spacing_m": float(req_xy["row_spacing_m"]),
        "point_spacing_m": float(req_xy["point_spacing_m"]),
        "row_direction_deg": float(req_xy["row_direction_deg"]),
        "start_corner": str(req_xy.get("start_corner", "se")),
        "robot": dict(req_xy.get("robot") or {}),
    }
    if row_anchor_wgs84 is not None:
        geo_request["row_anchor"] = row_anchor_wgs84
    if req_xy.get("lane_count") is not None:
        geo_request["lane_count"] = int(req_xy["lane_count"])
    if crop_walls_wgs84:
        geo_request["crop_walls"] = crop_walls_wgs84

    try:
        geo_response = coverage_request(geo_request)
    except ValueError as exc:
        return {
            "status": "ABSTAINED_GEOGRAPHIC_PLANNER_INFEASIBLE",
            "reason": str(exc),
            "geographic_planner_request": geo_request,
        }

    waypoints_wgs84 = [
        {
            "sequence": idx,
            "latitude": float(w["latitude"]),
            "longitude": float(w["longitude"]),
            "yaw_rad": float(w["yaw"]),
            "action": w["action"],
            "phase": w["phase"],
        }
        for idx, w in enumerate(geo_response.get("waypoints", []))
    ]
    row_endpoints_wgs84 = geometry_model.get("row_endpoints_wgs84", [])
    excluded_obstacles_wgs84 = geometry_model.get("excluded_obstacle_structures_wgs84", [])
    return {
        "status": "GEOGRAPHIC_PLANNED",
        "geographic_planner_request": geo_request,
        "geographic_planner_response": geo_response,
        "mission_geographic_fields": {
            "gnss_used": True,
            "localization_strategy": geographic_reference.get("localization_strategy"),
            "geographic_reference": deepcopy(geographic_reference),
            "origin_wgs84": [float(v) for v in geo_response.get("origin_wgs84", origin)],
            "row_direction_geographic_deg": float(geo_response["metrics"]["row_direction_deg"]),
            "row_anchor_wgs84": geo_request.get("row_anchor"),
            "row_endpoints_wgs84": row_endpoints_wgs84,
            "excluded_obstacle_structures_wgs84": excluded_obstacles_wgs84,
            "crop_walls_wgs84": crop_walls_wgs84,
            "polygon_wgs84": geo_response.get("polygon", []),
            "working_polygon_wgs84": geo_response.get("working_polygon", []),
            "row_paths_wgs84": geo_response.get("row_paths", []),
            "headland_paths_wgs84": geo_response.get("headland_paths", []),
            "waypoints_wgs84": waypoints_wgs84,
        },
    }


def enrich_parameter_summary_with_geography(
    parameter_summary: dict[str, Any],
    geographic_reference: dict[str, Any] | None,
    geometry_model: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Attach geographic companion representations to `parameter_summary` without altering provenance."""
    out = deepcopy(parameter_summary)
    origin = _valid_geo_ref(geographic_reference)
    if origin is None:
        out["geographic_reference"] = {
            "valid": False,
            "datum": "WGS84",
            "reason": (geographic_reference or {}).get("reason", "no_usable_gnss"),
        }
        out["geographic_parameters"] = {}
        return out

    assert geographic_reference is not None
    out["geographic_reference"] = deepcopy(geographic_reference)
    params = out.get("parameters", {})
    dir_entry = params.get("row_direction_deg", {})
    anchor_entry = params.get("row_anchor_xy_odom_m", {})

    dir_val = dir_entry.get("final_value")
    dir_unc = dir_entry.get("automatic_uncertainty")
    align_yaw_unc = geographic_reference.get("yaw_uncertainty_deg")
    if dir_unc is not None and align_yaw_unc is not None:
        comb_unc = math.hypot(float(dir_unc), float(align_yaw_unc))
    elif align_yaw_unc is not None:
        comb_unc = float(align_yaw_unc)
    else:
        comb_unc = dir_unc

    geo_params: dict[str, Any] = {
        "row_direction_geographic_deg": {
            "value": float(dir_val) % 180.0 if dir_val is not None else None,
            "provenance": dir_entry.get("final_provenance", "missing"),
            "automatic_provenance": dir_entry.get("automatic_provenance", "missing"),
            "uncertainty_deg": float(comb_unc) if comb_unc is not None else None,
            "units": "deg CW from geographic North [0, 180)",
            "coordinate_frame": "local_enu / WGS84",
        },
        "row_anchor_wgs84": {
            "value": (
                list(enu_to_wgs84((float(anchor_entry["final_value"][0]), float(anchor_entry["final_value"][1])), origin))
                if isinstance(anchor_entry.get("final_value"), (list, tuple)) and len(anchor_entry["final_value"]) >= 2
                else None
            ),
            "provenance": anchor_entry.get("final_provenance", "missing"),
            "automatic_provenance": anchor_entry.get("automatic_provenance", "missing"),
            "uncertainty_m": geographic_reference.get("translation_uncertainty_m"),
            "units": "[latitude_deg, longitude_deg]",
            "coordinate_frame": "WGS84",
        },
        "headland_observability": {
            "observable_from_perception": False,
            "provenance": params.get("headland_m", {}).get("final_provenance", "missing"),
            "note": "Perception does not measure obstacle-free headland clearance beyond crop walls.",
        },
    }
    if isinstance(geometry_model, dict) and geometry_model.get("row_endpoints_wgs84"):
        geo_params["row_endpoints_wgs84"] = {
            "value": geometry_model["row_endpoints_wgs84"],
            "provenance": "mixed_observed_and_inferred" if not geometry_model.get("endpoints_all_observed") else "observed",
            "coordinate_frame": "WGS84",
        }
    if isinstance(geometry_model, dict) and geometry_model.get("excluded_obstacle_structures_wgs84"):
        geo_params["excluded_obstacle_structures_wgs84"] = {
            "value": geometry_model["excluded_obstacle_structures_wgs84"],
            "provenance": "detected_outlier_kept_as_obstacle",
            "coordinate_frame": "WGS84",
        }
    out["geographic_parameters"] = geo_params
    return out
