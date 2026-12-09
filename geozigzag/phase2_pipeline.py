"""Reusable geometry-to-mission building blocks for the Phase 2 MVP."""

from __future__ import annotations

import math
import statistics
import argparse
import hashlib
import json
import os
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit


PARAMETER_STATUSES = {"detected", "inferred", "configured"}


def parameter_record(
    value: Any,
    status: str,
    source: str,
    *,
    method: str | None = None,
    uncertainty: Any | None = None,
) -> dict[str, Any]:
    """Return a JSON-ready parameter with explicit data/config provenance."""
    if status not in PARAMETER_STATUSES:
        raise ValueError(f"Parameter status must be one of {sorted(PARAMETER_STATUSES)}.")
    if not isinstance(source, str) or not source.strip():
        raise ValueError("Parameter source must be a non-empty string.")
    if isinstance(value, bool) or value is None:
        raise ValueError("Parameter value must be a finite number or a non-empty string.")
    if isinstance(value, (int, float)) and not math.isfinite(float(value)):
        raise ValueError("Parameter value must be finite.")
    if isinstance(value, str) and not value.strip():
        raise ValueError("Parameter value must not be empty.")
    result: dict[str, Any] = {"value": value, "status": status, "source": source}
    if method:
        result["method"] = method
    if uncertainty is not None:
        if isinstance(uncertainty, bool) or not isinstance(uncertainty, (int, float)):
            raise ValueError("Parameter uncertainty must be a finite non-negative number.")
        if not math.isfinite(float(uncertainty)) or uncertainty < 0:
            raise ValueError("Parameter uncertainty must be a finite non-negative number.")
        result["uncertainty"] = float(uncertainty)
    return result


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


def runtime_rotation_anchor(
    *,
    planned_xy: tuple[float, float],
    current_xy: tuple[float, float],
    position_tolerance_m: float,
    hard_cross_track_bound_m: float,
) -> tuple[float, float]:
    """Center a pivot on the current run's measured pose without prior-run tuning."""
    values = (*planned_xy, *current_xy, position_tolerance_m, hard_cross_track_bound_m)
    if any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value))
           for value in values):
        raise ValueError("Rotation anchor inputs must be finite numbers.")
    if position_tolerance_m <= 0 or hard_cross_track_bound_m < position_tolerance_m:
        raise ValueError("Rotation tolerances must be positive and within the hard cross-track bound.")
    error = math.dist(planned_xy, current_xy)
    if error > position_tolerance_m:
        raise ValueError(
            f"Current pose is outside position tolerance before rotation ({error:.6f} m)."
        )
    anchor = (
        (float(planned_xy[0]) + float(current_xy[0])) / 2.0,
        (float(planned_xy[1]) + float(current_xy[1])) / 2.0,
    )
    if math.dist(planned_xy, anchor) > hard_cross_track_bound_m:
        raise ValueError("Runtime rotation anchor exceeds hard cross-track bound.")
    return anchor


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


def _wrap_angle(angle: float) -> float:
    """Wrap an angle into the half-open interval (-pi, pi]."""
    wrapped = math.fmod(angle + math.pi, 2.0 * math.pi)
    if wrapped <= 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


def _point_to_segment_distance(
    point: tuple[float, float],
    start: tuple[float, float],
    end: tuple[float, float],
) -> float:
    """Shortest Euclidean distance from a point to a closed line segment."""
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if length_squared <= 0.0:
        return math.dist(point, start)
    t = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared
    t = min(1.0, max(0.0, t))
    return math.dist(point, (start[0] + t * dx, start[1] + t * dy))


def _segment_to_segment_distance(
    a_start: tuple[float, float],
    a_end: tuple[float, float],
    b_start: tuple[float, float],
    b_end: tuple[float, float],
) -> float:
    """Shortest distance between two closed segments in the plane."""

    def cross(origin: tuple[float, float], first: tuple[float, float],
              second: tuple[float, float]) -> float:
        return ((first[0] - origin[0]) * (second[1] - origin[1])
                - (first[1] - origin[1]) * (second[0] - origin[0]))

    d1 = cross(b_start, b_end, a_start)
    d2 = cross(b_start, b_end, a_end)
    d3 = cross(a_start, a_end, b_start)
    d4 = cross(a_start, a_end, b_end)
    if ((d1 > 0.0) != (d2 > 0.0)) and ((d3 > 0.0) != (d4 > 0.0)):
        return 0.0
    return min(
        _point_to_segment_distance(a_start, b_start, b_end),
        _point_to_segment_distance(a_end, b_start, b_end),
        _point_to_segment_distance(b_start, a_start, a_end),
        _point_to_segment_distance(b_end, a_start, a_end),
    )


def _observed_wall_segments(
    geometry_model: dict[str, Any],
) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """Rebuild the observed crop-wall segments in local Odom XY from the geometry model."""
    data = geometry_model.get("data_derived")
    assumptions = geometry_model.get("assumptions")
    if not isinstance(data, dict) or not isinstance(assumptions, dict):
        raise ValueError(
            "Geometry model lacks the data-derived wall modes needed to check the entry connection."
        )
    modes = data.get("wall_modes")
    direction = assumptions.get("row_direction_deg_local_odom")
    if not isinstance(modes, list) or not modes:
        raise ValueError("Geometry model has no observed wall modes to check the entry connection against.")
    if isinstance(direction, bool) or not isinstance(direction, (int, float)) \
            or not math.isfinite(float(direction)):
        raise ValueError("Geometry model lacks a finite local row direction for wall reconstruction.")
    theta = math.radians(float(direction))
    along = (math.sin(theta), math.cos(theta))
    normal = (math.cos(theta), -math.sin(theta))
    segments: list[tuple[tuple[float, float], tuple[float, float]]] = []
    for mode in modes:
        offset = mode.get("offset_m")
        interval = mode.get("robust_observed_s_interval_m")
        if isinstance(offset, bool) or not isinstance(offset, (int, float)) \
                or not math.isfinite(float(offset)):
            raise ValueError("Observed wall mode has a non-finite normal offset.")
        if (not isinstance(interval, list) or len(interval) != 2
                or any(isinstance(value, bool) or not isinstance(value, (int, float))
                       or not math.isfinite(float(value)) for value in interval)):
            raise ValueError("Observed wall mode lacks a finite longitudinal interval.")
        low, high = float(interval[0]), float(interval[1])
        if high <= low:
            raise ValueError("Observed wall mode has an empty longitudinal interval.")
        offset_value = float(offset)
        segments.append((
            (low * along[0] + offset_value * normal[0], low * along[1] + offset_value * normal[1]),
            (high * along[0] + offset_value * normal[0], high * along[1] + offset_value * normal[1]),
        ))
    return segments


def _pose_xy_yaw(pose: dict[str, Any], label: str) -> tuple[float, float, float]:
    """Extract a finite local Odom pose from a provenance record."""
    if not isinstance(pose, dict):
        raise ValueError(f"{label} must be a local Odom pose record.")
    values = []
    for key in ("x_m", "y_m", "yaw_rad"):
        value = pose.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(float(value)):
            raise ValueError(f"{label}.{key} must be a finite number.")
        values.append(float(value))
    return values[0], values[1], values[2]


def build_entry_connection(
    recognition_pose: dict[str, Any],
    execution_pose: dict[str, Any],
    first_waypoint: dict[str, Any],
    wall_segments: list[tuple[tuple[float, float], tuple[float, float]]],
    *,
    frame_id: str,
    entry_position_tolerance_m: float,
    entry_yaw_tolerance_rad: float,
    hard_cross_track_bound_m: float,
    clearance_m: float,
    registration_transform: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Validate the connection between the recognition pose and the execution start.

    The recognition pose is where the survey bag began. The execution pose is where
    the robot actually is when the mission starts. Sharing ``frame_id=odom`` does not
    by itself prove a shared origin, so the two poses are compared explicitly. When a
    registration transform is supplied it maps the recognition pose into the execution
    frame and the residual is validated instead. Any unsafe connection raises.
    """
    if frame_id != "odom":
        raise ValueError("Entry connection requires a local Odom route frame.")
    for label, value in (
        ("entry_position_tolerance_m", entry_position_tolerance_m),
        ("entry_yaw_tolerance_rad", entry_yaw_tolerance_rad),
        ("hard_cross_track_bound_m", hard_cross_track_bound_m),
        ("clearance_m", clearance_m),
    ):
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(float(value)) or float(value) <= 0.0:
            raise ValueError(f"{label} must be a positive finite number.")
    if entry_position_tolerance_m > hard_cross_track_bound_m:
        raise ValueError("Entry position tolerance must not exceed the hard cross-track bound.")
    if not wall_segments:
        raise ValueError("Entry connection requires observed crop-wall segments to check clearance.")

    recognition_x, recognition_y, recognition_yaw = _pose_xy_yaw(recognition_pose, "recognition_pose")
    execution_x, execution_y, execution_yaw = _pose_xy_yaw(execution_pose, "execution_pose")
    waypoint_x, waypoint_y, waypoint_yaw = _pose_xy_yaw(first_waypoint, "first_waypoint")

    recognition_in_execution_frame = None
    if registration_transform is not None:
        transform_x, transform_y, transform_yaw = _pose_xy_yaw(
            registration_transform, "registration_transform"
        )
        cos_yaw, sin_yaw = math.cos(transform_yaw), math.sin(transform_yaw)
        mapped_x = transform_x + cos_yaw * recognition_x - sin_yaw * recognition_y
        mapped_y = transform_y + sin_yaw * recognition_x + cos_yaw * recognition_y
        mapped_yaw = _wrap_angle(recognition_yaw + transform_yaw)
        recognition_in_execution_frame = {"x_m": mapped_x, "y_m": mapped_y, "yaw_rad": mapped_yaw}
        residual_xy = math.dist((mapped_x, mapped_y), (execution_x, execution_y))
        residual_yaw = abs(_wrap_angle(mapped_yaw - execution_yaw))
        origin_identity_method = "registration_transform"
    else:
        residual_xy = math.dist((recognition_x, recognition_y), (execution_x, execution_y))
        residual_yaw = abs(_wrap_angle(recognition_yaw - execution_yaw))
        origin_identity_method = "gazebo_same_simulation_odom_pose_agreement"

    origin_identity_verified = (
        residual_xy <= entry_position_tolerance_m
        and residual_yaw <= entry_yaw_tolerance_rad
    )
    connection_distance = math.dist((execution_x, execution_y), (waypoint_x, waypoint_y))
    connection_wall_clearance = min(
        _segment_to_segment_distance(
            (execution_x, execution_y), (waypoint_x, waypoint_y), wall_start, wall_end
        )
        for wall_start, wall_end in wall_segments
    )

    record = {
        "frame_id": "odom",
        "same_frame": True,
        "origin_identity_verified": origin_identity_verified,
        "origin_identity_method": origin_identity_method,
        "registration_transform": (
            None if registration_transform is None else {
                "x_m": float(registration_transform["x_m"]),
                "y_m": float(registration_transform["y_m"]),
                "yaw_rad": float(registration_transform["yaw_rad"]),
            }
        ),
        "recognition_pose_odom": {
            "source": "survey_bag_initial_odom",
            "x_m": recognition_x,
            "y_m": recognition_y,
            "yaw_rad": recognition_yaw,
        },
        "execution_pose_odom": {
            "source": (
                "fresh_no_command_preflight"
                if execution_pose is not recognition_pose
                else "survey_bag_initial_odom"
            ),
            "x_m": execution_x,
            "y_m": execution_y,
            "yaw_rad": execution_yaw,
        },
        "recognition_in_execution_frame_odom": recognition_in_execution_frame,
        "frame_identity_residual_xy_m": residual_xy,
        "frame_identity_residual_yaw_rad": residual_yaw,
        "first_waypoint_odom": {
            "sequence": first_waypoint.get("sequence"),
            "x_m": waypoint_x,
            "y_m": waypoint_y,
            "yaw_rad": waypoint_yaw,
        },
        "connection_distance_m": connection_distance,
        "connection_wall_clearance_m": connection_wall_clearance,
        "clearance_required_m": float(clearance_m),
        "entry_position_tolerance_m": float(entry_position_tolerance_m),
        "entry_yaw_tolerance_rad": float(entry_yaw_tolerance_rad),
        "hard_cross_track_bound_m": float(hard_cross_track_bound_m),
        "accepted": True,
    }

    if not origin_identity_verified:
        raise ValueError(
            f"Recognition and execution poses disagree by {residual_xy:.4f} m / "
            f"{residual_yaw:.4f} rad, beyond the configured entry tolerance; "
            "the shared Odom origin cannot be verified."
        )
    if connection_distance > entry_position_tolerance_m:
        raise ValueError(
            f"Execution pose is {connection_distance:.4f} m from the first route waypoint, "
            "beyond the configured entry position tolerance."
        )
    if connection_distance > hard_cross_track_bound_m:
        raise ValueError(
            f"Execution pose is {connection_distance:.4f} m from the first route waypoint, "
            "beyond the hard cross-track bound."
        )
    if connection_wall_clearance + 1e-6 < clearance_m:
        raise ValueError(
            f"Entry connection passes {connection_wall_clearance:.4f} m from an observed crop wall, "
            f"below the configured {clearance_m:.4f} m clearance."
        )
    return record


def build_execution_mission(
    route_data: dict[str, Any],
    geometry_model: dict[str, Any],
    config: dict[str, Any],
    *,
    preflight: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Export the checked local-metric planner route to the controller contract."""
    if route_data.get("frame_id") != "odom" or route_data.get("row_count") != 2:
        raise ValueError("The nominal execution contract requires two local-odom lanes.")
    if route_data.get("status") != "provisional_entry_inclusive_route_not_execution_authorized":
        raise ValueError("Planner route is not a provisional entry-inclusive route.")
    gate_data = route_data.get("initial_entry_corridor")
    if not isinstance(gate_data, dict):
        raise ValueError("Planner route lacks an initial-entry corridor check.")
    if route_data.get("working_route_within_planner_envelope") is not True:
        raise ValueError("Planner route is outside its configured field envelope.")
    wall_clearances = route_data.get("wall_clearances_m")
    clearance = float(config["planner"]["clearance_m"])
    if not isinstance(wall_clearances, list) or not wall_clearances or any(
        isinstance(value, bool) or not isinstance(value, (int, float))
        or not math.isfinite(float(value)) or float(value) + 1e-6 < clearance
        for value in wall_clearances
    ):
        raise ValueError("Planner route failed the measured crop-wall clearance gate.")
    if gate_data.get("from_measured_bag_pose_to_open_headland_approach") is not True:
        raise ValueError("Planner route lacks a measured entry-to-headland corridor check.")
    station_limit = route_data.get("initial_entry_station_limit_s_m")
    if not isinstance(station_limit, (int, float)) or not math.isfinite(float(station_limit)):
        raise ValueError("Route is missing its configured initial-entry station limit.")
    if gate_data.get("maximum_station_s_m", math.inf) > float(station_limit) + 1e-6:
        raise ValueError("Entry corridor advances beyond its configured headland station limit.")
    execution_config = config["execution"]
    if execution_config.get("open_headland_assumed_clear") is not True:
        raise ValueError("Simulation config must explicitly declare the prepared open headland.")
    limits = dict(execution_config["controller"])
    if limits.get("rotation_anchor_policy") != "runtime_midpoint":
        raise ValueError("Nominal pipeline requires current-run midpoint rotation anchoring.")
    position_tolerance = float(limits["position_tolerance_m"])
    hard_bound = float(limits["hard_cross_track_bound_m"])
    entry_config = execution_config["preflight"]
    entry_position_tolerance = float(entry_config["entry_position_tolerance_m"])
    entry_yaw_tolerance = float(entry_config["entry_yaw_tolerance_rad"])
    if not (0 < position_tolerance <= hard_bound and 0 < entry_position_tolerance <= hard_bound):
        raise ValueError("Position tolerances must be positive and within the hard cross-track bound.")

    bag_entry = geometry_model.get("planner_request_assumptions", {}).get(
        "initial_odom_pose_measured_from_bag"
    )
    if not isinstance(bag_entry, dict):
        raise ValueError("Mission export requires measured survey-bag Odom entry pose provenance.")
    live_entry = None
    if preflight is not None:
        if preflight.get("status") != "PASS" or not all(preflight.get("gates", {}).values()):
            raise ValueError("Fresh no-command Gazebo preflight did not pass all gates.")
        live_entry = preflight.get("median_live_pose_odom")
        if not isinstance(live_entry, dict):
            raise ValueError("Preflight PASS is missing its median live Odom pose.")
        for gate in ("odom_frames_are_odom_to_base_link", "odom_to_base_link_tf_available"):
            if preflight.get("gates", {}).get(gate) is not True:
                raise ValueError(
                    f"Preflight gate {gate} must pass before the Odom origin can be trusted."
                )
    execution_pose = live_entry or bag_entry

    waypoints = route_data.get("waypoints")
    if not isinstance(waypoints, list) or len(waypoints) < 2:
        raise ValueError("Planner route requires at least two waypoints.")
    if any(item.get("action") not in {"drive", "rotate"} for item in waypoints):
        raise ValueError("Planner waypoints contain an unsupported action.")

    registration_transform = execution_config.get("registration_transform")
    if registration_transform is not None and not isinstance(registration_transform, dict):
        raise ValueError("Configured registration_transform must be an object when present.")
    entry_connection = build_entry_connection(
        bag_entry,
        execution_pose,
        waypoints[0],
        _observed_wall_segments(geometry_model),
        frame_id=str(route_data.get("frame_id")),
        entry_position_tolerance_m=entry_position_tolerance,
        entry_yaw_tolerance_rad=entry_yaw_tolerance,
        hard_cross_track_bound_m=hard_bound,
        clearance_m=clearance,
        registration_transform=registration_transform,
    )
    previous_xy = (float(execution_pose["x_m"]), float(execution_pose["y_m"]))
    previous_sequence = None
    for index, waypoint in enumerate(waypoints):
        sequence = waypoint.get("sequence")
        if type(sequence) is not int or (previous_sequence is not None and sequence != previous_sequence + 1):
            raise ValueError("Planner waypoint sequence must be contiguous integers.")
        point_xy = (float(waypoint["x_m"]), float(waypoint["y_m"]))
        leg_length = math.dist(previous_xy, point_xy)
        # The first leg is the validated entry connection from the live execution pose
        # to the frozen route, so it is bounded by the entry tolerance. Every later leg
        # keeps the arrival tolerance.
        leg_tolerance = entry_position_tolerance if index == 0 else position_tolerance
        if waypoint["action"] == "rotate" and leg_length > leg_tolerance:
            raise ValueError("Rotate waypoints must remain within the configured position tolerance.")
        if waypoint["action"] == "drive" and leg_length <= leg_tolerance:
            raise ValueError("Drive waypoints must contain measurable translation.")
        previous_xy = point_xy
        previous_sequence = sequence
    allowed_provenance = {"detected", "inferred", "configured"}
    provenance = geometry_model.get("parameter_provenance")
    if not isinstance(provenance, dict) or not provenance:
        raise ValueError("Geometry model must identify detected, inferred and configured parameters.")
    if any(item.get("status") not in allowed_provenance for item in provenance.values()):
        raise ValueError("Geometry model contains an unclassified parameter.")

    route_length = math.dist(
        (float(execution_pose["x_m"]), float(execution_pose["y_m"])),
        (float(waypoints[0]["x_m"]), float(waypoints[0]["y_m"])),
    )
    for first, second in zip(waypoints, waypoints[1:]):
        route_length += math.dist(
            (float(first["x_m"]), float(first["y_m"])),
            (float(second["x_m"]), float(second["y_m"])),
        )
    truth_context = bool(
        geometry_model.get("planner_request_assumptions", {}).get(
            "axis_assumption_informed_by_prior_ground_truth_context", False
        )
    )
    mission = {
        "task_id": config["experiment"]["task_id"],
        "classification": "configured-axis local-metric pilot; isolated Gazebo only",
        "status": "provisional_simulation_only" if live_entry else "provisional_candidate_not_execution_authorized",
        "frame_id": "odom",
        "units": {"position": "m", "yaw": "rad"},
        "row_count": 2,
        "waypoints": waypoints,
        "route_length_m": route_length,
        "rotation_anchor_policy": "runtime_midpoint",
        "entry_gate": {
            "open_headland_verified": bool(live_entry),
            "open_headland_assumption": "configured prepared Gazebo scenario",
            "verification_scope": (
                "Configured prepared open headland, measured survey-entry approach station, "
                "and planner clearance checks against all observed crop-wall segments. Fresh "
                "no-command Odom/clock checks are added before execution."
            ),
            "position_tolerance_m": entry_position_tolerance,
            "yaw_tolerance_rad": entry_yaw_tolerance,
            "reference_pose_odom": {
                "source": "fresh_no_command_preflight" if live_entry else "survey_bag_initial_odom",
                "x_m": float(execution_pose["x_m"]),
                "y_m": float(execution_pose["y_m"]),
                "yaw_rad": float(execution_pose["yaw_rad"]),
            },
            "recognition_reference_pose_odom": {
                "source": "survey_bag_initial_odom",
                "x_m": float(bag_entry["x_m"]),
                "y_m": float(bag_entry["y_m"]),
                "yaw_rad": float(bag_entry["yaw_rad"]),
            },
            "entry_connection": entry_connection,
        },
        "execution_limits": limits,
        "acceptance": {
            "all_waypoints_must_be_reached_once_in_order": True,
            "mission_complete_event_required": True,
            "settled_stop_required": True,
            "maximum_waypoint_position_error_m": position_tolerance,
            "maximum_waypoint_heading_error_rad": float(limits["heading_tolerance_rad"]),
            "hard_cross_track_bound_m": hard_bound,
            "collision_contact_status": "not measured; no contact sensor is in the recorded graph",
        },
        "parameter_provenance": provenance,
        "source": geometry_model["source"],
        "geometry_status": {
            "row_start_and_spacing_data_derived": True,
            "row_axis_configured": True,
            "axis_informed_by_prior_truth_context": truth_context,
            "ground_truth_used_as_reconstruction_or_planner_input": False,
            "turn_adjustments_from_previous_execution_used": False,
        },
        "planner_validation": {
            "minimum_observed_wall_clearance_m": min(float(value) for value in wall_clearances),
            "working_route_within_planner_envelope": route_data.get("working_route_within_planner_envelope"),
            "entry_corridor": gate_data,
        },
        "known_limitations": [
            "The configured axis is not inferred by the nominal pilot estimator.",
            "The standard reconstruction reports orientation-family/model ambiguity outside this scoped pilot.",
            "Only a configured two-lane pilot is currently emitted by the mission controller contract.",
            "Dynamic collision/contact is not measured by this simulator graph.",
        ],
    }
    if live_entry:
        mission["entry_gate"]["preflight_status"] = preflight["status"]
        mission["entry_gate"]["preflight_output"] = preflight.get("output")
    return mission


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write_json_new(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        raise FileExistsError(f"Refusing to overwrite pipeline artifact: {path}")
    path.write_text(json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")


def _db3_for_bag(path: Path) -> Path:
    resolved = path.expanduser().resolve(strict=True)
    if resolved.is_file():
        if resolved.suffix != ".db3":
            raise ValueError(f"Expected a rosbag directory or SQLite .db3 file: {resolved}")
        return resolved
    candidates = sorted(resolved.glob("*.db3"))
    if len(candidates) != 1:
        raise ValueError(f"Expected exactly one .db3 file in {resolved}, found {len(candidates)}.")
    return candidates[0]


def _topic_environment(env: dict[str, str], topics: dict[str, str]) -> None:
    mapping = {
        "rgb": "GEOZIGZAG_TOPIC_RGB",
        "depth": "GEOZIGZAG_TOPIC_DEPTH",
        "rgb_info": "GEOZIGZAG_TOPIC_RGB_INFO",
        "depth_info": "GEOZIGZAG_TOPIC_DEPTH_INFO",
        "odom": "GEOZIGZAG_TOPIC_ODOM",
        "tf": "GEOZIGZAG_TOPIC_TF",
        "tf_static": "GEOZIGZAG_TOPIC_TF_STATIC",
        "clock": "GEOZIGZAG_TOPIC_CLOCK",
        "cmd_vel": "GEOZIGZAG_TOPIC_CMD_VEL",
        "mission_events": "GEOZIGZAG_TOPIC_MISSION_EVENTS",
        "imu": "GEOZIGZAG_TOPIC_IMU",
    }
    for key, name in mapping.items():
        if key in topics:
            env[name] = str(topics[key])


def _overlay_command(command: list[str], overlay_setup: Path | None) -> list[str]:
    command = [str(value) for value in command]
    if overlay_setup is None:
        return command
    if not overlay_setup.is_file():
        raise FileNotFoundError(f"ROS overlay setup file is missing: {overlay_setup}")
    script = f"source {shlex.quote(str(overlay_setup))} && exec {shlex.join(command)}"
    return ["bash", "--noprofile", "--norc", "-c", script]


def _log_tail(path: Path, lines: int = 30) -> str:
    try:
        return "\n".join(path.read_text(encoding="utf-8", errors="replace").splitlines()[-lines:])
    except OSError:
        return "<log unavailable>"


def _run_logged(
    command: list[str],
    log_path: Path,
    *,
    env: dict[str, str],
    cwd: Path,
    overlay_setup: Path | None = None,
    timeout_s: float | None = None,
) -> subprocess.CompletedProcess:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    wrapped = _overlay_command(command, overlay_setup)
    with log_path.open("x", encoding="utf-8") as log:
        result = subprocess.run(
            wrapped,
            cwd=cwd,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            timeout=timeout_s,
            check=False,
        )
    if result.returncode:
        raise RuntimeError(
            f"Command failed ({result.returncode}): {shlex.join(command)}\n"
            f"Last log lines:\n{_log_tail(log_path)}"
        )
    return result


def _start_logged(
    command: list[str],
    log_path: Path,
    *,
    env: dict[str, str],
    cwd: Path,
    overlay_setup: Path,
) -> tuple[subprocess.Popen, Any]:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    wrapped = _overlay_command(command, overlay_setup)
    log = log_path.open("x", encoding="utf-8")
    process = subprocess.Popen(
        wrapped,
        cwd=cwd,
        env=env,
        stdin=subprocess.DEVNULL,
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        text=True,
    )
    return process, log


def _stop_process(process: subprocess.Popen | None, log: Any | None, *, timeout_s: float = 15.0) -> None:
    if process is not None and process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=timeout_s)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5.0)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    if process.poll() is None:
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                        process.wait(timeout=5.0)
    if log is not None:
        log.close()


def _run_capture(command: list[str], *, env: dict[str, str], cwd: Path,
                 overlay_setup: Path | None = None, timeout_s: float = 10.0) -> subprocess.CompletedProcess[str]:
    wrapped = _overlay_command(command, overlay_setup)
    return subprocess.run(
        wrapped, cwd=cwd, env=env, text=True, capture_output=True,
        timeout=timeout_s, check=False,
    )


def _ros_nodes(root: Path, env: dict[str, str], overlay_setup: Path | None) -> list[str]:
    result = _run_capture(["ros2", "node", "list"], env=env, cwd=root,
                          overlay_setup=overlay_setup, timeout_s=10.0)
    if result.returncode:
        raise RuntimeError(f"Unable to inspect ROS graph: {result.stderr.strip()}")
    return sorted(line.strip() for line in result.stdout.splitlines() if line.strip().startswith("/"))


def _assert_loopback_port_free(uri: str) -> tuple[str, int]:
    parsed = urlsplit(uri)
    if parsed.scheme != "http" or parsed.hostname != "127.0.0.1" or parsed.port is None:
        raise ValueError("Gazebo master must use HTTP on an explicit 127.0.0.1 port.")
    try:
        with socket.create_connection((parsed.hostname, parsed.port), timeout=0.25):
            raise RuntimeError(f"Configured Gazebo port is already in use: {uri}")
    except ConnectionRefusedError:
        pass
    except TimeoutError:
        raise RuntimeError(f"Unable to verify that Gazebo port is free: {uri}")
    return parsed.hostname, parsed.port


def _wait_for_gazebo(
    process: subprocess.Popen,
    *,
    uri: str,
    expected_robot_fqn: str,
    root: Path,
    env: dict[str, str],
    overlay_setup: Path,
    timeout_s: float,
) -> list[str]:
    host, port = urlsplit(uri).hostname, urlsplit(uri).port
    deadline = time.monotonic() + timeout_s
    last_nodes: list[str] = []
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"Gazebo launch exited early with code {process.returncode}.")
        try:
            with socket.create_connection((host, port), timeout=0.25):
                last_nodes = _ros_nodes(root, env, overlay_setup)
                if expected_robot_fqn in last_nodes:
                    return last_nodes
        except (ConnectionRefusedError, TimeoutError, OSError):
            pass
        time.sleep(1.0)
    raise TimeoutError(
        f"Gazebo did not expose {expected_robot_fqn} within {timeout_s:.1f} s; "
        f"last ROS nodes: {last_nodes}."
    )


def _wait_for_node(
    process: subprocess.Popen,
    *,
    expected_fqn: str,
    root: Path,
    env: dict[str, str],
    overlay_setup: Path,
    timeout_s: float,
) -> list[str]:
    deadline = time.monotonic() + timeout_s
    last_nodes: list[str] = []
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"ROS recorder exited early with code {process.returncode}.")
        try:
            last_nodes = _ros_nodes(root, env, overlay_setup)
        except (OSError, RuntimeError, subprocess.TimeoutExpired):
            last_nodes = []
        if expected_fqn in last_nodes:
            return last_nodes
        time.sleep(0.5)
    raise TimeoutError(f"ROS recorder {expected_fqn} did not start; last ROS nodes: {last_nodes}.")


def _run_interactive_controller(
    command: list[str],
    log_path: Path,
    *,
    env: dict[str, str],
    cwd: Path,
    overlay_setup: Path,
) -> int:
    if not sys.stdin.isatty():
        raise RuntimeError("Gazebo execution requires a TTY for the controller's explicit ARM handshake.")
    wrapped = _overlay_command(command, overlay_setup)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("x", encoding="utf-8") as log:
        process = subprocess.Popen(
            wrapped,
            cwd=cwd,
            env=env,
            stdin=None,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        assert process.stdout is not None
        for line in process.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            log.write(line)
            log.flush()
        return process.wait()


def _execute_gazebo(
    *,
    root: Path,
    run_dir: Path,
    config: dict[str, Any],
    env: dict[str, str],
    route_data: dict[str, Any],
    geometry_model: dict[str, Any],
    stages: dict[str, Any],
) -> dict[str, Any]:
    execution = config["execution"]
    preflight_config = execution["preflight"]
    controller_config = execution["controller"]
    topics = config["topics"]
    namespace = str(execution.get("namespace", "wildboar_sim")).strip("/")
    if not namespace:
        raise ValueError("Gazebo robot namespace must be non-empty.")
    if not sys.stdin.isatty():
        raise RuntimeError("Use a terminal for --execute; the controller requires its explicit ARM handshake.")

    master_uri = str(execution["gazebo_master_uri"])
    host, port = _assert_loopback_port_free(master_uri)
    expected_robot_fqn = f"/{namespace}/differential_drive"
    existing_nodes = _ros_nodes(root, env, None)
    if existing_nodes:
        raise RuntimeError(
            f"ROS domain {env['ROS_DOMAIN_ID']} is not isolated; existing nodes: {existing_nodes}."
        )

    ros_build = run_dir / "ros_build"
    ros_install = run_dir / "ros_install"
    ros_logs = run_dir / "logs" / "colcon"
    print("[phase2] Building the Gazebo overlay in the run artifact directory.", flush=True)
    build = _run_logged(
        [
            "colcon", "--log-base", str(ros_logs), "build",
            "--base-paths", str(root / "ros2" / "geozigzag_gazebo"),
            "--packages-select", "geozigzag_gazebo",
            "--build-base", str(ros_build), "--install-base", str(ros_install),
            "--merge-install",
        ],
        run_dir / "logs" / "colcon_build.log",
        env=env,
        cwd=root / "ros2",
        timeout_s=600.0,
    )
    overlay_setup = ros_install / "local_setup.bash"
    if not overlay_setup.is_file():
        raise FileNotFoundError(f"Colcon did not produce the expected overlay: {overlay_setup}")
    stages["ros_build"] = {"status": "PASS", "return_code": build.returncode,
                           "install": str(ros_install)}

    share_dir = ros_install / "share" / "geozigzag_gazebo"
    scenario_arg = Path(str(execution["scenario"]))
    if not scenario_arg.is_absolute():
        scenario_arg = share_dir / "config" / "scenarios" / scenario_arg
    mapping_arg = Path(str(execution["mapping"]))
    if not mapping_arg.is_absolute():
        mapping_arg = share_dir / "config" / "mappings" / mapping_arg
    for required in (scenario_arg, mapping_arg):
        if not required.is_file():
            raise FileNotFoundError(f"Configured Gazebo asset does not exist: {required}")

    simulator_output = run_dir / "simulator_output"
    if simulator_output.exists():
        raise FileExistsError(f"Refusing to overwrite simulator output: {simulator_output}")
    simulator_output.mkdir(parents=True)
    launch_command = [
        "ros2", "launch", "geozigzag_gazebo", "phase2.launch.py",
        f"scenario:={scenario_arg}", f"mapping:={mapping_arg}",
        f"output_dir:={simulator_output}",
        f"ros_domain_id:={env['ROS_DOMAIN_ID']}", f"namespace:={namespace}",
        f"gui:={str(bool(execution.get('gui', False))).lower()}",
        f"rviz:={str(bool(execution.get('rviz', False))).lower()}",
        f"teleop:={str(bool(execution.get('teleop', False))).lower()}",
        "record:=false",
        f"camera_sensors:={str(bool(execution.get('camera_sensors', False))).lower()}",
        f"initial_x_m:={float(execution['initial_x_m'])}",
        f"initial_y_m:={float(execution['initial_y_m'])}",
        f"initial_yaw_deg:={float(execution['initial_yaw_deg'])}",
    ]
    simulator_proc: subprocess.Popen | None = None
    simulator_log = None
    recorder_proc: subprocess.Popen | None = None
    recorder_log = None
    controller_exit = None
    mission_path = run_dir / "planning" / "mission.json"
    bag_path = run_dir / "execution" / "rosbag" / "phase2_execution"
    recorder_name = str(execution.get("recorder_node_name", "phase2_bag_recorder"))
    if "/" in recorder_name or not recorder_name:
        raise ValueError("recorder_node_name must be a simple ROS node name.")
    recorder_fqn = f"/{recorder_name}"
    bag_db3 = None
    evaluation: dict[str, Any] = {}
    try:
        sim_env = dict(env)
        sim_env["GAZEBO_MASTER_URI"] = master_uri
        sim_env["ROS_MASTER_URI"] = master_uri
        simulator_proc, simulator_log = _start_logged(
            launch_command,
            run_dir / "logs" / "gazebo_launch.log",
            env=sim_env,
            cwd=root,
            overlay_setup=overlay_setup,
        )
        nodes_after_start = _wait_for_gazebo(
            simulator_proc,
            uri=master_uri,
            expected_robot_fqn=expected_robot_fqn,
            root=root,
            env=sim_env,
            overlay_setup=overlay_setup,
            timeout_s=float(execution.get("startup_timeout_s", 45.0)),
        )
        stages["gazebo_startup"] = {
            "status": "PASS", "master_uri": master_uri,
            "expected_robot_fqn": expected_robot_fqn,
            "observed_ros_nodes": nodes_after_start,
        }

        record_topics = [
            topics["clock"], topics["tf"], topics["tf_static"], topics["odom"],
            topics["cmd_vel"], topics["mission_events"], topics["imu"],
        ]
        bag_path.parent.mkdir(parents=True, exist_ok=True)
        if bag_path.exists():
            raise FileExistsError(f"Refusing to overwrite rosbag output: {bag_path}")
        recorder_command = [
            "ros2", "bag", "record", "--node-name", recorder_name,
            "-o", str(bag_path), *record_topics,
        ]
        recorder_proc, recorder_log = _start_logged(
            recorder_command,
            run_dir / "logs" / "rosbag_record.log",
            env=sim_env,
            cwd=root,
            overlay_setup=overlay_setup,
        )
        nodes_after_recorder = _wait_for_node(
            recorder_proc,
            expected_fqn=recorder_fqn,
            root=root,
            env=sim_env,
            overlay_setup=overlay_setup,
            timeout_s=float(execution.get("recorder_start_timeout_s", 10.0)),
        )
        stages["rosbag_recorder"] = {
            "status": "PASS", "node_fqn": recorder_fqn,
            "topics": record_topics, "observed_ros_nodes": nodes_after_recorder,
        }

        bag_entry = geometry_model["planner_request_assumptions"]["initial_odom_pose_measured_from_bag"]
        preflight_path = run_dir / "preflight" / "live_preflight.json"
        preflight_path.parent.mkdir(parents=True, exist_ok=True)
        preflight_command = [
            sys.executable, str(root / "scripts" / "phase2" / "preflight_no_command.py"),
            "--output", str(preflight_path),
            "--bag-entry-x-m", str(bag_entry["x_m"]),
            "--bag-entry-y-m", str(bag_entry["y_m"]),
            "--bag-entry-yaw-rad", str(bag_entry["yaw_rad"]),
            "--odom-topic", str(topics["odom"]), "--clock-topic", str(topics["clock"]),
            "--cmd-topic", str(topics["cmd_vel"]),
            "--expected-recorder-fqn", recorder_fqn,
            "--recorder-liveness-topic", str(topics["odom"]),
            "--wall-timeout-s", str(preflight_config["wall_timeout_s"]),
            "--minimum-odom-samples", str(preflight_config["minimum_odom_samples"]),
            "--minimum-clock-span-s", str(preflight_config["minimum_clock_span_s"]),
            "--maximum-position-drift-m", str(preflight_config["maximum_quiet_position_drift_m"]),
            "--maximum-yaw-drift-rad", str(preflight_config["maximum_quiet_yaw_drift_rad"]),
            "--maximum-entry-error-m", str(preflight_config["entry_position_tolerance_m"]),
        ]
        print("[phase2] Running the no-command Odom, clock, TF, and graph preflight.", flush=True)
        _run_logged(
            preflight_command,
            run_dir / "logs" / "preflight.log",
            env=sim_env,
            cwd=root,
            overlay_setup=overlay_setup,
            timeout_s=float(preflight_config["wall_timeout_s"]) + 10.0,
        )
        preflight = json.loads(preflight_path.read_text(encoding="utf-8"))
        if preflight.get("status") != "PASS" or not all(preflight.get("gates", {}).values()):
            raise RuntimeError("No-command preflight failed; mission execution remains disarmed.")
        stages["preflight"] = {
            "status": "PASS", "output": str(preflight_path),
            "gates": preflight["gates"],
        }

        mission = build_execution_mission(route_data, geometry_model, config, preflight=preflight)
        write_json_new(mission_path, mission)
        mission_sha = sha256_file(mission_path)
        event_path = run_dir / "execution" / "events.jsonl"
        controller_env = dict(sim_env)
        controller_env["GEOZIGZAG_ARTIFACT_ROOT"] = str(run_dir.resolve())
        controller_env["GEOZIGZAG_EXPECTED_ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
        controller_env["GEOZIGZAG_EXPECTED_ROS_LOCALHOST_ONLY"] = "1"
        controller_env["GEOZIGZAG_EXPECTED_GAZEBO_MASTER_URI"] = master_uri
        controller_env["GEOZIGZAG_RECORDER_FQN"] = recorder_fqn
        controller_env["GEOZIGZAG_DIFFERENTIAL_DRIVE_FQN"] = expected_robot_fqn
        controller_command = [
            sys.executable, str(root / "scripts" / "phase2" / "mission_controller.py"),
            "--mission", str(mission_path), "--expected-sha256", mission_sha,
            "--events-jsonl", str(event_path),
            "--expected-recorder-fqn", recorder_fqn,
        ]
        print(
            "[phase2] Mission, hash, recorder, and no-command gates are ready. "
            "The controller now requires the exact fresh ARM code before motion.",
            flush=True,
        )
        controller_exit = _run_interactive_controller(
            controller_command,
            run_dir / "logs" / "mission_controller.log",
            env=controller_env,
            cwd=root,
            overlay_setup=overlay_setup,
        )
        stages["mission_execution"] = {
            "status": "PASS" if controller_exit == 0 else "ABORTED_OR_FAILED",
            "controller_exit_code": controller_exit,
            "mission": str(mission_path), "mission_sha256": mission_sha,
            "events": str(event_path),
        }
        time.sleep(float(execution.get("post_mission_record_s", 2.1)))
    finally:
        _stop_process(recorder_proc, recorder_log)
        _stop_process(simulator_proc, simulator_log)

    if bag_path.exists():
        bag_db3 = _db3_for_bag(bag_path)
        analysis_root = run_dir / "analysis"
        analysis_root.mkdir(parents=True, exist_ok=True)
        bag_validation_path = analysis_root / "bag_validation.json"
        validator_env = dict(env)
        validator_command = [
            sys.executable, str(root / "scripts" / "phase2" / "validate_execution_bag.py"),
            "--bag", str(bag_path), "--db3", str(bag_db3),
            "--output-json", str(bag_validation_path),
        ]
        _run_logged(
            validator_command,
            run_dir / "logs" / "bag_validation.log",
            env=validator_env,
            cwd=root,
            overlay_setup=overlay_setup,
            timeout_s=180.0,
        )
        validation = json.loads(bag_validation_path.read_text(encoding="utf-8"))
        stages["bag_validation"] = {
            "status": "PASS" if (
                validation.get("sqlite_integrity_check") == "ok"
                and validation.get("required_topics_present") is True
                and validation.get("required_odom_tf_pair_present") is True
                and validation.get("clock", {}).get("strictly_monotonic") is True
                and validation.get("odom", {}).get("header_strictly_monotonic") is True
            ) else "FAIL",
            "output": str(bag_validation_path),
            "db3_sha256": validation.get("db3_sha256"),
        }
        if mission_path.exists():
            metrics_dir = analysis_root / "route_comparison"
            analysis_command = [
                sys.executable, str(root / "scripts" / "phase2" / "analyze_execution.py"),
                "--mission", str(mission_path), "--bag", str(bag_path),
                "--out", str(metrics_dir),
                "--clock-topic", str(topics["clock"]),
                "--odom-topic", str(topics["odom"]),
                "--cmd-topic", str(topics["cmd_vel"]),
                "--events-topic", str(topics["mission_events"]),
                "--max-speed-mps", str(controller_config["max_linear_speed_mps"]),
                "--coverage-tolerance-m", str(controller_config["position_tolerance_m"]),
            ]
            _run_logged(
                analysis_command,
                run_dir / "logs" / "route_analysis.log",
                env=validator_env,
                cwd=root,
                overlay_setup=overlay_setup,
                timeout_s=240.0,
            )
            metrics_path = metrics_dir / "metrics.json"
            metrics = json.loads(metrics_path.read_text(encoding="utf-8"))
            waypoints_pass = metrics.get("waypoint_arrivals", {}).get("complete_ordered_arrival_stream") is True
            complete_pass = (
                metrics.get("mission_complete", {}).get("status") == "observed"
                and metrics.get("mission_complete", {}).get("event_count") == 1
            )
            stop_pass = metrics.get("stop_evidence", {}).get("controller_status") == "settled_stop_verified"
            max_waypoint_error = metrics.get("waypoint_arrival_position_error_raw_m", {}).get("max")
            position_pass = (
                isinstance(max_waypoint_error, (int, float))
                and max_waypoint_error <= float(controller_config["position_tolerance_m"]) + 1e-9
            )
            evaluation = {
                "status": "PASS" if (
                    stages["bag_validation"]["status"] == "PASS"
                    and controller_exit == 0 and waypoints_pass and complete_pass and stop_pass and position_pass
                ) else "FAIL",
                "metrics": str(metrics_path),
                "waypoints_complete_in_order": waypoints_pass,
                "mission_complete_event": complete_pass,
                "controller_settled_stop": stop_pass,
                "waypoint_position_tolerance": {
                    "maximum_error_m": max_waypoint_error,
                    "limit_m": float(controller_config["position_tolerance_m"]),
                    "pass": position_pass,
                },
                "collision_contact": metrics.get("collision_contact_status"),
            }
            stages["route_evaluation"] = evaluation
    return {
        "controller_exit_code": controller_exit,
        "bag": str(bag_path) if bag_path.exists() else None,
        "bag_db3": str(bag_db3) if bag_db3 else None,
        "evaluation": evaluation,
        "mission": str(mission_path) if mission_path.exists() else None,
    }


def _reconstruction_environment(env: dict[str, str], config: dict[str, Any]) -> None:
    """Propagate optional reconstruction/segmentation settings to the RGB-D adapter."""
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


def _run_field_survey_stages(
    *,
    run_dir: Path,
    source_bag: Path,
    source_db3_sha256: str | None,
    config: dict[str, Any],
    frame_data: dict[str, Any],
    reconstruction_dir: Path,
    stages: dict[str, Any],
) -> str:
    """Run odometry comparison, data-driven GeoZigZag planning, and visualizations."""
    from .phase2_field_planner import estimate_field_and_plan
    from .phase2_field_report import generate_field_evaluation_report
    from .phase2_odom_compare import compare_odometry_streams, render_odometry_comparison_plot
    from .phase2_visualization import render_sample_rgbd_panels, render_topdown_reconstruction

    topics = config.get("topics", {})
    odom_dir = run_dir / "odometry"
    odom_dir.mkdir(parents=True, exist_ok=True)
    odom_report, odom_series = compare_odometry_streams(
        source_bag,
        primary_topic=str(topics.get("odom", "/wildboar2/odom")),
        wheel_topic=str(topics.get("wheel_odom", "/wildboar2/wheel/odometry")),
        zed_topic=str(topics.get("zed_odom", "/wildboar2/zed/odom")),
        tf_topic=str(topics.get("tf", "/tf")),
        tf_static_topic=str(topics.get("tf_static", "/tf_static")),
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

    primary_raw_poses = odom_series["raw_streams"].get(str(topics.get("odom", "/wildboar2/odom")), [])
    obs_jsonl = reconstruction_dir / "observations.jsonl"
    field_result = estimate_field_and_plan(
        frame_data,
        config=config,
        observations_jsonl=obs_jsonl,
        odom_poses=primary_raw_poses,
    )

    planning_dir = run_dir / "planning"
    planning_dir.mkdir(parents=True, exist_ok=True)
    if field_result["status"] == "PLANNED":
        geom_path = planning_dir / "field_geometry.json"
        req_path = planning_dir / "planner_request.json"
        resp_path = planning_dir / "planner_response.json"
        mission_path = planning_dir / "mission_candidate.json"
        write_json_new(geom_path, field_result["geometry_model"])
        write_json_new(req_path, field_result["planner_request"])
        write_json_new(resp_path, field_result["planner_response"])
        write_json_new(mission_path, field_result["mission_candidate"])
        stages["planner"] = {
            "status": "PASS",
            "field_geometry": str(geom_path),
            "planner_request": str(req_path),
            "planner_response": str(resp_path),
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
        stages["planner"] = {
            "status": "ABSTAINED",
            "abstention_status": field_result["status"],
            "reason": field_result.get("reason"),
            "report": str(abstain_path),
        }
        stages["mission_export"] = {
            "status": "ABSTAINED",
            "execution_authorized": False,
        }
        final_status = str(field_result["status"])

    viz_dir = run_dir / "visualizations"
    viz_paths = render_topdown_reconstruction(
        out_dir=viz_dir,
        frame_processing=frame_data,
        field_result=field_result,
        observations_jsonl=obs_jsonl,
        odom_poses=primary_raw_poses,
        odom_comparison_series=odom_series,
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
        "sample_rgbd_panels": panel_path,
    }
    report_path = generate_field_evaluation_report(
        run_dir=run_dir,
        source_bag=source_bag,
        source_db3_sha256=source_db3_sha256,
        frame_data=frame_data,
        odom_report=odom_report,
        field_result=field_result,
        viz_paths=viz_paths,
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
        default=Path(__file__).resolve().parents[1] / "configs/phase2_nominal_mvp.json",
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
        source_db3_sha = sha256_file(db3_path)
        expected_db3_sha = config["source"].get("expected_db3_sha256")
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
        env["GEOZIGZAG_RECONSTRUCTION_OUT"] = str(reconstruction_dir)
        if expected_db3_sha:
            env["GEOZIGZAG_EXPECTED_BAG_SHA256"] = str(expected_db3_sha)
        if config.get("source", {}).get("bag_gate"):
            env["GEOZIGZAG_BAG_GATE"] = str(Path(config["source"]["bag_gate"]).expanduser().resolve())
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
                    "--config", str(config_path), "--frame-processing", str(frame_path),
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
