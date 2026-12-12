"""Synthetic-ground-truth metrics for field survey estimates and routes."""

from __future__ import annotations

from dataclasses import dataclass
from statistics import median

from shapely.geometry import LineString

from .geography import enu_to_wgs84, row_basis, wgs84_to_enu
from .models import FieldEstimate
from .synthetic import SyntheticTruth


@dataclass(frozen=True)
class ValidationMetrics:
    row_spacing_error_m: float
    row_orientation_error_deg: float
    lane_anchor_lateral_error_m: float
    lane_count_correct: bool
    mean_lateral_route_error_m: float | None
    max_lateral_route_error_m: float | None
    collision_free: bool | None
    observation_count: int
    survey_distance_m: float | None
    planner_row_count: int | None


def _orientation_error(first: float, second: float) -> float:
    return abs((first - second + 90.0) % 180.0 - 90.0)


def _assign_rows_to_lane_indices(row_offsets, lane_offsets):
    """Assign straight parallel paths to unique lane centers in O(n log n)."""
    row_order = sorted(
        range(len(row_offsets)),
        key=lambda index: (median(row_offsets[index]), index),
    )
    lane_order = sorted(
        range(len(lane_offsets)), key=lambda index: (lane_offsets[index], index)
    )
    assignment = [None] * len(row_offsets)
    for row_index, lane_index in zip(row_order, lane_order):
        assignment[row_index] = lane_index
    return tuple(assignment)


def evaluate_estimate(
    estimate: FieldEstimate,
    truth: SyntheticTruth,
    planner_result: dict | None = None,
) -> ValidationMetrics:
    """Compare a survey estimate to separate test truth and optional route output."""
    if not isinstance(estimate, FieldEstimate):
        raise ValueError("Validation needs a FieldEstimate.")
    if not isinstance(truth, SyntheticTruth):
        raise ValueError("Validation truth must be a SyntheticTruth value.")
    expected_lane_count = len(truth.lane_offsets_m)
    estimated_anchor_ll = enu_to_wgs84(
        estimate.row_anchor_enu_m, estimate.origin_wgs84
    )
    estimated_anchor = wgs84_to_enu(estimated_anchor_ll, truth.origin_wgs84)
    normal = row_basis(truth.row_direction_deg)[1]
    estimated_normal_offset = (
        estimated_anchor[0] * normal[0] + estimated_anchor[1] * normal[1]
    )
    estimated_normal = row_basis(estimate.row_direction_deg)[1]
    normal_alignment = (
        estimated_normal[0] * normal[0] + estimated_normal[1] * normal[1]
    )
    first_lane_index = 0 if normal_alignment >= 0.0 else -1
    anchor_error = abs(
        estimated_normal_offset - truth.lane_offsets_m[first_lane_index]
    )

    mean_route_error = max_route_error = None
    collision_free = None
    planner_row_count = None
    lane_count_correct = estimate.lane_count == expected_lane_count
    if planner_result is not None:
        row_paths = planner_result.get("row_paths")
        if not isinstance(row_paths, (list, tuple)):
            raise ValueError("Planner result must include row_paths.")
        planner_row_count = len(row_paths)
        lane_count_correct = lane_count_correct and planner_row_count == expected_lane_count
        row_offsets = []
        for path in row_paths:
            path_offsets = []
            for point in path:
                east, north = wgs84_to_enu(point, truth.origin_wgs84)
                offset = east * normal[0] + north * normal[1]
                path_offsets.append(offset)
            if not path_offsets:
                raise ValueError("Planner row paths must contain at least one point.")
            row_offsets.append(path_offsets)
        route_errors = []
        if planner_row_count == expected_lane_count and expected_lane_count > 0:
            assigned_lanes = _assign_rows_to_lane_indices(
                row_offsets, truth.lane_offsets_m
            )
            assigned_errors = [
                [
                    abs(offset - truth.lane_offsets_m[lane_index])
                    for offset in path
                ]
                for path, lane_index in zip(row_offsets, assigned_lanes)
            ]
            route_errors = [error for errors in assigned_errors for error in errors]
            lane_count_correct = lane_count_correct and all(
                max(errors) <= 0.15 for errors in assigned_errors
            )
        else:
            route_errors = [
                min(abs(offset - expected) for expected in truth.lane_offsets_m)
                for path in row_offsets
                for offset in path
            ]
        if route_errors:
            mean_route_error = sum(route_errors) / len(route_errors)
            max_route_error = max(route_errors)

        waypoints = planner_result.get("waypoints")
        robot = planner_result.get("robot")
        if not waypoints or not isinstance(robot, dict) or "clearance_m" not in robot:
            raise ValueError("Planner result needs waypoints and robot clearance metadata.")
        route_points = [
            wgs84_to_enu(
                (waypoint["latitude"], waypoint["longitude"]), truth.origin_wgs84
            )
            for waypoint in waypoints
        ]
        route = LineString(route_points)
        clearance = robot["clearance_m"]
        wall_buffers = [
            LineString(endpoints).buffer(clearance)
            for endpoints in truth.wall_endpoints_enu_m
        ]
        collision_free = all(not route.intersects(wall) for wall in wall_buffers)

    return ValidationMetrics(
        row_spacing_error_m=abs(estimate.row_spacing_m - truth.row_spacing_m),
        row_orientation_error_deg=_orientation_error(
            estimate.row_direction_deg, truth.row_direction_deg
        ),
        lane_anchor_lateral_error_m=anchor_error,
        lane_count_correct=lane_count_correct,
        mean_lateral_route_error_m=mean_route_error,
        max_lateral_route_error_m=max_route_error,
        collision_free=collision_free,
        observation_count=estimate.observation_count,
        survey_distance_m=estimate.survey_distance_m,
        planner_row_count=planner_row_count,
    )
