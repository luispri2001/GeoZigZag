"""Planner request construction and independent survey diagnostics."""

from __future__ import annotations

from dataclasses import asdict

from shapely.geometry import LineString

from .geography import enu_to_wgs84, point_from_row_coordinates, row_basis
from .models import (
    FieldEstimate,
    InsufficientObservationsError,
    PlannerSettings,
)


def _require_observed_endpoints(estimate: FieldEstimate) -> None:
    missing = [
        index + 1
        for index, wall in enumerate(estimate.walls)
        if wall.endpoint_status != ("observed", "observed")
    ]
    if missing:
        rows = ", ".join(str(index) for index in missing)
        raise InsufficientObservationsError(
            "Planner payload requires observed endpoint evidence at both ends "
            f"of every wall; inferred endpoints remain on wall(s) {rows}."
        )


def _validate_lane_clearance(estimate: FieldEstimate, settings: PlannerSettings) -> None:
    along_start, along_end = estimate.common_longitudinal_extent_m
    _, normal = row_basis(estimate.row_direction_deg)
    crop_walls = [LineString(wall.endpoints_enu_m) for wall in estimate.walls]
    fitted_walls = [
        LineString(
            [
                point_from_row_coordinates(
                    wall.longitudinal_extent_m[0],
                    wall.normal_offset_m,
                    estimate.row_direction_deg,
                ),
                point_from_row_coordinates(
                    wall.longitudinal_extent_m[1],
                    wall.normal_offset_m,
                    estimate.row_direction_deg,
                ),
            ]
        )
        for wall in estimate.walls
    ]
    for wall in estimate.walls:
        endpoint_offsets = [
            endpoint[0] * normal[0] + endpoint[1] * normal[1]
            for endpoint in wall.endpoints_enu_m
        ]
        maximum_offset_error = max(
            abs(offset - wall.normal_offset_m) for offset in endpoint_offsets
        )
        if maximum_offset_error > settings.endpoint_offset_tolerance_m:
            raise InsufficientObservationsError(
                "A measured crop wall endpoint is offset from its fitted wall line "
                f"by {maximum_offset_error:.2f} m."
            )

    for lane_offset in estimate.lane_offsets_m:
        lane_line = LineString(
            [
                point_from_row_coordinates(
                    along_start, lane_offset, estimate.row_direction_deg
                ),
                point_from_row_coordinates(
                    along_end, lane_offset, estimate.row_direction_deg
                ),
            ]
        )
        for fitted_wall, crop_wall in zip(fitted_walls, crop_walls):
            distance = min(
                lane_line.distance(fitted_wall),
                lane_line.distance(crop_wall),
            )
            if distance <= settings.robot.clearance_m + 1e-6:
                raise InsufficientObservationsError(
                    f"An estimated navigation lane is only {distance:.2f} m from "
                    f"a fitted wall or exported crop wall; robot clearance is "
                    f"{settings.robot.clearance_m:.2f} m."
                )


def _validate_endpoint_alignment(
    estimate: FieldEstimate, settings: PlannerSettings
) -> None:
    common_start, common_end = estimate.common_longitudinal_extent_m
    tolerance = settings.endpoint_alignment_tolerance_m
    misaligned = [
        index + 1
        for index, wall in enumerate(estimate.walls)
        if abs(wall.longitudinal_extent_m[0] - common_start) > tolerance
        or abs(wall.longitudinal_extent_m[1] - common_end) > tolerance
    ]
    if misaligned:
        indices = ", ".join(str(index) for index in misaligned)
        raise InsufficientObservationsError(
            "Observed wall endpoint alignment exceeds the "
            f"{tolerance:.2f} m tolerance relative to the common route interval "
            f"for wall(s) {indices}."
        )


def build_planner_payload(
    estimate: FieldEstimate,
    settings: PlannerSettings | None = None,
) -> dict:
    """Build the exact measured-lane keys accepted by `coverage_request`."""
    if not isinstance(estimate, FieldEstimate):
        raise ValueError("Planner payload needs a FieldEstimate.")
    settings = settings or PlannerSettings()
    if not isinstance(settings, PlannerSettings):
        raise ValueError("Planner settings must be a PlannerSettings value.")
    _require_observed_endpoints(estimate)
    _validate_lane_clearance(estimate, settings)
    _validate_endpoint_alignment(estimate, settings)

    clearance = settings.robot.clearance_m
    headland = settings.robot.headland_m
    side_margin = clearance + headland
    # Leave enough known space beyond visible row ends for the planner's inset,
    # buffered wall clearance, and the configured turn tolerance.
    low_s, high_s = estimate.common_longitudinal_extent_m
    furthest_wall_start = min(wall.longitudinal_extent_m[0] for wall in estimate.walls)
    furthest_wall_end = max(wall.longitudinal_extent_m[1] for wall in estimate.walls)
    base_end_margin = headland + 2.0 * clearance + settings.turn_clearance_margin_m
    start_margin = base_end_margin + max(0.0, low_s - furthest_wall_start)
    end_margin = base_end_margin + max(0.0, furthest_wall_end - high_s)
    low_n = estimate.wall_offsets_m[0] - side_margin
    high_n = estimate.wall_offsets_m[-1] + side_margin
    local_vertices = (
        point_from_row_coordinates(low_s - start_margin, low_n, estimate.row_direction_deg),
        point_from_row_coordinates(low_s - start_margin, high_n, estimate.row_direction_deg),
        point_from_row_coordinates(high_s + end_margin, high_n, estimate.row_direction_deg),
        point_from_row_coordinates(high_s + end_margin, low_n, estimate.row_direction_deg),
    )
    vertices = [
        list(enu_to_wgs84(point, estimate.origin_wgs84))
        for point in local_vertices
    ]
    crop_walls = [
        [list(enu_to_wgs84(endpoint, estimate.origin_wgs84)) for endpoint in wall.endpoints_enu_m]
        for wall in estimate.walls
    ]
    anchor = list(enu_to_wgs84(estimate.row_anchor_enu_m, estimate.origin_wgs84))
    return {
        "vertices": vertices,
        "row_spacing_m": estimate.row_spacing_m,
        "row_direction_deg": estimate.row_direction_deg,
        "row_anchor": anchor,
        "lane_count": estimate.lane_count,
        "crop_walls": crop_walls,
        "point_spacing_m": settings.point_spacing_m,
        "start_corner": settings.start_corner,
        "robot": asdict(settings.robot),
    }


def estimate_diagnostics(estimate: FieldEstimate) -> dict:
    """Serialize confidence, residuals, support, endpoints and survey effort."""
    return {
        "confidence": {"value": estimate.confidence, "method": estimate.confidence_method},
        "residuals": {
            "mean_line_m": estimate.mean_line_residual_m,
            "max_line_m": estimate.max_line_residual_m,
            "orientation_spread_deg": estimate.orientation_spread_deg,
            "row_spacing_m": estimate.spacing_residual_m,
        },
        "coverage": {
            "common_observed_span_m": estimate.common_coverage_m,
            "overlap_fraction": estimate.overlap_fraction,
            "observation_count": estimate.observation_count,
            "robot_pose_count": estimate.robot_pose_count,
            "survey_distance_m": estimate.survey_distance_m,
        },
        "field_parameters": {
            "row_direction_deg": estimate.row_direction_deg,
            "row_spacing_m": estimate.row_spacing_m,
            "lane_count": estimate.lane_count,
            "wall_offsets_m": list(estimate.wall_offsets_m),
            "lane_offsets_m": list(estimate.lane_offsets_m),
            "row_anchor_enu_m": list(estimate.row_anchor_enu_m),
            "common_longitudinal_extent_m": list(
                estimate.common_longitudinal_extent_m
            ),
        },
        "walls": [
            {
                "normal_offset_m": wall.normal_offset_m,
                "endpoints_enu_m": [list(point) for point in wall.endpoints_enu_m],
                "endpoint_status": list(wall.endpoint_status),
                "endpoint_provenance": [
                    dict(record) for record in wall.endpoint_provenance
                ],
                "observation_count": wall.observation_count,
                "mean_line_residual_m": wall.mean_residual_m,
                "observed_coverage_intervals_m": [
                    list(interval) for interval in wall.observed_coverage_intervals_m
                ],
            }
            for wall in estimate.walls
        ],
        "model_selection": [
            dict(candidate) for candidate in estimate.model_selection_candidates
        ],
    }


def build_survey_output(
    estimate: FieldEstimate,
    settings: PlannerSettings | None = None,
) -> dict:
    """Separate payload construction status from untested planner feasibility."""
    diagnostics = estimate_diagnostics(estimate)
    try:
        payload = build_planner_payload(estimate, settings)
    except InsufficientObservationsError as error:
        return {
            "payload_ready": False,
            "planner_ready": False,
            "planner_feasibility": "insufficient_observations",
            "planner_payload": None,
            "insufficient_observations": str(error),
            "diagnostics": diagnostics,
        }
    return {
        "payload_ready": True,
        "planner_ready": None,
        "planner_feasibility": "not_evaluated",
        "planner_payload": payload,
        "insufficient_observations": None,
        "diagnostics": diagnostics,
    }
