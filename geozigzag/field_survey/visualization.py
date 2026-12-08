"""Dependency-free SVG rendering for survey observations and geometry."""

from __future__ import annotations

import math

from .geography import point_from_row_coordinates
from .models import FieldEstimate, SurveyDataset
from .synthetic import SyntheticTruth


def render_survey_svg(
    dataset: SurveyDataset,
    estimate: FieldEstimate,
    truth: SyntheticTruth | None = None,
    *,
    width_px: int = 800,
    height_px: int = 500,
    max_points: int = 1200,
) -> str:
    """Render a deterministic local ENU diagnostic without plotting packages."""
    if not isinstance(dataset, SurveyDataset) or not isinstance(estimate, FieldEstimate):
        raise ValueError("SVG rendering needs a SurveyDataset and FieldEstimate.")
    if truth is not None and not isinstance(truth, SyntheticTruth):
        raise ValueError("Visualization truth must be a SyntheticTruth value.")
    for name, value in (("width", width_px), ("height", height_px), ("point limit", max_points)):
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise ValueError(f"SVG {name} must be a positive integer.")
    if width_px < 120 or height_px < 120:
        raise ValueError("SVG dimensions must be at least 120 pixels.")

    points = [point[:2] for segment in dataset.segments for point in segment.points_enu_m]
    estimate_lines = [wall.endpoints_enu_m for wall in estimate.walls]
    lane_lines = [
        (
            point_from_row_coordinates(
                estimate.common_longitudinal_extent_m[0], offset, estimate.row_direction_deg
            ),
            point_from_row_coordinates(
                estimate.common_longitudinal_extent_m[1], offset, estimate.row_direction_deg
            ),
        )
        for offset in estimate.lane_offsets_m
    ]
    all_points = list(points) + [point for line in estimate_lines for point in line]
    all_points.extend(point for line in lane_lines for point in line)
    all_points.append(estimate.row_anchor_enu_m)
    if truth is not None:
        all_points.extend(point for line in truth.wall_endpoints_enu_m for point in line)
        all_points.extend(
            point_from_row_coordinates(0.0, offset, truth.row_direction_deg)
            for offset in truth.lane_offsets_m
        )
    min_x = min(point[0] for point in all_points)
    max_x = max(point[0] for point in all_points)
    min_y = min(point[1] for point in all_points)
    max_y = max(point[1] for point in all_points)
    span = max(max_x - min_x, max_y - min_y, 1.0)
    margin = max(0.5, span * 0.06)
    min_x, max_x = min_x - margin, max_x + margin
    min_y, max_y = min_y - margin, max_y + margin
    pad = 32.0
    scale = min(
        (width_px - 2.0 * pad) / max(max_x - min_x, 1e-9),
        (height_px - 2.0 * pad) / max(max_y - min_y, 1e-9),
    )
    drawing_width = (max_x - min_x) * scale
    drawing_height = (max_y - min_y) * scale
    x_pad = (width_px - drawing_width) / 2.0
    y_pad = (height_px - drawing_height) / 2.0

    def svg_point(point):
        return (
            x_pad + (point[0] - min_x) * scale,
            height_px - y_pad - (point[1] - min_y) * scale,
        )

    sample_stride = max(1, math.ceil(len(points) / max_points))
    sampled_points = points[::sample_stride]
    circles = []
    for point in sampled_points:
        x, y = svg_point(point)
        circles.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="1.2"/>')
    wall_elements = []
    for start, end in estimate_lines:
        x1, y1 = svg_point(start)
        x2, y2 = svg_point(end)
        wall_elements.append(
            f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}"/>'
        )
    lane_elements = []
    for start, end in lane_lines:
        x1, y1 = svg_point(start)
        x2, y2 = svg_point(end)
        lane_elements.append(
            f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}"/>'
        )
    anchor_x, anchor_y = svg_point(estimate.row_anchor_enu_m)
    truth_elements = []
    if truth is not None:
        for start, end in truth.wall_endpoints_enu_m:
            x1, y1 = svg_point(start)
            x2, y2 = svg_point(end)
            truth_elements.append(
                f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}"/>'
            )

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width_px}" height="{height_px}" viewBox="0 0 {width_px} {height_px}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<text x="18" y="22" font-family="sans-serif" font-size="14" fill="#111827">Field survey: local ENU geometry</text>',
        f'<g data-role="measured-wall-points" fill="#f59e0b" opacity="0.5">{"".join(circles)}</g>',
        f'<g data-role="estimated-walls" fill="none" stroke="#c2410c" stroke-width="2">{"".join(wall_elements)}</g>',
        f'<g data-role="estimated-lanes" fill="none" stroke="#2563eb" stroke-width="2">{"".join(lane_elements)}</g>',
        f'<circle data-role="row-anchor" cx="{anchor_x:.2f}" cy="{anchor_y:.2f}" r="4" fill="#16a34a"/>',
    ]
    if truth is not None:
        lines.append(
            f'<g data-role="ground-truth" fill="none" stroke="#6b7280" stroke-width="1" stroke-dasharray="5 4">{"".join(truth_elements)}</g>'
        )
    lines.extend(
        [
            '<g font-family="sans-serif" font-size="11" fill="#374151">',
            '<text x="18" y="42">Orange: observations · Rust: fitted walls · Blue: interior lanes · Green: first lane anchor</text>',
            '</g>',
            '</svg>',
        ]
    )
    return "\n".join(lines)
