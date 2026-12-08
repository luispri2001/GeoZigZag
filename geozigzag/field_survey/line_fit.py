"""Robust horizontal line fitting for RGB-D wall segment point clouds."""

from __future__ import annotations

import itertools
import math
import random
from dataclasses import dataclass

from .models import EstimatorConfig, InsufficientObservationsError, Point3


@dataclass(frozen=True)
class SegmentLineFit:
    direction_deg: float
    normal_offset_m: float
    longitudinal_extent_m: tuple[float, float]
    inlier_points_enu_m: tuple[Point3, ...]
    inlier_count: int
    total_points: int
    inlier_ratio: float
    rmse_m: float


def _distance_to_line(point, anchor, direction) -> float:
    dx, dy = point[0] - anchor[0], point[1] - anchor[1]
    return abs(dx * direction[1] - dy * direction[0])


def _major_axis(points_xy):
    mean_x = sum(point[0] for point in points_xy) / len(points_xy)
    mean_y = sum(point[1] for point in points_xy) / len(points_xy)
    covariance_xx = sum((point[0] - mean_x) ** 2 for point in points_xy)
    covariance_yy = sum((point[1] - mean_y) ** 2 for point in points_xy)
    covariance_xy = sum(
        (point[0] - mean_x) * (point[1] - mean_y) for point in points_xy
    )
    angle = 0.5 * math.atan2(
        2.0 * covariance_xy, covariance_xx - covariance_yy
    )
    return (mean_x, mean_y), (math.cos(angle), math.sin(angle))


def fit_segment_line(points_enu_m, config: EstimatorConfig | None = None) -> SegmentLineFit:
    """Fit one horizontal line with deterministic pair-consensus and TLS refit."""
    config = config or EstimatorConfig()
    if not isinstance(config, EstimatorConfig):
        raise ValueError("Line-fit config must be an EstimatorConfig.")
    if not isinstance(points_enu_m, (tuple, list)):
        raise ValueError("Line-fit points must be a sequence of XYZ triples.")
    points = []
    for point in points_enu_m:
        if (
            not isinstance(point, (tuple, list))
            or len(point) != 3
            or any(
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                for value in point
            )
        ):
            raise ValueError("Line-fit points must contain finite XYZ triples.")
        points.append(tuple(float(value) for value in point))
    if len(points) < config.min_inlier_points:
        raise InsufficientObservationsError(
            f"Line fit needs at least {config.min_inlier_points} points."
        )

    pair_count = len(points) * (len(points) - 1) // 2
    if pair_count <= 512:
        pairs = list(itertools.combinations(range(len(points)), 2))
    else:
        rng = random.Random(0)
        sampled_pairs = set()
        while len(sampled_pairs) < 512:
            first, second = rng.sample(range(len(points)), 2)
            sampled_pairs.add((min(first, second), max(first, second)))
        pairs = sorted(sampled_pairs)
    best_indices = ()
    best_score = None
    for first_index, second_index in pairs:
        first, second = points[first_index], points[second_index]
        dx, dy = second[0] - first[0], second[1] - first[1]
        span = math.hypot(dx, dy)
        if span < config.min_segment_span_m:
            continue
        direction = dx / span, dy / span
        distances = [
            _distance_to_line(point, first, direction) for point in points
        ]
        inliers = tuple(
            index
            for index, distance in enumerate(distances)
            if distance <= config.point_inlier_threshold_m
        )
        if len(inliers) < config.min_inlier_points:
            continue
        projections = [
            points[index][0] * direction[0] + points[index][1] * direction[1]
            for index in inliers
        ]
        inlier_span = max(projections) - min(projections)
        squared_error = sum(distances[index] ** 2 for index in inliers)
        score = (len(inliers), inlier_span, -squared_error)
        if best_score is None or score > best_score:
            best_score = score
            best_indices = inliers
    if not best_indices:
        raise InsufficientObservationsError(
            "Line fit has insufficient horizontal span or inlier support."
        )

    inlier_indices = best_indices
    for _ in range(4):
        anchor, direction = _major_axis(
            [(points[index][0], points[index][1]) for index in inlier_indices]
        )
        updated = tuple(
            index
            for index, point in enumerate(points)
            if _distance_to_line(point, anchor, direction)
            <= config.point_inlier_threshold_m
        )
        if len(updated) < config.min_inlier_points or updated == inlier_indices:
            break
        inlier_indices = updated

    inlier_points = tuple(points[index] for index in inlier_indices)
    inlier_ratio = len(inlier_points) / len(points)
    if len(inlier_points) < config.min_inlier_points or inlier_ratio < config.min_inlier_ratio:
        raise InsufficientObservationsError(
            "Line fit has too few inliers after rejecting depth outliers."
        )
    anchor, direction_xy = _major_axis(
        [(point[0], point[1]) for point in inlier_points]
    )
    direction_deg = math.degrees(math.atan2(direction_xy[0], direction_xy[1])) % 180.0
    theta = math.radians(direction_deg)
    along = math.sin(theta), math.cos(theta)
    normal = math.cos(theta), -math.sin(theta)
    offsets = [point[0] * normal[0] + point[1] * normal[1] for point in inlier_points]
    normal_offset = sorted(offsets)[len(offsets) // 2]
    along_values = [
        point[0] * along[0] + point[1] * along[1] for point in inlier_points
    ]
    residuals = [offset - normal_offset for offset in offsets]
    rmse = math.sqrt(sum(residual * residual for residual in residuals) / len(residuals))
    extent = min(along_values), max(along_values)
    if extent[1] - extent[0] < config.min_segment_span_m:
        raise InsufficientObservationsError(
            "Line fit has insufficient horizontal span after robust refitting."
        )
    return SegmentLineFit(
        direction_deg=direction_deg,
        normal_offset_m=normal_offset,
        longitudinal_extent_m=extent,
        inlier_points_enu_m=inlier_points,
        inlier_count=len(inlier_points),
        total_points=len(points),
        inlier_ratio=inlier_ratio,
        rmse_m=rmse,
    )
