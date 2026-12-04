"""Association and field-parameter estimation for straight parallel walls."""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

from .line_fit import SegmentLineFit, fit_segment_line
from .models import (
    EstimatorConfig,
    FieldEstimate,
    InsufficientObservationsError,
    SurveyDataset,
    WallEstimate,
)


_MAX_REFINEMENT_ITERATIONS = 4


@dataclass(frozen=True)
class _SegmentCandidate:
    segment: object
    fit: SegmentLineFit
    offset_m: float
    start_m: float
    end_m: float


def _median(values):
    ordered = sorted(values)
    middle = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[middle]
    return (ordered[middle - 1] + ordered[middle]) / 2.0


def _axial_difference_deg(first: float, second: float) -> float:
    return abs((first - second + 90.0) % 180.0 - 90.0)


def _orientation_consensus(fits, tolerance_deg, max_weight_m=1.0):
    best = None
    for candidate in fits:
        support = [
            fit
            for fit in fits
            if _axial_difference_deg(fit.direction_deg, candidate.direction_deg)
            <= tolerance_deg
        ]
        support_length = sum(
            min(
                fit.longitudinal_extent_m[1] - fit.longitudinal_extent_m[0],
                max_weight_m,
            )
            for fit in support
        )
        error = sum(
            _axial_difference_deg(fit.direction_deg, candidate.direction_deg)
            for fit in support
        ) / len(support)
        score = (support_length, len(support), -error)
        if best is None or score > best[0]:
            best = score, support
    if best is None:
        raise InsufficientObservationsError("No valid wall line segments were observed.")
    support = best[1]
    cos_sum = sin_sum = 0.0
    for fit in support:
        weight = min(
            fit.longitudinal_extent_m[1] - fit.longitudinal_extent_m[0], max_weight_m
        )
        doubled = math.radians(2.0 * fit.direction_deg)
        cos_sum += weight * math.cos(doubled)
        sin_sum += weight * math.sin(doubled)
    angle = (math.degrees(0.5 * math.atan2(sin_sum, cos_sum))) % 180.0
    total_weight = sum(
        min(
            fit.longitudinal_extent_m[1] - fit.longitudinal_extent_m[0],
            max_weight_m,
        )
        for fit in support
    )
    spread = math.sqrt(
        sum(
            min(
                fit.longitudinal_extent_m[1] - fit.longitudinal_extent_m[0],
                max_weight_m,
            )
            * _axial_difference_deg(fit.direction_deg, angle) ** 2
            for fit in support
        )
        / total_weight
    )
    return angle, support, spread


def _densest_offset_windows(offsets, weights, tolerance_m, max_windows):
    """Extract disjoint offset modes by repeated densest-window search."""
    order = sorted(range(len(offsets)), key=lambda index: offsets[index])
    remaining = list(order)
    windows = []
    for _ in range(max_windows):
        if not remaining:
            break
        best = None
        end = 0
        total = 0.0
        for start in range(len(remaining)):
            if end < start:
                end = start
                total = 0.0
            while (
                end < len(remaining)
                and offsets[remaining[end]] - offsets[remaining[start]] <= tolerance_m
            ):
                total += weights[remaining[end]]
                end += 1
            if best is None or total > best[0]:
                best = (total, start, end)
            total -= weights[remaining[start]]
        if best is None or best[0] <= 0.0:
            break
        _, start, end = best
        windows.append(remaining[start:end])
        remaining = remaining[:start] + remaining[end:]
    return windows


def _select_orientation(fits, config):
    """Pick the parallel-line bearing that explains the most observed support.

    Every candidate bearing is scored by the inlier weight of the strongest
    disjoint offset modes it produces, so a bearing is never chosen because it
    matches an expected geometry. Ties break towards the lowest angular spread.
    """
    if not fits:
        raise InsufficientObservationsError("No valid wall line segments were observed.")
    centroids = [
        (
            sum(point[0] for point in fit.inlier_points_enu_m)
            / len(fit.inlier_points_enu_m),
            sum(point[1] for point in fit.inlier_points_enu_m)
            / len(fit.inlier_points_enu_m),
        )
        for _, fit in fits
    ]
    weights = [float(fit.inlier_count) for _, fit in fits]
    max_windows = config.expected_wall_count + 2
    minimum_support = config.expected_wall_count

    def score(angle_deg):
        theta = math.radians(angle_deg)
        normal = math.cos(theta), -math.sin(theta)
        offsets = []
        selected_weights = []
        selected_fits = []
        for (segment, fit), centroid, weight in zip(fits, centroids, weights):
            if (
                _axial_difference_deg(fit.direction_deg, angle_deg)
                > config.orientation_tolerance_deg
            ):
                continue
            offsets.append(centroid[0] * normal[0] + centroid[1] * normal[1])
            selected_weights.append(weight)
            selected_fits.append((segment, fit))
        if len(offsets) < minimum_support:
            return None
        windows = _densest_offset_windows(
            offsets, selected_weights, config.wall_cluster_tolerance_m, max_windows
        )
        if len(windows) < config.expected_wall_count:
            return None
        ranked = sorted(
            windows,
            key=lambda window: -sum(selected_weights[index] for index in window),
        )[: config.expected_wall_count]
        members = [selected_fits[index] for window in ranked for index in window]
        total_weight = sum(
            selected_weights[index] for window in ranked for index in window
        )
        spread = math.sqrt(
            sum(
                _axial_difference_deg(fit.direction_deg, angle_deg) ** 2
                for _, fit in members
            )
            / len(members)
        )
        return (total_weight, -spread), members

    best = None
    for step, span in ((1.0, 180.0), (0.1, 1.0)):
        if best is None:
            candidates = [index * step for index in range(int(span / step))]
        else:
            center = best[1]
            candidates = [
                center + offset * step
                for offset in range(-int(span / step), int(span / step) + 1)
            ]
        for angle_deg in candidates:
            result = score(angle_deg % 180.0)
            if result is None:
                continue
            value, members = result
            if best is None or value > best[0]:
                best = (value, angle_deg % 180.0, members)
    if best is None:
        raise InsufficientObservationsError(
            f"Expected {config.expected_wall_count} wall clusters, but no parallel "
            f"orientation could explain the observed segments."
        )
    return best[1], best[2]


def _build_candidates(members, angle_deg, config):
    theta = math.radians(angle_deg)
    along = math.sin(theta), math.cos(theta)
    normal = math.cos(theta), -math.sin(theta)
    candidates = []
    for segment, fit in members:
        if (
            _axial_difference_deg(fit.direction_deg, angle_deg)
            > config.orientation_tolerance_deg
        ):
            continue
        offsets = [
            point[0] * normal[0] + point[1] * normal[1]
            for point in fit.inlier_points_enu_m
        ]
        along_values = [
            point[0] * along[0] + point[1] * along[1]
            for point in fit.inlier_points_enu_m
        ]
        candidates.append(
            _SegmentCandidate(
                segment=segment,
                fit=fit,
                offset_m=_median(offsets),
                start_m=min(along_values),
                end_m=max(along_values),
            )
        )
    return candidates


def _cluster_offsets_bounded(candidates, tolerance_m):
    """Cluster offsets without chaining: no cluster may exceed the tolerance."""
    groups = []
    for candidate in sorted(candidates, key=lambda item: item.offset_m):
        if groups and candidate.offset_m - groups[-1][0].offset_m <= tolerance_m:
            groups[-1].append(candidate)
            continue
        groups.append([candidate])
    return groups


def _filter_group_by_residual(group, angle_deg, threshold_m):
    """Drop observations whose points stray from the wall line beyond the threshold."""
    theta = math.radians(angle_deg)
    normal = math.cos(theta), -math.sin(theta)
    kept = list(group)
    for _ in range(_MAX_REFINEMENT_ITERATIONS):
        if not kept:
            break
        center = _median(
            [
                point[0] * normal[0] + point[1] * normal[1]
                for item in kept
                for point in item.fit.inlier_points_enu_m
            ]
        )
        survivors = []
        for item in kept:
            residuals = [
                abs(point[0] * normal[0] + point[1] * normal[1] - center)
                for point in item.fit.inlier_points_enu_m
            ]
            if max(residuals) <= threshold_m:
                survivors.append(item)
        if len(survivors) == len(kept):
            break
        kept = survivors
    return kept


def _enforce_width_bound(group, tolerance_m):
    """Trim a group until its accepted offsets fit inside the width bound."""
    kept = list(group)
    while len(kept) > 1:
        offsets = [item.offset_m for item in kept]
        if max(offsets) - min(offsets) <= tolerance_m:
            break
        center = _median(offsets)
        worst = max(kept, key=lambda item: abs(item.offset_m - center))
        kept = [item for item in kept if item is not worst]
    return kept


def _refine_wall_association(groups, angle_deg, config):
    """Refit each wall, then re-filter and re-bound its accepted observations."""
    threshold_m = config.point_inlier_threshold_m
    for _ in range(_MAX_REFINEMENT_ITERATIONS):
        group_fits = [
            fit_segment_line(
                [point for item in group for point in item.fit.inlier_points_enu_m],
                config,
            )
            for group in groups
        ]
        cos_sum = sin_sum = 0.0
        for fit in group_fits:
            weight = fit.longitudinal_extent_m[1] - fit.longitudinal_extent_m[0]
            doubled = math.radians(2.0 * fit.direction_deg)
            cos_sum += weight * math.cos(doubled)
            sin_sum += weight * math.sin(doubled)
        refined_angle = (math.degrees(0.5 * math.atan2(sin_sum, cos_sum))) % 180.0
        theta = math.radians(refined_angle)
        along = math.sin(theta), math.cos(theta)
        normal = math.cos(theta), -math.sin(theta)
        refined_groups = []
        for group in groups:
            rebuilt = []
            for item in group:
                offsets = [
                    point[0] * normal[0] + point[1] * normal[1]
                    for point in item.fit.inlier_points_enu_m
                ]
                along_values = [
                    point[0] * along[0] + point[1] * along[1]
                    for point in item.fit.inlier_points_enu_m
                ]
                rebuilt.append(
                    _SegmentCandidate(
                        segment=item.segment,
                        fit=item.fit,
                        offset_m=_median(offsets),
                        start_m=min(along_values),
                        end_m=max(along_values),
                    )
                )
            filtered = _filter_group_by_residual(rebuilt, refined_angle, threshold_m)
            refined_groups.append(
                _enforce_width_bound(filtered, config.wall_cluster_tolerance_m)
            )
        for group in refined_groups:
            if not group:
                raise InsufficientObservationsError(
                    f"Expected {config.expected_wall_count} wall clusters, but "
                    f"refinement rejected every observation on a wall."
                )
        converged = abs(
            _axial_difference_deg(refined_angle, angle_deg)
        ) < 1e-6 and all(
            len(before) == len(after)
            for before, after in zip(groups, refined_groups)
        )
        angle_deg = refined_angle
        groups = refined_groups
        if converged:
            break
    group_fits = [
        fit_segment_line(
            [point for item in group for point in item.fit.inlier_points_enu_m],
            config,
        )
        for group in groups
    ]
    return angle_deg, groups, group_fits


def _choose_equal_spaced_clusters(groups, expected_count, tolerance_m):
    centers = [_median([item.offset_m for item in group]) for group in groups]
    if len(groups) < expected_count:
        raise InsufficientObservationsError(
            f"Expected {expected_count} wall clusters, found {len(groups)}."
        )

    options = []
    max_support = max(len(group) for group in groups)
    minimum_support = max(1, math.ceil(max_support * 0.1))
    eligible = [
        index for index, group in enumerate(groups) if len(group) >= minimum_support
    ]
    for indices in itertools.combinations(eligible, expected_count):
        ordered = sorted(indices, key=lambda index: centers[index])
        offsets = [centers[index] for index in ordered]
        spacings = [second - first for first, second in zip(offsets, offsets[1:])]
        if any(spacing <= 0.0 for spacing in spacings):
            continue
        spacing = _median(spacings)
        residual = math.sqrt(
            sum((item - spacing) ** 2 for item in spacings) / len(spacings)
        )
        if max(abs(item - spacing) for item in spacings) > tolerance_m:
            continue
        support = sum(len(groups[index]) for index in ordered)
        span_support = sum(
            sum(item.end_m - item.start_m for item in groups[index])
            for index in ordered
        )
        options.append(((support, span_support, -residual), ordered, spacing, residual))
    if not options:
        raise InsufficientObservationsError(
            f"Could not associate {expected_count} equally spaced wall clusters."
        )
    _, selected, spacing, residual = max(options, key=lambda item: item[0])
    return [groups[index] for index in selected], spacing, residual


def _project(x, y, along, normal):
    return x * along[0] + y * along[1], x * normal[0] + y * normal[1]


def _merge_intervals(intervals, maximum_gap_m):
    merged = []
    for low, high in sorted(intervals):
        if high <= low:
            continue
        if merged and low <= merged[-1][1] + maximum_gap_m:
            merged[-1] = (merged[-1][0], max(merged[-1][1], high))
        else:
            merged.append((low, high))
    return tuple(merged)


def _intersect_interval_sets(first, second):
    intersections = []
    for first_low, first_high in first:
        for second_low, second_high in second:
            low, high = max(first_low, second_low), min(first_high, second_high)
            if high > low:
                intersections.append((low, high))
    return _merge_intervals(intersections, 0.0)


def _point_coverage_intervals(points, along, maximum_gap_m):
    projections = sorted(
        point[0] * along[0] + point[1] * along[1] for point in points
    )
    if not projections:
        return ()
    intervals = []
    start = previous = projections[0]
    for projection in projections[1:]:
        if projection - previous > maximum_gap_m:
            if previous > start:
                intervals.append((start, previous))
            start = projection
        previous = projection
    if previous > start:
        intervals.append((start, previous))
    return tuple(intervals)


def _wall_estimate(
    group,
    angle_deg,
    normal_offset_m,
    group_fit,
    endpoint_candidate_tolerance_m=0.15,
    endpoint_support_consistency_tolerance_m=0.1,
    max_unobserved_gap_m=0.75,
):
    theta = math.radians(angle_deg)
    along = math.sin(theta), math.cos(theta)
    normal = math.cos(theta), -math.sin(theta)
    points = [
        point
        for item in group
        for point in item.fit.inlier_points_enu_m
    ]
    along_values = [_project(point[0], point[1], along, normal)[0] for point in points]
    start_m, end_m = min(along_values), max(along_values)
    observed_intervals = [
        interval
        for item in group
        for interval in _point_coverage_intervals(
            item.fit.inlier_points_enu_m, along, max_unobserved_gap_m
        )
    ]
    coverage = _merge_intervals(observed_intervals, max_unobserved_gap_m)
    supported_start = min(interval[0] for interval in coverage)
    supported_end = max(interval[1] for interval in coverage)
    endpoint_candidates = [
        candidate
        for item in group
        for candidate in item.segment.endpoint_candidates_enu_m
        if abs(candidate[0] * normal[0] + candidate[1] * normal[1] - normal_offset_m)
        <= endpoint_candidate_tolerance_m
    ]
    candidate_values = [
        (candidate[0] * along[0] + candidate[1] * along[1], candidate)
        for candidate in endpoint_candidates
    ]
    start_candidate = min(
        (
            entry
            for entry in candidate_values
            if abs(entry[0] - start_m) <= endpoint_candidate_tolerance_m
        ),
        key=lambda entry: abs(entry[0] - start_m),
        default=None,
    )
    end_candidate = min(
        (
            entry
            for entry in candidate_values
            if abs(entry[0] - end_m) <= endpoint_candidate_tolerance_m
        ),
        key=lambda entry: abs(entry[0] - end_m),
        default=None,
    )
    if (
        start_candidate is not None
        and start_candidate[0]
        > supported_start + endpoint_support_consistency_tolerance_m
    ):
        start_candidate = None
    if (
        end_candidate is not None
        and end_candidate[0]
        < supported_end - endpoint_support_consistency_tolerance_m
    ):
        end_candidate = None
    start_extent_m = (
        min(start_m, start_candidate[0])
        if start_candidate is not None
        else start_m
    )
    end_extent_m = (
        max(end_m, end_candidate[0])
        if end_candidate is not None
        else end_m
    )
    start_point = (
        start_candidate[1]
        if start_candidate is not None and start_candidate[0] <= start_m
        else (
            start_extent_m * along[0] + normal_offset_m * normal[0],
            start_extent_m * along[1] + normal_offset_m * normal[1],
        )
    )
    end_point = (
        end_candidate[1]
        if end_candidate is not None and end_candidate[0] >= end_m
        else (
            end_extent_m * along[0] + normal_offset_m * normal[0],
            end_extent_m * along[1] + normal_offset_m * normal[1],
        )
    )
    estimated_extent = (
        start_extent_m,
        end_extent_m,
    )
    return WallEstimate(
        normal_offset_m=normal_offset_m,
        endpoints_enu_m=(tuple(start_point), tuple(end_point)),
        endpoint_status=(
            "observed" if start_candidate is not None else "inferred",
            "observed" if end_candidate is not None else "inferred",
        ),
        longitudinal_extent_m=estimated_extent,
        observation_count=len(group),
        mean_residual_m=group_fit.rmse_m,
        observed_coverage_intervals_m=coverage,
    )


def _survey_distance(dataset: SurveyDataset):
    if len(dataset.robot_poses) < 2:
        return None, len(dataset.robot_poses)
    poses = sorted(dataset.robot_poses, key=lambda item: item.timestamp_ns)
    unique = []
    for pose in poses:
        if unique and pose.timestamp_ns == unique[-1].timestamp_ns:
            continue
        unique.append(pose)
    if len(unique) < 2:
        return None, len(unique)
    distance = sum(
        math.dist(first.position_enu_m, second.position_enu_m)
        for first, second in zip(unique, unique[1:])
    )
    return distance, len(unique)


def estimate_field(
    dataset: SurveyDataset,
    config: EstimatorConfig | None = None,
) -> FieldEstimate:
    """Estimate common orientation, wall spacing, two-sided lane phase and ends."""
    config = config or EstimatorConfig()
    if not isinstance(dataset, SurveyDataset):
        raise ValueError("Field estimation needs a SurveyDataset.")
    if not isinstance(config, EstimatorConfig):
        raise ValueError("Field estimation config must be an EstimatorConfig.")

    fits = []
    for segment in dataset.segments:
        try:
            fit = fit_segment_line(segment.points_enu_m, config)
        except InsufficientObservationsError:
            continue
        fits.append((segment, fit))
    if len(fits) < config.expected_wall_count:
        raise InsufficientObservationsError(
            f"Expected {config.expected_wall_count} wall clusters, but only "
            f"{len(fits)} line segments were usable."
        )

    angle, orientation_members = _select_orientation(fits, config)
    candidates = _build_candidates(orientation_members, angle, config)
    groups = _cluster_offsets_bounded(candidates, config.wall_cluster_tolerance_m)
    selected_groups, row_spacing, spacing_residual = _choose_equal_spaced_clusters(
        groups, config.expected_wall_count, config.equal_spacing_tolerance_m
    )
    # Short camera views carry noisy direction estimates. Refit each associated
    # wall using its full surveyed span, then re-filter and re-bound the accepted
    # observations against the refined wall lines.
    angle, selected_groups, group_fits = _refine_wall_association(
        selected_groups, angle, config
    )
    ordered = sorted(
        zip(selected_groups, group_fits),
        key=lambda item: _median([candidate.offset_m for candidate in item[0]]),
    )
    selected_groups = [item[0] for item in ordered]
    group_fits = [item[1] for item in ordered]
    wall_offsets = tuple(
        _median([item.offset_m for item in group]) for group in selected_groups
    )
    refined_spacings = [
        second - first for first, second in zip(wall_offsets, wall_offsets[1:])
    ]
    row_spacing = _median(refined_spacings)
    spacing_residual = math.sqrt(
        sum((spacing - row_spacing) ** 2 for spacing in refined_spacings)
        / len(refined_spacings)
    )
    if max(abs(spacing - row_spacing) for spacing in refined_spacings) > config.equal_spacing_tolerance_m:
        raise InsufficientObservationsError(
            "Refined wall offsets do not support equally spaced crop rows."
        )
    group_weights = [
        fit.longitudinal_extent_m[1] - fit.longitudinal_extent_m[0]
        for fit in group_fits
    ]
    orientation_spread = math.sqrt(
        sum(
            weight * _axial_difference_deg(fit.direction_deg, angle) ** 2
            for fit, weight in zip(group_fits, group_weights)
        )
        / sum(group_weights)
    )
    theta = math.radians(angle)
    along = math.sin(theta), math.cos(theta)
    normal = math.cos(theta), -math.sin(theta)
    wall_estimates = tuple(
        _wall_estimate(
            group,
            angle,
            offset,
            group_fit,
            endpoint_candidate_tolerance_m=config.endpoint_candidate_tolerance_m,
            endpoint_support_consistency_tolerance_m=(
                config.endpoint_support_consistency_tolerance_m
            ),
            max_unobserved_gap_m=config.max_unobserved_gap_m,
        )
        for group, offset, group_fit in zip(selected_groups, wall_offsets, group_fits)
    )
    common_intervals = wall_estimates[0].observed_coverage_intervals_m
    for wall in wall_estimates[1:]:
        common_intervals = _intersect_interval_sets(
            common_intervals, wall.observed_coverage_intervals_m
        )
    if common_intervals:
        common_start, common_end = max(
            common_intervals, key=lambda interval: interval[1] - interval[0]
        )
        common_span = common_end - common_start
    else:
        common_start = common_end = common_span = 0.0
    if common_span < config.min_common_span_m:
        raise InsufficientObservationsError(
            f"Common observed interval span is {common_span:.2f} m; at least "
            f"{config.min_common_span_m:.2f} m is required."
        )
    union_start = min(wall.longitudinal_extent_m[0] for wall in wall_estimates)
    union_end = max(wall.longitudinal_extent_m[1] for wall in wall_estimates)
    union_span = max(union_end - union_start, 1e-9)
    overlap_fraction = min(1.0, common_span / union_span)
    lane_offsets = tuple(
        (first + second) / 2.0 for first, second in zip(wall_offsets, wall_offsets[1:])
    )
    anchor_s = (common_start + common_end) / 2.0
    row_anchor = (
        anchor_s * along[0] + lane_offsets[0] * normal[0],
        anchor_s * along[1] + lane_offsets[0] * normal[1],
    )
    selected_candidates = [item for group in selected_groups for item in group]
    residual_weights = [fit.inlier_count for fit in group_fits]
    total_residual_weight = sum(residual_weights)
    mean_residual = sum(
        fit.rmse_m * weight
        for fit, weight in zip(group_fits, residual_weights)
    ) / total_residual_weight
    max_residual = max(fit.rmse_m for fit in group_fits)
    fit_quality = math.exp(
        -mean_residual / max(config.point_inlier_threshold_m, 0.01)
    )
    orientation_quality = math.exp(
        -orientation_spread / max(config.orientation_tolerance_deg, 0.1)
    )
    spacing_quality = math.exp(
        -spacing_residual / max(config.equal_spacing_tolerance_m, 0.01)
    )
    support_quality = min(
        1.0, len(selected_candidates) / (config.expected_wall_count * 5.0)
    )
    confidence = (
        fit_quality
        * orientation_quality
        * spacing_quality
        * overlap_fraction
        * support_quality
    ) ** 0.2
    survey_distance, pose_count = _survey_distance(dataset)
    return FieldEstimate(
        origin_wgs84=dataset.origin_wgs84,
        row_direction_deg=angle,
        row_spacing_m=row_spacing,
        wall_offsets_m=wall_offsets,
        lane_offsets_m=lane_offsets,
        row_anchor_enu_m=row_anchor,
        common_longitudinal_extent_m=(common_start, common_end),
        walls=wall_estimates,
        lane_count=len(lane_offsets),
        observation_count=len(selected_candidates),
        robot_pose_count=pose_count,
        survey_distance_m=survey_distance,
        mean_line_residual_m=mean_residual,
        max_line_residual_m=max_residual,
        orientation_spread_deg=orientation_spread,
        spacing_residual_m=spacing_residual,
        common_coverage_m=common_span,
        overlap_fraction=overlap_fraction,
        confidence=confidence,
    )
