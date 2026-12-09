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
_MIN_ENDPOINT_VIEW_POSE_SEPARATION_M = 0.25


@dataclass(frozen=True)
class _SegmentCandidate:
    segment: object
    fit: SegmentLineFit
    offset_m: float
    start_m: float
    end_m: float


@dataclass(frozen=True)
class _WallModelCandidate:
    angle_deg: float
    groups: tuple[tuple[_SegmentCandidate, ...], ...]
    group_fits: tuple[SegmentLineFit, ...] | None
    spacing_m: float
    spacing_residual_m: float
    common_intervals_m: tuple[tuple[float, float], ...]
    common_coverage_m: float
    coverage_by_group_m: tuple[float, ...]
    orientation_spread_deg: float
    score: float
    orientation_pool: tuple[tuple[object, SegmentLineFit], ...] = ()


@dataclass(frozen=True)
class _OrientationFamily:
    angle_deg: float
    members: tuple[tuple[object, SegmentLineFit], ...]
    spread_deg: float


def _median(values):
    ordered = sorted(values)
    middle = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[middle]
    return (ordered[middle - 1] + ordered[middle]) / 2.0


def _axial_difference_deg(first: float, second: float) -> float:
    return abs((first - second + 90.0) % 180.0 - 90.0)


def _weighted_orientation_mean(members, config):
    cos_sum = sin_sum = 0.0
    weights = []
    for _, fit in members:
        weight = min(
            fit.longitudinal_extent_m[1] - fit.longitudinal_extent_m[0],
            config.max_orientation_weight_m,
        )
        weights.append(weight)
        doubled = math.radians(2.0 * fit.direction_deg)
        cos_sum += weight * math.cos(doubled)
        sin_sum += weight * math.sin(doubled)
    angle = (math.degrees(0.5 * math.atan2(sin_sum, cos_sum))) % 180.0
    total_weight = max(sum(weights), 1e-12)
    spread = math.sqrt(
        sum(
            weight * _axial_difference_deg(fit.direction_deg, angle) ** 2
            for weight, (_, fit) in zip(weights, members)
        )
        / total_weight
    )
    return angle, spread


def _orientation_families(fits, config):
    """Find observed axial-bearing modes and collapse overlapping seed neighborhoods."""
    ordered = sorted(fits, key=lambda item: item[0].observation_id)
    candidates = []
    radius = min(
        config.orientation_tolerance_deg,
        2.0 * config.max_model_orientation_spread_deg,
    )
    for _, seed_fit in ordered:
        angle = seed_fit.direction_deg % 180.0
        members = ()
        for _ in range(4):
            members = tuple(
                item
                for item in ordered
                if _axial_difference_deg(item[1].direction_deg, angle) <= radius
            )
            if len(members) < 2:
                break
            updated_angle, _ = _weighted_orientation_mean(members, config)
            if _axial_difference_deg(updated_angle, angle) < 1e-4:
                angle = updated_angle
                break
            angle = updated_angle
        members = tuple(
            item
            for item in ordered
            if _axial_difference_deg(item[1].direction_deg, angle) <= radius
        )
        if len(members) < 2:
            continue
        angle, spread = _weighted_orientation_mean(members, config)
        if spread > radius:
            continue
        expanded_members = tuple(
            item
            for item in ordered
            if _axial_difference_deg(item[1].direction_deg, angle)
            <= config.orientation_tolerance_deg
        )
        candidates.append(_OrientationFamily(angle, expanded_members, spread))

    candidates.sort(
        key=lambda family: (
            -len(family.members),
            family.spread_deg,
            family.angle_deg,
        )
    )
    families = []
    for candidate in candidates:
        candidate_ids = {item[0].observation_id for item in candidate.members}
        match = None
        for index, existing in enumerate(families):
            if _axial_difference_deg(candidate.angle_deg, existing.angle_deg) > radius:
                continue
            existing_ids = {item[0].observation_id for item in existing.members}
            overlap = len(candidate_ids & existing_ids) / max(
                min(len(candidate_ids), len(existing_ids)), 1
            )
            if overlap >= 0.8:
                match = index
                break
        if match is None:
            families.append(candidate)
            continue
        existing = families[match]
        if (len(candidate.members), -candidate.spread_deg) > (
            len(existing.members), -existing.spread_deg
        ):
            families[match] = candidate
    return tuple(sorted(families, key=lambda family: family.angle_deg))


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
    """Return the best orientation consensus without using a wall-count prior."""
    if not fits:
        raise InsufficientObservationsError("No valid wall line segments were observed.")
    ordered_fits = sorted(fits, key=lambda item: item[0].observation_id)
    best = None
    for angle_deg in range(180):
        members = [
            item
            for item in ordered_fits
            if _axial_difference_deg(item[1].direction_deg, angle_deg)
            <= config.orientation_tolerance_deg
        ]
        if len(members) < 2:
            continue
        weights = [
            min(
                fit.longitudinal_extent_m[1] - fit.longitudinal_extent_m[0],
                config.max_orientation_weight_m,
            )
            for _, fit in members
        ]
        total_weight = sum(weights)
        spread = math.sqrt(
            sum(
                weight * _axial_difference_deg(fit.direction_deg, angle_deg) ** 2
                for weight, (_, fit) in zip(weights, members)
            )
            / max(total_weight, 1e-12)
        )
        score = total_weight, -spread
        if best is None or score > best[0]:
            best = score, angle_deg, members
    if best is None:
        raise InsufficientObservationsError(
            "No parallel orientation has enough observed line support."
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
    for candidate in sorted(
        candidates,
        key=lambda item: (
            item.offset_m,
            getattr(item.segment, "observation_id", ""),
        ),
    ):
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


def _associate_candidates_to_modes(candidates, groups, angle_deg, config):
    """Reassociate views to existing modes after the common heading is refined."""
    if not groups or any(not group for group in groups):
        raise InsufficientObservationsError(
            "A selected wall mode has no residual-supported observation for reassociation."
        )
    centers = [
        _median([item.offset_m for item in group])
        for group in groups
    ]
    reassociated = [[] for _ in groups]
    for candidate in sorted(
        candidates,
        key=lambda item: (
            item.offset_m,
            getattr(item.segment, "observation_id", ""),
        ),
    ):
        distances = [abs(candidate.offset_m - center) for center in centers]
        mode_index = min(range(len(centers)), key=lambda index: (distances[index], index))
        if distances[mode_index] <= config.wall_cluster_tolerance_m:
            reassociated[mode_index].append(candidate)

    result = []
    for group in reassociated:
        filtered = _filter_group_by_residual(group, angle_deg, config.point_inlier_threshold_m)
        result.append(
            _enforce_width_bound(filtered, config.wall_cluster_tolerance_m)
        )
    if any(not group for group in result):
        raise InsufficientObservationsError(
            "A selected wall mode has no residual-supported observation after reassociation."
        )
    return result


def _refine_wall_association(groups, angle_deg, config, candidate_pool=None):
    """Refit walls, then re-filter and reassociate all views at the new heading."""
    threshold_m = config.point_inlier_threshold_m
    converged = False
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
        if candidate_pool is not None:
            all_candidates = _build_candidates(
                candidate_pool, refined_angle, config
            )
            refined_groups = _associate_candidates_to_modes(
                all_candidates, refined_groups, refined_angle, config
            )
        for group in refined_groups:
            if not group:
                raise InsufficientObservationsError(
                    "Residual refinement rejected every observation on a selected wall."
                )
        converged = (
            _axial_difference_deg(refined_angle, angle_deg) < 1e-6
            and _model_signature(groups) == _model_signature(refined_groups)
        )
        angle_deg = refined_angle
        groups = refined_groups
        if converged:
            break
    if not converged:
        raise InsufficientObservationsError(
            "Wall association did not stabilize under the refined orientation."
        )
    group_fits = [
        fit_segment_line(
            [point for item in group for point in item.fit.inlier_points_enu_m],
            config,
        )
        for group in groups
    ]
    return angle_deg, groups, group_fits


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


def _group_coverage(group, config):
    return _merge_intervals(
        [(item.start_m, item.end_m) for item in group],
        config.max_unobserved_gap_m,
    )


def _interval_length(intervals):
    return sum(high - low for low, high in intervals)


def _model_signature(groups):
    return tuple(
        tuple(sorted(item.segment.observation_id for item in group))
        for group in groups
    )


def _evaluate_wall_model(
    groups, angle_deg, config, group_fits=None, orientation_pool=()
):
    """Score one observed equally spaced set using unique longitudinal support."""
    if group_fits is not None and len(group_fits) != len(groups):
        return None
    if group_fits is None:
        ordered = tuple(
            sorted(groups, key=lambda group: _median([item.offset_m for item in group]))
        )
        ordered_fits = None
    else:
        aligned = sorted(
            zip(groups, group_fits),
            key=lambda item: _median([candidate.offset_m for candidate in item[0]]),
        )
        ordered = tuple(item[0] for item in aligned)
        ordered_fits = tuple(item[1] for item in aligned)
    if len(ordered) < 2 or any(not group for group in ordered):
        return None
    centers = [_median([item.offset_m for item in group]) for group in ordered]
    spacings = [second - first for first, second in zip(centers, centers[1:])]
    if any(spacing <= config.wall_cluster_tolerance_m for spacing in spacings):
        return None
    spacing = _median(spacings)
    residual = math.sqrt(
        sum((item - spacing) ** 2 for item in spacings) / len(spacings)
    )
    if max(abs(item - spacing) for item in spacings) > config.equal_spacing_tolerance_m:
        return None

    coverage_by_group = tuple(
        _interval_length(_group_coverage(group, config)) for group in ordered
    )
    common = _group_coverage(ordered[0], config)
    for group in ordered[1:]:
        common = _intersect_interval_sets(common, _group_coverage(group, config))
    common_coverage = _interval_length(common)
    if common_coverage < config.min_common_span_m:
        return None

    spreads = []
    spread_weights = []
    for index, group in enumerate(ordered):
        if group_fits is None:
            errors = [
                _axial_difference_deg(item.fit.direction_deg, angle_deg)
                for item in group
            ]
        else:
            errors = [
                _axial_difference_deg(ordered_fits[index].direction_deg, angle_deg)
            ]
        spreads.append(_median(errors))
        spread_weights.append(
            min(coverage_by_group[index], config.max_orientation_weight_m)
        )
    orientation_spread = math.sqrt(
        sum(weight * spread**2 for weight, spread in zip(spread_weights, spreads))
        / max(sum(spread_weights), 1e-12)
    )
    spread_limit = (
        config.max_model_orientation_spread_deg
        if group_fits is not None
        else config.orientation_tolerance_deg
    )
    if orientation_spread > spread_limit:
        return None
    orientation_quality = math.exp(
        -orientation_spread / max(spread_limit, 0.1)
    )
    spacing_quality = math.exp(
        -residual / max(config.equal_spacing_tolerance_m, 0.01)
    )
    # Each selected mode contributes its merged longitudinal coverage. Repeated
    # overlapping frames therefore do not increase the model score; a partially
    # viewed but repeated wall can still contribute independently of common span.
    score = sum(coverage_by_group) * orientation_quality * spacing_quality
    return _WallModelCandidate(
        angle_deg=angle_deg % 180.0,
        groups=ordered,
        group_fits=ordered_fits,
        spacing_m=spacing,
        spacing_residual_m=residual,
        common_intervals_m=tuple(common),
        common_coverage_m=common_coverage,
        coverage_by_group_m=coverage_by_group,
        orientation_spread_deg=orientation_spread,
        score=score,
        orientation_pool=tuple(orientation_pool),
    )


def _spaced_group_models(groups, config):
    """Generate observed arithmetic offset modes without a configured count."""
    supported = [
        group
        for group in groups
        if _interval_length(_group_coverage(group, config))
        >= config.min_common_span_m
    ]
    ordered = sorted(
        supported,
        key=lambda group: (
            _median([item.offset_m for item in group]),
            min(item.segment.observation_id for item in group),
        ),
    )
    centers = [_median([item.offset_m for item in group]) for group in ordered]
    seen = set()
    for first_index, second_index in itertools.combinations(range(len(ordered)), 2):
        spacing = centers[second_index] - centers[first_index]
        if spacing <= config.wall_cluster_tolerance_m:
            continue
        progression = [first_index, second_index]
        initial_model = (ordered[first_index], ordered[second_index])
        seen.add(_model_signature(initial_model))
        yield initial_model
        cursor = second_index
        while True:
            target = centers[cursor] + spacing
            matches = []
            for candidate_index in range(cursor + 1, len(ordered)):
                difference = abs(centers[candidate_index] - target)
                if centers[candidate_index] > target + config.equal_spacing_tolerance_m:
                    break
                if difference <= config.equal_spacing_tolerance_m:
                    coverage = _interval_length(
                        _group_coverage(ordered[candidate_index], config)
                    )
                    matches.append((difference, -coverage, candidate_index))
            if not matches:
                break
            cursor = min(matches)[2]
            progression.append(cursor)
            for length in range(2, len(progression) + 1):
                model = tuple(ordered[index] for index in progression[:length])
                signature = _model_signature(model)
                if signature not in seen:
                    seen.add(signature)
                    yield model


def _candidate_is_equivalent(first, second, config):
    """Collapse angle-grid duplicates while retaining distinct evidence families."""
    if len(first.groups) != len(second.groups):
        return False
    if _axial_difference_deg(first.angle_deg, second.angle_deg) > 1.0:
        return False
    first_ids = {item.segment.observation_id for group in first.groups for item in group}
    second_ids = {item.segment.observation_id for group in second.groups for item in group}
    union = first_ids | second_ids
    if not union or len(first_ids & second_ids) / len(union) < 0.7:
        return False
    first_offsets = [
        _median([item.offset_m for item in group]) for group in first.groups
    ]
    second_offsets = [
        _median([item.offset_m for item in group]) for group in second.groups
    ]
    return all(
        abs(left - right) <= config.wall_cluster_tolerance_m
        for left, right in zip(first_offsets, second_offsets)
    )


def _raise_if_partial_mode_is_ambiguous(fits, selected, config):
    """Flag an alternative equal-spacing progression with incomplete coverage."""
    selected_ids = {
        item.segment.observation_id
        for group in selected.groups
        for item in group
    }
    selected_offsets = [
        _median([item.offset_m for item in group]) for group in selected.groups
    ]
    angle = selected.angle_deg
    aligned = [
        item
        for item in fits
        if _axial_difference_deg(item[1].direction_deg, angle)
        <= config.max_model_orientation_spread_deg
    ]
    all_groups = _cluster_offsets_bounded(
        _build_candidates(aligned, angle, config),
        config.wall_cluster_tolerance_m,
    )
    minimum_partial_extent = (
        selected.common_coverage_m * config.partial_mode_min_extent_ratio
    )
    for group in all_groups:
        group_ids = {item.segment.observation_id for item in group}
        if (
            group_ids & selected_ids
            or len(group_ids) < config.partial_mode_min_observations
        ):
            continue
        intervals = _group_coverage(group, config)
        coverage = _interval_length(intervals)
        longitudinal_extent = intervals[-1][1] - intervals[0][0]
        if longitudinal_extent < minimum_partial_extent:
            continue
        offset = _median([item.offset_m for item in group])
        if min(abs(offset - selected_offset) for selected_offset in selected_offsets) <= (
            config.wall_cluster_tolerance_m
        ):
            continue
        candidate_offsets = sorted((*selected_offsets, offset))
        candidate_spacings = [
            second - first
            for first, second in zip(candidate_offsets, candidate_offsets[1:])
        ]
        if any(spacing <= config.wall_cluster_tolerance_m for spacing in candidate_spacings):
            continue
        candidate_spacing = _median(candidate_spacings)
        if max(
            abs(spacing - candidate_spacing) for spacing in candidate_spacings
        ) <= config.equal_spacing_tolerance_m:
            selected_summary = _wall_model_summary(selected)
            selected_summary["candidate_type"] = "selected_wall_model"
            partial_summary = {
                "selected": False,
                "candidate_type": "partial_offset_mode",
                "row_direction_deg": angle,
                "wall_count": len(candidate_offsets),
                "row_spacing_m": candidate_spacing,
                "normal_offset_m": offset,
                "unique_coverage_m": coverage,
                "longitudinal_extent_m": [
                    intervals[0][0],
                    intervals[-1][1],
                ],
                "observation_count": len(group_ids),
                "support_discontinuous": len(intervals) > 1,
            }
            raise InsufficientObservationsError(
                "Ambiguous field model: repeated observations support an additional "
                f"partial equal-spacing offset mode near {offset:.3f} m, with "
                f"{coverage:.2f} m observed across {longitudinal_extent:.2f} m.",
                model_selection_candidates=[selected_summary, partial_summary],
            )


def _wall_model_summary(candidate, selected=False):
    return {
        "selected": bool(selected),
        "row_direction_deg": candidate.angle_deg,
        "wall_count": len(candidate.groups),
        "row_spacing_m": candidate.spacing_m,
        "spacing_residual_m": candidate.spacing_residual_m,
        "common_coverage_m": candidate.common_coverage_m,
        "orientation_spread_deg": candidate.orientation_spread_deg,
        "score": candidate.score,
        "walls": [
            {
                "normal_offset_m": _median([item.offset_m for item in group]),
                "unique_coverage_m": candidate.coverage_by_group_m[index],
                "observation_count": len(
                    {item.segment.observation_id for item in group}
                ),
            }
            for index, group in enumerate(candidate.groups)
        ],
    }


def _select_wall_model(fits, config):
    """Jointly select orientation and supported offset-mode count from evidence."""
    ordered_fits = sorted(fits, key=lambda item: item[0].observation_id)
    raw_candidates = {}
    for family in _orientation_families(ordered_fits, config):
        angle_deg = family.angle_deg
        candidates = _build_candidates(family.members, angle_deg, config)
        groups = _cluster_offsets_bounded(
            candidates, config.wall_cluster_tolerance_m
        )
        for groups_for_model in _spaced_group_models(groups, config):
            model = _evaluate_wall_model(
                groups_for_model,
                angle_deg,
                config,
                orientation_pool=family.members,
            )
            if model is None:
                continue
            signature = (round(angle_deg, 3), _model_signature(model.groups))
            previous = raw_candidates.get(signature)
            if previous is None or model.score > previous.score:
                raw_candidates[signature] = model
    if not raw_candidates:
        raise InsufficientObservationsError(
            "No orientation and equally spaced wall-mode model has the required "
            "common observed coverage."
        )

    ranked_raw = sorted(
        raw_candidates.values(), key=lambda item: (-item.score, item.angle_deg)
    )
    refinement_margin = max(
        0.2, config.model_ambiguity_relative_tolerance * 4.0
    )
    raw_by_angle_and_count = {}
    for candidate in ranked_raw:
        key = (round(candidate.angle_deg, 3), len(candidate.groups))
        raw_by_angle_and_count.setdefault(key, []).append(candidate)
    refinement_candidates = []
    for candidates_at_angle in raw_by_angle_and_count.values():
        best_score = candidates_at_angle[0].score
        refinement_candidates.extend(
            candidate
            for candidate in candidates_at_angle
            if candidate.score >= best_score * (1.0 - refinement_margin)
        )
    refined_by_signature = {}
    for raw in refinement_candidates:
        try:
            angle, groups, group_fits = _refine_wall_association(
                raw.groups,
                raw.angle_deg,
                config,
                candidate_pool=raw.orientation_pool,
            )
        except InsufficientObservationsError:
            continue
        refined = _evaluate_wall_model(
            groups,
            angle,
            config,
            group_fits,
            orientation_pool=raw.orientation_pool,
        )
        if refined is None:
            continue
        signature = (round(refined.angle_deg, 3), _model_signature(refined.groups))
        previous = refined_by_signature.get(signature)
        if previous is None or refined.score > previous.score:
            refined_by_signature[signature] = refined
    if not refined_by_signature:
        raise InsufficientObservationsError(
            "All candidate wall models failed residual and coverage revalidation."
        )

    ranked = sorted(
        refined_by_signature.values(),
        key=lambda item: (-item.score, item.angle_deg, len(item.groups)),
    )
    distinct = []
    for candidate in ranked:
        if not any(
            _candidate_is_equivalent(candidate, existing, config)
            for existing in distinct
        ):
            distinct.append(candidate)
    winner = distinct[0]
    if len(distinct) > 1:
        runner_up = distinct[1]
        minimum_score = winner.score * (
            1.0 - config.model_ambiguity_relative_tolerance
        )
        if runner_up.score >= minimum_score:
            summaries = [
                _wall_model_summary(candidate)
                for candidate in (winner, runner_up)
            ]
            raise InsufficientObservationsError(
                "Ambiguous field model: comparable orientation/count candidates "
                f"remain ({summaries}).",
                model_selection_candidates=summaries,
            )
    _raise_if_partial_mode_is_ambiguous(fits, winner, config)
    summaries = tuple(
        _wall_model_summary(candidate, selected=(index == 0))
        for index, candidate in enumerate(distinct[:5])
    )
    return winner, summaries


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


def _classified_endpoint_claim(
    evidence_items,
    along,
    normal,
    normal_offset_m,
    extreme_s_m,
    terminal_sign,
    endpoint_candidate_tolerance_m,
    endpoint_support_consistency_tolerance_m,
):
    """Return a physical endpoint claim only when repeated views agree.

    A claim needs at least two distinct captures whose terminal points agree
    within the support-consistency tolerance, whose longitudinal position sits
    at the wall track extreme, and whose boundary evidence shows the wall
    surface ending rather than being clipped, occluded or merely re-segmented.
    """
    from .endpoints import (
        ENDPOINT_CLASS_PHYSICAL_ENDPOINT,
        MIN_DEPTH_BOUNDARY_M,
        MIN_PIXEL_CLEARANCE_PX,
        requests_color_mask,
    )

    usable = []
    for item in evidence_items:
        if item.endpoint_class != ENDPOINT_CLASS_PHYSICAL_ENDPOINT:
            continue
        if item.status != "observed" or item.visibility != "visible":
            continue
        if item.image_border_clearance_px < MIN_PIXEL_CLEARANCE_PX:
            continue
        if item.camera_odom_xyz_m is None or item.outside_odom_xyz_m is None:
            continue
        boundary = item.boundary_pair
        inside_uv = boundary.get("inside_pixel_uv")
        outside_uv = boundary.get("outside_pixel_uv")
        inside_depth = boundary.get("inside_depth_m", item.depth_m)
        outside_depth = boundary.get("outside_depth_m")
        inside_rgb = boundary.get("inside_rgb")
        outside_rgb = boundary.get("outside_rgb")
        outside_clearance = boundary.get("outside_image_border_clearance_px", -1)
        if (
            not isinstance(inside_uv, (list, tuple))
            or tuple(inside_uv) != tuple(item.pixel_uv)
            or not isinstance(outside_uv, (list, tuple))
        ):
            continue
        if (
            isinstance(outside_clearance, bool)
            or not isinstance(outside_clearance, int)
            or outside_clearance < MIN_PIXEL_CLEARANCE_PX
        ):
            continue
        if (
            not isinstance(inside_depth, (int, float))
            or not isinstance(outside_depth, (int, float))
            or not math.isfinite(float(inside_depth))
            or not math.isfinite(float(outside_depth))
            or float(outside_depth) - float(inside_depth) < MIN_DEPTH_BOUNDARY_M
        ):
            continue
        if item.mask_source is None:
            # Compatibility for older evidence that predates mask-decision
            # provenance. New evidence must retain and consume its original
            # decision rather than being reclassified from RGB samples.
            has_target_transition = (
                requests_color_mask(inside_rgb) is True
                and requests_color_mask(outside_rgb) is False
            )
        else:
            has_target_transition = (
                item.inside_is_target is True and item.outside_is_target is False
            )
        if not has_target_transition:
            continue
        offset = item.odom_xyz_m[0] * normal[0] + item.odom_xyz_m[1] * normal[1]
        if abs(offset - normal_offset_m) > endpoint_candidate_tolerance_m:
            continue
        s_value = item.odom_xyz_m[0] * along[0] + item.odom_xyz_m[1] * along[1]
        # Candidate-to-support alignment is a strict 2D gate, separate from the
        # looser per-candidate uncertainty tolerance. Axial and lateral error
        # both matter when assigning a boundary to this support endpoint.
        support_alignment_tolerance_m = min(
            endpoint_candidate_tolerance_m,
            endpoint_support_consistency_tolerance_m,
        )
        if abs(s_value - extreme_s_m) > support_alignment_tolerance_m:
            continue
        support_alignment_error_m = math.hypot(
            s_value - extreme_s_m,
            offset - normal_offset_m,
        )
        if support_alignment_error_m > support_alignment_tolerance_m:
            continue
        # A reported physical edge cannot sit well inside the continuously
        # observed wall support. Permit only a small penetration explained by
        # that capture's stated endpoint uncertainty.
        interior_distance = (
            s_value - extreme_s_m
            if terminal_sign < 0.0
            else extreme_s_m - s_value
        )
        interior_slack = min(
            endpoint_candidate_tolerance_m,
            max(item.uncertainty_1sigma_m * 3.0, 0.02),
        )
        if interior_distance > interior_slack:
            continue
        outside_s = (
            item.outside_odom_xyz_m[0] * along[0]
            + item.outside_odom_xyz_m[1] * along[1]
        )
        if terminal_sign * (outside_s - s_value) <= 0.0:
            continue
        usable.append((s_value, item))
    if len(usable) < 2:
        return None
    if len({item.timestamp_ns for _, item in usable}) < 2:
        return None
    if len({item.source_observation_id for _, item in usable}) < 2:
        return None
    points = [(item.odom_xyz_m[0], item.odom_xyz_m[1]) for _, item in usable]
    spread = max(
        (math.dist(first, second) for first, second in itertools.combinations(points, 2)),
        default=0.0,
    )
    if spread > endpoint_support_consistency_tolerance_m:
        return None
    positions = [item.camera_odom_xyz_m[:2] for _, item in usable]
    separation = max(
        (
            math.dist(first, second)
            for first, second in itertools.combinations(positions, 2)
        ),
        default=0.0,
    )
    if separation < _MIN_ENDPOINT_VIEW_POSE_SEPARATION_M:
        return None
    sigma = max(item.uncertainty_1sigma_m for _, item in usable)
    sigma = max(sigma, spread / 2.0)
    if sigma > endpoint_candidate_tolerance_m:
        return None
    mean_s = sum(s_value for s_value, _ in usable) / len(usable)
    point = (
        mean_s * along[0] + normal_offset_m * normal[0],
        mean_s * along[1] + normal_offset_m * normal[1],
    )
    return {
        "point": point,
        "s_m": mean_s,
        "sigma_m": sigma,
        "evidence": tuple(item for _, item in usable),
        "method": "multi_view_visible_terminal_edge",
    }


def _endpoint_provenance_record(claim, candidate, extent_s_m, tolerance_m):
    """Serialize one wall end into the validator's endpoint_provenance shape."""
    if claim is not None:
        evidence = []
        for item in claim["evidence"]:
            evidence.append(
                {
                    "evidence_type": "visible_terminal_edge",
                    "source_observation_id": item.source_observation_id,
                    "timestamp_ns": item.timestamp_ns,
                    "pixel_uv": list(item.pixel_uv),
                    "depth_m": item.depth_m,
                    "odom_xyz_m": list(item.odom_xyz_m),
                    "camera_odom_xyz_m": list(item.camera_odom_xyz_m),
                    "outside_odom_xyz_m": list(item.outside_odom_xyz_m),
                    "tf_lookup_stamp_ns": item.tf_lookup_stamp_ns,
                    "camera_info_stamp_ns": item.camera_info_stamp_ns,
                    "visibility": item.visibility,
                    "boundary_pair": dict(item.boundary_pair),
                    "image_border_clearance_px": item.image_border_clearance_px,
                    "mask_source": item.mask_source,
                    "inside_is_target": item.inside_is_target,
                    "outside_is_target": item.outside_is_target,
                    "notes": item.notes,
                }
            )
        return {
            "status": "observed",
            "method": claim["method"],
            "uncertainty_1sigma_m": claim["sigma_m"],
            "evidence": evidence,
        }
    return {
        "status": "inferred",
        "method": "insufficient_physical_endpoint_evidence",
        "uncertainty_1sigma_m": tolerance_m,
        "evidence": [],
    }


def _wall_estimate(
    group,
    angle_deg,
    normal_offset_m,
    group_fit,
    endpoint_candidate_tolerance_m=0.15,
    endpoint_support_consistency_tolerance_m=0.1,
    max_unobserved_gap_m=0.75,
    endpoint_evidence_items=None,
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
    if endpoint_evidence_items is None:
        endpoint_items = [
            evidence
            for item in group
            for evidence in item.segment.endpoint_evidence
        ]
    else:
        endpoint_items = list(endpoint_evidence_items)
    has_classified_evidence = bool(endpoint_items)
    start_claim = end_claim = None
    if has_classified_evidence:
        start_claim = _classified_endpoint_claim(
            endpoint_items,
            along,
            normal,
            normal_offset_m,
            start_m,
            -1.0,
            endpoint_candidate_tolerance_m,
            endpoint_support_consistency_tolerance_m,
        )
        end_claim = _classified_endpoint_claim(
            endpoint_items,
            along,
            normal,
            normal_offset_m,
            end_m,
            1.0,
            endpoint_candidate_tolerance_m,
            endpoint_support_consistency_tolerance_m,
        )
        start_candidate = (
            (start_claim["s_m"], start_claim["point"]) if start_claim else None
        )
        end_candidate = (
            (end_claim["s_m"], end_claim["point"]) if end_claim else None
        )
    else:
        # Legacy 2D coordinates have no boundary class, raw-frame reference,
        # or uncertainty. They may not establish an observed physical end.
        start_candidate = None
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
    provenance = (
        _endpoint_provenance_record(
            start_claim,
            start_candidate,
            start_extent_m,
            endpoint_candidate_tolerance_m,
        ),
        _endpoint_provenance_record(
            end_claim,
            end_candidate,
            end_extent_m,
            endpoint_candidate_tolerance_m,
        ),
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
        endpoint_provenance=provenance,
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
    if len(fits) < 2:
        raise InsufficientObservationsError(
            f"At least two usable line segments are required; found {len(fits)}."
        )

    selected_model, model_summaries = _select_wall_model(fits, config)
    angle = selected_model.angle_deg
    selected_groups = list(selected_model.groups)
    group_fits = list(selected_model.group_fits or ())
    if len(group_fits) != len(selected_groups):
        raise InsufficientObservationsError(
            "Selected wall model is missing its refined line fits."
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
    endpoint_evidence_items = tuple(
        evidence
        for segment in dataset.segments
        for evidence in segment.endpoint_evidence
    )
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
            endpoint_evidence_items=endpoint_evidence_items,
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
    unique_wall_coverage = [
        _interval_length(wall.observed_coverage_intervals_m)
        for wall in wall_estimates
    ]
    residual_weights = [max(coverage, 1e-9) for coverage in unique_wall_coverage]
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
    support_quality = sum(
        min(1.0, coverage / max(2.0 * config.min_common_span_m, 1e-9))
        for coverage in unique_wall_coverage
    ) / len(unique_wall_coverage)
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
        model_selection_candidates=model_summaries,
    )
