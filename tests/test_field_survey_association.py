"""Regression tests for bounded-width wall association and orientation selection."""

import math
import unittest
from dataclasses import replace
from unittest import mock

from geozigzag.field_survey import estimator as estimator_module
from geozigzag.field_survey.estimator import (
    _SegmentCandidate,
    _associate_candidates_to_modes,
    _build_candidates,
    _cluster_offsets_bounded,
    _median,
    _refine_wall_association,
    _select_orientation,
    _select_wall_model,
    estimate_field,
)
from geozigzag.field_survey.line_fit import fit_segment_line
from geozigzag.field_survey.models import (
    EstimatorConfig,
    InsufficientObservationsError,
    SurveyDataset,
    WallSegmentObservation,
)
from geozigzag.field_survey.synthetic import make_parallel_wall_case


def _candidate(offset_m):
    return _SegmentCandidate(segment=None, fit=None, offset_m=offset_m, start_m=0.0, end_m=1.0)


def _single_linkage(offsets, tolerance_m):
    """Reference implementation of the previous chaining-prone clustering."""
    groups = []
    for offset in sorted(offsets):
        if not groups or offset - groups[-1][-1] > tolerance_m:
            groups.append([offset])
        else:
            groups[-1].append(offset)
    return groups


def _fit_all(dataset, config):
    fits = []
    for segment in dataset.segments:
        try:
            fits.append((segment, fit_segment_line(segment.points_enu_m, config)))
        except InsufficientObservationsError:
            continue
    return fits


def _rename_segment(segment, observation_id):
    return replace(
        segment,
        observation_id=observation_id,
        endpoint_evidence=tuple(
            replace(
                evidence,
                source_observation_id=observation_id,
            )
            for evidence in segment.endpoint_evidence
        ),
    )


def _combine_cases(*cases):
    segments = []
    for prefix, case in enumerate(cases):
        segments.extend(
            _rename_segment(segment, f"family-{prefix}-{segment.observation_id}")
            for segment in case.dataset.segments
        )
    return SurveyDataset(cases[0].dataset.origin_wgs84, tuple(segments))


def _associate(dataset, config):
    """Replay the association pipeline and return the accepted groups."""
    fits = _fit_all(dataset, config)
    selected, _ = _select_wall_model(fits, config)
    refined_angle = selected.angle_deg
    refined_groups = selected.groups
    refined_groups = sorted(
        refined_groups, key=lambda group: _median([item.offset_m for item in group])
    )
    return refined_angle, refined_groups


def _group_width(group, angle_deg):
    theta = math.radians(angle_deg)
    normal = math.cos(theta), -math.sin(theta)
    values = [
        point[0] * normal[0] + point[1] * normal[1]
        for item in group
        for point in item.fit.inlier_points_enu_m
    ]
    return max(values) - min(values)


def _misaligned_long_segment(offset_m, true_direction_deg, error_deg, length_m):
    """A long segment centred on the wall but rotated by ``error_deg``."""
    true_theta = math.radians(true_direction_deg)
    true_normal = math.cos(true_theta), -math.sin(true_theta)
    rotated_theta = math.radians(true_direction_deg + error_deg)
    rotated_along = math.sin(rotated_theta), math.cos(rotated_theta)
    centre = offset_m * true_normal[0], offset_m * true_normal[1]
    points = []
    for index in range(40):
        along_position = -length_m / 2.0 + index * length_m / 39.0
        points.append(
            (
                centre[0] + along_position * rotated_along[0],
                centre[1] + along_position * rotated_along[1],
                0.2,
            )
        )
    return WallSegmentObservation(
        observation_id="misaligned-long-frame",
        timestamp_ns=10**12,
        points_enu_m=tuple(points),
    )


class BoundedWidthClusteringTests(unittest.TestCase):
    def test_bounded_width_clustering_does_not_chain_across_walls(self):
        offsets = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]
        tolerance_m = 0.25

        chained = _single_linkage(offsets, tolerance_m)
        self.assertEqual(len(chained), 1)
        self.assertGreater(chained[0][-1] - chained[0][0], tolerance_m)

        bounded = _cluster_offsets_bounded(
            [_candidate(offset) for offset in offsets], tolerance_m
        )
        self.assertGreater(len(bounded), 1)
        for group in bounded:
            values = [item.offset_m for item in group]
            self.assertLessEqual(max(values) - min(values), tolerance_m)

    def test_bounded_width_clustering_keeps_dense_wall_intact(self):
        offsets = [-1.0, -0.98, -1.02, -0.99, 0.0, 0.01, -0.01, 1.0, 1.02, 0.99]
        groups = _cluster_offsets_bounded(
            [_candidate(offset) for offset in offsets], 0.25
        )
        self.assertEqual(len(groups), 3)
        self.assertEqual([len(group) for group in groups], [4, 3, 3])


class OrientationSelectionTests(unittest.TestCase):
    def test_competing_orientation_families_select_the_better_supported_one(self):
        # The competing family has more segments because its views are shorter.
        # Unique longitudinal coverage and spatial-mode support must decide.
        dominant = make_parallel_wall_case(
            seed=101,
            row_direction_deg=0.0,
            wall_count=3,
            wall_length_m=10.0,
            segment_length_m=2.0,
            noise_std_m=0.01,
        )
        competing = make_parallel_wall_case(
            seed=202,
            row_direction_deg=60.0,
            wall_count=2,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )
        self.assertGreater(
            len(competing.dataset.segments), len(dominant.dataset.segments)
        )
        dataset = _combine_cases(dominant, competing)

        estimate = estimate_field(dataset, EstimatorConfig())

        angular_error = abs(
            (estimate.row_direction_deg - 0.0 + 90.0) % 180.0 - 90.0
        )
        self.assertLess(angular_error, 0.5)
        self.assertAlmostEqual(estimate.row_spacing_m, 1.0, delta=0.05)
        self.assertEqual(len(estimate.wall_offsets_m), 3)
        self.assertTrue(estimate.model_selection_candidates[0]["selected"])
        self.assertEqual(estimate.model_selection_candidates[0]["wall_count"], 3)

    def test_comparable_orientation_models_are_reported_as_ambiguous(self):
        first = make_parallel_wall_case(
            seed=111,
            row_direction_deg=12.0,
            wall_count=3,
            row_spacing_m=1.1,
            wall_length_m=9.0,
            segment_length_m=1.0,
            noise_std_m=0.01,
        )
        second = make_parallel_wall_case(
            seed=222,
            row_direction_deg=71.0,
            wall_count=3,
            row_spacing_m=1.1,
            wall_length_m=9.0,
            segment_length_m=1.0,
            noise_std_m=0.01,
        )

        with self.assertRaisesRegex(InsufficientObservationsError, "Ambiguous") as error:
            estimate_field(_combine_cases(first, second), EstimatorConfig())
        candidates = error.exception.model_selection_candidates
        self.assertGreaterEqual(len(candidates), 2)
        self.assertTrue(
            all(candidate["wall_count"] == 3 for candidate in candidates[:2])
        )

    def test_midpoint_between_orientation_families_is_not_a_valid_model(self):
        first = make_parallel_wall_case(
            seed=131,
            row_direction_deg=37.0,
            wall_count=3,
            row_spacing_m=1.0,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )
        second = make_parallel_wall_case(
            seed=232,
            row_direction_deg=53.0,
            wall_count=3,
            row_spacing_m=1.0,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )

        with self.assertRaisesRegex(InsufficientObservationsError, "Ambiguous") as error:
            estimate_field(_combine_cases(first, second), EstimatorConfig())
        self.assertNotIn("45.0", str(error.exception))

    def test_orientation_selection_ignores_expected_geometry(self):
        case = make_parallel_wall_case(
            seed=303,
            row_direction_deg=112.0,
            wall_count=3,
            row_spacing_m=1.7,
            wall_length_m=12.0,
            segment_length_m=0.6,
            noise_std_m=0.01,
        )
        config = EstimatorConfig()
        fits = _fit_all(case.dataset, config)

        angle, members = _select_orientation(fits, config)

        angular_error = abs((angle - 112.0 + 90.0) % 180.0 - 90.0)
        self.assertLess(angular_error, 0.5)
        self.assertGreater(len(members), 0)


class ResidualFilterTests(unittest.TestCase):
    def test_long_misaligned_observation_does_not_widen_the_wall_cluster(self):
        case = make_parallel_wall_case(
            seed=404,
            row_direction_deg=0.0,
            wall_count=3,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )
        misaligned = _misaligned_long_segment(
            offset_m=-1.0, true_direction_deg=0.0, error_deg=8.0, length_m=7.0
        )
        dataset = SurveyDataset(
            origin_wgs84=case.dataset.origin_wgs84,
            segments=case.dataset.segments + (misaligned,),
        )
        config = EstimatorConfig()

        angle, groups = _associate(dataset, config)

        accepted_ids = {
            item.segment.observation_id for group in groups for item in group
        }
        self.assertNotIn("misaligned-long-frame", accepted_ids)
        for group in groups:
            self.assertLessEqual(
                _group_width(group, angle), config.wall_cluster_tolerance_m
            )
        offsets = [_median([item.offset_m for item in group]) for group in groups]
        for offset, expected in zip(offsets, (-1.0, 0.0, 1.0)):
            self.assertAlmostEqual(offset, expected, delta=0.05)

    def test_outliers_do_not_break_wall_association(self):
        case = make_parallel_wall_case(
            seed=505,
            row_direction_deg=25.0,
            wall_count=3,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.02,
            outlier_probability=0.15,
            missing_observation_probability=0.1,
        )
        config = EstimatorConfig()

        angle, groups = _associate(case.dataset, config)

        self.assertEqual(len(groups), 3)
        for group in groups:
            self.assertLessEqual(
                _group_width(group, angle), config.wall_cluster_tolerance_m
            )
        offsets = [_median([item.offset_m for item in group]) for group in groups]
        for offset, expected in zip(offsets, (-1.0, 0.0, 1.0)):
            self.assertAlmostEqual(offset, expected, delta=0.06)


class WallCountTests(unittest.TestCase):
    def test_two_wall_case_is_inferred_with_default_config(self):
        case = make_parallel_wall_case(
            seed=606,
            row_direction_deg=15.0,
            wall_count=2,
            row_spacing_m=1.2,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )
        estimate = estimate_field(case.dataset, EstimatorConfig())

        self.assertEqual(len(estimate.wall_offsets_m), 2)
        self.assertEqual(estimate.lane_count, 1)
        self.assertAlmostEqual(estimate.row_spacing_m, 1.2, delta=0.05)
        self.assertAlmostEqual(
            estimate.wall_offsets_m[1] - estimate.wall_offsets_m[0], 1.2, delta=0.05
        )

    def test_four_wall_case_is_inferred_with_default_config(self):
        case = make_parallel_wall_case(
            seed=707,
            row_direction_deg=70.0,
            wall_count=4,
            row_spacing_m=0.9,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )
        estimate = estimate_field(case.dataset, EstimatorConfig())

        self.assertEqual(len(estimate.wall_offsets_m), 4)
        self.assertEqual(estimate.lane_count, 3)
        self.assertAlmostEqual(estimate.row_spacing_m, 0.9, delta=0.05)
        spacings = [
            second - first
            for first, second in zip(
                estimate.wall_offsets_m, estimate.wall_offsets_m[1:]
            )
        ]
        for spacing in spacings:
            self.assertAlmostEqual(spacing, 0.9, delta=0.05)

    def test_refined_orientation_reassociates_segments_split_by_noisy_heading(self):
        case = make_parallel_wall_case(
            seed=61,
            wall_count=3,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.03,
            endpoint_evidence=True,
        )

        estimate = estimate_field(case.dataset, EstimatorConfig())

        observations_per_wall = (
            case.truth.nominal_observation_count // case.truth.wall_count
        )
        self.assertTrue(estimate.walls)
        self.assertTrue(
            all(wall.observation_count == observations_per_wall for wall in estimate.walls),
            [wall.observation_count for wall in estimate.walls],
        )

    def test_missing_views_on_one_wall_do_not_remove_its_supported_mode(self):
        case = make_parallel_wall_case(
            seed=717,
            row_direction_deg=28.0,
            wall_count=3,
            row_spacing_m=1.15,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.015,
        )
        segments = tuple(
            segment
            for segment in case.dataset.segments
            if segment.observation_id != "wall-3-frame-10"
        )
        estimate = estimate_field(
            SurveyDataset(case.dataset.origin_wgs84, segments), EstimatorConfig()
        )

        self.assertEqual(len(estimate.wall_offsets_m), 3)
        self.assertAlmostEqual(estimate.row_spacing_m, 1.15, delta=0.06)

    def test_duplicate_observations_do_not_change_model_score_or_geometry(self):
        case = make_parallel_wall_case(
            seed=727,
            row_direction_deg=53.0,
            wall_count=3,
            row_spacing_m=1.05,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.012,
        )
        duplicated = _combine_cases(case, case)

        original = estimate_field(case.dataset, EstimatorConfig())
        repeated = estimate_field(duplicated, EstimatorConfig())

        self.assertEqual(len(repeated.wall_offsets_m), len(original.wall_offsets_m))
        self.assertAlmostEqual(repeated.row_direction_deg, original.row_direction_deg, delta=1e-6)
        self.assertAlmostEqual(repeated.row_spacing_m, original.row_spacing_m, delta=1e-6)
        for first, second in zip(original.wall_offsets_m, repeated.wall_offsets_m):
            self.assertAlmostEqual(first, second, delta=1e-6)
        self.assertAlmostEqual(
            repeated.model_selection_candidates[0]["score"],
            original.model_selection_candidates[0]["score"],
            delta=1e-6,
        )
        self.assertAlmostEqual(repeated.confidence, original.confidence, delta=1e-6)

    def test_legacy_expected_count_does_not_change_inferred_model(self):
        case = make_parallel_wall_case(
            seed=808,
            wall_count=3,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )
        estimates = [
            estimate_field(case.dataset, EstimatorConfig(expected_wall_count=count))
            for count in (2, 3, 4)
        ]
        for estimate in estimates:
            self.assertEqual(len(estimate.wall_offsets_m), 3)
        self.assertEqual(
            [estimate.row_direction_deg for estimate in estimates],
            [estimates[0].row_direction_deg] * len(estimates),
        )
        self.assertEqual(
            [estimate.wall_offsets_m for estimate in estimates],
            [estimates[0].wall_offsets_m] * len(estimates),
        )

    def test_reordering_observations_does_not_change_selected_geometry(self):
        case = make_parallel_wall_case(
            seed=818,
            row_direction_deg=37.0,
            wall_count=4,
            row_spacing_m=1.3,
            wall_length_m=9.0,
            segment_length_m=0.6,
            noise_std_m=0.015,
        )
        reversed_dataset = SurveyDataset(
            case.dataset.origin_wgs84, tuple(reversed(case.dataset.segments))
        )

        forward = estimate_field(case.dataset, EstimatorConfig())
        reversed_estimate = estimate_field(reversed_dataset, EstimatorConfig())

        self.assertEqual(len(forward.wall_offsets_m), len(reversed_estimate.wall_offsets_m))
        self.assertAlmostEqual(forward.row_direction_deg, reversed_estimate.row_direction_deg, delta=1e-6)
        self.assertAlmostEqual(forward.row_spacing_m, reversed_estimate.row_spacing_m, delta=1e-6)
        for first, second in zip(forward.wall_offsets_m, reversed_estimate.wall_offsets_m):
            self.assertAlmostEqual(first, second, delta=1e-6)


class RefinementRevalidationTests(unittest.TestCase):
    def test_reassociation_rejects_mode_without_refined_support(self):
        with self.assertRaisesRegex(InsufficientObservationsError, "selected wall mode"):
            _associate_candidates_to_modes([], [[]], 0.0, EstimatorConfig())

    def test_refinement_revalidates_width_and_residuals_after_refit(self):
        case = make_parallel_wall_case(
            seed=909,
            row_direction_deg=40.0,
            wall_count=3,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.02,
            outlier_probability=0.1,
        )
        config = EstimatorConfig()
        fits = _fit_all(case.dataset, config)
        selected, _ = _select_wall_model(fits, config)
        refined_angle, refined_groups, group_fits = _refine_wall_association(
            selected.groups, selected.angle_deg, config
        )
        self.assertEqual(len(refined_groups), len(selected.groups))
        self.assertEqual(len(group_fits), len(selected.groups))
        for group in refined_groups:
            self.assertLessEqual(
                _group_width(group, refined_angle),
                config.wall_cluster_tolerance_m,
            )
        for fit in group_fits:
            self.assertLessEqual(fit.rmse_m, config.point_inlier_threshold_m)

    def test_refinement_continues_when_equal_size_mode_members_swap(self):
        case = make_parallel_wall_case(
            seed=919,
            row_direction_deg=17.0,
            wall_count=2,
            row_spacing_m=1.2,
            wall_length_m=6.0,
            segment_length_m=1.0,
            noise_std_m=0.005,
            endpoint_evidence=False,
        )
        config = EstimatorConfig()
        fits = _fit_all(case.dataset, config)
        groups = _cluster_offsets_bounded(
            _build_candidates(fits, case.truth.row_direction_deg, config),
            config.wall_cluster_tolerance_m,
        )
        self.assertEqual(len(groups), 2)
        stable_angle, stable_groups, _ = _refine_wall_association(
            groups, case.truth.row_direction_deg, config
        )
        calls = []

        def swap_once(candidates, refined_groups, angle_deg, active_config):
            calls.append(tuple(
                tuple(sorted(item.segment.observation_id for item in group))
                for group in refined_groups
            ))
            if len(calls) == 1:
                return [refined_groups[1], refined_groups[0]]
            return refined_groups

        with mock.patch.object(
            estimator_module,
            "_associate_candidates_to_modes",
            side_effect=swap_once,
        ):
            _refine_wall_association(
                stable_groups,
                stable_angle,
                config,
                candidate_pool=fits,
            )

        self.assertEqual(len(calls), 2)


if __name__ == "__main__":
    unittest.main()
