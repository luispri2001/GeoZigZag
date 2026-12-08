"""Regression tests for bounded-width wall association and orientation selection."""

import math
import unittest
from dataclasses import replace

from geozigzag.field_survey import estimator as estimator_module
from geozigzag.field_survey.estimator import (
    _SegmentCandidate,
    _build_candidates,
    _choose_equal_spaced_clusters,
    _cluster_offsets_bounded,
    _median,
    _refine_wall_association,
    _select_orientation,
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


def _associate(dataset, config):
    """Replay the association pipeline and return the accepted groups."""
    fits = _fit_all(dataset, config)
    angle, members = _select_orientation(fits, config)
    candidates = _build_candidates(members, angle, config)
    groups = _cluster_offsets_bounded(candidates, config.wall_cluster_tolerance_m)
    selected, _, _ = _choose_equal_spaced_clusters(
        groups, config.expected_wall_count, config.equal_spacing_tolerance_m
    )
    refined_angle, refined_groups, _ = _refine_wall_association(
        selected, angle, config
    )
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
        # The competing family has more segments but only two walls, so it cannot
        # explain the expected wall count. Segment count alone must not win.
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
        dataset = SurveyDataset(
            origin_wgs84=dominant.dataset.origin_wgs84,
            segments=dominant.dataset.segments
            + tuple(
                replace(
                    segment,
                    observation_id=f"competing-{segment.observation_id}",
                    endpoint_evidence=tuple(
                        replace(
                            evidence,
                            source_observation_id=(
                                f"competing-{evidence.source_observation_id}"
                            ),
                        )
                        for evidence in segment.endpoint_evidence
                    ),
                )
                for segment in competing.dataset.segments
            ),
        )

        estimate = estimate_field(dataset, EstimatorConfig())

        angular_error = abs(
            (estimate.row_direction_deg - 0.0 + 90.0) % 180.0 - 90.0
        )
        self.assertLess(angular_error, 0.5)
        self.assertAlmostEqual(estimate.row_spacing_m, 1.0, delta=0.05)
        self.assertEqual(len(estimate.wall_offsets_m), 3)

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
    def test_two_wall_case_is_reconstructed_without_hardcoded_count(self):
        case = make_parallel_wall_case(
            seed=606,
            row_direction_deg=15.0,
            wall_count=2,
            row_spacing_m=1.2,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )
        config = EstimatorConfig(expected_wall_count=2)

        estimate = estimate_field(case.dataset, config)

        self.assertEqual(len(estimate.wall_offsets_m), 2)
        self.assertEqual(estimate.lane_count, 1)
        self.assertAlmostEqual(estimate.row_spacing_m, 1.2, delta=0.05)
        self.assertAlmostEqual(
            estimate.wall_offsets_m[1] - estimate.wall_offsets_m[0], 1.2, delta=0.05
        )

    def test_four_wall_case_is_reconstructed_without_hardcoded_count(self):
        case = make_parallel_wall_case(
            seed=707,
            row_direction_deg=70.0,
            wall_count=4,
            row_spacing_m=0.9,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )
        config = EstimatorConfig(expected_wall_count=4)

        estimate = estimate_field(case.dataset, config)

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

    def test_expected_wall_count_mismatch_is_reported(self):
        case = make_parallel_wall_case(
            seed=808,
            wall_count=3,
            wall_length_m=10.0,
            segment_length_m=0.5,
            noise_std_m=0.01,
        )
        with self.assertRaisesRegex(InsufficientObservationsError, "wall clusters"):
            estimate_field(case.dataset, EstimatorConfig(expected_wall_count=4))


class RefinementRevalidationTests(unittest.TestCase):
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
        angle, members = _select_orientation(fits, config)
        candidates = _build_candidates(members, angle, config)
        groups = _cluster_offsets_bounded(
            candidates, config.wall_cluster_tolerance_m
        )
        selected, _, _ = _choose_equal_spaced_clusters(
            groups, config.expected_wall_count, config.equal_spacing_tolerance_m
        )

        refined_angle, refined_groups, group_fits = _refine_wall_association(
            selected, angle, config
        )

        self.assertEqual(len(refined_groups), config.expected_wall_count)
        self.assertEqual(len(group_fits), config.expected_wall_count)
        for group in refined_groups:
            self.assertLessEqual(
                _group_width(group, refined_angle),
                config.wall_cluster_tolerance_m,
            )
        for fit in group_fits:
            self.assertLessEqual(fit.rmse_m, config.point_inlier_threshold_m)


if __name__ == "__main__":
    unittest.main()
