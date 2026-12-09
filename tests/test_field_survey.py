import math
import unittest
from dataclasses import replace
from unittest import mock

from pyproj import Geod

from geozigzag.field_survey.estimator import estimate_field
from geozigzag.field_survey.line_fit import SegmentLineFit, fit_segment_line
from geozigzag.field_survey.estimator import _orientation_consensus
from geozigzag.field_survey.geography import (
    enu_to_wgs84,
    point_from_row_coordinates,
    row_basis,
    wgs84_to_enu,
)
from geozigzag.field_survey.models import (
    EstimatorConfig,
    InsufficientObservationsError,
    PlannerSettings,
    SurveyDataset,
    TimedRobotPose,
    WallSegmentObservation,
)
from geozigzag.field_survey.synthetic import make_parallel_wall_case
from geozigzag.field_survey.payload import build_planner_payload, build_survey_output
from geozigzag.field_survey.validation import evaluate_estimate
from geozigzag.field_survey import validation as field_validation
from geozigzag.field_survey.visualization import render_survey_svg
from geozigzag.robot import RobotProfile
from geozigzag.geometry import ll_to_xy


class ObservationContractTests(unittest.TestCase):
    def test_wall_segment_rejects_nonfinite_coordinates(self):
        with self.assertRaisesRegex(ValueError, "finite"):
            WallSegmentObservation(
                observation_id="frame-1-wall-1",
                timestamp_ns=1,
                points_enu_m=((0.0, 0.0, math.nan), (0.0, 1.0, 0.2)),
            )

    def test_dataset_rejects_invalid_wgs84_origin(self):
        segment = WallSegmentObservation(
            observation_id="frame-1-wall-1",
            timestamp_ns=1,
            points_enu_m=((0.0, 0.0, 0.2), (0.0, 1.0, 0.2)),
        )
        with self.assertRaisesRegex(ValueError, "WGS84"):
            SurveyDataset(origin_wgs84=(91.0, -5.0), segments=(segment,))

    def test_synthetic_observations_are_seeded_and_truth_is_separate(self):
        case_a = make_parallel_wall_case(
            seed=17,
            noise_std_m=0.025,
            missing_observation_probability=0.15,
            outlier_probability=0.05,
        )
        case_b = make_parallel_wall_case(
            seed=17,
            noise_std_m=0.025,
            missing_observation_probability=0.15,
            outlier_probability=0.05,
        )

        self.assertEqual(case_a.dataset, case_b.dataset)
        self.assertEqual(case_a.truth, case_b.truth)
        self.assertNotIn("truth", vars(case_a.dataset))
        self.assertEqual(case_a.truth.wall_count, 3)
        self.assertEqual(len(case_a.truth.lane_offsets_m), 2)
        self.assertLess(
            len(case_a.dataset.segments), case_a.truth.nominal_observation_count
        )

        angle = math.radians(case_a.truth.row_direction_deg)
        normal = math.cos(angle), -math.sin(angle)
        residuals = [
            min(
                abs(point[0] * normal[0] + point[1] * normal[1] - offset)
                for offset in case_a.truth.wall_offsets_m
            )
            for segment in case_a.dataset.segments
            for point in segment.points_enu_m
        ]
        self.assertTrue(any(residual > 0.2 for residual in residuals))
        self.assertTrue(any(0.01 < residual <= 0.2 for residual in residuals))
        candidate_points = [
            point
            for segment in case_a.dataset.segments
            for point in segment.endpoint_candidates_enu_m
        ]
        self.assertTrue(candidate_points)
        self.assertTrue(
            any(
                min(math.dist(point, endpoint) for wall in case_a.truth.wall_endpoints_enu_m for endpoint in wall)
                > 1e-5
                for point in candidate_points
            )
        )


class RobustLineFitTests(unittest.TestCase):
    def test_single_long_transverse_segment_cannot_outvote_many_row_segments(self):
        fits = [
            SegmentLineFit(
                direction_deg=0.0,
                normal_offset_m=float(index),
                longitudinal_extent_m=(0.0, 0.5),
                inlier_points_enu_m=(),
                inlier_count=10,
                total_points=10,
                inlier_ratio=1.0,
                rmse_m=0.0,
            )
            for index in range(60)
        ]
        fits.append(
            SegmentLineFit(
                direction_deg=90.0,
                normal_offset_m=0.0,
                longitudinal_extent_m=(0.0, 50.0),
                inlier_points_enu_m=(),
                inlier_count=100,
                total_points=100,
                inlier_ratio=1.0,
                rmse_m=0.0,
            )
        )
        angle, support, _ = _orientation_consensus(fits, 7.0)
        self.assertLess(min(angle, 180.0 - angle), 0.1)
        self.assertEqual(len(support), 60)

    def test_line_fit_uses_horizontal_projection_and_rejects_outliers(self):
        bearing_deg = 35.0
        theta = math.radians(bearing_deg)
        along = math.sin(theta), math.cos(theta)
        normal = math.cos(theta), -math.sin(theta)
        points = []
        for index in range(31):
            s = -2.0 + index * 0.13
            points.append(
                (
                    1.2 * normal[0] + s * along[0],
                    1.2 * normal[1] + s * along[1],
                    (index % 6) * 0.1,
                )
            )
        points.extend(((5.0, -4.0, 0.1), (-3.0, 7.0, 0.4), (0.0, 0.0, 0.2)))

        fit = fit_segment_line(tuple(points), EstimatorConfig())

        self.assertAlmostEqual(fit.direction_deg, bearing_deg, delta=0.05)
        self.assertEqual(fit.inlier_count, 31)
        self.assertLess(fit.rmse_m, 1e-8)
        self.assertAlmostEqual(fit.normal_offset_m, 1.2, places=7)

    def test_line_fit_rejects_observations_without_horizontal_span(self):
        points = tuple((1.0, 2.0, index * 0.1) for index in range(8))
        with self.assertRaisesRegex(InsufficientObservationsError, "horizontal span"):
            fit_segment_line(points, EstimatorConfig())

    def test_large_point_cloud_does_not_materialize_all_point_pairs(self):
        points = tuple((0.2 * index, 0.0, 0.1) for index in range(128))
        with mock.patch(
            "geozigzag.field_survey.line_fit.itertools.combinations",
            side_effect=AssertionError("quadratic pair materialization"),
        ):
            fit = fit_segment_line(points, EstimatorConfig())
        self.assertAlmostEqual(fit.direction_deg, 90.0, delta=0.01)


class FieldEstimationTests(unittest.TestCase):
    def test_three_noisy_walls_give_two_interior_lanes_and_first_lane_anchor(self):
        case = make_parallel_wall_case(
            seed=26,
            row_direction_deg=35.0,
            noise_std_m=0.02,
            missing_observation_probability=0.12,
            outlier_probability=0.05,
        )

        estimate = estimate_field(case.dataset, EstimatorConfig())

        self.assertAlmostEqual(estimate.row_direction_deg, 35.0, delta=0.25)
        self.assertAlmostEqual(estimate.row_spacing_m, 1.0, delta=0.04)
        refined_spacing = (
            estimate.wall_offsets_m[1] - estimate.wall_offsets_m[0]
            + estimate.wall_offsets_m[2] - estimate.wall_offsets_m[1]
        ) / 2.0
        self.assertAlmostEqual(estimate.row_spacing_m, refined_spacing, places=8)
        self.assertEqual(estimate.lane_count, 2)
        self.assertEqual(len(estimate.lane_offsets_m), 2)
        self.assertAlmostEqual(estimate.lane_offsets_m[0], -0.5, delta=0.03)
        self.assertAlmostEqual(estimate.lane_offsets_m[1], 0.5, delta=0.03)
        self.assertGreater(estimate.common_coverage_m, 8.0)
        self.assertGreater(estimate.observation_count, 10)
        self.assertAlmostEqual(estimate.survey_distance_m, 9.5, delta=0.1)
        self.assertLess(estimate.mean_line_residual_m, 0.04)
        self.assertGreater(estimate.confidence, 0.7)
        self.assertAlmostEqual(estimate.row_anchor_enu_m[0] * math.cos(math.radians(35.0)) - estimate.row_anchor_enu_m[1] * math.sin(math.radians(35.0)), -0.5, delta=0.03)
        self.assertEqual(
            estimate.walls[0].endpoint_status,
            ("observed", "observed"),
        )

    def test_orientation_is_axial_and_endpoint_status_is_inferred_without_edge_evidence(self):
        case = make_parallel_wall_case(
            seed=29,
            row_direction_deg=179.0,
            noise_std_m=0.01,
            endpoint_evidence=False,
        )
        estimate = estimate_field(case.dataset, EstimatorConfig())

        angular_error = abs((estimate.row_direction_deg - 179.0 + 90.0) % 180.0 - 90.0)
        self.assertLess(angular_error, 0.15)
        self.assertEqual(estimate.walls[0].endpoint_status, ("inferred", "inferred"))

    def test_observed_endpoint_evidence_sets_common_extent_not_noisy_point_extrema(self):
        case = make_parallel_wall_case(
            seed=61,
            noise_std_m=0.03,
            endpoint_evidence=True,
        )

        estimate = estimate_field(case.dataset)

        self.assertTrue(
            all(wall.endpoint_status == ("observed", "observed") for wall in estimate.walls)
        )
        self.assertAlmostEqual(estimate.common_longitudinal_extent_m[0], -5.0, delta=0.15)
        self.assertAlmostEqual(estimate.common_longitudinal_extent_m[1], 5.0, delta=0.15)

    def test_missing_wall_is_inferred_and_insufficient_common_extent_is_reported(self):
        case = make_parallel_wall_case(seed=31)
        missing_wall = SurveyDataset(
            origin_wgs84=case.dataset.origin_wgs84,
            segments=tuple(
                segment
                for segment in case.dataset.segments
                if not segment.observation_id.startswith("wall-3-")
            ),
            robot_poses=case.dataset.robot_poses,
        )
        estimate = estimate_field(missing_wall, EstimatorConfig())
        self.assertEqual(len(estimate.wall_offsets_m), 2)
        self.assertAlmostEqual(estimate.row_spacing_m, 1.0, delta=0.05)

        short_case = make_parallel_wall_case(
            seed=37,
            wall_length_m=1.5,
            segment_length_m=0.5,
        )
        with self.assertRaisesRegex(InsufficientObservationsError, "[Cc]ommon observed"):
            estimate_field(short_case.dataset, EstimatorConfig())

    def test_disconnected_endpoint_patches_do_not_count_as_full_wall_coverage(self):
        case = make_parallel_wall_case(
            seed=83,
            noise_std_m=0.005,
            endpoint_evidence=True,
        )
        sparse_center = tuple(
            segment
            for segment in case.dataset.segments
            if not segment.observation_id.startswith("wall-2-")
            or segment.observation_id.endswith("frame-1")
            or segment.observation_id.endswith("frame-20")
        )
        dataset = SurveyDataset(
            origin_wgs84=case.dataset.origin_wgs84,
            segments=sparse_center,
            robot_poses=case.dataset.robot_poses,
        )
        with self.assertRaisesRegex(InsufficientObservationsError, "partial equal-spacing") as error:
            estimate_field(dataset)
        candidates = error.exception.model_selection_candidates
        self.assertEqual(len(candidates), 2)
        self.assertTrue(
            any(candidate.get("candidate_type") == "selected_wall_model" for candidate in candidates)
        )
        partial = next(
            candidate
            for candidate in candidates
            if candidate.get("candidate_type") == "partial_offset_mode"
        )
        extent = partial["longitudinal_extent_m"]
        self.assertGreaterEqual(extent[1] - extent[0], 5.0)
        self.assertLess(partial["unique_coverage_m"], extent[1] - extent[0])

    def test_disconnected_point_groups_inside_one_observation_do_not_count_as_coverage(self):
        segments = []
        for wall_index, offset in enumerate((-1.0, 0.0, 1.0)):
            points = tuple(
                (offset, along, 0.2 + 0.02 * sample_index)
                for low, high in ((-5.0, -4.8), (4.8, 5.0))
                for sample_index, along in enumerate(
                    low + index * (high - low) / 5.0 for index in range(6)
                )
            )
            segments.append(
                WallSegmentObservation(
                    observation_id=f"wall-{wall_index + 1}-sparse-frame",
                    timestamp_ns=wall_index,
                    points_enu_m=points,
                )
            )
        dataset = SurveyDataset(
            origin_wgs84=(42.0, -5.0),
            segments=tuple(segments),
        )
        with self.assertRaisesRegex(InsufficientObservationsError, "Common observed"):
            estimate_field(dataset)

    def test_config_contracts_reject_unsafe_thresholds(self):
        with self.assertRaisesRegex(ValueError, "wall count"):
            EstimatorConfig(expected_wall_count=1)
        with self.assertRaisesRegex(ValueError, "ambiguity tolerance"):
            EstimatorConfig(model_ambiguity_relative_tolerance=1.0)
        with self.assertRaisesRegex(ValueError, "Model orientation spread"):
            EstimatorConfig(max_model_orientation_spread_deg=45.0)
        with self.assertRaisesRegex(ValueError, "Partial mode observation"):
            EstimatorConfig(partial_mode_min_observations=1)
        with self.assertRaisesRegex(ValueError, "Partial mode extent ratio"):
            EstimatorConfig(partial_mode_min_extent_ratio=1.0)
        with self.assertRaisesRegex(ValueError, "max_orientation_weight_m"):
            EstimatorConfig(max_orientation_weight_m=0.0)
        with self.assertRaisesRegex(ValueError, "max_unobserved_gap_m"):
            EstimatorConfig(max_unobserved_gap_m=0.0)
        with self.assertRaisesRegex(ValueError, "endpoint_candidate_tolerance_m"):
            EstimatorConfig(endpoint_candidate_tolerance_m=0.0)
        with self.assertRaisesRegex(
            ValueError, "endpoint_support_consistency_tolerance_m"
        ):
            EstimatorConfig(endpoint_support_consistency_tolerance_m=0.0)
        with self.assertRaisesRegex(ValueError, "[Pp]oint spacing"):
            PlannerSettings(point_spacing_m=0.05)
        with self.assertRaisesRegex(ValueError, "alignment tolerance"):
            PlannerSettings(endpoint_alignment_tolerance_m=0.0)
        with self.assertRaisesRegex(ValueError, "offset tolerance"):
            PlannerSettings(endpoint_offset_tolerance_m=0.0)
        with self.assertRaisesRegex(ValueError, "heading"):
            TimedRobotPose(1, (0.0, 0.0), heading_rad=math.nan)


class GeographicPayloadTests(unittest.TestCase):
    def test_local_geodesy_matches_independent_wgs84_distance_at_100m(self):
        geod = Geod(ellps="WGS84")
        origin = (42.0, -5.0)
        expected_lon, expected_lat, _ = geod.fwd(origin[1], origin[0], 0.0, 100.0)
        actual = ll_to_xy(expected_lat, expected_lon, *origin)
        self.assertAlmostEqual(actual[0], 0.0, delta=0.005)
        self.assertAlmostEqual(actual[1], 100.0, delta=0.005)

    def test_enu_wgs84_round_trip_and_anchor_convention_at_multiple_bearings(self):
        origin = (42.0, -5.0)
        for bearing in (0.0, 35.0, 90.0):
            with self.subTest(bearing=bearing):
                local = (12.3, -4.5)
                geographic = enu_to_wgs84(local, origin)
                recovered = wgs84_to_enu(geographic, origin)
                self.assertAlmostEqual(recovered[0], local[0], delta=0.001)
                self.assertAlmostEqual(recovered[1], local[1], delta=0.001)

                case = make_parallel_wall_case(
                    seed=41,
                    row_direction_deg=bearing,
                    noise_std_m=0.005,
                    endpoint_evidence=True,
                )
                estimate = estimate_field(case.dataset)
                payload = build_planner_payload(estimate, PlannerSettings())
                anchor = wgs84_to_enu(payload["row_anchor"], origin)
                theta = math.radians(payload["row_direction_deg"])
                positive_normal = math.cos(theta), -math.sin(theta)
                self.assertAlmostEqual(
                    anchor[0] * positive_normal[0] + anchor[1] * positive_normal[1],
                    -0.5,
                    delta=0.03,
                )

    def test_payload_keeps_robot_settings_separate_and_uses_observed_endpoints(self):
        case = make_parallel_wall_case(
            seed=43,
            row_direction_deg=35.0,
            noise_std_m=0.005,
            endpoint_evidence=True,
        )
        estimate = estimate_field(case.dataset)
        robot = RobotProfile(kind="skid_steer", clearance_m=0.45, headland_m=2.2)
        settings = PlannerSettings(point_spacing_m=0.7, start_corner="se", robot=robot)

        payload = build_planner_payload(estimate, settings)

        self.assertEqual(
            set(payload),
            {
                "vertices",
                "row_spacing_m",
                "row_direction_deg",
                "row_anchor",
                "lane_count",
                "crop_walls",
                "point_spacing_m",
                "start_corner",
                "robot",
            },
        )
        self.assertEqual(payload["lane_count"], 2)
        self.assertAlmostEqual(payload["row_spacing_m"], 1.0, delta=0.02)
        self.assertEqual(payload["point_spacing_m"], 0.7)
        self.assertEqual(payload["start_corner"], "se")
        self.assertEqual(payload["robot"]["kind"], "skid_steer")
        self.assertEqual(payload["robot"]["clearance_m"], 0.45)
        self.assertEqual(len(payload["crop_walls"]), 3)
        self.assertTrue(
            all(wall.endpoint_status == ("observed", "observed") for wall in estimate.walls)
        )

        vertices_enu = [wgs84_to_enu(point, estimate.origin_wgs84) for point in payload["vertices"]]
        theta = math.radians(estimate.row_direction_deg)
        along = math.sin(theta), math.cos(theta)
        low_s = min(x * along[0] + y * along[1] for x, y in vertices_enu)
        high_s = max(x * along[0] + y * along[1] for x, y in vertices_enu)
        inset = robot.clearance_m + robot.headland_m
        self.assertAlmostEqual(
            low_s + inset,
            estimate.common_longitudinal_extent_m[0]
            - robot.clearance_m
            - settings.turn_clearance_margin_m,
            delta=0.02,
        )
        self.assertAlmostEqual(
            high_s - inset,
            estimate.common_longitudinal_extent_m[1]
            + robot.clearance_m
            + settings.turn_clearance_margin_m,
            delta=0.02,
        )

    def test_inferred_endpoints_report_insufficient_evidence_for_planner_payload(self):
        case = make_parallel_wall_case(
            seed=53,
            endpoint_evidence=False,
        )
        estimate = estimate_field(case.dataset)

        with self.assertRaisesRegex(InsufficientObservationsError, "endpoint evidence"):
            build_planner_payload(estimate, PlannerSettings())

    def test_survey_output_preserves_diagnostics_when_payload_is_not_ready(self):
        case = make_parallel_wall_case(seed=59, endpoint_evidence=False)
        estimate = estimate_field(case.dataset)

        output = build_survey_output(estimate, PlannerSettings())

        self.assertFalse(output["planner_ready"])
        self.assertIsNone(output["planner_payload"])
        self.assertIn("endpoint evidence", output["insufficient_observations"])
        self.assertGreater(output["diagnostics"]["confidence"]["value"], 0.0)
        self.assertIn("mean_line_m", output["diagnostics"]["residuals"])
        self.assertGreater(output["diagnostics"]["coverage"]["observation_count"], 0)
        self.assertEqual(
            output["diagnostics"]["walls"][0]["endpoint_status"],
            ["inferred", "inferred"],
        )

    def test_survey_output_does_not_claim_route_feasibility_without_planner_result(self):
        case = make_parallel_wall_case(seed=89, endpoint_evidence=True)
        estimate = estimate_field(case.dataset)
        output = build_survey_output(estimate, PlannerSettings())
        self.assertTrue(output["payload_ready"])
        self.assertIsNone(output["planner_ready"])
        self.assertEqual(output["planner_feasibility"], "not_evaluated")

    def test_payload_rejects_non_aligned_wall_endpoints(self):
        case = make_parallel_wall_case(seed=97, endpoint_evidence=True)
        estimate = estimate_field(case.dataset)
        walls = list(estimate.walls)
        center = walls[1]
        walls[1] = replace(
            center,
            endpoints_enu_m=((0.0, -6.0), (0.0, 6.0)),
            longitudinal_extent_m=(-6.0, 6.0),
        )
        misaligned = replace(estimate, walls=tuple(walls))
        with self.assertRaisesRegex(InsufficientObservationsError, "alignment"):
            build_planner_payload(misaligned, PlannerSettings())

    def test_interior_endpoint_candidates_cannot_trim_observed_wall_extents(self):
        case = make_parallel_wall_case(seed=107, noise_std_m=0.005)
        along, normal = row_basis(case.truth.row_direction_deg)
        segments = []
        for segment in case.dataset.segments:
            candidates = []
            for point in segment.endpoint_candidates_enu_m:
                longitudinal = point[0] * along[0] + point[1] * along[1]
                lateral = point[0] * normal[0] + point[1] * normal[1]
                inward = longitudinal + (0.6 if longitudinal < 0 else -0.6)
                candidates.append(
                    point_from_row_coordinates(
                        inward, lateral, case.truth.row_direction_deg
                    )
                )
            # Isolate the legacy 2D candidate contract: without the raw RGB-D
            # boundary evidence, these coordinates cannot become observed ends.
            segments.append(
                replace(
                    segment,
                    endpoint_candidates_enu_m=tuple(candidates),
                    endpoint_evidence=(),
                )
            )
        dataset = SurveyDataset(
            origin_wgs84=case.dataset.origin_wgs84,
            segments=tuple(segments),
            robot_poses=case.dataset.robot_poses,
        )
        estimate = estimate_field(dataset)
        self.assertAlmostEqual(estimate.common_coverage_m, 10.0, delta=0.15)
        self.assertTrue(
            any(status == "inferred" for wall in estimate.walls for status in wall.endpoint_status)
        )
        output = build_survey_output(estimate, PlannerSettings())
        self.assertFalse(output["payload_ready"])

    def test_candidate_inside_continuous_end_support_does_not_make_payload_ready(self):
        case = make_parallel_wall_case(
            seed=47,
            noise_std_m=0.005,
            endpoint_evidence=True,
        )
        along, normal = row_basis(case.truth.row_direction_deg)
        segments = []
        for segment in case.dataset.segments:
            if segment.observation_id != "wall-2-frame-20":
                segments.append(segment)
                continue
            extended_points = []
            for point in segment.points_enu_m:
                longitudinal = point[0] * along[0] + point[1] * along[1]
                lateral = point[0] * normal[0] + point[1] * normal[1]
                extended_xy = point_from_row_coordinates(
                    longitudinal + 0.14,
                    lateral,
                    case.truth.row_direction_deg,
                )
                extended_points.append((*extended_xy, point[2]))
            segments.append(replace(segment, points_enu_m=tuple(extended_points)))
        dataset = SurveyDataset(
            origin_wgs84=case.dataset.origin_wgs84,
            segments=tuple(segments),
            robot_poses=case.dataset.robot_poses,
        )
        estimate = estimate_field(dataset)
        center_wall = min(estimate.walls, key=lambda wall: abs(wall.normal_offset_m))
        self.assertIn("inferred", center_wall.endpoint_status)
        output = build_survey_output(estimate, PlannerSettings())
        self.assertFalse(output["payload_ready"])

    def test_payload_checks_clearance_against_exported_wall_endpoints(self):
        case = make_parallel_wall_case(seed=109, endpoint_evidence=True)
        estimate = estimate_field(case.dataset)
        walls = list(estimate.walls)
        middle = walls[1]
        walls[1] = replace(
            middle,
            endpoints_enu_m=((0.5, -5.0), (0.5, 5.0)),
        )
        displaced_wall = replace(estimate, walls=tuple(walls))
        output = build_survey_output(displaced_wall, PlannerSettings())
        self.assertFalse(output["payload_ready"])
        self.assertIn("fitted wall", output["insufficient_observations"])

    def test_payload_checks_clearance_against_fitted_wall_lines(self):
        case = make_parallel_wall_case(seed=127, endpoint_evidence=True)
        estimate = estimate_field(case.dataset)
        offsets = (0.0, 0.74, 1.8)
        exported_offsets = (-0.05, 0.79, 1.8)
        walls = tuple(
            replace(
                wall,
                normal_offset_m=offset,
                endpoints_enu_m=((exported, -5.0), (exported, 5.0)),
                longitudinal_extent_m=(-5.0, 5.0),
            )
            for wall, offset, exported in zip(
                estimate.walls, offsets, exported_offsets
            )
        )
        close_fit_lines = replace(
            estimate,
            row_direction_deg=0.0,
            row_spacing_m=0.74,
            wall_offsets_m=offsets,
            lane_offsets_m=(0.37, 1.27),
            row_anchor_enu_m=(0.37, 0.0),
            common_longitudinal_extent_m=(-5.0, 5.0),
            walls=walls,
        )
        output = build_survey_output(close_fit_lines, PlannerSettings())
        self.assertFalse(output["payload_ready"])
        self.assertIn("fitted wall", output["insufficient_observations"])

    def test_payload_rejects_lanes_inside_wall_clearance(self):
        case = make_parallel_wall_case(
            seed=101,
            row_spacing_m=0.7,
            noise_std_m=0.005,
            endpoint_evidence=True,
        )
        estimate = estimate_field(case.dataset)
        settings = PlannerSettings(robot=RobotProfile(clearance_m=0.4))
        with self.assertRaisesRegex(InsufficientObservationsError, "clearance"):
            build_planner_payload(estimate, settings)


class FieldValidationAndVisualizationTests(unittest.TestCase):
    def test_synthetic_geometry_metrics_use_truth_only_after_estimation(self):
        case = make_parallel_wall_case(
            seed=67,
            row_direction_deg=35.0,
            noise_std_m=0.015,
            missing_observation_probability=0.05,
            outlier_probability=0.03,
            endpoint_evidence=True,
        )
        estimate = estimate_field(case.dataset)

        metrics = evaluate_estimate(estimate, case.truth)

        self.assertLess(metrics.row_spacing_error_m, 0.04)
        self.assertLess(metrics.row_orientation_error_deg, 0.2)
        self.assertLess(metrics.lane_anchor_lateral_error_m, 0.03)
        self.assertTrue(metrics.lane_count_correct)
        self.assertIsNone(metrics.mean_lateral_route_error_m)
        self.assertIsNone(metrics.max_lateral_route_error_m)
        self.assertIsNone(metrics.collision_free)
        self.assertEqual(metrics.observation_count, estimate.observation_count)
        self.assertAlmostEqual(metrics.survey_distance_m, 9.5, delta=0.1)

    def test_svg_visualization_is_deterministic_and_labels_measurements_and_estimates(self):
        case = make_parallel_wall_case(seed=71, noise_std_m=0.01)
        estimate = estimate_field(case.dataset)

        first = render_survey_svg(case.dataset, estimate, case.truth)
        second = render_survey_svg(case.dataset, estimate, case.truth)

        self.assertEqual(first, second)
        self.assertIn('<svg xmlns="http://www.w3.org/2000/svg"', first)
        self.assertIn('data-role="measured-wall-points"', first)
        self.assertIn('data-role="estimated-walls"', first)
        self.assertIn('data-role="estimated-lanes"', first)
        self.assertIn('data-role="ground-truth"', first)

    def test_anchor_validation_is_invariant_to_axial_orientation_reversal(self):
        case = make_parallel_wall_case(
            seed=2,
            row_direction_deg=0.0,
            noise_std_m=0.005,
            endpoint_evidence=True,
        )
        estimate = estimate_field(case.dataset)
        metrics = evaluate_estimate(estimate, case.truth)
        self.assertLess(metrics.row_orientation_error_deg, 0.01)
        self.assertLess(metrics.lane_anchor_lateral_error_m, 0.03)

    def test_anchor_validation_detects_switch_to_the_other_lane(self):
        case = make_parallel_wall_case(
            seed=113,
            row_direction_deg=35.0,
            noise_std_m=0.005,
        )
        estimate = estimate_field(case.dataset)
        second_lane_anchor = point_from_row_coordinates(
            0.0, estimate.lane_offsets_m[1], estimate.row_direction_deg
        )
        switched = replace(estimate, row_anchor_enu_m=second_lane_anchor)
        metrics = evaluate_estimate(switched, case.truth)
        self.assertGreater(metrics.lane_anchor_lateral_error_m, 0.9)

    def test_lane_assignment_scales_without_factorial_permutation_search(self):
        path_offsets = [[lane + 0.01] * 4 for lane in reversed(range(10))]
        with mock.patch(
            "itertools.permutations",
            side_effect=AssertionError("factorial lane assignment"),
        ):
            assignments = field_validation._assign_rows_to_lane_indices(
                path_offsets, list(range(10))
            )
        self.assertEqual(assignments, tuple(reversed(range(10))))

    def test_duplicate_planner_paths_fail_lane_count_and_inflate_route_error(self):
        case = make_parallel_wall_case(seed=103, endpoint_evidence=True)
        estimate = estimate_field(case.dataset)
        path = [
            enu_to_wgs84(point, case.truth.origin_wgs84)
            for point in ((-0.5, -4.0), (-0.5, 0.0), (-0.5, 4.0))
        ]
        planner_result = {
            "row_paths": [path, path],
            "waypoints": [
                {"latitude": point[0], "longitude": point[1]} for point in path
            ],
            "robot": {"clearance_m": 0.4},
        }
        metrics = evaluate_estimate(estimate, case.truth, planner_result)
        self.assertFalse(metrics.lane_count_correct)
        self.assertGreater(metrics.mean_lateral_route_error_m, 0.1)
        self.assertGreater(metrics.max_lateral_route_error_m, 0.1)


if __name__ == "__main__":
    unittest.main()
