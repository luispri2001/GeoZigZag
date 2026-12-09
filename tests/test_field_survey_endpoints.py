"""Regression tests for physical wall endpoint classification."""

import math
import unittest
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from geozigzag.field_survey.endpoints import (
    ENDPOINT_CLASS_IMAGE_BOUNDARY,
    ENDPOINT_CLASS_OCCLUSION_BOUNDARY,
    ENDPOINT_CLASS_PHYSICAL_ENDPOINT,
    ENDPOINT_CLASS_SEGMENTATION_BOUNDARY,
    ENDPOINT_CLASS_UNKNOWN,
    MIN_PIXEL_CLEARANCE_PX,
    adjacent_outside_pixel,
    build_endpoint_evidence,
    classify_terminal,
    endpoint_uncertainty,
    image_border_clearance,
    normalize_mask_decision,
    physical_endpoint_candidates,
    requests_color_mask,
)
from geozigzag.field_survey.estimator import estimate_field
from geozigzag.field_survey.models import (
    EndpointEvidence,
    EstimatorConfig,
    SurveyDataset,
    TimedRobotPose,
    WallSegmentObservation,
)
from geozigzag.field_survey.payload import estimate_diagnostics
from geozigzag.field_survey.synthetic import make_parallel_wall_case

ORANGE = (230, 120, 20)
GREY = (120, 120, 120)
WIDTH, HEIGHT = 640, 480


def _evidence(
    *,
    observation_id,
    timestamp_ns,
    which,
    odom_xyz_m,
    endpoint_class=ENDPOINT_CLASS_PHYSICAL_ENDPOINT,
    status="observed",
    visibility="visible",
    clearance=239,
    sigma=0.03,
    camera_odom_xyz_m=None,
    outside_odom_xyz_m=None,
):
    if outside_odom_xyz_m is None:
        x, y, z = odom_xyz_m
        outside_odom_xyz_m = (
            x - 0.2 if which == "local_start" else x + 0.2,
            y,
            z,
        )
    return EndpointEvidence(
        endpoint_class=endpoint_class,
        status=status,
        uncertainty_1sigma_m=sigma,
        source_observation_id=observation_id,
        timestamp_ns=timestamp_ns,
        pixel_uv=(320, 240),
        depth_m=float(odom_xyz_m[2]),
        odom_xyz_m=odom_xyz_m,
        tf_lookup_stamp_ns=timestamp_ns,
        camera_info_stamp_ns=timestamp_ns,
        visibility=visibility,
        boundary_pair={
            "inside_pixel_uv": [320, 240],
            "outside_pixel_uv": [321, 240],
            "inside_depth_m": float(odom_xyz_m[2]),
            "outside_depth_m": float(odom_xyz_m[2]) + 0.5,
            "inside_rgb": [230, 120, 20],
            "outside_rgb": [120, 120, 120],
            "outside_image_border_clearance_px": min(321, 240, WIDTH - 1 - 321, HEIGHT - 1 - 240),
            "image_width_px": WIDTH,
            "image_height_px": HEIGHT,
        },
        image_border_clearance_px=clearance,
        which=which,
        **(
            {"camera_odom_xyz_m": camera_odom_xyz_m}
            if camera_odom_xyz_m is not None
            else {}
        ),
        **(
            {"outside_odom_xyz_m": outside_odom_xyz_m}
            if outside_odom_xyz_m is not None
            else {}
        ),
    )


class ColorMaskTests(unittest.TestCase):
    def test_orange_is_target_and_grey_is_not(self):
        self.assertTrue(requests_color_mask(ORANGE))
        self.assertFalse(requests_color_mask(GREY))

    def test_missing_sample_is_unknown(self):
        self.assertIsNone(requests_color_mask(None))


class MaskDecisionNormalizationTests(unittest.TestCase):
    def test_python_bools_pass_through(self):
        self.assertIs(normalize_mask_decision(True), True)
        self.assertIs(normalize_mask_decision(False), False)

    def test_none_means_no_decision(self):
        self.assertIsNone(normalize_mask_decision(None))

    def test_opencv_uint8_mask_values_are_accepted(self):
        # OpenCV masks are uint8 0/255, not Python bools.
        self.assertIs(normalize_mask_decision(np.uint8(255)), True)
        self.assertIs(normalize_mask_decision(np.uint8(0)), False)

    def test_numpy_boolean_scalars_are_accepted(self):
        self.assertIs(normalize_mask_decision(np.bool_(True)), True)
        self.assertIs(normalize_mask_decision(np.bool_(False)), False)

    def test_plain_integers_zero_and_one_are_accepted(self):
        self.assertIs(normalize_mask_decision(1), True)
        self.assertIs(normalize_mask_decision(0), False)

    def test_malformed_values_are_rejected(self):
        for value in (2, 128, 1.5, "true", object()):
            with self.assertRaises(ValueError):
                normalize_mask_decision(value)

    def test_opencv_uint8_decision_is_not_a_false_segmentation_boundary(self):
        # A genuine transition expressed as uint8 255/0 must classify as a
        # physical endpoint, not as a segmentation artefact.
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
            inside_is_target=np.uint8(255),
            outside_is_target=np.uint8(0),
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_PHYSICAL_ENDPOINT)
        self.assertEqual(result["status"], "observed")
        self.assertEqual(result["mask_source"], "authoritative")
        self.assertIs(result["inside_is_target"], True)
        self.assertIs(result["outside_is_target"], False)

    def test_numpy_bool_decision_is_not_a_false_segmentation_boundary(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
            inside_is_target=np.bool_(True),
            outside_is_target=np.bool_(False),
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_PHYSICAL_ENDPOINT)
        self.assertEqual(result["mask_source"], "authoritative")

    def test_approximation_path_is_labelled(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
        )
        self.assertEqual(result["mask_source"], "rgb_approximation")


class BorderClearanceTests(unittest.TestCase):
    def test_clearance_measures_nearest_border(self):
        self.assertEqual(image_border_clearance(0, 240, WIDTH, HEIGHT), 0)
        self.assertEqual(image_border_clearance(320, 240, WIDTH, HEIGHT), 239)
        self.assertEqual(image_border_clearance(639, 479, WIDTH, HEIGHT), 0)

    def test_outside_pixel_is_four_adjacent_and_continues_outwards(self):
        outside = adjacent_outside_pixel((400, 240), (390, 240), WIDTH, HEIGHT)
        self.assertEqual(outside, (401, 240))
        self.assertEqual(abs(outside[0] - 400) + abs(outside[1] - 240), 1)

    def test_outside_pixel_returns_none_at_border(self):
        self.assertIsNone(adjacent_outside_pixel((639, 240), (630, 240), WIDTH, HEIGHT))


class ClassificationTests(unittest.TestCase):
    def test_image_boundary_when_terminal_is_clipped(self):
        result = classify_terminal(
            inside_uv=(1, 240),
            reference_uv=(10, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_IMAGE_BOUNDARY)
        self.assertEqual(result["status"], "clipped")
        self.assertEqual(result["visibility"], "clipped")
        self.assertLess(result["image_border_clearance_px"], MIN_PIXEL_CLEARANCE_PX)

    def test_physical_endpoint_when_surface_behind_is_farther(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_PHYSICAL_ENDPOINT)
        self.assertEqual(result["status"], "observed")
        self.assertEqual(result["visibility"], "visible")
        self.assertEqual(result["boundary_pair"]["outside_pixel_uv"], [401, 240])

    def test_caller_supplied_mask_decision_overrides_the_approximation(self):
        # A caller that owns an authoritative colour mask (OpenCV) must be able
        # to supply the decision, because the pure-Python approximation can
        # disagree with OpenCV exactly on a hue threshold boundary.
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
            inside_is_target=True,
            outside_is_target=False,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_PHYSICAL_ENDPOINT)
        self.assertEqual(result["status"], "observed")

    def test_caller_supplied_mask_decision_can_downgrade_to_segmentation(self):
        # The authoritative mask says the colour did not transition, so the
        # terminal is a segmentation artefact even though the depth step is
        # large enough for a physical endpoint.
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
            inside_is_target=True,
            outside_is_target=True,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_SEGMENTATION_BOUNDARY)
        self.assertNotEqual(result["status"], "observed")

    def test_partial_mask_injection_never_discards_an_authoritative_negative(self):
        # The review's contradictory case: an explicit negative inside decision
        # plus orange/grey RGB and a large depth step. Recomputing the missing
        # side would discard the negative and false-promote a physical endpoint.
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
            inside_is_target=False,
            outside_is_target=None,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_UNKNOWN)
        self.assertNotEqual(result["status"], "observed")
        self.assertIn("partial_authoritative_mask_decision", result["reasons"])
        self.assertIs(result["inside_is_target"], False)
        self.assertIsNone(result["outside_is_target"])

    def test_partial_mask_injection_with_a_positive_side_stays_unknown(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
            inside_is_target=True,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_UNKNOWN)
        self.assertNotEqual(result["status"], "observed")
        self.assertIs(result["inside_is_target"], True)
        self.assertIsNone(result["outside_is_target"])

    def test_occlusion_boundary_when_surface_behind_is_nearer(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=6.0,
            outside_rgb=GREY,
            outside_depth_m=3.0,
            width=WIDTH,
            height=HEIGHT,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_OCCLUSION_BOUNDARY)
        self.assertEqual(result["status"], "occluded")
        self.assertEqual(result["visibility"], "occluded")

    def test_segmentation_boundary_when_mask_does_not_transition(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=ORANGE,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_SEGMENTATION_BOUNDARY)
        self.assertEqual(result["status"], "ambiguous")
        self.assertNotEqual(result["status"], "observed")

    def test_unknown_when_depth_step_is_ambiguous(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=3.05,
            width=WIDTH,
            height=HEIGHT,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_UNKNOWN)
        self.assertEqual(result["status"], "ambiguous")

    def test_unknown_when_outside_depth_is_invalid(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=0.0,
            width=WIDTH,
            height=HEIGHT,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_UNKNOWN)
        self.assertEqual(result["status"], "ambiguous")

    def test_unknown_when_outside_rgb_sample_is_missing(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=None,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_UNKNOWN)
        self.assertEqual(result["status"], "ambiguous")

    def test_missing_outward_direction_inside_image_is_unknown_not_image_boundary(self):
        result = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(400, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=None,
            outside_depth_m=None,
            width=WIDTH,
            height=HEIGHT,
        )

        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_UNKNOWN)

    def test_outside_sample_near_image_border_is_clipped(self):
        result = classify_terminal(
            inside_uv=(2, 240),
            reference_uv=(10, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
        )
        self.assertEqual(result["endpoint_class"], ENDPOINT_CLASS_IMAGE_BOUNDARY)
        self.assertEqual(result["status"], "clipped")

    def test_never_observed_without_a_real_surface_end(self):
        for outside_rgb, outside_depth in ((ORANGE, 6.0), (GREY, 3.0), (GREY, 3.05)):
            result = classify_terminal(
                inside_uv=(400, 240),
                reference_uv=(390, 240),
                inside_rgb=ORANGE,
                inside_depth_m=3.0,
                outside_rgb=outside_rgb,
                outside_depth_m=outside_depth,
                width=WIDTH,
                height=HEIGHT,
            )
            self.assertNotEqual(result["status"], "observed")


class UncertaintyTests(unittest.TestCase):
    def test_uncertainty_is_bounded_and_positive(self):
        self.assertGreaterEqual(endpoint_uncertainty(0.0, 1.0), 0.02)
        self.assertLessEqual(endpoint_uncertainty(5.0, 100.0), 0.15)

    def test_uncertainty_grows_with_range(self):
        self.assertGreater(endpoint_uncertainty(0.01, 8.0), endpoint_uncertainty(0.01, 1.0))


class EvidenceConstructionTests(unittest.TestCase):
    def test_physical_evidence_requires_a_complete_authoritative_transition(self):
        evidence = _evidence(
            observation_id="frame-1",
            timestamp_ns=123,
            which="local_end",
            odom_xyz_m=(1.0, 2.0, 3.0),
        )

        with self.assertRaisesRegex(ValueError, "complete target-mask transition"):
            replace(
                evidence,
                mask_source="authoritative",
                inside_is_target=True,
                outside_is_target=None,
            )

    def test_build_endpoint_evidence_preserves_provenance(self):
        classification = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
        )
        evidence = build_endpoint_evidence(
            classification,
            observation_id="obs-1",
            timestamp_ns=123,
            which="local_end",
            pixel_uv=(400, 240),
            depth_m=3.0,
            odom_xyz_m=(1.0, 2.0, 3.0),
            tf_lookup_stamp_ns=123,
            camera_info_stamp_ns=123,
            line_rmse_m=0.01,
            camera_odom_xyz_m=(0.0, 0.0, 0.0),
            outside_odom_xyz_m=(1.2, 2.0, 3.0),
        )
        self.assertEqual(evidence.endpoint_class, ENDPOINT_CLASS_PHYSICAL_ENDPOINT)
        self.assertEqual(evidence.source_observation_id, "obs-1")
        self.assertEqual(evidence.tf_lookup_stamp_ns, 123)
        self.assertEqual(evidence.camera_info_stamp_ns, 123)
        self.assertEqual(evidence.boundary_pair["outside_pixel_uv"], (401, 240))
        self.assertEqual(evidence.camera_odom_xyz_m, (0.0, 0.0, 0.0))
        self.assertEqual(evidence.outside_odom_xyz_m, (1.2, 2.0, 3.0))

    def test_build_endpoint_evidence_preserves_authoritative_mask_decisions(self):
        classification = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
            inside_is_target=np.bool_(True),
            outside_is_target=np.uint8(0),
        )
        evidence = build_endpoint_evidence(
            classification,
            observation_id="opencv-obs",
            timestamp_ns=123,
            which="local_end",
            pixel_uv=(400, 240),
            depth_m=3.0,
            odom_xyz_m=(1.0, 2.0, 3.0),
            tf_lookup_stamp_ns=123,
            camera_info_stamp_ns=123,
            line_rmse_m=0.01,
        )

        self.assertEqual(evidence.mask_source, "authoritative")
        self.assertIs(evidence.inside_is_target, True)
        self.assertIs(evidence.outside_is_target, False)

    def test_tf_lookup_must_use_the_observation_timestamp(self):
        classification = classify_terminal(
            inside_uv=(400, 240),
            reference_uv=(390, 240),
            inside_rgb=ORANGE,
            inside_depth_m=3.0,
            outside_rgb=GREY,
            outside_depth_m=6.0,
            width=WIDTH,
            height=HEIGHT,
        )
        with self.assertRaises(ValueError):
            build_endpoint_evidence(
                classification,
                observation_id="obs-1",
                timestamp_ns=123,
                which="local_end",
                pixel_uv=(400, 240),
                depth_m=3.0,
                odom_xyz_m=(1.0, 2.0, 3.0),
                tf_lookup_stamp_ns=124,
                camera_info_stamp_ns=123,
                line_rmse_m=0.01,
            )

    def test_only_physical_endpoints_become_candidates(self):
        physical = _evidence(
            observation_id="a", timestamp_ns=1, which="local_end", odom_xyz_m=(1.0, 0.0, 3.0)
        )
        occluded = _evidence(
            observation_id="b",
            timestamp_ns=2,
            which="local_end",
            odom_xyz_m=(1.0, 0.0, 3.0),
            endpoint_class=ENDPOINT_CLASS_OCCLUSION_BOUNDARY,
            status="occluded",
            visibility="occluded",
        )
        candidates = physical_endpoint_candidates((physical, occluded))
        self.assertEqual(candidates, ((1.0, 0.0),))

    def test_partial_authoritative_transition_cannot_be_a_candidate(self):
        invalid = SimpleNamespace(
            endpoint_class=ENDPOINT_CLASS_PHYSICAL_ENDPOINT,
            status="observed",
            mask_source="authoritative",
            inside_is_target=True,
            outside_is_target=None,
            odom_xyz_m=(1.0, 0.0, 3.0),
        )

        self.assertEqual(physical_endpoint_candidates((invalid,)), ())

    def test_segment_rejects_evidence_from_a_different_capture(self):
        evidence = _evidence(
            observation_id="source-frame",
            timestamp_ns=123,
            which="local_end",
            odom_xyz_m=(1.0, 2.0, 3.0),
        )
        with self.assertRaises(ValueError):
            WallSegmentObservation(
                observation_id="other-frame",
                timestamp_ns=124,
                points_enu_m=((0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
                endpoint_evidence=(evidence,),
            )

    def test_physical_evidence_requires_four_connected_boundary_pixels(self):
        evidence = _evidence(
            observation_id="frame-1",
            timestamp_ns=123,
            which="local_end",
            odom_xyz_m=(1.0, 2.0, 3.0),
        )
        invalid_boundary = dict(evidence.boundary_pair)
        invalid_boundary["outside_pixel_uv"] = [322, 240]

        with self.assertRaisesRegex(ValueError, "adjacent"):
            replace(evidence, boundary_pair=invalid_boundary)

    def test_physical_evidence_requires_matching_inside_pixel_depth(self):
        evidence = _evidence(
            observation_id="frame-1",
            timestamp_ns=123,
            which="local_end",
            odom_xyz_m=(1.0, 2.0, 3.0),
        )
        invalid_boundary = dict(evidence.boundary_pair)
        invalid_boundary["inside_depth_m"] = 2.5

        with self.assertRaisesRegex(ValueError, "inside depth"):
            replace(evidence, boundary_pair=invalid_boundary)

    def test_physical_evidence_rejects_boolean_outside_depth(self):
        evidence = _evidence(
            observation_id="frame-1",
            timestamp_ns=123,
            which="local_end",
            odom_xyz_m=(1.0, 2.0, 3.0),
        )
        invalid_boundary = dict(evidence.boundary_pair)
        invalid_boundary["outside_depth_m"] = True

        with self.assertRaisesRegex(ValueError, "outside depth"):
            replace(evidence, boundary_pair=invalid_boundary)

    def test_camera_info_timestamp_must_be_near_the_capture(self):
        evidence = _evidence(
            observation_id="frame-1",
            timestamp_ns=123,
            which="local_end",
            odom_xyz_m=(1.0, 2.0, 3.0),
        )

        with self.assertRaisesRegex(ValueError, "CameraInfo timestamp"):
            replace(evidence, camera_info_stamp_ns=123 + 50_000_001)

    def test_boundary_provenance_is_copied_and_immutable(self):
        evidence = _evidence(
            observation_id="frame-1",
            timestamp_ns=123,
            which="local_end",
            odom_xyz_m=(1.0, 2.0, 3.0),
        )
        supplied_boundary = dict(evidence.boundary_pair)
        supplied_boundary["inside_pixel_uv"] = [320, 240]
        evidence = replace(evidence, boundary_pair=supplied_boundary)
        original_pixel = evidence.boundary_pair["inside_pixel_uv"]
        supplied_boundary["inside_pixel_uv"][0] = 999

        with self.assertRaisesRegex(TypeError, "immutable"):
            evidence.boundary_pair["inside_depth_m"] = 99.0
        with self.assertRaises(TypeError):
            evidence.boundary_pair["inside_pixel_uv"][0] = 99

        self.assertEqual(evidence.boundary_pair["inside_pixel_uv"], original_pixel)

    def test_synthetic_endpoint_evidence_is_multiview_and_source_labeled(self):
        case = make_parallel_wall_case(seed=19, endpoint_evidence=True)
        evidence = [
            item
            for segment in case.dataset.segments
            for item in segment.endpoint_evidence
        ]
        self.assertTrue(evidence)
        self.assertTrue(all("synthetic" in item.notes for item in evidence))
        for endpoint_side in ("local_start", "local_end"):
            views = [item for item in evidence if item.which == endpoint_side]
            self.assertGreaterEqual(len({item.timestamp_ns for item in views}), 2)


class EstimatorEndpointPromotionTests(unittest.TestCase):
    """The estimator must not promote non-physical evidence to observed."""

    WALL_OFFSETS = (0.0, 1.0)
    SPAN_M = 2.5

    def _dataset(self, evidence_by_observation, candidates_by_observation=None):
        segments = []
        poses = []
        for index in range(6):
            stamp = index * 1_000_000_000
            x = -self.SPAN_M + index * 1.0
            for wall_index, offset in enumerate(self.WALL_OFFSETS):
                points = tuple(
                    (-self.SPAN_M + step * 0.1, offset, 0.5) for step in range(51)
                )
                segments.append(
                    WallSegmentObservation(
                        observation_id=f"obs-{index}-{wall_index}",
                        timestamp_ns=stamp,
                        points_enu_m=points,
                        endpoint_candidates_enu_m=(
                            candidates_by_observation(index, stamp, wall_index)
                            if candidates_by_observation
                            else ()
                        ),
                        endpoint_evidence=evidence_by_observation(
                            index, stamp, wall_index
                        ),
                    )
                )
            poses.append(TimedRobotPose(stamp, (x, 1.0), 0.0))
        return SurveyDataset(
            origin_wgs84=(0.0, 0.0),
            segments=tuple(segments),
            robot_poses=tuple(poses),
        )

    def test_repeated_physical_evidence_promotes_endpoint(self):
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                    camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        statuses = {wall.endpoint_status for wall in estimate.walls}
        self.assertIn(("observed", "observed"), statuses)

    def test_outside_support_alignment_gate_does_not_inflate_repeated_view_spread(self):
        candidate_x = {0: 2.50, 1: 2.54, 2: 2.62}

        def evidence(index, stamp, wall_index):
            if index not in candidate_x:
                return ()
            x = candidate_x[index]
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which="local_end",
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                    camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence),
            EstimatorConfig(expected_wall_count=2),
        )

        for wall in estimate.walls:
            self.assertEqual(wall.endpoint_status[1], "observed")
            evidence_ids = {
                item["source_observation_id"]
                for item in wall.endpoint_provenance[1]["evidence"]
            }
            self.assertEqual(len(evidence_ids), 2)
            self.assertTrue(
                all(item_id.split("-")[1] in {"0", "1"} for item_id in evidence_ids)
            )

    def test_lateral_support_misalignment_cannot_promote_physical_endpoint(self):
        candidate_x = {0: 2.50, 1: 2.54}

        def evidence(index, stamp, wall_index):
            if index not in candidate_x:
                return ()
            x = candidate_x[index]
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which="local_end",
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index] + 0.12, 0.5),
                    camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence),
            EstimatorConfig(expected_wall_count=2),
        )

        for wall in estimate.walls:
            self.assertEqual(wall.endpoint_status[1], "inferred")

    def test_authoritative_mask_decisions_survive_multiview_estimator_promotion(self):
        def authoritative_evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            outside_x = x - 0.2 if which == "local_start" else x + 0.2
            classification = classify_terminal(
                inside_uv=(400, 240),
                reference_uv=(390, 240),
                inside_rgb=ORANGE,
                inside_depth_m=3.0,
                outside_rgb=ORANGE,
                outside_depth_m=6.0,
                width=WIDTH,
                height=HEIGHT,
                inside_is_target=True,
                outside_is_target=False,
            )
            return (
                build_endpoint_evidence(
                    classification,
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    pixel_uv=(400, 240),
                    depth_m=3.0,
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                    tf_lookup_stamp_ns=stamp,
                    camera_info_stamp_ns=stamp,
                    line_rmse_m=0.01,
                    camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
                    outside_odom_xyz_m=(outside_x, self.WALL_OFFSETS[wall_index], 0.5),
                ),
            )

        estimate = estimate_field(
            self._dataset(authoritative_evidence), EstimatorConfig(expected_wall_count=2)
        )

        self.assertTrue(
            all(wall.endpoint_status == ("observed", "observed") for wall in estimate.walls)
        )

    def test_axial_orientation_reversal_keeps_both_physical_ends_observed(self):
        case = make_parallel_wall_case(
            seed=41,
            row_direction_deg=0.0,
            noise_std_m=0.005,
            endpoint_evidence=True,
        )

        estimate = estimate_field(case.dataset)

        self.assertAlmostEqual(estimate.row_direction_deg, 180.0, delta=0.02)
        self.assertTrue(
            all(wall.endpoint_status == ("observed", "observed") for wall in estimate.walls)
        )

    def test_single_view_physical_evidence_stays_inferred(self):
        def evidence(index, stamp, wall_index):
            if index != 0:
                return ()
            return (
                _evidence(
                    observation_id=f"obs-0-{wall_index}",
                    timestamp_ns=stamp,
                    which="local_start",
                    odom_xyz_m=(-self.SPAN_M, self.WALL_OFFSETS[wall_index], 0.5),
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        for wall in estimate.walls:
            self.assertNotEqual(wall.endpoint_status, ("observed", "observed"))

    def test_unclassified_legacy_candidate_never_marks_endpoint_observed(self):
        def no_evidence(index, stamp, wall_index):
            return ()

        def legacy_candidate(index, stamp, wall_index):
            if index == 0:
                return ((-self.SPAN_M, self.WALL_OFFSETS[wall_index]),)
            return ()

        estimate = estimate_field(
            self._dataset(no_evidence, legacy_candidate),
            EstimatorConfig(expected_wall_count=2),
        )
        for wall in estimate.walls:
            self.assertEqual(wall.endpoint_status[0], "inferred")
            for record in wall.endpoint_provenance:
                if record["status"] == "observed":
                    self.assertGreaterEqual(len(record["evidence"]), 2)

    def test_camera_views_must_be_separated_by_at_least_quarter_meter(self):
        def close_camera_evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            camera_x = (0.0, 0.15, 1.0, 1.5)[(0, 1, 4, 5).index(index)]
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                    camera_odom_xyz_m=(camera_x, 0.0, 1.0),
                ),
            )

        dataset = self._dataset(close_camera_evidence)
        estimate = estimate_field(dataset, EstimatorConfig(expected_wall_count=2))
        for wall in estimate.walls:
            self.assertEqual(wall.endpoint_status[0], "inferred")
            self.assertEqual(wall.endpoint_status[1], "observed")

    def test_declared_physical_status_requires_a_raw_target_color_transition(self):
        for inside_rgb, outside_rgb in (
            ([120, 120, 120], [120, 120, 120]),
            ([230, 120, 20], [230, 120, 20]),
        ):
            with self.subTest(inside_rgb=inside_rgb, outside_rgb=outside_rgb):
                def evidence(index, stamp, wall_index):
                    if index not in (0, 1, 4, 5):
                        return ()
                    which = "local_start" if index < 2 else "local_end"
                    x = -self.SPAN_M if index < 2 else self.SPAN_M
                    item = _evidence(
                        observation_id=f"obs-{index}-{wall_index}",
                        timestamp_ns=stamp,
                        which=which,
                        odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                        camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
                    )
                    boundary = dict(item.boundary_pair)
                    boundary["inside_rgb"] = inside_rgb
                    boundary["outside_rgb"] = outside_rgb
                    return (replace(item, boundary_pair=boundary),)

                estimate = estimate_field(
                    self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
                )
                for wall in estimate.walls:
                    self.assertNotEqual(wall.endpoint_status, ("observed", "observed"))

    def test_missing_exact_camera_pose_evidence_keeps_endpoint_inferred(self):
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                ),
            )

        dataset = self._dataset(evidence)
        estimate = estimate_field(dataset, EstimatorConfig(expected_wall_count=2))
        for wall in estimate.walls:
            self.assertEqual(wall.endpoint_status, ("inferred", "inferred"))

    def test_boundary_sample_must_project_beyond_declared_terminal(self):
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            # The outside samples point inward, so they cannot prove the wall
            # terminates at the declared track extreme.
            outside_x = x + 0.2 if which == "local_start" else x - 0.2
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                    camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
                    outside_odom_xyz_m=(outside_x, self.WALL_OFFSETS[wall_index], 0.5),
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        for wall in estimate.walls:
            self.assertEqual(wall.endpoint_status, ("inferred", "inferred"))

    def test_occluded_evidence_never_promotes_endpoint(self):
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                    endpoint_class=ENDPOINT_CLASS_OCCLUSION_BOUNDARY,
                    status="occluded",
                    visibility="occluded",
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        for wall in estimate.walls:
            self.assertNotEqual(wall.endpoint_status, ("observed", "observed"))

    def test_clipped_evidence_never_promotes_endpoint(self):
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                    endpoint_class=ENDPOINT_CLASS_IMAGE_BOUNDARY,
                    status="clipped",
                    visibility="clipped",
                    clearance=0,
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        for wall in estimate.walls:
            self.assertNotEqual(wall.endpoint_status, ("observed", "observed"))

    def test_inconsistent_repeated_views_stay_inferred(self):
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            # The second start view disagrees by 0.4 m, beyond the tolerance.
            offset = 0.4 if index == 1 else 0.0
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    odom_xyz_m=(x + offset, self.WALL_OFFSETS[wall_index], 0.5),
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        for wall in estimate.walls:
            self.assertNotEqual(wall.endpoint_status, ("observed", "observed"))

    def test_provenance_is_emitted_for_every_wall_end(self):
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                    camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        diagnostics = estimate_diagnostics(estimate)
        for wall in diagnostics["walls"]:
            self.assertEqual(len(wall["endpoint_provenance"]), 2)
            for record in wall["endpoint_provenance"]:
                self.assertIn(record["status"], {"observed", "inferred"})
                self.assertGreater(record["uncertainty_1sigma_m"], 0.0)
                self.assertTrue(record["method"])
                if record["status"] == "observed":
                    self.assertGreaterEqual(len(record["evidence"]), 2)
                else:
                    self.assertEqual(record["evidence"], [])

    def test_observed_provenance_carries_timestamp_and_tf_provenance(self):
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            return (
                _evidence(
                    observation_id=f"obs-{index}-{wall_index}",
                    timestamp_ns=stamp,
                    which=which,
                    odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                    camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        diagnostics = estimate_diagnostics(estimate)
        observed = [
            record
            for wall in diagnostics["walls"]
            for record in wall["endpoint_provenance"]
            if record["status"] == "observed"
        ]
        self.assertTrue(observed)
        for record in observed:
            for item in record["evidence"]:
                self.assertEqual(item["evidence_type"], "visible_terminal_edge")
                self.assertEqual(item["tf_lookup_stamp_ns"], item["timestamp_ns"])
                self.assertEqual(item["camera_info_stamp_ns"], item["timestamp_ns"])
                self.assertEqual(item["visibility"], "visible")
                self.assertGreaterEqual(
                    item["image_border_clearance_px"], MIN_PIXEL_CLEARANCE_PX
                )

    def test_authoritative_mask_decision_survives_estimator_promotion(self):
        # The RGB samples are deliberately ambiguous for the approximation: the
        # inside pixel is grey and the outside pixel is orange, so recomputing
        # the mask from RGB would reject the evidence. The authoritative
        # decisions recorded with the evidence must be consumed instead.
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            item = _evidence(
                observation_id=f"obs-{index}-{wall_index}",
                timestamp_ns=stamp,
                which=which,
                odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
            )
            boundary = dict(item.boundary_pair)
            boundary["inside_rgb"] = [120, 120, 120]
            boundary["outside_rgb"] = [230, 120, 20]
            return (
                replace(
                    item,
                    boundary_pair=boundary,
                    mask_source="authoritative",
                    inside_is_target=True,
                    outside_is_target=False,
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        statuses = {wall.endpoint_status for wall in estimate.walls}
        self.assertIn(("observed", "observed"), statuses)

    def test_approximation_is_used_when_no_mask_decision_was_recorded(self):
        # Same ambiguous RGB, but no recorded decision: the approximation must
        # reject it, so the endpoint stays inferred.
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            item = _evidence(
                observation_id=f"obs-{index}-{wall_index}",
                timestamp_ns=stamp,
                which=which,
                odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
            )
            boundary = dict(item.boundary_pair)
            boundary["inside_rgb"] = [120, 120, 120]
            boundary["outside_rgb"] = [230, 120, 20]
            return (replace(item, boundary_pair=boundary),)

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        for wall in estimate.walls:
            self.assertNotEqual(wall.endpoint_status, ("observed", "observed"))

    def test_mask_provenance_is_serialized_in_diagnostics(self):
        def evidence(index, stamp, wall_index):
            if index not in (0, 1, 4, 5):
                return ()
            which = "local_start" if index < 2 else "local_end"
            x = -self.SPAN_M if index < 2 else self.SPAN_M
            item = _evidence(
                observation_id=f"obs-{index}-{wall_index}",
                timestamp_ns=stamp,
                which=which,
                odom_xyz_m=(x, self.WALL_OFFSETS[wall_index], 0.5),
                camera_odom_xyz_m=(index * 0.5, 0.0, 1.0),
            )
            return (
                replace(
                    item,
                    mask_source="authoritative",
                    inside_is_target=True,
                    outside_is_target=False,
                ),
            )

        estimate = estimate_field(
            self._dataset(evidence), EstimatorConfig(expected_wall_count=2)
        )
        diagnostics = estimate_diagnostics(estimate)
        observed = [
            record
            for wall in diagnostics["walls"]
            for record in wall["endpoint_provenance"]
            if record["status"] == "observed"
        ]
        self.assertTrue(observed)
        for record in observed:
            for item in record["evidence"]:
                self.assertEqual(item["mask_source"], "authoritative")
                self.assertIs(item["inside_is_target"], True)
                self.assertIs(item["outside_is_target"], False)


if __name__ == "__main__":
    unittest.main()
