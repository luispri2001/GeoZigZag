"""Regression tests for RGB-D terminal sampling and evidence construction."""

import json
import unittest
from dataclasses import asdict
from types import SimpleNamespace

import numpy as np

from geozigzag.field_survey.endpoints import (
    ENDPOINT_CLASS_IMAGE_BOUNDARY,
    ENDPOINT_CLASS_OCCLUSION_BOUNDARY,
    ENDPOINT_CLASS_PHYSICAL_ENDPOINT,
    ENDPOINT_CLASS_SEGMENTATION_BOUNDARY,
    ENDPOINT_CLASS_UNKNOWN,
)
from geozigzag.field_survey.models import EndpointEvidence
from geozigzag.field_survey.rgbd_endpoints import (
    FrameSampler,
    classify_wall_terminal,
    is_physical_endpoint,
    is_promoted_physical_endpoint,
    physical_candidates_from_evidence,
    terminal_reference_pixel,
)

ORANGE = (230, 120, 20)
GREY = (120, 120, 120)
WIDTH, HEIGHT = 640, 480
STAMP_NS = 311_791_000_000


class _DictSampler(FrameSampler):
    """Sampler backed by explicit per-pixel dictionaries."""

    def __init__(self, rgb_by_pixel, depth_by_pixel, target_by_pixel):
        self._rgb = rgb_by_pixel
        self._depth = depth_by_pixel
        self._target = target_by_pixel

    def rgb(self, u, v):
        return self._rgb.get((u, v))

    def depth(self, u, v):
        return self._depth.get((u, v))

    def is_target(self, u, v):
        return self._target.get((u, v))


def _project(u, v, z):
    """Minimal pinhole projection into a synthetic odom frame."""
    fx = fy = 381.36246688113556
    cx, cy = 319.5, 239.5
    return ((u - cx) * z / fx, (v - cy) * z / fy, z)


def _sampler(inside_rgb, outside_rgb, inside_depth, outside_depth, inside_target, outside_target):
    return _DictSampler(
        {(400, 240): inside_rgb, (401, 240): outside_rgb},
        {(400, 240): inside_depth, (401, 240): outside_depth},
        {(400, 240): inside_target, (401, 240): outside_target},
    )


class TerminalReferencePixelTests(unittest.TestCase):
    def test_reference_steps_inward_from_the_low_end(self):
        pixels = [(100 + index, 240) for index in range(10)]
        self.assertEqual(terminal_reference_pixel(pixels, 0), (103, 240))

    def test_reference_steps_inward_from_the_high_end(self):
        pixels = [(100 + index, 240) for index in range(10)]
        self.assertEqual(terminal_reference_pixel(pixels, 9), (106, 240))

    def test_reference_is_clamped_for_short_segments(self):
        pixels = [(100, 240), (101, 240)]
        self.assertEqual(terminal_reference_pixel(pixels, 0), (101, 240))

    def test_reference_is_none_for_a_single_pixel(self):
        self.assertIsNone(terminal_reference_pixel([(100, 240)], 0))

    def test_reference_is_none_for_an_out_of_range_index(self):
        pixels = [(100 + index, 240) for index in range(5)]
        self.assertIsNone(terminal_reference_pixel(pixels, 7))


class ClassifyWallTerminalTests(unittest.TestCase):
    def _classify(self, sampler, which="local_end"):
        return classify_wall_terminal(
            sampler,
            observation_id="rgbd_0422_line_00",
            timestamp_ns=STAMP_NS,
            which=which,
            terminal_uv=(400, 240),
            reference_uv=(390, 240),
            width=WIDTH,
            height=HEIGHT,
            line_rmse_m=0.006,
            project_to_odom=_project,
            camera_odom_xyz_m=(-0.1858, 5.1198, -0.0076),
            tf_lookup_stamp_ns=STAMP_NS,
            camera_info_stamp_ns=STAMP_NS,
        )

    def test_physical_endpoint_produces_valid_evidence(self):
        sampler = _sampler(ORANGE, GREY, 3.0, 6.0, True, False)
        result = self._classify(sampler)
        self.assertEqual(
            result["classification"]["endpoint_class"], ENDPOINT_CLASS_PHYSICAL_ENDPOINT
        )
        self.assertIsInstance(result["evidence"], EndpointEvidence)
        self.assertTrue(is_physical_endpoint(result["evidence"]))
        self.assertEqual(result["evidence"].which, "local_end")
        self.assertEqual(result["evidence"].pixel_uv, (400, 240))
        self.assertEqual(result["evidence"].tf_lookup_stamp_ns, STAMP_NS)
        self.assertEqual(result["evidence"].camera_info_stamp_ns, STAMP_NS)
        self.assertIsNotNone(result["evidence"].outside_odom_xyz_m)

    def test_physical_endpoint_becomes_a_candidate(self):
        sampler = _sampler(ORANGE, GREY, 3.0, 6.0, True, False)
        result = self._classify(sampler)
        candidates = physical_candidates_from_evidence((result["evidence"],))
        self.assertEqual(len(candidates), 1)
        self.assertAlmostEqual(candidates[0][0], result["evidence"].odom_xyz_m[0])
        self.assertAlmostEqual(candidates[0][1], result["evidence"].odom_xyz_m[1])

    def test_occlusion_boundary_is_not_a_candidate(self):
        sampler = _sampler(ORANGE, GREY, 6.0, 3.0, True, False)
        result = self._classify(sampler)
        self.assertEqual(
            result["classification"]["endpoint_class"], ENDPOINT_CLASS_OCCLUSION_BOUNDARY
        )
        self.assertFalse(is_physical_endpoint(result["evidence"]))
        self.assertEqual(physical_candidates_from_evidence((result["evidence"],)), ())

    def test_segmentation_boundary_is_not_a_candidate(self):
        sampler = _sampler(ORANGE, ORANGE, 3.0, 6.0, True, True)
        result = self._classify(sampler)
        self.assertEqual(
            result["classification"]["endpoint_class"], ENDPOINT_CLASS_SEGMENTATION_BOUNDARY
        )
        self.assertFalse(is_physical_endpoint(result["evidence"]))
        self.assertEqual(physical_candidates_from_evidence((result["evidence"],)), ())

    def test_image_boundary_is_not_a_candidate(self):
        sampler = _DictSampler(
            {(1, 240): ORANGE, (0, 240): GREY},
            {(1, 240): 3.0, (0, 240): 6.0},
            {(1, 240): True, (0, 240): False},
        )
        result = classify_wall_terminal(
            sampler,
            observation_id="rgbd_0422_line_00",
            timestamp_ns=STAMP_NS,
            which="local_start",
            terminal_uv=(1, 240),
            reference_uv=(10, 240),
            width=WIDTH,
            height=HEIGHT,
            line_rmse_m=0.006,
            project_to_odom=_project,
            camera_odom_xyz_m=(-0.1858, 5.1198, -0.0076),
            tf_lookup_stamp_ns=STAMP_NS,
            camera_info_stamp_ns=STAMP_NS,
        )
        self.assertEqual(
            result["classification"]["endpoint_class"], ENDPOINT_CLASS_IMAGE_BOUNDARY
        )
        self.assertFalse(is_physical_endpoint(result["evidence"]))
        self.assertEqual(physical_candidates_from_evidence((result["evidence"],)), ())

    def test_ambiguous_depth_step_stays_unknown(self):
        sampler = _sampler(ORANGE, GREY, 3.0, 3.05, True, False)
        result = self._classify(sampler)
        self.assertEqual(result["classification"]["endpoint_class"], ENDPOINT_CLASS_UNKNOWN)
        self.assertFalse(is_physical_endpoint(result["evidence"]))

    def test_invalid_terminal_depth_yields_no_evidence(self):
        sampler = _sampler(ORANGE, GREY, 0.0, 6.0, True, False)
        result = self._classify(sampler)
        self.assertIsNone(result["evidence"])
        self.assertEqual(result["reason"], "terminal_depth_invalid")
        # The classification is still reported so the terminal is not silently lost.
        self.assertIn("endpoint_class", result["classification"])

    def test_missing_outside_sample_stays_unknown_without_evidence_loss(self):
        sampler = _DictSampler(
            {(400, 240): ORANGE},
            {(400, 240): 3.0},
            {(400, 240): True},
        )
        result = self._classify(sampler)
        self.assertEqual(result["classification"]["endpoint_class"], ENDPOINT_CLASS_UNKNOWN)
        self.assertIsInstance(result["evidence"], EndpointEvidence)
        self.assertIsNone(result["evidence"].outside_odom_xyz_m)

    def test_opencv_uint8_mask_values_are_normalized(self):
        # A real OpenCV mask is uint8 0/255, not a Python bool.
        sampler = _sampler(ORANGE, GREY, 3.0, 6.0, np.uint8(255), np.uint8(0))
        result = self._classify(sampler)
        self.assertEqual(
            result["classification"]["endpoint_class"], ENDPOINT_CLASS_PHYSICAL_ENDPOINT
        )
        self.assertEqual(result["evidence"].mask_source, "authoritative")
        self.assertIs(result["evidence"].inside_is_target, True)
        self.assertIs(result["evidence"].outside_is_target, False)

    def test_numpy_boolean_mask_values_are_normalized(self):
        sampler = _sampler(ORANGE, GREY, 3.0, 6.0, np.bool_(True), np.bool_(False))
        result = self._classify(sampler)
        self.assertEqual(
            result["classification"]["endpoint_class"], ENDPOINT_CLASS_PHYSICAL_ENDPOINT
        )
        self.assertEqual(result["evidence"].mask_source, "authoritative")

    def test_partial_authoritative_mask_never_discards_a_known_negative(self):
        # The sampler returns a known negative inside decision but no outside
        # decision. The orange/grey RGB would otherwise false-promote.
        sampler = _DictSampler(
            {(400, 240): ORANGE, (401, 240): GREY},
            {(400, 240): 3.0, (401, 240): 6.0},
            {(400, 240): False},
        )
        result = self._classify(sampler)
        self.assertEqual(result["classification"]["endpoint_class"], ENDPOINT_CLASS_UNKNOWN)
        self.assertNotEqual(result["classification"]["status"], "observed")
        self.assertIs(result["evidence"].inside_is_target, False)
        self.assertIsNone(result["evidence"].outside_is_target)
        self.assertFalse(is_physical_endpoint(result["evidence"]))

    def test_partial_authoritative_transition_is_not_physical(self):
        invalid = SimpleNamespace(
            endpoint_class=ENDPOINT_CLASS_PHYSICAL_ENDPOINT,
            status="observed",
            mask_source="authoritative",
            inside_is_target=True,
            outside_is_target=None,
        )

        self.assertFalse(is_physical_endpoint(invalid))
        self.assertEqual(physical_candidates_from_evidence((invalid,)), ())

    def test_nonfinite_outside_depth_is_normalized_before_evidence_serialization(self):
        sampler = _sampler(ORANGE, GREY, 3.0, float("nan"), True, False)

        result = self._classify(sampler)

        self.assertIsNone(result["classification"]["boundary_pair"]["outside_depth_m"])
        self.assertIsNotNone(result["evidence"])
        json.dumps(asdict(result["evidence"]), allow_nan=False)

    def test_authoritative_mask_decision_is_used_verbatim(self):
        # The sampler says the outside pixel is still target colour even though
        # its RGB would pass the pure-Python approximation. The caller's
        # decision must win.
        sampler = _sampler(ORANGE, GREY, 3.0, 6.0, True, True)
        result = self._classify(sampler)
        self.assertEqual(
            result["classification"]["endpoint_class"], ENDPOINT_CLASS_SEGMENTATION_BOUNDARY
        )


class MultiViewPromotionTests(unittest.TestCase):
    """A single view is a candidate; promotion needs separated, agreeing views."""

    def _evidence(self, *, observation_id, timestamp_ns, camera_xy, endpoint_xy):
        sampler = _sampler(ORANGE, GREY, 3.0, 6.0, True, False)
        return classify_wall_terminal(
            sampler,
            observation_id=observation_id,
            timestamp_ns=timestamp_ns,
            which="local_end",
            terminal_uv=(400, 240),
            reference_uv=(390, 240),
            width=WIDTH,
            height=HEIGHT,
            line_rmse_m=0.006,
            project_to_odom=lambda u, v, z: (endpoint_xy[0], endpoint_xy[1], z),
            camera_odom_xyz_m=(camera_xy[0], camera_xy[1], 1.0),
            tf_lookup_stamp_ns=timestamp_ns,
            camera_info_stamp_ns=timestamp_ns,
        )["evidence"]

    def test_single_view_stays_a_candidate(self):
        evidence = self._evidence(
            observation_id="rgbd_0001_line_00",
            timestamp_ns=STAMP_NS,
            camera_xy=(0.0, 0.0),
            endpoint_xy=(3.0, -5.8),
        )
        self.assertTrue(is_physical_endpoint(evidence))
        self.assertFalse(is_promoted_physical_endpoint((evidence,)))

    def test_repeated_views_at_the_same_pose_do_not_promote(self):
        first = self._evidence(
            observation_id="rgbd_0001_line_00",
            timestamp_ns=STAMP_NS,
            camera_xy=(0.0, 0.0),
            endpoint_xy=(3.0, -5.8),
        )
        second = self._evidence(
            observation_id="rgbd_0002_line_00",
            timestamp_ns=STAMP_NS + 1_000_000_000,
            camera_xy=(0.05, 0.0),
            endpoint_xy=(3.0, -5.8),
        )
        self.assertFalse(is_promoted_physical_endpoint((first, second)))

    def test_separated_agreeing_views_promote(self):
        first = self._evidence(
            observation_id="rgbd_0840_line_01",
            timestamp_ns=STAMP_NS,
            camera_xy=(2.583, -1.283),
            endpoint_xy=(3.879, -5.834),
        )
        second = self._evidence(
            observation_id="rgbd_0912_line_01",
            timestamp_ns=STAMP_NS + 7_684_000_000,
            camera_xy=(3.798, -4.109),
            endpoint_xy=(3.846, -5.764),
        )
        self.assertTrue(is_promoted_physical_endpoint((first, second)))

    def test_separated_but_disagreeing_views_do_not_promote(self):
        first = self._evidence(
            observation_id="rgbd_0840_line_01",
            timestamp_ns=STAMP_NS,
            camera_xy=(2.583, -1.283),
            endpoint_xy=(3.879, -5.834),
        )
        second = self._evidence(
            observation_id="rgbd_0912_line_01",
            timestamp_ns=STAMP_NS + 7_684_000_000,
            camera_xy=(3.798, -4.109),
            endpoint_xy=(4.500, -5.764),
        )
        self.assertFalse(is_promoted_physical_endpoint((first, second)))

    def test_non_physical_evidence_never_promotes(self):
        sampler = _sampler(ORANGE, GREY, 6.0, 3.0, True, False)
        occluded = classify_wall_terminal(
            sampler,
            observation_id="rgbd_0001_line_00",
            timestamp_ns=STAMP_NS,
            which="local_end",
            terminal_uv=(400, 240),
            reference_uv=(390, 240),
            width=WIDTH,
            height=HEIGHT,
            line_rmse_m=0.006,
            project_to_odom=lambda u, v, z: (3.0, -5.8, z),
            camera_odom_xyz_m=(0.0, 0.0, 1.0),
            tf_lookup_stamp_ns=STAMP_NS,
            camera_info_stamp_ns=STAMP_NS,
        )["evidence"]
        self.assertFalse(is_promoted_physical_endpoint((occluded, occluded)))


if __name__ == "__main__":
    unittest.main()
