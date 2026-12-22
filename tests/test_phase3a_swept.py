"""Tests for swept.py using only invented synthetic fixtures (unittest; pytest-compatible)."""

import math
import random
import unittest

from experiments.phase3a.evaluation.swept import pose_clearance, se2_motion_bound, validate, wrap_angle

BOX = [(-5, -5), (5, -5), (5, 5), (-5, 5)]
BIG_BOX = [(-20, -20), (20, -20), (20, 20), (-20, 20)]
SQUARE = [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)]
SMALL_SQUARE = [(-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2)]
RECT = [(-0.5, -0.25), (0.5, -0.25), (0.5, 0.25), (-0.5, 0.25)]
BAR_CENTERED = [(-1.0, -0.1), (1.0, -0.1), (1.0, 0.1), (-1.0, 0.1)]
BAR_ONE_SIDED = [(0.0, -0.05), (2.0, -0.05), (2.0, 0.05), (0.0, 0.05)]  # origin at one end
L_SHAPE = [(0, 0), (10, 0), (10, 2), (2, 2), (2, 10), (0, 10)]


def _brute_min(poses, hull, boundary, plants, count=300):
    """Dense independent sampling of the same shortest-arc interpolation."""
    best = math.inf
    for (x0, y0, a0), (x1, y1, a1) in zip(poses, poses[1:]):
        delta = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
        for k in range(count + 1):
            t = k / count
            pose = (x0 + t * (x1 - x0), y0 + t * (y1 - y0), a0 + t * delta)
            best = min(best, pose_clearance(pose, hull, boundary, plants))
    return best


class TestAcceptance(unittest.TestCase):
    def test_straight_path_accepted_with_expected_clearance(self):
        plants = [("a", 2.0, 2.0, 0.25)]
        res = validate([(0, 0, 0), (2, 0, 0)], RECT, BOX, plants, margin=0.0)
        self.assertTrue(res["accepted"], res["reasons"])
        self.assertEqual(res["reasons"], [])
        # True minimum is 1.5 m (plant gap at the final pose); bound loses <= step/2.
        self.assertLessEqual(res["minimum_clearance_m"], 1.5 + 1e-9)
        self.assertGreaterEqual(res["minimum_clearance_m"], 1.5 - 0.0051)

    def test_margin_threshold(self):
        plants = [("a", 2.0, 2.0, 0.25)]
        poses = [(0, 0, 0), (2, 0, 0)]
        self.assertTrue(validate(poses, RECT, BOX, plants, margin=1.4)["accepted"])
        res = validate(poses, RECT, BOX, plants, margin=1.51)
        self.assertFalse(res["accepted"])
        self.assertTrue(any("plant a" in r for r in res["reasons"]))

    def test_single_pose_margin_threshold(self):
        plants = [("p", 1.0, 0.0, 0.2)]  # gap = 0.5 - 0.2 = 0.3
        self.assertTrue(validate([(0, 0, 0)], SQUARE, BOX, plants, 0.29)["accepted"])
        self.assertFalse(validate([(0, 0, 0)], SQUARE, BOX, plants, 0.31)["accepted"])
        res = validate([(0, 0, 0)], SQUARE, BOX, plants, 0.0)
        self.assertAlmostEqual(res["minimum_clearance_m"], 0.3, places=9)

    def test_no_plants_only_boundary(self):
        res = validate([(0, 0, 0)], SQUARE, BOX, [], 0.5)
        self.assertTrue(res["accepted"])
        self.assertAlmostEqual(res["minimum_clearance_m"], 4.5, places=9)

    def test_hull_orientation_and_closing_vertex_do_not_matter(self):
        plants = [("p", 1.0, 0.0, 0.2)]
        cw = list(reversed(SQUARE))
        closed = SQUARE + [SQUARE[0]]
        base = validate([(0, 0, 0), (0.5, 0, 0.3)], SQUARE, BOX, plants, 0.0)
        for variant in (cw, closed):
            res = validate([(0, 0, 0), (0.5, 0, 0.3)], variant, BOX, plants, 0.0)
            self.assertEqual(res["accepted"], base["accepted"])
            self.assertAlmostEqual(res["minimum_clearance_m"], base["minimum_clearance_m"], places=9)


class TestIntermediateMotion(unittest.TestCase):
    def test_translation_does_not_tunnel_through_thin_plant(self):
        plants = [("thin", 0.0, 0.0, 0.01)]
        for pose in [(-2, 0, 0), (2, 0, 0)]:
            self.assertTrue(validate([pose], SMALL_SQUARE, BOX, plants, 0.0)["accepted"])
        res = validate([(-2, 0, 0), (2, 0, 0)], SMALL_SQUARE, BOX, plants, 0.0)
        self.assertFalse(res["accepted"])
        self.assertLess(res["minimum_clearance_m"], 0.0)

    def test_collision_only_in_middle_of_rotation(self):
        plants = [("mid", 0.7, 0.7, 0.05)]
        for yaw in (0.0, math.pi / 2):  # both endpoints are clear
            self.assertTrue(validate([(0, 0, yaw)], BAR_CENTERED, BOX, plants, 0.0)["accepted"])
        res = validate([(0, 0, 0), (0, 0, math.pi / 2)], BAR_CENTERED, BOX, plants, 0.0)
        self.assertFalse(res["accepted"])
        self.assertTrue(any("plant mid" in r for r in res["reasons"]))

    def test_offset_hull_sweeps_wide_arc(self):
        # Hull far from the body origin: rotating about the origin sweeps a big arc.
        hull = [(4, 0), (5, 0), (5, 1), (4, 1)]
        plants = [("arc", 2.9, 3.5, 0.05)]
        for yaw in (0.0, math.pi / 2):
            self.assertTrue(validate([(0, 0, yaw)], hull, BIG_BOX, plants, 0.0)["accepted"])
        res = validate([(0, 0, 0), (0, 0, math.pi / 2)], hull, BIG_BOX, plants, 0.0)
        self.assertFalse(res["accepted"])

    def test_collision_only_after_appending_third_segment(self):
        plants = [("late", 3.0, 0.0, 0.05)]
        poses = [(-3, -3, 0), (-3, 3, 0), (3, 3, 0)]
        res = validate(poses, SMALL_SQUARE, BOX, plants, 0.0)
        self.assertTrue(res["accepted"], res["reasons"])  # arrives at x=3 only via y=+-3 legs
        poses = [(-3, -3, 0), (-3, 3, 0), (3, 3, 0), (3, -3, 0)]
        res = validate(poses, SMALL_SQUARE, BOX, plants, 0.0)
        self.assertFalse(res["accepted"])
        self.assertTrue(any("segment 2" in r for r in res["reasons"]))

    def test_coarse_step_is_conservative_not_unsafe(self):
        poses = [(-2, 0, 0), (2, 0, 0)]
        safe = [("far", 0.0, 0.9, 0.05)]  # true gap 0.65
        close = [("near", 0.0, 0.5, 0.05)]  # true gap 0.25
        self.assertTrue(validate(poses, SMALL_SQUARE, BOX, safe, 0.0, step=1.0)["accepted"])
        coarse = validate(poses, SMALL_SQUARE, BOX, close, 0.0, step=1.0)
        fine = validate(poses, SMALL_SQUARE, BOX, close, 0.0, step=0.01)
        self.assertFalse(coarse["accepted"])  # pessimistic because the step is coarse
        self.assertTrue(fine["accepted"])
        self.assertLess(coarse["minimum_clearance_m"], fine["minimum_clearance_m"])
        self.assertLessEqual(fine["minimum_clearance_m"], 0.25 + 1e-9)


class TestYawHandling(unittest.TestCase):
    def test_wrap_angle(self):
        self.assertAlmostEqual(wrap_angle(3 * math.pi / 2), -math.pi / 2)
        self.assertAlmostEqual(wrap_angle(-3 * math.pi / 2), math.pi / 2)
        self.assertAlmostEqual(wrap_angle(0.3 + 4 * math.pi), 0.3)

    def test_short_arc_across_pi_is_used(self):
        # 3.1 -> -3.1 is a 0.083 rad turn through pi, not a 6.2 rad turn through 0.
        # A long sweep would pass the +y axis at yaw pi/2 and hit this plant.
        plants = [("up", 0.0, 1.0, 0.1)]
        res = validate([(0, 0, 3.1), (0, 0, -3.1)], BAR_ONE_SIDED, BOX, plants, 0.0)
        self.assertTrue(res["accepted"], res["reasons"])
        self.assertGreater(res["minimum_clearance_m"], 0.5)

    def test_short_arc_across_pi_still_detects_collision_on_it(self):
        # Bar extends along +x at yaw 0 and along -x at yaw pi. Plant sits on the -x axis.
        plants = [("west", -1.5, 0.0, 0.05)]
        for yaw in (3.0, -3.0):  # endpoints are clear (gap about 0.11 m)
            self.assertTrue(validate([(0, 0, yaw)], BAR_ONE_SIDED, BOX, plants, 0.0)["accepted"])
        res = validate([(0, 0, 3.0), (0, 0, -3.0)], BAR_ONE_SIDED, BOX, plants, 0.0)
        self.assertFalse(res["accepted"])

    def test_half_turn_checks_both_directions(self):
        for plant_y in (1.0, -1.0):  # CCW sweep covers +y, CW sweep covers -y
            plants = [("side", 0.0, plant_y, 0.1)]
            self.assertTrue(validate([(0, 0, 0)], BAR_ONE_SIDED, BOX, plants, 0.0)["accepted"])
            res = validate([(0, 0, 0), (0, 0, math.pi)], BAR_ONE_SIDED, BOX, plants, 0.0)
            self.assertFalse(res["accepted"], f"plant at y={plant_y} must be rejected")
            res = validate([(0, 0, 0), (0, 0, -math.pi)], BAR_ONE_SIDED, BOX, plants, 0.0)
            self.assertFalse(res["accepted"], f"plant at y={plant_y} must be rejected")


class TestContainment(unittest.TestCase):
    def test_concave_boundary_cut_through_notch_rejected(self):
        # Both endpoints lie inside the L-shaped corridor; the straight line does not.
        for pose in [(8, 1, 0), (1, 8, 0)]:
            self.assertTrue(validate([pose], SMALL_SQUARE, L_SHAPE, [], 0.0)["accepted"])
        res = validate([(8, 1, 0), (1, 8, 0)], SMALL_SQUARE, L_SHAPE, [], 0.0)
        self.assertFalse(res["accepted"])
        self.assertLess(res["minimum_clearance_m"], 0.0)
        self.assertTrue(any(r.startswith("boundary") for r in res["reasons"]))

    def test_concave_boundary_following_corridor_accepted(self):
        res = validate([(8, 1, 0), (1, 1, 0), (1, 8, 0)], SMALL_SQUARE, L_SHAPE, [], 0.1)
        self.assertTrue(res["accepted"], res["reasons"])
        self.assertLessEqual(res["minimum_clearance_m"], 0.8 + 1e-9)
        self.assertGreater(res["minimum_clearance_m"], 0.79)

    def test_start_pose_outside_boundary(self):
        res = validate([(9, 0, 0), (0, 0, 0)], SQUARE, BOX, [], 0.0)
        self.assertFalse(res["accepted"])
        self.assertTrue(any(r.startswith("boundary") for r in res["reasons"]))

    def test_wide_hull_straddling_notch_is_negative(self):
        # Hull edge spans the notch with both ends inside: vertex-only checks would miss it.
        hull = [(-3, -0.2), (3, -0.2), (3, 0.2), (-3, 0.2)]
        boundary = [(0, 0), (10, 0), (10, 2), (6, 2), (6, 1.5), (4, 1.5), (4, 2), (0, 2)]
        # Hull centred at (5, 1.9): its edge crosses the dent between x=4..6.
        self.assertLess(pose_clearance((5, 1.7, 0), hull, boundary, []), 0.0)

    def test_margin_applies_to_boundary(self):
        res = validate([(0, 0, 0)], SQUARE, BOX, [], 4.6)
        self.assertFalse(res["accepted"])
        self.assertTrue(any(r.startswith("boundary") for r in res["reasons"]))


class TestPlants(unittest.TestCase):
    def test_plant_centre_inside_hull_is_negative(self):
        res = validate([(0, 0, 0)], SQUARE, BOX, [("in", 0.0, 0.0, 0.1)], 0.0)
        self.assertFalse(res["accepted"])
        self.assertLess(res["minimum_clearance_m"], 0.0)

    def test_every_blocking_plant_is_reported(self):
        plants = [("p1", 0.0, 0.0, 0.1), ("p2", 0.1, 0.1, 0.1), ("ok", 4.0, 4.0, 0.1)]
        res = validate([(0, 0, 0)], SQUARE, BOX, plants, 0.0)
        joined = " | ".join(res["reasons"])
        self.assertIn("plant p1", joined)
        self.assertIn("plant p2", joined)
        self.assertNotIn("plant ok", joined)

    def test_zero_radius_plant_on_swept_path(self):
        res = validate([(-2, 0, 0), (2, 0, 0)], SMALL_SQUARE, BOX, [("pt", 0.0, 0.1, 0.0)], 0.0)
        self.assertFalse(res["accepted"])


class TestBounds(unittest.TestCase):
    def test_motion_bound_dominates_actual_point_displacement(self):
        rng = random.Random(1234)
        for _ in range(200):
            px, py = rng.uniform(-3, 3), rng.uniform(-3, 3)
            radius = math.hypot(px, py)
            dx, dy = rng.uniform(-2, 2), rng.uniform(-2, 2)
            th0 = rng.uniform(-math.pi, math.pi)
            dth = rng.uniform(-math.pi, math.pi)
            t = rng.random()

            def place(tt):
                a = th0 + tt * dth
                return (
                    math.cos(a) * px - math.sin(a) * py + tt * dx,
                    math.sin(a) * px + math.cos(a) * py + tt * dy,
                )

            x0, y0 = place(0.0)
            xt, yt = place(t)
            moved = math.hypot(xt - x0, yt - y0)
            self.assertLessEqual(moved, t * se2_motion_bound(dx, dy, dth, radius) + 1e-12)

    def test_lower_bound_never_exceeds_dense_sampling_and_is_tight(self):
        poses = [(0, 0, 0.0), (3, 1, 1.2), (3, 3, -1.0)]
        plants = [("a", 1.0, 2.0, 0.2), ("b", 4.0, -1.0, 0.1), ("c", -2.0, 3.0, 0.3)]
        res = validate(poses, BAR_CENTERED, BIG_BOX, plants, 0.0)
        brute = _brute_min(poses, BAR_CENTERED, BIG_BOX, plants, count=2000)
        self.assertLessEqual(res["minimum_clearance_m"], brute + 1e-9)
        self.assertGreaterEqual(res["minimum_clearance_m"], brute - 0.011)

    def test_random_acceptance_is_sound(self):
        rng = random.Random(20261222)
        for trial in range(15):
            half_w, half_h = rng.uniform(0.2, 0.8), rng.uniform(0.1, 0.4)
            hull = [(-half_w, -half_h), (half_w, -half_h), (half_w, half_h), (-half_w, half_h)]
            poses = [
                (rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-3.0, 3.0)) for _ in range(3)
            ]
            plants = [
                (f"r{j}", rng.uniform(-4, 4), rng.uniform(-4, 4), rng.uniform(0.0, 0.3))
                for j in range(4)
            ]
            margin = 0.05
            res = validate(poses, hull, [(-6, -6), (6, -6), (6, 6), (-6, 6)], plants, margin, 0.05)
            brute = _brute_min(
                poses, hull, [(-6, -6), (6, -6), (6, 6), (-6, 6)], plants, count=300
            )
            self.assertLessEqual(res["minimum_clearance_m"], brute + 1e-9, f"trial {trial}")
            if res["accepted"]:
                self.assertGreaterEqual(brute, margin - 1e-9, f"trial {trial}")
            else:
                self.assertTrue(res["reasons"])


class TestInputValidation(unittest.TestCase):
    def test_invalid_inputs_raise(self):
        ok = dict(poses=[(0, 0, 0)], hull=SQUARE, boundary=BOX, plants=[], margin=0.0)
        bad_cases = [
            dict(poses=[]),
            dict(poses=[(0, 0)]),
            dict(poses=[(0, float("nan"), 0)]),
            dict(poses=[(0, 0, float("inf"))]),
            dict(hull=[(0, 0), (1, 1)]),
            dict(hull=[(0, 0), (1, 1), (1, 0), (0, 1)]),  # self-intersecting bow-tie
            dict(boundary=[(0, 0), (1, 0), (2, 0)]),  # zero area
            dict(plants=[("x", 0, 0, -0.1)]),
            dict(plants=[("x", 0, 0)]),
            dict(margin=-0.1),
            dict(margin=float("nan")),
        ]
        for override in bad_cases:
            kwargs = {**ok, **override}
            with self.assertRaises(ValueError, msg=str(override)):
                validate(**kwargs)
        for step in (0.0, -0.01, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                validate(**ok, step=step)

    def test_too_many_samples_raises_instead_of_hanging(self):
        with self.assertRaises(ValueError):
            validate([(0, 0, 0), (1e6, 0, 0)], SQUARE, [(-1e7, -1e7), (1e7, -1e7), (1e7, 1e7), (-1e7, 1e7)], [], 0.0)

    def test_result_shape(self):
        res = validate([(0, 0, 0)], SQUARE, BOX, [], 0.0)
        self.assertEqual(set(res), {"accepted", "minimum_clearance_m", "reasons"})
        self.assertIsInstance(res["accepted"], bool)
        self.assertIsInstance(res["minimum_clearance_m"], float)
        self.assertIsInstance(res["reasons"], list)


if __name__ == "__main__":
    unittest.main()

def test_tangent_at_zero_margin_is_contact():
    assert not validate([(0, 0, 0)], SQUARE, BOX, [("stem", 1, 0, .5)], 0)["accepted"]
