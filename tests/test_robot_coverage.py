import csv
import json
import math
import random
import tempfile
import unittest
from pathlib import Path

import yaml
from shapely.geometry import LineString, Polygon

from geozigzag.export import export_route_bundle
from geozigzag.geometry import ll_to_xy, normalize_angle, xy_to_ll
from geozigzag.headland import dubins_words, sample_dubins
from geozigzag.robot import RobotProfile
from geozigzag.robot_coverage import coverage_request, generate_robot_coverage


def field_xy(points):
    return [xy_to_ll(x, y, 42, -5) for x, y in points]


def row_offsets(result, bearing_deg):
    origin = result["origin_wgs84"]
    angle = math.radians(bearing_deg % 180)
    normal = math.cos(angle), -math.sin(angle)
    offsets = []
    for path in result["row_paths"]:
        endpoints = [ll_to_xy(*point, *origin) for point in path]
        offsets.append(
            sum(point[0] * normal[0] + point[1] * normal[1] for point in endpoints)
            / len(endpoints)
        )
    return sorted(offsets)


def point_offset(result, point, bearing_deg):
    xy = ll_to_xy(*point, *result["origin_wgs84"])
    angle = math.radians(bearing_deg % 180)
    return xy[0] * math.cos(angle) - xy[1] * math.sin(angle)


class DubinsTests(unittest.TestCase):
    def test_all_six_words_reach_pose_with_bounded_curvature(self):
        rng = random.Random(42)
        words = set()
        for _ in range(100):
            start = (
                rng.uniform(-10, 10),
                rng.uniform(-10, 10),
                rng.uniform(-math.pi, math.pi),
            )
            goal = (
                rng.uniform(-10, 10),
                rng.uniform(-10, 10),
                rng.uniform(-math.pi, math.pi),
            )
            radius = rng.uniform(0.5, 4)
            for word, lengths in dubins_words(start, goal, radius):
                words.add(word)
                poses = sample_dubins(start, word, lengths, radius, 0.1)
                self.assertLess(math.dist(poses[-1][:2], goal[:2]), 1e-8)
                self.assertAlmostEqual(
                    normalize_angle(poses[-1][2] - goal[2]), 0, places=9
                )
                for a, b in zip(poses, poses[1:]):
                    delta = abs(normalize_angle(b[2] - a[2]))
                    chord = math.dist(a[:2], b[:2])
                    if delta > 1e-8:
                        measured_radius = chord / (2 * math.sin(delta / 2))
                        self.assertAlmostEqual(measured_radius, radius, places=7)
        self.assertEqual(words, {"LSL", "LSR", "RSL", "RSR", "RLR", "LRL"})


class RobotCoverageTests(unittest.TestCase):
    def setUp(self):
        self.field = field_xy([(0, 0), (30, 0), (30, 60), (0, 60)])

    def plan(self, kind="differential", **kwargs):
        return generate_robot_coverage(
            self.field,
            2,
            1,
            0,
            robot=RobotProfile(kind=kind, clearance_m=0.8, headland_m=8),
            **kwargs,
        )

    def test_different_kinematics_and_continuous_containment(self):
        for kind in ["differential", "skid_steer", "ackermann"]:
            result = self.plan(kind)
            origin = result["origin_wgs84"]
            field = Polygon([ll_to_xy(*v, *origin) for v in self.field])
            path = LineString(
                [
                    ll_to_xy(w["latitude"], w["longitude"], *origin)
                    for w in result["waypoints"]
                ]
            )
            self.assertTrue(field.buffer(-0.79999).covers(path))
            work = Polygon([ll_to_xy(*v, *origin) for v in result["working_polygon"]])
            for turn in result["headland_paths"]:
                line = LineString([ll_to_xy(*v, *origin) for v in turn])
                self.assertLess(line.intersection(work.buffer(-0.0011)).length, 1e-7)
            self.assertEqual(result["rows"], 7)
            rotates = [w for w in result["waypoints"] if w["action"] == "rotate"]
            self.assertEqual(bool(rotates), kind != "ackermann")
            length = sum(
                math.dist(a, b) for a, b in zip(path.coords, list(path.coords)[1:])
            )
            self.assertAlmostEqual(length, result["distance_m"], delta=0.02)

    def test_ackermann_has_continuous_heading_and_no_pivots(self):
        result = self.plan("ackermann")
        points = result["waypoints"]
        radius = result["robot"]["minimum_radius_m"]
        origin = result["origin_wgs84"]
        for a, b in zip(points, points[1:]):
            chord = math.dist(
                ll_to_xy(a["latitude"], a["longitude"], *origin),
                ll_to_xy(b["latitude"], b["longitude"], *origin),
            )
            delta = abs(normalize_angle(b["yaw"] - a["yaw"]))
            self.assertGreater(chord, 1e-8)
            self.assertLessEqual(delta, chord / radius + 0.001)

    def test_radius_depends_on_wheelbase_and_steering(self):
        self.assertAlmostEqual(
            RobotProfile(
                kind="ackermann", wheelbase_m=2, max_steering_deg=45
            ).minimum_radius_m,
            2,
        )

    def test_route_matrix_across_robot_types_fields_and_row_bearings(self):
        small_ackermann = RobotProfile(
            kind="ackermann",
            clearance_m=0.55,
            headland_m=4,
            wheelbase_m=0.8,
            max_steering_deg=50,
        )
        field_shapes = {
            "rectangle": field_xy([(0, 0), (24, 0), (24, 38), (0, 38)]),
            "trapezoid": field_xy([(0, 0), (42, 0), (38, 58), (4, 54)]),
        }
        cases = [
            ("rectangle", "differential", 0, 2.5, RobotProfile(headland_m=2)),
            ("rectangle", "differential", 35, 1.2, RobotProfile(headland_m=2)),
            (
                "rectangle",
                "skid_steer",
                90,
                1.2,
                RobotProfile(kind="skid_steer", headland_m=3),
            ),
            ("rectangle", "ackermann", 0, 1.2, small_ackermann),
            ("rectangle", "ackermann", 35, 1.2, small_ackermann),
            ("rectangle", "ackermann", 90, 1.2, small_ackermann),
            ("trapezoid", "differential", 35, 1.2, RobotProfile(headland_m=3)),
            (
                "trapezoid",
                "skid_steer",
                90,
                1.2,
                RobotProfile(kind="skid_steer", headland_m=2),
            ),
            ("trapezoid", "ackermann", 0, 2.5, small_ackermann),
            ("trapezoid", "ackermann", 35, 1.2, small_ackermann),
            ("trapezoid", "ackermann", 90, 1.2, small_ackermann),
        ]
        for shape, kind, bearing, row_spacing, profile in cases:
            with self.subTest(
                shape=shape, robot=kind, bearing=bearing, spacing=row_spacing
            ):
                result = generate_robot_coverage(
                    field_shapes[shape], row_spacing, 0.9, bearing, robot=profile
                )
                self.assertGreater(result["rows"], 1)
                self.assertGreater(result["metrics"]["total_route_length_m"], 0)
                self.assertAlmostEqual(
                    result["metrics"]["curve_sampling_difference_m"],
                    result["metrics"]["total_route_length_m"]
                    - result["metrics"]["waypoint_polyline_length_m"],
                    delta=1e-6,
                )
                origin = result["origin_wgs84"]
                field = Polygon(
                    [ll_to_xy(*point, *origin) for point in field_shapes[shape]]
                )
                route = LineString(
                    [
                        ll_to_xy(w["latitude"], w["longitude"], *origin)
                        for w in result["waypoints"]
                    ]
                )
                self.assertTrue(field.buffer(-profile.clearance_m + 1e-5).covers(route))

    def test_large_ackermann_radius_needs_a_wider_headland(self):
        field = field_xy([(0, 0), (82, 0), (82, 54), (0, 54)])
        vehicle = RobotProfile(
            kind="ackermann",
            clearance_m=0.75,
            headland_m=8,
            wheelbase_m=2.4,
            max_steering_deg=30,
        )
        with self.assertRaisesRegex(ValueError, "No checked ackermann turn"):
            generate_robot_coverage(field, 2.5, 1, 0, robot=vehicle)
        result = generate_robot_coverage(
            field,
            2.5,
            1,
            0,
            robot=RobotProfile(
                kind="ackermann",
                clearance_m=0.75,
                headland_m=12,
                wheelbase_m=2.4,
                max_steering_deg=30,
            ),
        )
        self.assertEqual(result["rows"], 23)
        self.assertGreater(result["robot"]["minimum_radius_m"], 4)

    def test_turns_that_cross_the_crop_area_are_rejected(self):
        trapezoid = field_xy([(0, 0), (42, 0), (38, 58), (4, 54)])
        with self.assertRaisesRegex(ValueError, "No checked differential turn"):
            generate_robot_coverage(
                trapezoid,
                1.2,
                0.9,
                35,
                robot=RobotProfile(kind="differential", headland_m=2),
            )

    def test_zero_headland_rectangle_allows_boundary_pivots_along_long_side(self):
        wide_rectangle = field_xy(
            [(0, 0), (14.3, 0), (14.3, 4.2), (0, 4.2)]
        )
        profile = RobotProfile(
            kind="differential", clearance_m=0.4, headland_m=0
        )
        result = generate_robot_coverage(
            wide_rectangle, 0.75, 5, 90, robot=profile
        )

        self.assertEqual(result["rows"], 5)
        self.assertAlmostEqual(result["metrics"]["average_row_length_m"], 13.5, places=2)
        origin = result["origin_wgs84"]
        allowed = Polygon(
            [ll_to_xy(*point, *origin) for point in wide_rectangle]
        ).buffer(-profile.clearance_m)
        route = LineString(
            [
                ll_to_xy(w["latitude"], w["longitude"], *origin)
                for w in result["waypoints"]
            ]
        )
        self.assertTrue(allowed.buffer(1e-6).covers(route))

    def test_all_start_corners_and_arbitrary_bearing(self):
        for corner in ["nw", "ne", "sw", "se"]:
            result = self.plan(start_corner=corner)
            first = result["waypoints"][0]
            x, y = ll_to_xy(first["latitude"], first["longitude"], 42, -5)
            self.assertEqual(x < 15, corner.endswith("w"))
            self.assertEqual(y > 30, corner.startswith("n"))
        result = generate_robot_coverage(
            self.field, 2, 1, 27, robot=RobotProfile(headland_m=3)
        )
        self.assertGreater(result["rows"], 1)

    def test_explicit_none_anchor_preserves_centered_grid(self):
        profile = RobotProfile(clearance_m=0.4, headland_m=3)
        centered = generate_robot_coverage(
            self.field, 2, 1, 0, robot=profile
        )
        explicit_none = generate_robot_coverage(
            self.field,
            2,
            1,
            0,
            robot=profile,
            row_anchor=None,
            lane_count=None,
        )

        self.assertEqual(explicit_none["waypoints"], centered["waypoints"])
        self.assertEqual(explicit_none["row_paths"], centered["row_paths"])
        self.assertEqual(explicit_none["metrics"]["row_spacing_m"], 2)

    def test_anchor_sets_row_phase_for_multiple_orientations(self):
        field = field_xy([(-40, -40), (40, -40), (40, 40), (-40, 40)])
        profile = RobotProfile(clearance_m=0.4, headland_m=3)

        for bearing in (0, 35, 90, 135):
            with self.subTest(bearing=bearing):
                anchor = xy_to_ll(0, 0, 42, -5)
                result = generate_robot_coverage(
                    field,
                    row_spacing_m=2,
                    point_spacing_m=1,
                    row_direction_deg=bearing,
                    robot=profile,
                    row_anchor=anchor,
                    lane_count=3,
                )
                offsets = row_offsets(result, bearing)

                self.assertEqual(len(offsets), 3)
                self.assertAlmostEqual(offsets[0], 0, places=4)
                self.assertAlmostEqual(offsets[1] - offsets[0], 2, places=4)
                self.assertAlmostEqual(offsets[2] - offsets[1], 2, places=4)

    def test_anchor_uses_requested_spacing(self):
        field = field_xy([(-20, -30), (20, -30), (20, 30), (-20, 30)])
        profile = RobotProfile(clearance_m=0.4, headland_m=3)
        anchor = xy_to_ll(-5, 0, 42, -5)

        for spacing in (1, 2.5):
            with self.subTest(spacing=spacing):
                result = generate_robot_coverage(
                    field,
                    row_spacing_m=spacing,
                    point_spacing_m=1,
                    row_direction_deg=0,
                    robot=profile,
                    row_anchor=anchor,
                    lane_count=3,
                )
                offsets = row_offsets(result, 0)
                self.assertEqual(len(offsets), 3)
                for first, second in zip(offsets, offsets[1:]):
                    self.assertAlmostEqual(second - first, spacing, places=4)

    def test_anchor_without_lane_count_spans_field_on_anchored_phase(self):
        field = field_xy([(-20, -30), (20, -30), (20, 30), (-20, 30)])
        anchor = xy_to_ll(12, 0, 42, -5)
        result = generate_robot_coverage(
            field,
            row_spacing_m=3,
            point_spacing_m=1,
            row_direction_deg=35,
            robot=RobotProfile(clearance_m=0.4, headland_m=3),
            row_anchor=anchor,
        )
        offsets = row_offsets(result, 35)
        anchor_offset = point_offset(result, anchor, 35)

        self.assertGreater(len(offsets), 2)
        self.assertTrue(any(math.isclose(offset, anchor_offset, abs_tol=1e-4) for offset in offsets))
        for offset in offsets:
            index = round((offset - anchor_offset) / 3)
            self.assertAlmostEqual(offset, anchor_offset + index * 3, places=4)

    def test_anchor_phase_is_kept_for_asymmetric_field(self):
        trapezoid = field_xy([(0, 0), (20, 0), (14, 36), (6, 36)])
        anchor = xy_to_ll(8, 18, 42, -5)
        result = generate_robot_coverage(
            trapezoid,
            row_spacing_m=2,
            point_spacing_m=1,
            row_direction_deg=0,
            robot=RobotProfile(clearance_m=0.4, headland_m=2),
            row_anchor=anchor,
            lane_count=2,
        )
        offsets = row_offsets(result, 0)

        self.assertEqual(len(offsets), 2)
        self.assertAlmostEqual(offsets[0], point_offset(result, anchor, 0), places=3)
        self.assertAlmostEqual(offsets[1] - offsets[0], 2, places=3)

    def test_three_crop_walls_produce_two_clear_interior_lanes(self):
        field = field_xy([(-3, 0), (5, 0), (5, 40), (-3, 40)])
        walls_xy = [[(x, 5), (x, 35)] for x in (0, 1, 2)]
        walls = [[xy_to_ll(x, y, 42, -5) for x, y in wall] for wall in walls_xy]
        profile = RobotProfile(clearance_m=0.4, headland_m=2)
        result = generate_robot_coverage(
            field,
            row_spacing_m=1,
            point_spacing_m=1,
            row_direction_deg=0,
            robot=profile,
            row_anchor=xy_to_ll(0.5, 20, 42, -5),
            lane_count=2,
            crop_walls=walls,
        )
        origin = result["origin_wgs84"]
        route = LineString(
            [ll_to_xy(w["latitude"], w["longitude"], *origin) for w in result["waypoints"]]
        )
        wall_lines = [
            LineString([ll_to_xy(*point, *origin) for point in wall])
            for wall in walls
        ]
        offsets = row_offsets(result, 0)

        self.assertEqual(result["rows"], 2)
        self.assertEqual(len(result["row_paths"]), 2)
        anchor = xy_to_ll(0.5, 20, 42, -5)
        self.assertAlmostEqual(offsets[0], point_offset(result, anchor, 0), places=3)
        self.assertAlmostEqual(offsets[1] - offsets[0], 1, places=3)
        for wall in wall_lines:
            self.assertFalse(route.intersects(wall.buffer(profile.clearance_m)))
        for path in result["headland_paths"]:
            turn = LineString([ll_to_xy(*point, *origin) for point in path])
            for wall in wall_lines:
                self.assertFalse(turn.intersects(wall.buffer(profile.clearance_m)))
        self.assertTrue(any(w["action"] == "rotate" for w in result["waypoints"]))

    def test_differential_turn_can_drive_around_wall_end_inside_headland(self):
        field = field_xy([(-3, 0), (5, 0), (5, 40), (-3, 40)])
        wall_xy = [(1, 1.3), (1, 38.7)]
        profile = RobotProfile(kind="differential", clearance_m=0.4, headland_m=2)
        result = generate_robot_coverage(
            field, row_spacing_m=1, row_direction_deg=0, robot=profile,
            row_anchor=xy_to_ll(0.5, 20, 42, -5), lane_count=2,
            crop_walls=[[xy_to_ll(*point, 42, -5) for point in wall_xy]],
        )
        self.assertEqual(result["rows"], 2)
        turn, = result["headland_paths"]
        turn_xy = LineString([ll_to_xy(*point, 42, -5) for point in turn])
        self.assertFalse(turn_xy.intersects(LineString(wall_xy).buffer(profile.clearance_m)))
        allowed = Polygon([ll_to_xy(*point, 42, -5) for point in field]).buffer(-profile.clearance_m)
        self.assertTrue(allowed.buffer(1e-5).covers(turn_xy))

    def test_headland_connection_that_crosses_crop_wall_is_rejected(self):
        field = field_xy([(-3, 0), (5, 0), (5, 40), (-3, 40)])
        walls = [
            [xy_to_ll(x, y, 42, -5) for y in (0, 40)]
            for x in (0, 1, 2)
        ]
        with self.assertRaisesRegex(ValueError, "crop wall"):
            generate_robot_coverage(
                field,
                row_spacing_m=1,
                point_spacing_m=1,
                row_direction_deg=0,
                robot=RobotProfile(clearance_m=0.4, headland_m=2),
                row_anchor=xy_to_ll(0.5, 20, 42, -5),
                lane_count=2,
                crop_walls=walls,
            )

    def test_navigation_lane_that_intersects_crop_wall_clearance_is_rejected(self):
        field = field_xy([(-3, 0), (5, 0), (5, 40), (-3, 40)])
        wall = [xy_to_ll(0.7, y, 42, -5) for y in (5, 35)]

        with self.assertRaisesRegex(ValueError, "Navigation lane 1 intersects crop wall"):
            generate_robot_coverage(
                field,
                row_spacing_m=1,
                point_spacing_m=1,
                row_direction_deg=0,
                robot=RobotProfile(clearance_m=0.4, headland_m=2),
                row_anchor=xy_to_ll(0.5, 20, 42, -5),
                lane_count=1,
                crop_walls=[wall],
            )

    def test_invalid_anchor_lane_count_and_crop_walls(self):
        for anchor in (
            [85.1, -5],
            [42, 181],
            [42],
            [float("nan"), -5],
            [True, -5],
            "42,-5",
        ):
            with self.subTest(anchor=anchor), self.assertRaises(ValueError):
                coverage_request({"vertices": self.field, "row_anchor": anchor})
        for count in (0, -1, 1.5, True):
            with self.subTest(lane_count=count), self.assertRaises(ValueError):
                coverage_request(
                    {"vertices": self.field, "row_anchor": [42, -5], "lane_count": count}
                )
        with self.assertRaisesRegex(ValueError, "requires row_anchor"):
            coverage_request({"vertices": self.field, "lane_count": 2})
        with self.assertRaises(ValueError):
            coverage_request(
                {
                    "vertices": self.field,
                    "crop_walls": [[[42, -5]]],
                }
            )
        with self.assertRaisesRegex(ValueError, "working area"):
            generate_robot_coverage(
                self.field,
                row_anchor=xy_to_ll(100, 100, 42, -5),
                robot=RobotProfile(headland_m=2),
            )
        with self.assertRaisesRegex(ValueError, "beyond the working area"):
            generate_robot_coverage(
                self.field,
                row_spacing_m=2,
                row_anchor=xy_to_ll(15, 30, 42, -5),
                lane_count=100,
                robot=RobotProfile(headland_m=2),
            )
        with self.assertRaises(ValueError):
            generate_robot_coverage(self.field, row_direction_deg=True)

    def test_infeasible_turns_fail_without_returning_partial_route(self):
        with self.assertRaisesRegex(ValueError, "No checked ackermann turn"):
            generate_robot_coverage(
                self.field,
                2,
                1,
                0,
                robot=RobotProfile(kind="ackermann", headland_m=0.1, wheelbase_m=3),
            )
        with self.assertRaisesRegex(ValueError, "working area"):
            generate_robot_coverage(self.field, robot=RobotProfile(headland_m=100))

    def test_concave_field_is_checked_including_connectors(self):
        concave = field_xy(
            [(0, 0), (40, 0), (40, 60), (30, 60), (30, 20), (10, 20), (10, 60), (0, 60)]
        )
        with self.assertRaisesRegex(ValueError, "No checked|connected working area"):
            generate_robot_coverage(concave, 2, 1, 90, robot=RobotProfile(headland_m=2))

    def test_invalid_profile_and_request(self):
        for kwargs in [
            {"kind": "unknown"},
            {"wheelbase_m": 0},
            {"max_steering_deg": 90},
            {"headland_m": float("nan")},
            {"clearance_m": -1},
        ]:
            with self.assertRaises(ValueError):
                RobotProfile(**kwargs)
        for spacing in [0, float("nan"), float("inf"), -0.1]:
            with self.assertRaises(ValueError):
                generate_robot_coverage(self.field, spacing)
        with self.assertRaises(ValueError):
            coverage_request({"vertices": self.field, "unexpected": True})
        bowtie = field_xy([(0, 0), (20, 20), (0, 20), (20, 0)])
        with self.assertRaises(ValueError):
            generate_robot_coverage(bowtie)

    def test_export_preserves_stationary_rotations_and_orientations(self):
        result = self.plan()
        with tempfile.TemporaryDirectory() as folder:
            export_route_bundle(result["waypoints"], folder)
            with Path(folder, "waypoints.csv").open() as f:
                rows = list(csv.DictReader(f))
            document = yaml.safe_load(Path(folder, "waypoints.yaml").read_text())
            geojson = json.loads(Path(folder, "route.geojson").read_text())
        self.assertEqual(len(rows), len(result["waypoints"]))
        for i, w in enumerate(result["waypoints"]):
            self.assertEqual(rows[i]["action"], w["action"])
            self.assertEqual(document["waypoints"][i]["action"], w["action"])
            q = document["waypoints"][i]["orientation"]
            self.assertAlmostEqual(sum(v * v for v in q.values()), 1, places=10)
            if w["action"] == "rotate":
                self.assertEqual(rows[i]["latitude"], rows[i - 1]["latitude"])
                self.assertEqual(rows[i]["longitude"], rows[i - 1]["longitude"])
        self.assertEqual(len(geojson["features"]), len(rows) + 1)

    def test_lane_anchors_plan_variable_irregular_aisles_with_crop_walls(self):
        # Representative real-measured field: 4 crop rows at [0.0, 1.00, 2.02, 3.49] m
        # -> 3 aisles at midpoints [0.50, 1.51, 2.755] m -> inter-aisle spacings [1.01, 1.245] m.
        origin = (42.5987, -5.5671)
        row_qs = [0.0, 1.00, 2.02, 3.49]
        aisle_qs = [(a + b) / 2.0 for a, b in zip(row_qs, row_qs[1:])]
        clearance_m = 0.30
        headland_m = 1.15
        pad = clearance_m + headland_m
        field = [
            xy_to_ll(q, s, *origin)
            for q, s in [
                (-pad - 0.5, -0.55 - pad),
                (3.49 + pad + 0.5, -0.55 - pad),
                (3.49 + pad + 0.5, 7.55 + pad),
                (-pad - 0.5, 7.55 + pad),
            ]
        ]
        crop_walls = [
            [xy_to_ll(q, 0.0, *origin), xy_to_ll(q, 7.0, *origin)]
            for q in row_qs
        ]
        lane_anchors = [xy_to_ll(q, 3.5, *origin) for q in aisle_qs]
        result = coverage_request(
            {
                "vertices": field,
                "row_spacing_m": 1.02,
                "point_spacing_m": 0.5,
                "row_direction_deg": 0.0,
                "start_corner": "sw",
                "robot": {
                    "kind": "skid_steer",
                    "clearance_m": clearance_m,
                    "headland_m": headland_m,
                },
                "lane_anchors": lane_anchors,
                "crop_walls": crop_walls,
            }
        )
        self.assertEqual(result["rows"], 3)
        offsets = row_offsets(result, 0.0)
        self.assertEqual(len(offsets), 3)
        self.assertAlmostEqual(offsets[1] - offsets[0], 1.01, places=3)
        self.assertAlmostEqual(offsets[2] - offsets[1], 1.245, places=3)
        self.assertEqual(len(result["metrics"]["lane_spacings_m"]), 2)
        self.assertAlmostEqual(result["metrics"]["lane_spacings_m"][0], 1.01, places=3)
        self.assertAlmostEqual(result["metrics"]["lane_spacings_m"][1], 1.245, places=3)
        self.assertGreaterEqual(result["metrics"]["minimum_wall_clearance_m"], 0.49)
        self.assertEqual(result["metrics"]["crop_wall_count"], 4)

    def test_lane_anchors_validation_and_mutual_exclusivity(self):
        anchor_a = xy_to_ll(10, 30, 42, -5)
        anchor_b = xy_to_ll(14, 30, 42, -5)
        with self.assertRaisesRegex(ValueError, "cannot be combined"):
            generate_robot_coverage(
                self.field,
                row_anchor=anchor_a,
                lane_anchors=[anchor_a, anchor_b],
                robot=RobotProfile(headland_m=2),
            )
        with self.assertRaisesRegex(ValueError, "separated by at least"):
            generate_robot_coverage(
                self.field,
                row_direction_deg=0,
                lane_anchors=[anchor_a, xy_to_ll(10.01, 30, 42, -5)],
                robot=RobotProfile(headland_m=2),
            )
        with self.assertRaisesRegex(ValueError, "working area"):
            generate_robot_coverage(
                self.field,
                row_direction_deg=0,
                lane_anchors=[xy_to_ll(100, 100, 42, -5)],
                robot=RobotProfile(headland_m=2),
            )
        with self.assertRaisesRegex(ValueError, "intersects crop wall"):
            generate_robot_coverage(
                self.field,
                row_direction_deg=0,
                lane_anchors=[anchor_a],
                crop_walls=[[xy_to_ll(10.05, 10, 42, -5), xy_to_ll(10.05, 50, 42, -5)]],
                robot=RobotProfile(clearance_m=0.5, headland_m=2),
            )
