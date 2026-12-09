"""Contract checks between the Phase 2 field survey and coverage planner."""

import copy
import json
import math
from pathlib import Path
import unittest

from shapely.geometry import LineString, Polygon

from geozigzag.geometry import ll_to_xy, xy_to_ll
from geozigzag.robot import RobotProfile
from geozigzag.robot_coverage import coverage_request, generate_robot_coverage


REFERENCE_FIXTURE = (
    Path(__file__).resolve().parents[1]
    / "configs"
    / "phase2_reference_scenario.json"
)


def field_point(x, y, heading_deg=0.0, origin=(42.6, -5.57)):
    """Convert Gazebo field-local ENU coordinates to planner WGS84 inputs."""
    heading = math.radians(heading_deg)
    east = x * math.cos(heading) - y * math.sin(heading)
    north = x * math.sin(heading) + y * math.cos(heading)
    return xy_to_ll(east, north, *origin)


def line_centres_xy(result):
    centres = []
    for row in result["row_paths"]:
        endpoints = [ll_to_xy(*point, *result["origin_wgs84"]) for point in row]
        centres.append(
            (
                sum(point[0] for point in endpoints) / len(endpoints),
                sum(point[1] for point in endpoints) / len(endpoints),
            )
        )
    return centres


def normal_offsets(result, bearing_deg):
    theta = math.radians(bearing_deg % 180)
    normal = math.cos(theta), -math.sin(theta)
    return sorted(
        x * normal[0] + y * normal[1]
        for x, y in line_centres_xy(result)
    )


def make_gazebo_case(heading_deg, spacing_m, clearance_m):
    """Build the baseline geometry used by Agent 3, with a chosen variant."""
    field = [
        field_point(x, y, heading_deg)
        for x, y in [(-8, -3), (8, -3), (8, 3), (-8, 3)]
    ]
    walls = [
        [field_point(x, y, heading_deg) for x in (-5, 5)]
        for y in (spacing_m, 0, -spacing_m)
    ]
    anchor = field_point(0, spacing_m / 2, heading_deg)
    request = {
        "vertices": field,
        "row_spacing_m": spacing_m,
        "point_spacing_m": 0.8,
        "row_direction_deg": (90 - heading_deg) % 180,
        "start_corner": "nw",
        "row_anchor": anchor,
        "lane_count": 2,
        "crop_walls": walls,
        "robot": {
            "kind": "differential",
            "clearance_m": clearance_m,
            # The physical 3 m headlands are represented by wall endpoints.
            # This smaller uniform inset leaves room for both lanes in 6 m width.
            "headland_m": 2.0,
        },
    }
    return request, anchor


class Phase2PlannerContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fixture = json.loads(REFERENCE_FIXTURE.read_text(encoding="utf-8"))
        cls.metadata = cls.fixture["scenario_metadata"]
        cls.request = cls.fixture["planner_request"]

    def test_reference_scenario_generates_two_interior_lanes(self):
        result = coverage_request(self.request)
        self.assertEqual(self.metadata["field_length_m"], 16.0)
        self.assertEqual(self.metadata["field_width_m"], 6.0)
        self.assertEqual(self.metadata["physical_end_headland_m"], 3.0)
        self.assertEqual(self.metadata["crop_wall_count"], 3)
        self.assertEqual(self.metadata["crop_wall_length_m"], 10.0)
        self.assertEqual(self.metadata["crop_wall_thickness_m"], 0.05)
        self.assertEqual(self.metadata["row_spacing_m"], 1.0)
        self.assertEqual(self.metadata["interior_navigation_lane_count"], 2)
        origin = result["origin_wgs84"]
        field_xy = [ll_to_xy(*point, *origin) for point in self.request["vertices"]]
        bounds = Polygon(field_xy).bounds
        self.assertAlmostEqual(bounds[2] - bounds[0], 16.0, places=3)
        self.assertAlmostEqual(bounds[3] - bounds[1], 6.0, places=3)
        wall_lines = [
            LineString([ll_to_xy(*point, *origin) for point in wall])
            for wall in self.request["crop_walls"]
        ]
        self.assertEqual(len(wall_lines), 3)
        for wall in wall_lines:
            self.assertAlmostEqual(wall.length, 10.0, places=3)
        self.assertEqual(result["rows"], 2)
        self.assertEqual(len(result["row_paths"]), 2)

        offsets = normal_offsets(result, self.request["row_direction_deg"])
        anchor = self.request["row_anchor"]
        anchor_xy = ll_to_xy(*anchor, *result["origin_wgs84"])
        theta = math.radians(self.request["row_direction_deg"])
        anchor_offset = anchor_xy[0] * math.cos(theta) - anchor_xy[1] * math.sin(theta)
        self.assertAlmostEqual(offsets[0], anchor_offset, places=3)
        self.assertAlmostEqual(offsets[1] - offsets[0], 1.0, places=3)

    def test_phase2_headland_connections_pass_beyond_finite_wall_endpoints(self):
        result = coverage_request(self.request)
        origin = result["origin_wgs84"]
        clearance = self.request["robot"]["clearance_m"]
        wall_half_length = self.metadata["crop_wall_length_m"] / 2
        for wall in self.request["crop_walls"]:
            wall_line = LineString([ll_to_xy(*point, *origin) for point in wall])
            route = LineString(
                [
                    ll_to_xy(w["latitude"], w["longitude"], *origin)
                    for w in result["waypoints"]
                ]
            )
            self.assertFalse(route.intersects(wall_line.buffer(clearance)))

        self.assertEqual(len(result["headland_paths"]), 1)
        turn = [
            ll_to_xy(*point, *origin)
            for point in result["headland_paths"][0]
        ]
        # At row_direction=90 degrees the wall ends lie at east +/-5 m.
        # A direct connector is clear only after the buffered wall end at 5.4 m.
        self.assertTrue(
            all(abs(point[0]) > wall_half_length + clearance for point in turn)
        )

    def test_three_metre_physical_headland_is_not_a_supported_uniform_inset(self):
        request = copy.deepcopy(self.request)
        request["robot"]["headland_m"] = self.metadata["physical_end_headland_m"]
        with self.assertRaisesRegex(ValueError, "no connected working area"):
            coverage_request(request)

    def test_anchor_must_be_the_first_lane_in_positive_normal_order(self):
        result = coverage_request(self.request)
        anchor_xy = ll_to_xy(*self.request["row_anchor"], *result["origin_wgs84"])
        offsets = normal_offsets(result, self.request["row_direction_deg"])
        theta = math.radians(self.request["row_direction_deg"])
        anchor_offset = anchor_xy[0] * math.cos(theta) - anchor_xy[1] * math.sin(theta)
        self.assertAlmostEqual(offsets[0], anchor_offset, places=3)

        # Moving the anchor to the southern lane would march another full metre
        # south, outside the two-lane corridor. lane_count does not infer a
        # different ordering from crop_walls.
        wrong_side = copy.deepcopy(self.request)
        wrong_side["row_anchor"] = xy_to_ll(0, -0.5, 42.6, -5.57)
        with self.assertRaisesRegex(ValueError, "beyond the working area"):
            coverage_request(wrong_side)

    def test_gazebo_cardinal_conventions_and_positive_normal(self):
        field = [
            xy_to_ll(x, y, 42.6, -5.57)
            for x, y in [(-40, -40), (40, -40), (40, 40), (-40, 40)]
        ]
        expected = {
            # Planner bearing 0 points rows north; its positive normal is east.
            0: ((0.0, 2.0), (0.0, 0.0)),
            # Planner bearing 90 points rows east; its positive normal is south.
            90: ((0.0, 0.0), (-2.0, 0.0)),
        }
        for bearing, (expected_x, expected_y) in expected.items():
            with self.subTest(bearing=bearing):
                result = generate_robot_coverage(
                    field,
                    row_spacing_m=2,
                    point_spacing_m=1,
                    row_direction_deg=bearing,
                    row_anchor=xy_to_ll(0, 0, 42.6, -5.57),
                    lane_count=2,
                    robot=RobotProfile(clearance_m=0.4, headland_m=3),
                )
                centres = line_centres_xy(result)
                self.assertEqual(len(centres), 2)
                for actual, wanted in zip(sorted(x for x, _ in centres), expected_x):
                    self.assertAlmostEqual(actual, wanted, places=3)
                for actual, wanted in zip(sorted(y for _, y in centres), expected_y):
                    self.assertAlmostEqual(actual, wanted, places=3)

    def test_rotated_and_narrow_gazebo_cases_match_anchor_and_spacing(self):
        cases = (
            (35.0, 1.0, 0.4),
            (0.0, 0.75, 0.3),
            (35.0, 0.75, 0.3),
        )
        for heading_deg, spacing_m, clearance_m in cases:
            with self.subTest(
                heading_deg=heading_deg,
                spacing_m=spacing_m,
                clearance_m=clearance_m,
            ):
                request, anchor = make_gazebo_case(
                    heading_deg, spacing_m, clearance_m
                )
                result = coverage_request(request)
                bearing = (90 - heading_deg) % 180
                self.assertEqual(result["rows"], 2)
                self.assertAlmostEqual(
                    result["metrics"]["row_direction_deg"], bearing
                )
                offsets = normal_offsets(result, bearing)
                anchor_xy = ll_to_xy(*anchor, *result["origin_wgs84"])
                theta = math.radians(bearing)
                anchor_offset = (
                    anchor_xy[0] * math.cos(theta)
                    - anchor_xy[1] * math.sin(theta)
                )
                self.assertAlmostEqual(offsets[0], anchor_offset, places=3)
                self.assertAlmostEqual(
                    offsets[1] - offsets[0], spacing_m, places=3
                )

                row_axis = math.sin(theta), math.cos(theta)
                for row in result["row_paths"]:
                    points = [
                        ll_to_xy(*point, *result["origin_wgs84"])
                        for point in row
                    ]
                    dx, dy = points[1][0] - points[0][0], points[1][1] - points[0][1]
                    length = math.hypot(dx, dy)
                    self.assertGreater(length, 1.0)
                    self.assertGreater(
                        abs((dx * row_axis[0] + dy * row_axis[1]) / length),
                        0.99999,
                    )

                route = LineString(
                    [
                        ll_to_xy(w["latitude"], w["longitude"], *result["origin_wgs84"])
                        for w in result["waypoints"]
                    ]
                )
                for wall in request["crop_walls"]:
                    wall_line = LineString(
                        [ll_to_xy(*point, *result["origin_wgs84"]) for point in wall]
                    )
                    self.assertFalse(
                        route.intersects(wall_line.buffer(clearance_m))
                    )


if __name__ == "__main__":
    unittest.main()
