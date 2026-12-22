import math
import unittest

from experiments.phase3a.survey.run import load_config, normalize_boundary, rebase_frame


def boundary():
    return {
        "schema_version": "1.0",
        "frame_id": "odom",
        "units": "m",
        "source": "measured_four_corner_fixes",
        "corner_fixes_sha256": "a" * 64,
        "vertices_xy_m": [[0.0, 0.0], [8.0, 0.0], [8.0, 4.0], [0.0, 4.0]],
    }


class BoundaryContractTests(unittest.TestCase):
    def test_accepts_measured_four_corner_polygon(self):
        actual = normalize_boundary(boundary())
        self.assertEqual(actual["frame_id"], "odom")
        self.assertEqual(actual["units"], "m")
        self.assertEqual(len(actual["vertices_xy_m"]), 4)

    def test_rejects_nonfinite_polygon_coordinates(self):
        item = boundary()
        item["vertices_xy_m"][1][0] = math.nan
        with self.assertRaisesRegex(ValueError, "finite"):
            normalize_boundary(item)

    def test_rejects_self_intersecting_boundary(self):
        item = boundary()
        item["vertices_xy_m"] = [[0, 0], [4, 4], [0, 4], [4, 0]]
        with self.assertRaisesRegex(ValueError, "valid polygon"):
            normalize_boundary(item)

    def test_rejects_truth_derived_or_unhashed_boundary(self):
        item = boundary()
        item["corner_fixes_sha256"] = "0" * 63
        with self.assertRaisesRegex(ValueError, "SHA-256"):
            normalize_boundary(item)

    def test_rejects_wrong_coordinate_frame(self):
        item = boundary()
        item["frame_id"] = "world"
        with self.assertRaisesRegex(ValueError, "odom"):
            normalize_boundary(item)

    def test_default_config_is_sensor_only_auto_axis_and_execution_disabled(self):
        actual = load_config(None)
        self.assertEqual(actual["experiment"]["pipeline_mode"], "field_survey")
        self.assertFalse(actual["execution"]["enabled"])
        self.assertEqual(actual["reconstruction"]["row_direction_deg"], "auto")
        self.assertEqual(actual["reconstruction"]["minimum_common_span_m"], 0.8)
        self.assertNotIn("scenario", actual)
        self.assertNotIn("ground_truth", actual)


class InitialRelativeFrameTests(unittest.TestCase):
    def test_rebases_position_direction_endpoints_and_points(self):
        frame = {
            "pose": {"x_m": 4.0, "y_m": 3.0},
            "records": [
                {
                    "observation_id": "f-0",
                    "direction_deg_local_odom": 90.0,
                    "normal_offset_local_odom_m": -3.0,
                    "endpoint_extrema": [
                        {"point_odom_xy": [4.0, 2.0]},
                        {"point_odom_xy": [4.0, 4.0]},
                    ],
                }
            ],
            "points": [
                {
                    "observation_id": "f-0",
                    "points_odom_xyz_m": [[4.0, 2.0, 1.0], [4.0, 4.0, 1.0]],
                }
            ],
        }
        actual = rebase_frame(frame, origin_xy_m=(2.0, 1.0), origin_yaw_rad=math.pi / 2)
        self.assertAlmostEqual(actual["pose"]["x_m"], 2.0)
        self.assertAlmostEqual(actual["pose"]["y_m"], -2.0)
        self.assertAlmostEqual(actual["records"][0]["direction_deg_local_odom"], 0.0)
        self.assertAlmostEqual(actual["records"][0]["normal_offset_local_odom_m"], 2.0)
        self.assertAlmostEqual(actual["points"][0]["points_odom_xyz_m"][0][0], 1.0)
        self.assertAlmostEqual(actual["points"][0]["points_odom_xyz_m"][0][1], -2.0)


if __name__ == "__main__":
    unittest.main()
