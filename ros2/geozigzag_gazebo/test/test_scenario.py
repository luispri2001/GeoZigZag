"""Tests for the pure-Python Gazebo scenario generator."""

import json
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

from geozigzag_gazebo.scenario import (
    build_ground_truth,
    load_scenario_config,
    render_world_sdf,
    transform_field_pose,
    write_scenario_outputs,
)


SCENARIOS = Path(__file__).resolve().parents[1] / "config" / "scenarios"


class ScenarioTest(unittest.TestCase):
    def load_overrides(self, **groups):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "scenario.yaml"
            path.write_text(yaml.safe_dump({"name": "custom", **groups}), encoding="utf-8")
            return load_scenario_config(path)

    def test_baseline_geometry(self):
        config = load_scenario_config(SCENARIOS / "baseline.yaml")
        self.assertEqual((config.field.length_m, config.field.width_m), (16.0, 6.0))
        self.assertEqual(
            (config.rows.length_m, config.rows.height_m, config.rows.thickness_m),
            (10.0, 0.5, 0.05),
        )
        truth = build_ground_truth(config)
        self.assertEqual(truth["row_count"], 3)
        self.assertEqual(truth["free_corridor_width_m"], 0.95)
        self.assertEqual([land["length_m"] for land in truth["headlands"]], [3.0, 3.0])
        self.assertEqual(
            [row["start"]["field_m"] for row in truth["rows"]],
            [[-5.0, -1.0, 0.0], [-5.0, 0.0, 0.0], [-5.0, 1.0, 0.0]],
        )
        self.assertEqual(
            [lane["start"]["field_m"] for lane in truth["lanes"]],
            [[-5.0, -0.5, 0.0], [-5.0, 0.5, 0.0]],
        )
        self.assertEqual(truth["lanes"][0]["end"]["field_m"], [5.0, -0.5, 0.0])
        self.assertEqual(truth["field"]["corners"][2]["field_m"], [8.0, 3.0, 0.0])
        self.assertEqual(truth["headlands"][0]["corners"][1]["field_m"], [-5.0, -3.0, 0.0])

    def test_scenario_variants(self):
        variants = {
            "baseline": (3, 1.0, 0.0),
            "narrow": (3, 0.75, 0.0),
            "wide": (3, 1.5, 0.0),
            "rotated": (3, 1.0, 35.0),
            "extended": (5, 1.0, 0.0),
            "noisy": (3, 1.0, 0.0),
        }
        for name, dimensions in variants.items():
            with self.subTest(scenario=name):
                config = load_scenario_config(SCENARIOS / f"{name}.yaml")
                self.assertEqual(config.name, name)
                self.assertEqual(
                    (config.rows.count, config.rows.spacing_m, config.field.heading_deg),
                    dimensions,
                )
                truth = build_ground_truth(config)
                self.assertEqual(len(truth["rows"]), config.rows.count)
                self.assertEqual(len(truth["lanes"]), config.rows.count - 1)
        extended = build_ground_truth(load_scenario_config(SCENARIOS / "extended.yaml"))
        self.assertEqual(
            [row["start"]["field_m"][1] for row in extended["rows"]],
            [-2.0, -1.0, 0.0, 1.0, 2.0],
        )
        baseline = load_scenario_config(SCENARIOS / "baseline.yaml")
        noisy = load_scenario_config(SCENARIOS / "noisy.yaml")
        for noise in (
            "gnss_position_stddev_m",
            "gnss_velocity_stddev_mps",
            "imu_angular_velocity_stddev_rad_s",
            "imu_linear_acceleration_stddev_mps2",
            "depth_stddev_m",
        ):
            with self.subTest(noise=noise):
                self.assertGreater(getattr(noisy.noise, noise), 0.0)
                self.assertEqual(getattr(baseline.noise, noise), 0.0)
        self.assertEqual(
            (baseline.camera.width, baseline.camera.height, baseline.camera.update_rate_hz),
            (640, 480, 30.0),
        )
        self.assertEqual(baseline.camera.height_m, 0.20)

    def test_rotated_geometry_in_enu_and_wgs84(self):
        config = load_scenario_config(SCENARIOS / "rotated.yaml")
        truth = build_ground_truth(config)
        self.assertAlmostEqual(truth["yaw_rad"], 0.6108652381980153)
        self.assertAlmostEqual(truth["azimuth_deg"], 55.0)
        fixtures = (
            (truth["rows"][0]["start"], (-3.5221837851, -3.6870342260),
             (42.5999668788, -5.5700429839)),
            (truth["rows"][0]["end"], (4.6693366578, 2.0487301375),
             (42.6000184041, -5.5699430165)),
            (truth["lanes"][0]["start"], (-3.8089720033, -3.2774582039),
             (42.5999705581, -5.5700464838)),
            (truth["field"]["corners"][0], (-4.8324870453, -7.0460676237),
             (42.5999367041, -5.5700589745)),
        )
        for point, (east, north), (lat, lon) in fixtures:
            self.assertAlmostEqual(point["world_enu_m"][0], east, places=9)
            self.assertAlmostEqual(point["world_enu_m"][1], north, places=9)
            self.assertAlmostEqual(point["wgs84"]["latitude_deg"], lat, places=9)
            self.assertAlmostEqual(point["wgs84"]["longitude_deg"], lon, places=9)
            self.assertEqual(point["wgs84"]["elevation_m"], 840.0)

    def test_transform_field_pose_rotates_position_and_yaw(self):
        config = load_scenario_config(SCENARIOS / "rotated.yaml")
        x, y, yaw = transform_field_pose(config, -6.5, -0.5, math.radians(160))
        self.assertAlmostEqual(x, -5.0377000697, places=9)
        self.assertAlmostEqual(y, -4.1378228584, places=9)
        self.assertAlmostEqual(yaw, math.radians(-165), places=9)
        self.assertEqual(
            (config.robot_pose.x_m, config.robot_pose.y_m, config.robot_pose.yaw_deg),
            (-6.5, -0.5, 0.0),
        )
        robot_pose = build_ground_truth(config)["robot_pose"]
        self.assertAlmostEqual(robot_pose["yaw_rad"], math.radians(35))

    def test_even_row_count_centers_rows_and_default_robot_pose(self):
        config = self.load_overrides(rows={"count": 4})
        truth = build_ground_truth(config)
        self.assertEqual(
            [row["start"]["field_m"][1] for row in truth["rows"]],
            [-1.5, -0.5, 0.5, 1.5],
        )
        self.assertEqual(
            [lane["start"]["field_m"][1] for lane in truth["lanes"]],
            [-1.0, 0.0, 1.0],
        )
        self.assertEqual(config.robot_pose.y_m, 0.0)

    def test_invalid_scenario_values_are_rejected(self):
        invalid = (
            ("field", {"length_m": 0.0}),
            ("field", {"width_m": 2.0}),
            ("field", {"heading_deg": float("nan")}),
            ("rows", {"length_m": 17.0}),
            ("rows", {"spacing_m": 0.05}),
            ("rows", {"count": 3.5}),
            ("rows", {"count": True}),
            ("rows", {"height_m": -1.0}),
            ("origin", {"latitude_deg": 90.0}),
            ("origin", {"latitude_deg": 89.999999}),
            ("origin", {"latitude_deg": -91.0}),
            ("origin", {"longitude_deg": 180.1}),
            ("robot_pose", {"x_m": 9.0}),
            ("camera", {"width": 0}),
            ("camera", {"near_clip_m": 3.0, "far_clip_m": 2.0}),
            ("noise", {"depth_stddev_m": -0.01}),
            ("noise", {"depth_stdev_m": 0.01}),
            ("noise", []),
            ("seed", -1),
        )
        for group, value in invalid:
            with self.subTest(group=group, value=value):
                with self.assertRaises(ValueError):
                    self.load_overrides(**{group: value})

    def test_wgs84_points_wrap_at_the_antimeridian(self):
        config = self.load_overrides(origin={"latitude_deg": 0.0, "longitude_deg": 179.99999})
        end = build_ground_truth(config)["rows"][1]["end"]["wgs84"]
        self.assertAlmostEqual(end["longitude_deg"], -179.9999650842, places=9)
        self.assertEqual(end["latitude_deg"], 0.0)

    def test_sdf_places_static_wall_visuals_and_collisions_at_rotated_positions(self):
        config = load_scenario_config(SCENARIOS / "rotated.yaml")
        world = ET.fromstring(render_world_sdf(config)).find("world")
        spherical = world.find("spherical_coordinates")
        self.assertEqual(spherical.findtext("world_frame_orientation"), "ENU")
        self.assertEqual(float(spherical.findtext("heading_deg")), 0.0)
        self.assertEqual(float(spherical.findtext("latitude_deg")), 42.6)
        self.assertEqual(float(spherical.findtext("longitude_deg")), -5.57)
        self.assertEqual(float(spherical.findtext("elevation")), 840.0)
        models = world.findall("model")
        self.assertEqual(len(models), 4)
        self.assertTrue(all(model.findtext("static") == "true" for model in models))
        field = world.find("model[@name='field']")
        field_pose = [float(value) for value in field.findtext("pose").split()]
        field_size = [float(value) for value in field.findtext(
            "link/collision/geometry/box/size"
        ).split()]
        self.assertEqual(field_size[:2], [16.0, 6.0])
        self.assertAlmostEqual(field_pose[2] + field_size[2] / 2, 0.0)
        self.assertAlmostEqual(field_pose[5], math.radians(35))
        first_wall = world.find("model[@name='crop_wall_1']")
        x, y, z, roll, pitch, yaw = [float(value) for value in first_wall.findtext("pose").split()]
        self.assertAlmostEqual(x, 0.5735764364, places=9)
        self.assertAlmostEqual(y, -0.8191520443, places=9)
        self.assertEqual((z, roll, pitch), (0.25, 0.0, 0.0))
        self.assertAlmostEqual(yaw, math.radians(35))
        for geometry in ("collision", "visual"):
            size = first_wall.findtext(f"link/{geometry}/geometry/box/size")
            self.assertEqual([float(value) for value in size.split()], [10.0, 0.05, 0.5])
        self.assertIsNotNone(world.find("light"))
        self.assertEqual(world.findall(".//plugin"), [])
        self.assertEqual(world.findall(".//sensor"), [])

    def test_outputs_are_separate_and_byte_stable_for_the_same_seed(self):
        config = self.load_overrides(seed=42)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            world_path, truth_path = write_scenario_outputs(config, root / "first")
            next_world, next_truth = write_scenario_outputs(config, root / "second")
            self.assertEqual(world_path.suffix, ".world")
            self.assertEqual(truth_path.name, "ground_truth.json")
            self.assertEqual(world_path.read_bytes(), next_world.read_bytes())
            self.assertEqual(truth_path.read_bytes(), next_truth.read_bytes())
            truth = json.loads(truth_path.read_text(encoding="utf-8"))
            self.assertEqual(truth, build_ground_truth(config))
            self.assertEqual(truth["seed"], 42)
            self.assertEqual(truth["parameters"]["seed"], 42)
            self.assertNotIn("ground_truth", world_path.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
