"""Profile and odometry controller tests without a running simulator."""

from dataclasses import replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import yaml

from geozigzag_gazebo import observations
from geozigzag_gazebo.scenario import load_scenario_config


CONFIG = Path(__file__).resolve().parents[1] / "config"
NANOSECONDS = 1_000_000_000


class ObservationTests(unittest.TestCase):
    def setUp(self):
        self.obs = observations
        self.scenario = load_scenario_config(CONFIG / "scenarios/baseline.yaml")

    def load(self, name):
        return self.obs.load_observation_profile(CONFIG / "observations" / f"{name}.yaml")

    def document(self, actions):
        return {
            "name": "test_profile",
            "initial_pose": {"x_m": -6.5, "y_m": -0.5, "yaw_deg": 0.0},
            "actions": actions,
        }

    def parse(self, document):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "profile.yaml"
            path.write_text(yaml.safe_dump(document), encoding="utf-8")
            return self.obs.load_observation_profile(path)

    def test_required_profiles_load(self):
        for name in (
            "static_frontal", "static_ranges", "oblique_left", "oblique_right",
            "multiple_headings", "partial_headland", "complete_headland", "opposite_headland",
        ):
            with self.subTest(profile=name):
                profile = self.load(name)
                self.assertEqual(profile.name, name)
                self.assertTrue(self.obs.profile_actions(profile))

    def test_static_profiles_command_only_zero(self):
        for name in (
            "static_frontal", "static_ranges", "oblique_left", "oblique_right",
            "opposite_headland",
        ):
            with self.subTest(profile=name):
                profile = self.load(name)
                controller = self.obs.ObservationController(profile, self.scenario)
                self.assertTrue(all(
                    isinstance(action, self.obs.Observe)
                    for action in self.obs.profile_actions(profile)
                ))
                labels = []
                for tick in range(500):
                    step = controller.advance(tick * 100_000_000, self.obs.OdometryPose(0, 0, 0))
                    self.assertEqual((step.linear_mps, step.angular_rad_s), (0.0, 0.0))
                    if step.label:
                        labels.append(step.label)
                    if step.done:
                        break
                self.assertTrue(step.done)
                self.assertTrue(labels)

    def test_oblique_views_face_opposite_sides(self):
        self.assertGreater(self.load("oblique_left").initial_pose.yaw_deg, 0.0)
        self.assertLess(self.load("oblique_right").initial_pose.yaw_deg, 0.0)

    def test_static_ranges_presets_select_distinct_distances_without_motion(self):
        profile = self.load("static_ranges")
        for name, x_m in (("near", -5.8), ("mid", -6.5), ("far", -7.3)):
            with self.subTest(preset=name):
                pose = self.obs.select_initial_pose(profile, self.scenario.robot_pose, name, {})
                self.assertEqual(pose.x_m, x_m)
                self.assertEqual(pose.y_m, -0.5)
        default = self.obs.select_initial_pose(profile, self.scenario.robot_pose, "", {})
        self.assertEqual(default.x_m, -6.5)
        pose = self.obs.select_initial_pose(
            profile, self.scenario.robot_pose, "near", {"x_m": -6.25, "yaw_deg": 10},
        )
        self.assertEqual((pose.x_m, pose.y_m, pose.yaw_deg), (-6.25, -0.5, 10))
        with self.assertRaises(ValueError):
            self.obs.select_initial_pose(profile, self.scenario.robot_pose, "unknown", {})

    def test_multiple_headings_has_distinct_views_without_translation(self):
        profile = self.load("multiple_headings")
        heading = profile.initial_pose.yaw_deg
        headings = set()
        for action in self.obs.profile_actions(profile):
            if isinstance(action, self.obs.RotateTo):
                heading = action.yaw_deg
            elif isinstance(action, self.obs.Observe):
                headings.add(heading)
            else:
                self.fail("Multiple headings must stay at the initial position")
        self.assertGreaterEqual(len(headings), 3)

    def test_complete_headland_observes_safe_corner_insets_and_uses_an_interior_lane(self):
        profile = self.load("complete_headland")
        x_m, y_m = profile.initial_pose.x_m, profile.initial_pose.y_m
        yaw = math.radians(profile.initial_pose.yaw_deg)
        corners = set()
        through_lane = False
        for action in self.obs.profile_actions(profile):
            if isinstance(action, self.obs.Observe):
                if 7.0 <= abs(x_m) <= 7.75 and 2.0 <= abs(y_m) <= 2.75:
                    corners.add((math.copysign(1, x_m), math.copysign(1, y_m)))
            elif isinstance(action, self.obs.RotateTo):
                yaw = math.radians(action.yaw_deg)
            elif isinstance(action, self.obs.DriveDistance):
                previous_x, previous_y = x_m, y_m
                x_m += action.distance_m * math.cos(yaw)
                y_m += action.distance_m * math.sin(yaw)
                self.assertLessEqual(abs(x_m), 7.751)
                self.assertLessEqual(abs(y_m), 2.751)
                if min(previous_x, x_m) <= 5.0 and max(previous_x, x_m) >= -5.0:
                    through_lane = True
                    self.assertAlmostEqual(previous_y, y_m)
                    self.assertAlmostEqual(abs(previous_y), 0.5)
        self.assertEqual(corners, {(-1, -1), (-1, 1), (1, -1), (1, 1)})
        self.assertTrue(through_lane)

    def test_invalid_or_unbounded_actions_are_rejected(self):
        drive = {"type": "drive_distance", "distance_m": 1.0, "speed_mps": 0.2, "timeout_s": 12}
        rotate = {"type": "rotate_to", "yaw_deg": 30, "speed_rad_s": 0.6, "timeout_s": 12}
        for actions in (
            [], "observe", [{"type": "explore"}], [{"type": "observe", "label": "unbounded"}],
            [{"type": "observe", "label": "nonfinite", "duration_s": math.inf}],
            [{"type": "observe", "label": "", "duration_s": 1}],
            [{"type": "observe", "label": "coords", "duration_s": 1, "x_m": -6.5}],
            [{**drive, "distance_m": -1.0}], [{**drive, "distance_m": 50.0}],
            [{**drive, "speed_mps": 2.0}], [{**drive, "speed_mps": True}],
            [{**drive, "timeout_s": 0}], [{**drive, "timeout_s": 1000}],
            [{**rotate, "yaw_deg": math.nan}], [{**rotate, "speed_rad_s": 5}],
        ):
            with self.subTest(actions=actions), self.assertRaises(ValueError):
                self.parse(self.document(actions))

    def test_yaml_requires_a_mapping_and_initial_pose(self):
        for document in ([], self.document([]) | {"initial_pose": {"x_m": 0, "y_m": False}}):
            with self.subTest(document=document), self.assertRaises(ValueError):
                self.parse(document)

    def test_rotation_uses_field_and_spawn_heading_with_encoder_increments(self):
        scenario = replace(self.scenario, field=replace(self.scenario.field, heading_deg=35))
        profile = self.parse(self.document([
            {"type": "rotate_to", "yaw_deg": 35, "speed_rad_s": 0.5, "timeout_s": 12},
        ]))
        controller = self.obs.ObservationController(
            profile, scenario, initial_world_yaw_rad=math.radians(20),
        )
        odom = self.obs.OdometryPose(10, -10, math.radians(155))
        controller.advance(2 * NANOSECONDS, odom)
        step = controller.advance(3 * NANOSECONDS, odom)
        self.assertEqual(step.linear_mps, 0)
        self.assertAlmostEqual(step.angular_rad_s, 0.5)
        # 155 + 50 degrees wraps across the encoder odometry yaw discontinuity.
        step = controller.advance(4 * NANOSECONDS, replace(odom, yaw_rad=math.radians(-155)))
        self.assertEqual(step.angular_rad_s, 0)
        self.assertTrue(controller.advance(5 * NANOSECONDS, odom).done)

    def test_rotated_field_target_is_relative_to_zero_encoder_yaw(self):
        scenario = replace(self.scenario, field=replace(self.scenario.field, heading_deg=35))
        profile = self.parse(self.document([
            {"type": "rotate_to", "yaw_deg": -20, "speed_rad_s": 0.5, "timeout_s": 12},
        ]))
        controller = self.obs.ObservationController(profile, scenario)
        odom = self.obs.OdometryPose(0, 0, 0)
        controller.advance(2 * NANOSECONDS, odom)
        self.assertAlmostEqual(controller.advance(3 * NANOSECONDS, odom).angular_rad_s, -0.5)
        relative = replace(odom, yaw_rad=math.radians(-20))
        self.assertEqual(controller.advance(4 * NANOSECONDS, relative).angular_rad_s, 0)
        self.assertTrue(controller.advance(5 * NANOSECONDS, relative).done)

    def test_wheel_displacement_follows_measured_heading_during_skid(self):
        tracker = self.obs.HeadingCorrectedOdometry()
        tracker.update(self.obs.OdometryPose(0, 0, 0), math.radians(133), 0.0, NANOSECONDS)
        # Encoder wheels report a 150-degree turn while the IMU measures 90 degrees.
        pose = tracker.update(
            self.obs.OdometryPose(0, 0, math.radians(150)), math.radians(-137), 0.0,
            2 * NANOSECONDS,
        )
        self.assertAlmostEqual(pose.yaw_rad, math.pi / 2)
        # The encoder reports a 1 m advance in its frame after the turn.
        pose = tracker.update(
            self.obs.OdometryPose(-math.sqrt(3) / 2, 0.5, math.radians(150)),
            math.radians(-137), 1.0, 3 * NANOSECONDS,
        )
        self.assertAlmostEqual(pose.x_m, 0)
        self.assertAlmostEqual(pose.y_m, 1.05)

    def test_drive_ends_on_measured_distance_and_respects_speed_cap(self):
        profile = self.parse(self.document([
            {"type": "drive_distance", "distance_m": 1.0, "speed_mps": 0.2, "timeout_s": 12},
        ]))
        controller = self.obs.ObservationController(profile, self.scenario)
        odom = self.obs.OdometryPose(7, 9, math.pi / 2)
        controller.advance(2 * NANOSECONDS, odom)
        self.assertAlmostEqual(controller.advance(3 * NANOSECONDS, odom).linear_mps, 0.2)
        step = controller.advance(4 * NANOSECONDS, replace(odom, y_m=9.95))
        self.assertGreater(step.linear_mps, 0)
        self.assertLessEqual(step.linear_mps, 0.2)
        step = controller.advance(5 * NANOSECONDS, replace(odom, y_m=10.0))
        self.assertEqual(step.linear_mps, 0)
        self.assertTrue(controller.advance(6 * NANOSECONDS, odom).done)

    def test_drive_corrects_lateral_entry_against_the_nominal_profile_path(self):
        profile = self.parse(self.document([
            {"type": "drive_distance", "distance_m": 1.0, "speed_mps": 0.2, "timeout_s": 12},
            {"type": "rotate_to", "yaw_deg": 0, "speed_rad_s": 0.5, "timeout_s": 12},
            {"type": "drive_distance", "distance_m": 2.0, "speed_mps": 0.2, "timeout_s": 12},
        ]))
        controller = self.obs.ObservationController(profile, self.scenario)
        on_lane = self.obs.OdometryPose(0, 0, 0)
        controller.advance(2 * NANOSECONDS, on_lane)
        controller.advance(2_600_000_000, on_lane)

        biased_entry = self.obs.OdometryPose(1.0, 0.15, 0)
        controller.advance(3 * NANOSECONDS, biased_entry)
        controller.advance(3_400_000_000, biased_entry)
        controller.advance(3_800_000_000, biased_entry)

        step = controller.advance(3_850_000_000, biased_entry)
        self.assertLess(step.angular_rad_s, 0.0)

    def test_drive_aborts_at_longitudinal_target_outside_robot_clearance(self):
        profile = self.parse(self.document([
            {"type": "drive_distance", "distance_m": 1.0, "speed_mps": 0.2, "timeout_s": 12},
        ]))
        controller = self.obs.ObservationController(profile, self.scenario)
        controller.advance(2 * NANOSECONDS, self.obs.OdometryPose(0, 0, 0))
        controller.advance(2_600_000_000, self.obs.OdometryPose(0, 0, 0))

        with self.assertRaisesRegex(ValueError, "cross-track clearance"):
            controller.advance(3 * NANOSECONDS, self.obs.OdometryPose(1.0, 0.21, 0))

    def test_narrow_row_spacing_accounts_for_rotated_robot_footprint(self):
        scenario = replace(
            self.scenario,
            rows=replace(self.scenario.rows, spacing_m=0.75),
        )
        profile = self.parse(self.document([
            {"type": "drive_distance", "distance_m": 1.0, "speed_mps": 0.2, "timeout_s": 12},
        ]))
        controller = self.obs.ObservationController(profile, scenario)
        controller.advance(2 * NANOSECONDS, self.obs.OdometryPose(0, 0, 0))
        controller.advance(2_600_000_000, self.obs.OdometryPose(0, 0, 0))

        with self.assertRaisesRegex(ValueError, "cross-track clearance"):
            controller.advance(3 * NANOSECONDS, self.obs.OdometryPose(1.0, 0.08, 0))

    def test_active_drive_aborts_when_fresh_feedback_is_lost(self):
        profile = self.parse(self.document([
            {"type": "drive_distance", "distance_m": 1.0, "speed_mps": 0.2, "timeout_s": 12},
        ]))
        controller = self.obs.ObservationController(profile, self.scenario)
        odom = self.obs.OdometryPose(0, 0, 0)
        controller.advance(2 * NANOSECONDS, odom)
        controller.advance(2_600_000_000, odom)

        with self.assertRaisesRegex(TimeoutError, "Lost fresh odometry"):
            controller.advance(2_650_000_000, None)

    def test_sensor_stamp_freshness_bounds_old_and_future_samples(self):
        now_ns = 10 * NANOSECONDS
        self.assertTrue(self.obs.timestamp_is_fresh(
            now_ns - 200_000_000, now_ns, 250_000_000, 50_000_000,
        ))
        self.assertFalse(self.obs.timestamp_is_fresh(
            now_ns - 250_000_001, now_ns, 250_000_000, 50_000_000,
        ))
        self.assertTrue(self.obs.timestamp_is_fresh(
            now_ns + 50_000_000, now_ns, 250_000_000, 50_000_000,
        ))
        self.assertFalse(self.obs.timestamp_is_fresh(
            now_ns + 50_000_001, now_ns, 250_000_000, 50_000_000,
        ))

    def test_motion_feedback_expires_when_imu_is_stale_even_if_odometry_is_fresh(self):
        now_ns = 10 * NANOSECONDS
        self.assertTrue(self.obs.motion_feedback_is_fresh(
            now_ns - 200_000_000, now_ns - 200_000_000, now_ns,
            250_000_000, 50_000_000,
        ))
        self.assertFalse(self.obs.motion_feedback_is_fresh(
            now_ns - 250_000_000, now_ns - 450_000_000, now_ns,
            250_000_000, 50_000_000,
        ))
        self.assertFalse(self.obs.motion_feedback_is_fresh(
            now_ns - 200_000_000, None, now_ns, 250_000_000, 50_000_000,
        ))

    def test_sensor_callbacks_accept_only_monotonic_timestamps(self):
        self.assertTrue(self.obs.is_newer_stamp(100, None))
        self.assertTrue(self.obs.is_newer_stamp(101, 100))
        self.assertFalse(self.obs.is_newer_stamp(100, 100))
        self.assertFalse(self.obs.is_newer_stamp(99, 100))

    def test_stalled_motion_times_out_in_ros_time(self):
        profile = self.parse(self.document([
            {"type": "drive_distance", "distance_m": 1.0, "speed_mps": 0.2, "timeout_s": 8},
        ]))
        controller = self.obs.ObservationController(profile, self.scenario)
        odom = self.obs.OdometryPose(0, 0, 0)
        controller.advance(10 * NANOSECONDS, odom)
        controller.advance(11 * NANOSECONDS, odom)
        for _ in range(100):
            self.assertGreater(controller.advance(11 * NANOSECONDS, odom).linear_mps, 0)
        with self.assertRaises(TimeoutError):
            controller.advance(19 * NANOSECONDS, odom)

    def test_observation_duration_and_label_follow_simulation_time(self):
        profile = self.parse(self.document([
            {"type": "observe", "duration_s": 2, "label": "frontal"},
        ]))
        controller = self.obs.ObservationController(profile, self.scenario)
        odom = self.obs.OdometryPose(0, 0, 0)
        controller.advance(10 * NANOSECONDS, odom)
        self.assertEqual(controller.advance(11 * NANOSECONDS, odom).label, "frontal")
        step = controller.advance(12 * NANOSECONDS, odom)
        self.assertIsNone(step.label)
        self.assertFalse(step.done)
        self.assertTrue(controller.advance(14 * NANOSECONDS, odom).done)

    def test_event_serializes_only_label_timestamp_and_sensor_mapping(self):
        topics = {"odometry": "/sim/custom_odom", "events": "/sim/markers"}
        frames = {"odom": "odom", "base": "base_link"}
        payload = self.obs.observation_event("corner_southwest", 23_000_000_456, topics, frames)
        event = json.loads(payload)
        self.assertEqual(event, {
            "label": "corner_southwest", "stamp": {"sec": 23, "nanosec": 456},
            "topics": topics, "frames": frames,
        })


if __name__ == "__main__":
    unittest.main()
