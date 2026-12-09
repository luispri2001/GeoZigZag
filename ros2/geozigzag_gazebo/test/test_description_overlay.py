"""Contract tests for the generated Wildboar description and domain wrapper."""

from copy import deepcopy
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
MAPPING = PACKAGE / "config" / "mappings" / "simulation.yaml"


# The reduced fixture retains the links and SDF names consumed by the overlay.
STOCK_DESCRIPTION = """<robot name="wildboar">
  <link name="base_link"/>
  <link name="box"/>
  <link name="zed_camera_link"/>
  <link name="zed_camera_depth_frame"/>
  <link name="zed_camera_depth_optical_frame"/>
  <link name="imu_link"/>
  <link name="ublox_rtk_base_link"/>
  <joint name="base_link_joint" type="fixed">
    <parent link="base_link"/><child link="box"/>
    <origin rpy="0 0 1.5707963267948966"/>
  </joint>
  <joint name="zed_camera_link_joint" type="fixed">
    <origin xyz="0.0 -0.180018 0.143" rpy="0 0 4.71238898038469"/>
    <parent link="box"/><child link="zed_camera_link"/>
  </joint>
  <joint name="zed_camera_depth_optical_joint" type="fixed">
    <origin xyz="0 0 0" rpy="-1.5707963267948966 0 -1.5707963267948966"/>
    <parent link="zed_camera_depth_frame"/><child link="zed_camera_depth_optical_frame"/>
  </joint>
  <joint name="front_left_wheel" type="continuous">
    <parent link="box"/><origin xyz="0.086 -0.130017 -0.125"/>
  </joint>
  <gazebo reference="zed_camera_depth_frame">
    <sensor name="zed_camera_sensor" type="depth">
      <camera>
        <image><width>1920</width><height>1080</height><format>R8G8B8</format></image>
        <clip><near>0.05</near><far>100.0</far></clip>
        <noise><type>gaussian</type><stddev>0.007</stddev></noise>
      </camera>
      <plugin filename="libgazebo_ros_camera.so" name="zed_node">
        <ros><namespace>zed</namespace><remapping>~/image_raw:=old/rgb</remapping></ros>
        <camera_name>zed_node</camera_name>
        <frame_name>zed_camera_depth_optical_frame</frame_name>
      </plugin>
    </sensor>
  </gazebo>
  <gazebo reference="zed_camera_left_camera_frame">
    <sensor name="zed_camera_left_sensor" type="camera">
      <camera/>
      <plugin filename="libgazebo_ros_camera.so" name="zed_node_left">
        <ros><namespace>zed/zed_node</namespace></ros>
        <camera_name>left</camera_name>
        <frame_name>zed_camera_left_camera_optical_frame</frame_name>
      </plugin>
    </sensor>
  </gazebo>
  <gazebo reference="imu_link">
    <sensor name="imu_sensor" type="imu">
      <imu><angular_velocity><x><noise type="gaussian">
        <stddev>0.1</stddev><bias_mean>0.1</bias_mean>
      </noise></x></angular_velocity></imu>
      <plugin filename="libgazebo_ros_imu_sensor.so" name="imu_controller">
        <frame_name>imu_link</frame_name>
      </plugin>
    </sensor>
  </gazebo>
  <gazebo reference="ublox_rtk_base_link">
    <sensor name="ublox_rtk_sensor" type="gps">
      <gps>
        <vertical_sensing><horizontal><noise type="gaussian"/></horizontal></vertical_sensing>
      </gps>
      <plugin filename="libgazebo_ros_gps_sensor.so" name="ublox"/>
    </sensor>
  </gazebo>
  <gazebo>
    <plugin filename="libgazebo_ros_joint_state_publisher.so" name="robot_joint_state"/>
    <plugin filename="libgazebo_ros_diff_drive.so" name="differential_drive">
      <left_joint>front_left_wheel</left_joint>
      <wheel_diameter>0.1651</wheel_diameter>
      <robot_base_frame>base_link</robot_base_frame>
    </plugin>
  </gazebo>
</robot>"""


class DescriptionOverlayTests(unittest.TestCase):
    def setUp(self) -> None:
        from geozigzag_gazebo.description_overlay import overlay_robot_description

        self.overlay = overlay_robot_description
        self.mapping = yaml.safe_load(MAPPING.read_text(encoding="utf-8"))
        self.config = {
            "namespace": "trial",
            "mapping": self.mapping,
            "camera": {
                "width": 320, "height": 240, "update_rate_hz": 12,
                "horizontal_fov_rad": 1.2, "near_clip_m": 0.12,
                "far_clip_m": 11.0, "height_m": 0.20,
            },
            "noise": {
                "rgb_stddev": 0.004,
                "depth_stddev_m": 0.0,
                "gnss_position_stddev_m": 0.03,
                "gnss_velocity_stddev_mps": 0.05,
                "imu_angular_velocity_stddev_rad_s": 0.002,
                "imu_linear_acceleration_stddev_mps2": 0.015,
            },
            "robot_pose": {"z_m": 0.0},
        }

    def test_existing_camera_is_forward_at_configured_ground_height(self) -> None:
        from geozigzag_gazebo.description_overlay import WILDBOAR_GROUNDED_BASE_HEIGHT_M

        self.assertAlmostEqual(WILDBOAR_GROUNDED_BASE_HEIGHT_M, 0.20755)
        stock = ET.fromstring(STOCK_DESCRIPTION)
        optical = "joint[@name='zed_camera_depth_optical_joint']"
        mounts = []
        for extra_z in (0.0, 0.05, 0.25):
            with self.subTest(extra_z=extra_z):
                self.config["robot_pose"]["z_m"] = extra_z
                robot = ET.fromstring(self.overlay(STOCK_DESCRIPTION, self.config))
                self.assertEqual(len(robot.findall(".//sensor[@type='depth']")), 1)
                self.assertEqual(len(robot.findall(".//plugin")), len(stock.findall(".//plugin")))
                self.assertEqual(
                    ET.tostring(robot.find(optical)), ET.tostring(stock.find(optical))
                )
                mount = robot.find("joint[@name='zed_camera_link_joint']/origin")
                x, y, z = map(float, mount.get("xyz").split())
                mounts.append(dict(mount.attrib))
                self.assertAlmostEqual(x, 0.0)
                self.assertAlmostEqual(y, -0.180018)
                self.assertAlmostEqual(0.20755 + z, 0.20)
                box = robot.find("joint[@name='base_link_joint']/origin")
                box_yaw = float(box.get("rpy").split()[2])
                yaw = float(mount.get("rpy").split()[2]) + box_yaw
                self.assertAlmostEqual(math.cos(yaw), 1.0)
                self.assertAlmostEqual(math.sin(yaw), 0.0)
        self.assertEqual(mounts, [mounts[0]] * 3)

    def test_disabled_camera_sensors_keep_robot_frames_and_navigation_plugins(self) -> None:
        config = deepcopy(self.config)
        config["camera_sensors_enabled"] = False
        robot = ET.fromstring(self.overlay(STOCK_DESCRIPTION, config))

        self.assertEqual(robot.findall(".//sensor[@type='camera']"), [])
        self.assertEqual(robot.findall(".//sensor[@type='depth']"), [])
        self.assertEqual(robot.findall(".//plugin[@name='zed_node']"), [])
        self.assertIsNotNone(robot.find("link[@name='zed_camera_link']"))
        self.assertIsNotNone(robot.find("link[@name='zed_camera_depth_optical_frame']"))
        self.assertIsNotNone(robot.find("joint[@name='zed_camera_link_joint']"))
        self.assertIsNotNone(robot.find(".//sensor[@name='imu_sensor']"))
        self.assertIsNotNone(robot.find(".//sensor[@name='ublox_rtk_sensor']"))
        self.assertIsNotNone(robot.find(".//plugin[@name='differential_drive']"))
        self.assertIsNotNone(robot.find(".//plugin[@name='robot_joint_state']"))

    def test_existing_link_cannot_be_substituted_for_a_sensor_mount(self) -> None:
        for key in ("imu", "gnss", "camera_optical", "base"):
            with self.subTest(frame=key):
                config = deepcopy(self.config)
                config["mapping"]["frames"][key] = "box"
                with self.assertRaises(ValueError):
                    self.overlay(STOCK_DESCRIPTION, config)

    def test_existing_camera_uses_custom_topic_and_calibration_settings(self) -> None:
        self.mapping["topics"]["rgb"] = "trial_camera/color"
        robot = ET.fromstring(self.overlay(STOCK_DESCRIPTION, self.config))
        sensor = robot.find(".//sensor[@type='depth']")
        plugin = sensor.find("plugin")
        self.assertEqual(plugin.findtext("ros/namespace"), "/trial")
        self.assertEqual(plugin.findtext("frame_name"), "zed_camera_depth_optical_frame")
        self.assertEqual(plugin.findtext("ros/parameter[@name='use_sim_time']"), "true")
        camera = plugin.findtext("camera_name")
        remaps = {tuple(rule.text.split(":=")) for rule in plugin.findall("ros/remapping")}
        self.assertEqual(remaps, {
            (f"{camera}/image_raw", "trial_camera/color"),
            (f"{camera}/camera_info", self.mapping["topics"]["camera_info"]),
            (f"{camera}/depth/image_raw", self.mapping["topics"]["depth"]),
            (f"{camera}/depth/camera_info", self.mapping["topics"]["depth_camera_info"]),
            (f"{camera}/points", self.mapping["topics"]["point_cloud"]),
        })
        self.assertEqual(sensor.findtext("camera/image/format"), "R8G8B8")
        self.assertEqual(self.mapping["encodings"],
                         {"rgb": "rgb8", "depth": "32FC1", "depth_units": "m"})
        self.assertEqual(int(sensor.findtext("camera/image/width")), 320)
        self.assertEqual(int(sensor.findtext("camera/image/height")), 240)
        self.assertEqual(float(sensor.findtext("update_rate")), 12)
        self.assertAlmostEqual(float(sensor.findtext("camera/horizontal_fov")), 1.2)
        self.assertAlmostEqual(float(sensor.findtext("camera/noise/stddev")), 0.004)
        self.assertAlmostEqual(float(plugin.findtext("min_depth")), 0.12)
        self.assertAlmostEqual(float(plugin.findtext("max_depth")), 11.0)
        self.assertAlmostEqual(float(plugin.findtext("cx")), 159.5)
        self.assertAlmostEqual(float(plugin.findtext("cy")), 119.5)

    def test_set_gnss_and_imu_noise_replaces_stock_defaults(self) -> None:
        robot = ET.fromstring(self.overlay(STOCK_DESCRIPTION, self.config))
        gps = robot.find(".//sensor[@type='gps']")
        self.assertEqual(gps.findtext("plugin/frame_name"), "ublox_rtk_base_link")
        self.assertIsNone(gps.find("gps/vertical_sensing"))
        for property_, expected in (("position", 0.03), ("velocity", 0.05)):
            for plane in ("horizontal", "vertical"):
                path = f"gps/{property_}_sensing/{plane}/noise/stddev"
                self.assertAlmostEqual(float(gps.findtext(path)), expected)
        imu = robot.find(".//sensor[@name='imu_sensor']")
        self.assertEqual(imu.findtext("plugin/frame_name"), "imu_link")
        for property_, expected in (("angular_velocity", 0.002), ("linear_acceleration", 0.015)):
            for axis in "xyz":
                noise = imu.find(f"imu/{property_}/{axis}/noise")
                self.assertAlmostEqual(float(noise.findtext("stddev")), expected)
                self.assertIsNone(noise.find("bias_mean"))
        drive = robot.find(".//plugin[@name='differential_drive']")
        self.assertEqual(drive.findtext("robot_base_frame"), "base_link")
        self.assertEqual(drive.findtext("odometry_frame"), "odom")
        self.assertEqual(drive.findtext("odometry_source"), "0")  # Wheel encoders.

    def test_zero_noise_removes_stock_camera_imu_and_gnss_noise(self) -> None:
        config = deepcopy(self.config)
        config["noise"] = dict.fromkeys(config["noise"], 0.0)
        robot = ET.fromstring(self.overlay(STOCK_DESCRIPTION, config))
        self.assertTrue(all(float(node.text) == 0.0 for node in robot.findall(".//stddev")))

    def test_nonzero_depth_noise_routes_raw_depth_to_internal_topic(self) -> None:
        self.config["noise"]["depth_stddev_m"] = 0.015
        robot = ET.fromstring(self.overlay(STOCK_DESCRIPTION, self.config))
        camera = robot.find(".//sensor[@type='depth']/plugin")
        mappings = {rule.text for rule in camera.findall("ros/remapping")}
        self.assertIn("zed_node/depth/image_raw:=_geozigzag/depth_raw", mappings)
        self.assertIn("zed_node/points:=_geozigzag/points_raw", mappings)
        self.assertNotIn(f"zed_node/depth/image_raw:={self.mapping['topics']['depth']}", mappings)

    def test_depth_noise_preserves_invalid_pixels_padding_and_endianness(self) -> None:
        from geozigzag_gazebo.description_overlay import add_depth_noise

        raw = struct.pack(">fffcccc", 2.0, float("inf"), float("nan"), b"a", b"b", b"c", b"d")
        data = add_depth_noise(raw, 3, 1, 16, True, 0.05, np.random.default_rng(42))
        values = struct.unpack(">fff", data[:12])
        self.assertAlmostEqual(values[0], 2.01523585, places=6)
        self.assertTrue(math.isinf(values[1]))
        self.assertTrue(math.isnan(values[2]))
        self.assertEqual(data[12:], b"abcd")

    def test_noisy_cloud_stays_on_same_optical_rays_as_noisy_depth(self) -> None:
        from geozigzag_gazebo.description_overlay import add_depth_noise, add_point_cloud_noise

        cloud = SimpleNamespace(
            data=struct.pack("<fffIfffI", -0.5, 0.25, 2.0, 0xDEADBEEF,
                             float("inf"), float("inf"), float("inf"), 0x0102ABCD),
            width=2, height=1, row_step=32, point_step=16, is_bigendian=False,
            fields=[SimpleNamespace(name=name, offset=offset) for name, offset in
                    (("x", 0), ("y", 4), ("z", 8), ("rgb", 12))],
        )
        raw_depth = struct.pack("<ff", 2.0, float("inf"))
        depth = add_depth_noise(raw_depth, 2, 1, 8, False, 0.05, np.random.default_rng(42))
        points = add_point_cloud_noise(cloud, 0.05, np.random.default_rng(42))
        x, y, z, color = struct.unpack("<fffI", points[:16])
        self.assertEqual(z, struct.unpack("<ff", depth)[0])
        self.assertAlmostEqual(x / z, -0.25)
        self.assertAlmostEqual(y / z, 0.125)
        self.assertEqual(color, 0xDEADBEEF)
        self.assertEqual(points[16:], cloud.data[16:])


class DomainGuardTests(unittest.TestCase):
    def test_explicit_physical_domain_must_not_collide(self) -> None:
        from geozigzag_gazebo.description_overlay import validate_domain_id

        with self.assertRaisesRegex(ValueError, "physical"):
            validate_domain_id(220, 220)
        validate_domain_id(220, 10)
        validate_domain_id(220, None)

    def test_invalid_ros_domain_id_is_rejected(self) -> None:
        from geozigzag_gazebo.description_overlay import validate_domain_id

        with self.assertRaises(ValueError):
            validate_domain_id(233, None)
        with self.assertRaises(ValueError):
            validate_domain_id(220, -1)

    def test_wrapper_assigns_domain_to_child_and_rejects_collision(self) -> None:
        script = str(PACKAGE / "scripts" / "in_sim_domain.sh")
        child = [
            sys.executable, "-c",
            "import os; print(os.environ['ROS_DOMAIN_ID'], os.environ['ROS_LOCALHOST_ONLY'])",
        ]
        env = dict(os.environ, ROS_DOMAIN_ID="4", ROS_LOCALHOST_ONLY="0")
        default = subprocess.run([script, "--", *child], env=env, text=True, capture_output=True)
        self.assertEqual(default.returncode, 0, default.stderr)
        self.assertEqual(default.stdout.strip(), "220 1")
        configured = subprocess.run(
            [script, "--domain-id", "221", "--physical-domain-id", "220", "--", *child],
            env=env, text=True, capture_output=True,
        )
        self.assertEqual(configured.returncode, 0, configured.stderr)
        self.assertEqual(configured.stdout.strip(), "221 1")
        rejected = subprocess.run(
            [script, "--domain-id", "220", "--physical-domain-id", "220", "--", *child],
            env=env, text=True, capture_output=True,
        )
        self.assertNotEqual(rejected.returncode, 0)
        self.assertEqual(rejected.stdout, "")
        self.assertIn("physical", rejected.stderr)


if __name__ == "__main__":
    unittest.main()
