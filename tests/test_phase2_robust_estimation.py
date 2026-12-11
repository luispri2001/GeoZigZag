"""Regression and adversarial tests for GeoZigZag Phase 2 robust estimation."""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

from geozigzag.field_survey.geography import enu_to_wgs84, point_from_row_coordinates
from geozigzag.phase2_field_planner import (
    estimate_field_geometry,
    plan_mission_from_geometry,
)
from geozigzag.phase2_georef import (
    georeference_geometry_model,
    plan_geographic_mission_from_geometry,
)
from geozigzag.phase2_gnss_trajectory import (
    align_odom_stream_to_gnss_enu,
    extract_native_to_observation_se2,
    transform_frame_data_and_observations_to_enu,
)
from geozigzag.phase2_odom_compare import compare_odometry_streams
from geozigzag.phase2_parameter_completion import build_parameter_summary
from geozigzag.phase2_pipeline import main as pipeline_main
from geozigzag.phase2_source_selection import select_localization_source_by_evidence
from geozigzag.phase2_web_api import discover_phase2_runs, load_phase2_run, replan_phase2_request

PROJECT_ROOT = Path(__file__).resolve().parents[1]

try:
    import rosbag2_py
    from builtin_interfaces.msg import Time as RosTime
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, Image, Imu, NavSatFix, NavSatStatus
    from tf2_msgs.msg import TFMessage
    from ublox_msgs.msg import NavPVT, NavRELPOSNED9, NavSTATUS, RxmRTCM

    HAS_ROS2 = True
    HAS_ROS2_UBLOX = True
except ImportError:
    HAS_ROS2 = False
    HAS_ROS2_UBLOX = False


def _planar_mat(dpsi_rad: float, tx: float, ty: float, tz: float = 0.0) -> list[list[float]]:
    c, s = math.cos(dpsi_rad), math.sin(dpsi_rad)
    return [
        [c, -s, 0.0, tx],
        [s, c, 0.0, ty],
        [0.0, 0.0, 1.0, tz],
        [0.0, 0.0, 0.0, 1.0],
    ]


class ProvenanceValidationAdversarialTests(unittest.TestCase):
    def test_rejects_contradictory_unaligned_flags_and_masks(self) -> None:
        with self.assertRaisesRegex(ValueError, "Contradictory provenance"):
            extract_native_to_observation_se2({
                "odom_frame": "odom",
                "odom_origin_aligned_to_tf": False,
                "observation_frame_provenance": {
                    "frame_kind": "tf_aligned_local_odom",
                    "transform_applied_count": 0,
                },
            })

        with self.assertRaisesRegex(ValueError, "Contradictory alignment flags"):
            extract_native_to_observation_se2({
                "odom_frame": "odom",
                "odom_origin_aligned_to_tf": False,
                "observation_frame_provenance": {"aligned_to_tf_at_first_pose": True},
            })

        with self.assertRaisesRegex(ValueError, "Contradictory provenance"):
            extract_native_to_observation_se2({
                "odom_frame": "odom",
                "odom_origin_aligned_to_tf": False,
                "native_to_observation_se2": {"dpsi_rad": 0.2, "tx_m": 1.0, "ty_m": 0.0},
            })

    def test_rejects_singular_nonorthogonal_nonfinite_and_masked_matrices(self) -> None:
        # Singular 2x2 planar block
        singular = [[0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 2.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
        with self.assertRaisesRegex(ValueError, "invalid/singular"):
            extract_native_to_observation_se2({
                "odom_origin_aligned_to_tf": True,
                "odom_align_matrix_4x4": singular,
            })

        # Improper reflection det=-1
        refl = [[1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
        with self.assertRaisesRegex(ValueError, "invalid/singular"):
            extract_native_to_observation_se2({
                "odom_origin_aligned_to_tf": True,
                "odom_align_matrix_4x4": refl,
            })

        # Valid native_to_observation_se2 MUST NOT mask a tilted/conflicting 4x4 matrix
        tilted = _planar_mat(0.4, 2.0, -1.0)
        tilted[0][2] = 0.35
        with self.assertRaisesRegex(ValueError, "non-planar"):
            extract_native_to_observation_se2({
                "odom_origin_aligned_to_tf": True,
                "native_to_observation_se2": {"dpsi_rad": 0.4, "tx_m": 2.0, "ty_m": -1.0},
                "odom_align_matrix_4x4": tilted,
            })

        # Valid native_to_observation_se2 MUST NOT mask a conflicting 4x4 SE(2) matrix
        with self.assertRaisesRegex(ValueError, "Contradictory alignment metadata"):
            extract_native_to_observation_se2({
                "odom_origin_aligned_to_tf": True,
                "native_to_observation_se2": {"dpsi_rad": 0.4, "tx_m": 2.0, "ty_m": -1.0},
                "odom_align_matrix_4x4": _planar_mat(0.8, 2.0, -1.0),
            })

        # Non-finite and bool-masked fields fail closed
        with self.assertRaisesRegex(ValueError, "non-finite"):
            extract_native_to_observation_se2({
                "odom_origin_aligned_to_tf": True,
                "native_to_observation_se2": {"dpsi_rad": float("nan"), "tx_m": 0.0, "ty_m": 0.0},
            })
        with self.assertRaisesRegex(ValueError, "numeric scalar"):
            extract_native_to_observation_se2({
                "odom_origin_aligned_to_tf": True,
                "native_to_observation_se2": {"dpsi_rad": True, "tx_m": 0.0, "ty_m": 0.0},
            })

    def test_rejects_topic_child_mismatch_and_heterogeneous_frame_pairs(self) -> None:
        base_fd = {
            "odom_frame": "odom",
            "odom_topic": "/wildboar2/zed/odom",
            "odom_source": "odom_topic",
            "odom_child_frame_id": "zed_camera_link",
            "odom_origin_aligned_to_tf": True,
            "native_to_observation_se2": {"dpsi_rad": 0.3, "tx_m": 1.0, "ty_m": -2.0},
            "odom_align_matrix_4x4": _planar_mat(0.3, 1.0, -2.0),
        }
        self.assertIsNotNone(
            extract_native_to_observation_se2(
                base_fd,
                expected_odom_topic="/wildboar2/zed/odom",
                expected_odom_source="odom_topic",
                expected_child_frame_id="zed_camera_link",
            )
        )
        with self.assertRaisesRegex(ValueError, "odom_topic mismatch"):
            extract_native_to_observation_se2(base_fd, expected_odom_topic="/wildboar2/wheel/odometry")
        with self.assertRaisesRegex(ValueError, "odom_child_frame_id mismatch"):
            extract_native_to_observation_se2(base_fd, expected_child_frame_id="base_link")
        with self.assertRaisesRegex(ValueError, "heterogeneous odom_frame_pairs"):
            extract_native_to_observation_se2({
                **base_fd,
                "odom_frame_pairs": [
                    {"frame_id": "odom", "child_frame_id": "zed_camera_link", "count": 5},
                    {"frame_id": "map", "child_frame_id": "zed_camera_link", "count": 2},
                ],
            })


@unittest.skipUnless(HAS_ROS2, "ROS 2 required for odom compare and RGB-D attitude gating tests")
class OdomCompareAndBagHardeningTests(unittest.TestCase):
    def _write_bag(
        self,
        bag_dir: Path,
        *,
        include_zed_static_mount: bool = True,
        heterogeneous_zed_child: bool = False,
        tilt_after_idx: int | None = None,
        tilt_via_imu_only: bool = False,
    ) -> None:
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3"),
            rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
        )
        bag_topics = [
            ("/tf_static", "tf2_msgs/msg/TFMessage"),
            ("/tf", "tf2_msgs/msg/TFMessage"),
            ("/wildboar2/odom", "nav_msgs/msg/Odometry"),
            ("/wildboar2/wheel/odometry", "nav_msgs/msg/Odometry"),
            ("/wildboar2/zed/odom", "nav_msgs/msg/Odometry"),
            ("/wildboar2/imu", "sensor_msgs/msg/Imu"),
            ("/wildboar2/zed/rgb/color/rect/camera_info", "sensor_msgs/msg/CameraInfo"),
            ("/wildboar2/zed/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
            ("/wildboar2/zed/rgb/color/rect/image", "sensor_msgs/msg/Image"),
            ("/wildboar2/zed/depth/depth_registered", "sensor_msgs/msg/Image"),
        ]
        for name, mtype in bag_topics:
            writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=mtype, serialization_format="cdr"))

        def ros_stamp(ns: int) -> RosTime:
            return RosTime(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))

        def make_tf(parent: str, child: str, xyz: tuple[float, float, float], q_xyzw: tuple[float, float, float, float], ns: int) -> TransformStamped:
            tr = TransformStamped()
            tr.header.stamp = ros_stamp(ns)
            tr.header.frame_id = parent
            tr.child_frame_id = child
            tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = xyz
            tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w = q_xyzw
            return tr

        t0 = 1_700_200_000_000_000_000
        q_opt = tuple(float(v) for v in Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_quat())
        tfs = [
            make_tf("base_footprint", "base_link", (0.0, 0.0, 0.1413), (0.0, 0.0, 0.0, 1.0), t0),
            make_tf("base_link", "imu_link", (0.0, 0.0, 0.10), (0.0, 0.0, 0.0, 1.0), t0),
        ]
        if include_zed_static_mount:
            tfs.extend([
                make_tf("base_link", "zed_camera_link", (0.18, 0.0, 0.143), (0.0, 0.0, 0.0, 1.0), t0),
                make_tf("zed_camera_link", "zed_left_camera_frame_optical", (0.0, 0.06, 0.015), q_opt, t0),
            ])
        else:
            # Missing link between base_link and zed_camera_link, yet optical frame attaches to base_link directly
            tfs.append(make_tf("base_link", "zed_left_camera_frame_optical", (0.18, 0.06, 0.158), q_opt, t0))
        tf_static = TFMessage(transforms=tfs)
        writer.write("/tf_static", serialize_message(tf_static), t0)

        w, h = 64, 48
        fx = fy = 60.0
        cx, cy = 32.0, 24.0

        def make_ci(ns: int) -> CameraInfo:
            ci = CameraInfo()
            ci.header.stamp = ros_stamp(ns)
            ci.header.frame_id = "zed_left_camera_frame_optical"
            ci.width, ci.height = w, h
            ci.distortion_model = "plumb_bob"
            ci.d = [0.0] * 5
            ci.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            ci.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            return ci

        depth_arr = np.full((h, w), 1.5, dtype=np.float32)
        bgra_arr = np.full((h, w, 4), (20, 120, 230, 255), dtype=np.uint8)
        for idx in range(8):
            ns = t0 + idx * 100_000_000
            pitch_deg = 52.0 if (tilt_after_idx is not None and idx >= tilt_after_idx) else 2.0
            cam_pitch = 2.0 if tilt_via_imu_only else pitch_deg
            q_cam = tuple(float(v) for v in Rotation.from_euler("y", cam_pitch, degrees=True).as_quat())
            q_imu = tuple(float(v) for v in Rotation.from_euler("y", pitch_deg, degrees=True).as_quat())
            q_id = (0.0, 0.0, 0.0, 1.0)
            x = 0.25 * idx

            writer.write("/tf", serialize_message(TFMessage(transforms=[
                make_tf("odom", "base_footprint", (x, 0.0, 0.0), q_cam if not tilt_via_imu_only else q_id, ns),
            ])), ns)

            odom_msg = Odometry()
            odom_msg.header.stamp = ros_stamp(ns)
            odom_msg.header.frame_id = "odom"
            odom_msg.child_frame_id = "base_footprint"
            odom_msg.pose.pose.position.x = x
            odom_msg.pose.pose.orientation.w = 1.0
            writer.write("/wildboar2/odom", serialize_message(odom_msg), ns)

            wheel_msg = Odometry()
            wheel_msg.header.stamp = ros_stamp(ns)
            wheel_msg.header.frame_id = "odom"
            wheel_msg.child_frame_id = "base_link"
            wheel_msg.pose.pose.position.x = x
            wheel_msg.pose.pose.orientation.w = 1.0
            writer.write("/wildboar2/wheel/odometry", serialize_message(wheel_msg), ns)

            zed_msg = Odometry()
            zed_msg.header.stamp = ros_stamp(ns)
            zed_msg.header.frame_id = "odom"
            zed_msg.child_frame_id = "zed_other_frame" if (heterogeneous_zed_child and idx >= 4) else "zed_camera_link"
            zed_msg.pose.pose.position.x = x + 0.18
            zed_msg.pose.pose.orientation.x, zed_msg.pose.pose.orientation.y, zed_msg.pose.pose.orientation.z, zed_msg.pose.pose.orientation.w = q_cam
            writer.write("/wildboar2/zed/odom", serialize_message(zed_msg), ns)

            imu_msg = Imu()
            imu_msg.header.stamp = ros_stamp(ns)
            imu_msg.header.frame_id = "imu_link"
            imu_msg.orientation.x, imu_msg.orientation.y, imu_msg.orientation.z, imu_msg.orientation.w = q_imu
            writer.write("/wildboar2/imu", serialize_message(imu_msg), ns)

            writer.write("/wildboar2/zed/rgb/color/rect/camera_info", serialize_message(make_ci(ns)), ns)
            writer.write("/wildboar2/zed/depth/camera_info", serialize_message(make_ci(ns)), ns)

            rgb_msg = Image()
            rgb_msg.header.stamp = ros_stamp(ns)
            rgb_msg.header.frame_id = "zed_left_camera_frame_optical"
            rgb_msg.height, rgb_msg.width, rgb_msg.encoding, rgb_msg.step = h, w, "bgra8", w * 4
            rgb_msg.data = bgra_arr.tobytes()
            writer.write("/wildboar2/zed/rgb/color/rect/image", serialize_message(rgb_msg), ns)

            depth_msg = Image()
            depth_msg.header.stamp = ros_stamp(ns)
            depth_msg.header.frame_id = "zed_left_camera_frame_optical"
            depth_msg.height, depth_msg.width, depth_msg.encoding, depth_msg.step = h, w, "32FC1", w * 4
            depth_msg.data = depth_arr.tobytes()
            writer.write("/wildboar2/zed/depth/depth_registered", serialize_message(depth_msg), ns)

        del writer

    def test_compare_odom_fails_closed_on_missing_extrinsic_and_heterogeneous_frames(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bag_missing = Path(tmp) / "bag_missing"
            self._write_bag(bag_missing, include_zed_static_mount=False)
            rep, series = compare_odometry_streams(bag_missing)
            self.assertFalse(rep["streams"]["zed_odom"]["base_conversion_valid"])
            self.assertIn("missing_static_extrinsic", rep["streams"]["zed_odom"]["base_conversion_reason"])
            self.assertEqual(series["base_streams"]["zed_odom"], [])
            self.assertTrue(rep["streams"]["wheel_odom"]["base_conversion_valid"])

            bag_het = Path(tmp) / "bag_het"
            self._write_bag(bag_het, include_zed_static_mount=True, heterogeneous_zed_child=True)
            rep_h, series_h = compare_odometry_streams(bag_het)
            self.assertFalse(rep_h["streams"]["zed_odom"]["base_conversion_valid"])
            self.assertIn("heterogeneous_odom_frame_pairs", rep_h["streams"]["zed_odom"]["base_conversion_reason"])
            self.assertEqual(series_h["base_streams"]["zed_odom"], [])

    def test_reconstruct_rejects_heterogeneous_odom_and_drops_extreme_tilt_frames(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bag_het = Path(tmp) / "bag_het"
            self._write_bag(bag_het, include_zed_static_mount=True, heterogeneous_zed_child=True)
            py_path = str(PROJECT_ROOT) + (":" + os.environ["PYTHONPATH"] if os.environ.get("PYTHONPATH") else "")
            env = {
                **os.environ,
                "PYTHONPATH": py_path,
                "GEOZIGZAG_SOURCE_BAG": str(bag_het),
                "GEOZIGZAG_RECONSTRUCTION_OUT": str(Path(tmp) / "out_het"),
                "GEOZIGZAG_TOPIC_RGB": "/wildboar2/zed/rgb/color/rect/image",
                "GEOZIGZAG_TOPIC_DEPTH": "/wildboar2/zed/depth/depth_registered",
                "GEOZIGZAG_TOPIC_RGB_INFO": "/wildboar2/zed/rgb/color/rect/camera_info",
                "GEOZIGZAG_TOPIC_DEPTH_INFO": "/wildboar2/zed/depth/camera_info",
                "GEOZIGZAG_TOPIC_ODOM": "/wildboar2/zed/odom",
                "GEOZIGZAG_ODOM_SOURCE": "odom_topic",
                "GEOZIGZAG_RUN_PRELIMINARY_ESTIMATOR": "0",
            }
            proc = subprocess.run(
                [sys.executable, str(PROJECT_ROOT / "scripts/phase2/reconstruct_rgbd_bag.py")],
                env=env, cwd=PROJECT_ROOT, text=True, capture_output=True, check=False,
            )
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("heterogeneous", proc.stderr)

            # IMU tilt gating (even when odom pose tilt is 0, like EKF): drops tilted frames >= idx 5!
            bag_tilt = Path(tmp) / "bag_tilt"
            self._write_bag(bag_tilt, tilt_after_idx=5, tilt_via_imu_only=True)
            out_tilt = Path(tmp) / "out_tilt"
            env_tilt = {
                **os.environ,
                "PYTHONPATH": py_path,
                "GEOZIGZAG_SOURCE_BAG": str(bag_tilt),
                "GEOZIGZAG_RECONSTRUCTION_OUT": str(out_tilt),
                "GEOZIGZAG_TOPIC_RGB": "/wildboar2/zed/rgb/color/rect/image",
                "GEOZIGZAG_TOPIC_DEPTH": "/wildboar2/zed/depth/depth_registered",
                "GEOZIGZAG_TOPIC_RGB_INFO": "/wildboar2/zed/rgb/color/rect/camera_info",
                "GEOZIGZAG_TOPIC_DEPTH_INFO": "/wildboar2/zed/depth/camera_info",
                "GEOZIGZAG_TOPIC_ODOM": "/wildboar2/odom",
                "GEOZIGZAG_TOPIC_IMU": "/wildboar2/imu",
                "GEOZIGZAG_ODOM_SOURCE": "tf",
                "GEOZIGZAG_SEGMENTATION_MODE": "height_band",
                "GEOZIGZAG_MAX_ATTITUDE_TILT_DEG": "35.0",
                "GEOZIGZAG_RUN_PRELIMINARY_ESTIMATOR": "0",
            }
            proc_t = subprocess.run(
                [sys.executable, str(PROJECT_ROOT / "scripts/phase2/reconstruct_rgbd_bag.py")],
                env=env_tilt, cwd=PROJECT_ROOT, text=True, capture_output=True, check=True,
            )
            fp = json.loads((out_tilt / "frame_processing.json").read_text(encoding="utf-8"))
            self.assertEqual(fp["counts"]["paired_frames"], 8)
            self.assertEqual(fp["counts"]["tf_resolved_frames"], 5)
            self.assertEqual(fp["counts"]["dropped_extreme_attitude_tilt"], 3)
            self.assertEqual(
                [r["status"] for r in fp["frame_records"][5:]],
                ["dropped_extreme_attitude_tilt"] * 3,
            )


class EnuTemporalAndOutageGatingTests(unittest.TestCase):
    def test_unaligned_frame_records_cleared_and_unbridged_coast_gated(self) -> None:
        t0 = 1_700_300_000_000_000_000
        origin = (40.4250, -3.6950)
        # 25 odom poses at 0.5 s spacing (0..12 s), robot walks +0.4 m per step = 9.6 m
        # GNSS fixes cover 0..6.0 s only (6 s unbridged terminal coast of 4.8 m > 1.0 m!)
        from geozigzag.field_survey.geography import enu_to_wgs84

        odom_poses = []
        epochs = []
        frame_records = []
        obs_records = []
        obs_rows = []
        for k in range(25):
            ts = t0 + k * 500_000_000
            x = 0.4 * k
            odom_poses.append({"timestamp_ns": ts, "x_m": x, "y_m": 0.0, "yaw_rad": 0.0})
            frame_records.append({"frame_index": k, "stamp_ns": ts, "transform_translation_odom": [x, 0.0, 0.3]})
            oid = f"obs_{k:02d}"
            pts = [[x, 1.0, 0.5], [x + 0.5, 1.0, 0.5]]
            obs_records.append({
                "observation_id": oid,
                "frame_index": k,
                "timestamp_ns": ts,
                "direction_deg_local_odom": 90.0,
                "endpoint_extrema": [{"point_odom_xy": pts[0][:2]}, {"point_odom_xy": pts[1][:2]}],
            })
            obs_rows.append({"observation_id": oid, "timestamp_ns": ts, "points_odom_xyz_m": pts})
            if k <= 12:
                lat, lon = enu_to_wgs84((x, 0.0), origin)
                epochs.append({
                    "epoch_index": k, "timestamp_ns": ts, "lat_deg": lat, "lon_deg": lon,
                    "h_acc_m": 0.015, "tier": "rtk_fixed", "accepted": True,
                })
        # Also append an out-of-segment frame record to verify transform_translation_odom is cleared!
        odom_sub = odom_poses[:25]
        # Force an unaligned second segment by truncating alignment segments to seg0 only ([0, 12s])
        # Wait: add an out-of-span record at +20 s
        ts_oob = t0 + 20_000_000_000
        frame_records.append({"frame_index": 99, "stamp_ns": ts_oob, "transform_translation_odom": [77.0, 88.0, 0.3]})
        obs_records.append({
            "observation_id": "obs_oob", "frame_index": 99, "timestamp_ns": ts_oob,
            "direction_deg_local_odom": 90.0, "endpoint_extrema": [{"point_odom_xy": [77.0, 88.0]}],
        })
        obs_rows.append({"observation_id": "obs_oob", "timestamp_ns": ts_oob, "points_odom_xyz_m": [[77.0, 88.0, 0.5]]})

        align = align_odom_stream_to_gnss_enu("primary_odom", odom_sub, epochs, origin_wgs84=origin)
        self.assertTrue(align["valid"])
        self.assertGreater(align["unbridged_outage_coast_m"], 4.0)

        with tempfile.TemporaryDirectory() as tmp:
            obs_in = Path(tmp) / "obs_in.jsonl"
            obs_in.write_text("\n".join(json.dumps(r) for r in obs_rows) + "\n", encoding="utf-8")
            fd_in = {
                "odom_frame": "odom",
                "odom_origin_aligned_to_tf": False,
                "counts": {},
                "frame_records": frame_records,
                "observation_records": obs_records,
            }
            enu_fd, _, _, stats = transform_frame_data_and_observations_to_enu(
                fd_in,
                observations_jsonl=obs_in,
                odom_poses=odom_sub,
                alignment_result=align,
                out_dir=Path(tmp) / "enu",
            )
            self.assertEqual(enu_fd["xy_frame"], "local_enu")
            self.assertEqual(enu_fd["z_datum"], "local_observation_height")
            # k=0..14 keep (coast <= 0.8 m at k=14, while k=15 has coast=1.2 m > 1.0 m), k=15..24 dropped as outage, 99 unaligned
            self.assertEqual(stats["kept_observations"], 15)
            self.assertEqual(stats["dropped_unsupported_gnss_outage"], 10)
            self.assertEqual(stats["dropped_unaligned_segment"], 1)

            f99 = next(f for f in enu_fd["frame_records"] if f["frame_index"] == 99)
            self.assertIsNone(f99["transform_translation_odom"])
            self.assertFalse(f99["alignment_valid"])
            self.assertEqual(f99["unaligned_transform_translation_local_odom"], [77.0, 88.0, 0.3])
            self.assertEqual(f99["alignment_drop_reason"], "dropped_unaligned_segment")

            f20 = next(f for f in enu_fd["frame_records"] if f["frame_index"] == 20)
            self.assertIsNone(f20["transform_translation_odom"])
            self.assertEqual(f20["alignment_drop_reason"], "dropped_unsupported_gnss_outage")

    def test_drift_model_refuses_large_odom_gap_interpolation(self) -> None:
        t0 = 1_700_300_000_000_000_000
        t_mid = t0 + 2_000_000_000
        t_end = t0 + 4_000_000_000
        # 4s gap between odom samples [t0, t_end]; observation at t_mid MUST fail closed instead of unpivoted fallback!
        align = {
            "valid": True,
            "source_key": "zed_odom",
            "enu_poses": [],
            "segments": [
                {
                    "segment_id": 0,
                    "valid": True,
                    "start_ns": t0,
                    "end_ns": t_end,
                    "yaw_offset_rad": 0.1,
                    "translation_enu_m": [0.0, 0.0],
                    "drift_model": {
                        "knot_times_s": [t0 / 1e9, t_end / 1e9],
                        "knot_dpsi_rad": [0.1, 0.2],
                        "knot_drift_east_m": [0.0, 0.5],
                        "knot_drift_north_m": [0.0, 0.5],
                    },
                }
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            obs_in = Path(tmp) / "obs.jsonl"
            obs_in.write_text(json.dumps({
                "observation_id": "mid_gap",
                "timestamp_ns": t_mid,
                "points_odom_xyz_m": [[1.0, 2.0, 0.5]],
            }) + "\n", encoding="utf-8")
            _, _, _, stats = transform_frame_data_and_observations_to_enu(
                {
                    "odom_frame": "odom",
                    "odom_origin_aligned_to_tf": False,
                    "counts": {},
                    "frame_records": [],
                    "observation_records": [{
                        "observation_id": "mid_gap",
                        "timestamp_ns": t_mid,
                        "direction_deg_local_odom": 45.0,
                        "endpoint_extrema": [{"point_odom_xy": [1.0, 2.0]}],
                    }],
                },
                observations_jsonl=obs_in,
                odom_poses=[
                    {"timestamp_ns": t0, "x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
                    {"timestamp_ns": t_end, "x_m": 4.0, "y_m": 0.0, "yaw_rad": 0.0},
                ],
                alignment_result=align,
                out_dir=Path(tmp) / "enu",
            )
            self.assertEqual(stats["kept_observations"], 0)
            self.assertEqual(stats["dropped_unanchored_drift_odom_gap"], 1)


class SourceArbitrationTests(unittest.TestCase):
    def _align_entry(
        self,
        key: str,
        *,
        valid: bool = True,
        rmse: float = 0.08,
        yaw_unc: float = 0.2,
        gnss_cov: float = 1.0,
        coast_m: float = 0.0,
        mode: str = "gnss_rigid_se2_enu",
    ) -> dict:
        if not valid:
            return {"source_key": key, "valid": False, "reason": "test_invalid"}
        return {
            "source_key": key,
            "valid": True,
            "mode": mode,
            "localization_reset_segments_detected": 1,
            "aligned_segments": 1,
            "matched_gnss_epoch_count": int(round(100 * gnss_cov)),
            "inlier_gnss_epoch_count": int(round(98 * gnss_cov)),
            "gnss_epoch_coverage_fraction": gnss_cov,
            "final_rmse_m": rmse,
            "rigid_rmse_m": rmse,
            "yaw_uncertainty_deg": yaw_unc,
            "peak_outage_position_uncertainty_m": max(rmse, coast_m * 0.03),
            "unbridged_outage_coast_m": coast_m,
            "segments": [{"segment_id": 0, "valid": True, "dominant_tier": "rtk_fixed", "pair_count": int(round(100 * gnss_cov)), "inlier_count": int(round(98 * gnss_cov))}],
        }

    def _counts_entry(self, *, paired: int = 100, tf_ok: int = 100, tilt_drops: int = 0) -> dict:
        return {
            "counts": {
                "paired_frames": paired,
                "tf_resolved_frames": tf_ok,
                "dropped_extreme_attitude_tilt": tilt_drops,
                "observations": tf_ok * 2,
            }
        }

    def _geom_ready(self, *, walls: int = 3, span_m: float = 6.0, spacing_rms: float = 0.01, line_rmse: float = 0.05) -> dict:
        spacings = [1.05] * max(1, walls - 1)
        return {
            "status": "GEOMETRY_READY",
            "geometry_model": {
                "wall_count": walls,
                "spacings_m": spacings,
                "spacing_corroborated_multi_gap": walls >= 3,
                "spacing_residual_rms_m": spacing_rms,
                "longest_contiguous_observed_span_m": span_m,
                "common_longitudinal_extent_m": [0.0, span_m],
                "walls": [{"line_rmse_m": line_rmse} for _ in range(walls)],
            },
        }

    def test_rejects_lowest_rmse_dropout_and_ekf_outage_coast(self) -> None:
        loc = {
            "per_source_alignments": {
                "primary_odom": self._align_entry("primary_odom", rmse=0.14, coast_m=2.8, mode="gnss_drift_corrected_se2_enu"),
                "wheel_odom": self._align_entry("wheel_odom", rmse=0.02, gnss_cov=0.65),
                "zed_odom": self._align_entry("zed_odom", rmse=0.05, gnss_cov=0.99, coast_m=0.15),
            }
        }
        gq_rep = {"counts": {"accepted_epochs": 100}}
        odom_rep = {"streams": {k: {"available": True, "base_conversion_valid": True} for k in ("primary_odom", "wheel_odom", "zed_odom")}}
        enu_fd = {
            "primary_odom": self._counts_entry(paired=100, tf_ok=99),
            "wheel_odom": self._counts_entry(paired=100, tf_ok=64),
            "zed_odom": self._counts_entry(paired=100, tf_ok=99),
        }
        enu_geom = {
            "primary_odom": {"status": "ABSTAINED_INSUFFICIENT_COMMON_SUPPORT"},
            "wheel_odom": self._geom_ready(walls=3, span_m=3.5),
            "zed_odom": self._geom_ready(walls=3, span_m=6.5),
        }
        arb = select_localization_source_by_evidence(
            gnss_localization=loc,
            gnss_quality_report=gq_rep,
            odom_report=odom_rep,
            enu_frame_data_by_source=enu_fd,
            enu_geom_by_source=enu_geom,
        )
        self.assertEqual(arb["status"], "SELECTED")
        self.assertEqual(arb["selected_odom_source"], "zed_odom")
        self.assertFalse(arb["candidates"]["wheel_odom"]["credible"])
        self.assertTrue(any("low_odom_frame_availability" in r for r in arb["rejected_sources"]["wheel_odom"]))
        self.assertTrue(any("low_gnss_epoch_coverage" in r for r in arb["rejected_sources"]["wheel_odom"]))
        self.assertFalse(arb["candidates"]["primary_odom"]["credible"])
        self.assertTrue(any("excessive_unbridged_outage_coast" in r for r in arb["rejected_sources"]["primary_odom"]))

        # Legacy explicit policies still work when requested
        arb_best_rmse = select_localization_source_by_evidence(
            gnss_localization=loc, gnss_quality_report=gq_rep, odom_report=odom_rep,
            enu_frame_data_by_source=enu_fd, enu_geom_by_source=enu_geom,
            config={"gnss": {"source_selection": "best_gnss_rmse"}},
        )
        self.assertEqual(arb_best_rmse["selected_odom_source"], "wheel_odom")

    def test_primary_tie_breaker_and_total_abstention(self) -> None:
        loc_tie = {
            "per_source_alignments": {
                "primary_odom": self._align_entry("primary_odom", rmse=0.07, yaw_unc=0.15),
                "wheel_odom": self._align_entry("wheel_odom", valid=False),
                "zed_odom": self._align_entry("zed_odom", rmse=0.05, yaw_unc=0.12),
            }
        }
        gq_rep = {"counts": {"accepted_epochs": 100}}
        odom_rep = {
            "streams": {
                "primary_odom": {"available": True, "base_conversion_valid": True},
                "wheel_odom": {"available": False, "base_conversion_valid": False},
                "zed_odom": {"available": True, "base_conversion_valid": True},
            }
        }
        enu_fd = {"primary_odom": self._counts_entry(), "zed_odom": self._counts_entry()}
        enu_geom = {"primary_odom": self._geom_ready(walls=3, span_m=6.0), "zed_odom": self._geom_ready(walls=3, span_m=6.1)}
        arb_tie = select_localization_source_by_evidence(
            gnss_localization=loc_tie, gnss_quality_report=gq_rep, odom_report=odom_rep,
            enu_frame_data_by_source=enu_fd, enu_geom_by_source=enu_geom,
        )
        self.assertEqual(arb_tie["selected_odom_source"], "primary_odom")
        self.assertTrue(arb_tie["primary_tie_breaker_applied"])

        # Total abstention when all remaining aligned sources suffer excessive attitude tilt failures
        enu_fd_tilt = {
            "primary_odom": self._counts_entry(paired=100, tf_ok=60, tilt_drops=40),
            "zed_odom": self._counts_entry(paired=100, tf_ok=62, tilt_drops=38),
        }
        arb_abs = select_localization_source_by_evidence(
            gnss_localization=loc_tie, gnss_quality_report=gq_rep, odom_report=odom_rep,
            enu_frame_data_by_source=enu_fd_tilt, enu_geom_by_source=enu_geom,
        )
        self.assertEqual(arb_abs["status"], "ABSTAINED_NO_CREDIBLE_LOCALIZATION_SOURCE")
        self.assertIsNone(arb_abs["selected_odom_source"])
        self.assertEqual(arb_abs["credible_sources"], [])

    @unittest.skipUnless(HAS_ROS2_UBLOX, "ROS 2 + ublox_msgs required for end-to-end arbitration abstention test")
    def test_end_to_end_rtk_bag_abstains_when_all_sources_fail_attitude_credibility(self) -> None:
        from geozigzag.field_survey.geography import enu_to_wgs84, row_basis

        origin = (40.4310, -3.6880)
        along, normal = row_basis(60.0)
        along_np = np.array(along, dtype=np.float64)
        normal_np = np.array(normal, dtype=np.float64)
        q_opt = tuple(float(v) for v in Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_quat())

        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            bag_dir = tmp_path / "flipped_survey_bag"
            writer = rosbag2_py.SequentialWriter()
            writer.open(
                rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
            )
            for name, mtype in (
                ("/tf_static", "tf2_msgs/msg/TFMessage"),
                ("/tf", "tf2_msgs/msg/TFMessage"),
                ("/wildboar2/odom", "nav_msgs/msg/Odometry"),
                ("/wildboar2/wheel/odometry", "nav_msgs/msg/Odometry"),
                ("/wildboar2/zed/odom", "nav_msgs/msg/Odometry"),
                ("/wildboar2/imu", "sensor_msgs/msg/Imu"),
                ("/wildboar2/zed/rgb/color/rect/camera_info", "sensor_msgs/msg/CameraInfo"),
                ("/wildboar2/zed/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
                ("/wildboar2/zed/rgb/color/rect/image", "sensor_msgs/msg/Image"),
                ("/wildboar2/zed/depth/depth_registered", "sensor_msgs/msg/Image"),
                ("/wildboar2/fix", "sensor_msgs/msg/NavSatFix"),
                ("/wildboar2/navpvt", "ublox_msgs/msg/NavPVT"),
                ("/wildboar2/navstatus", "ublox_msgs/msg/NavSTATUS"),
            ):
                writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=mtype, serialization_format="cdr"))

            def ros_stamp(ns: int) -> RosTime:
                return RosTime(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))

            def make_tf(parent: str, child: str, xyz: tuple[float, float, float], q_xyzw: tuple[float, float, float, float], ns: int) -> TransformStamped:
                tr = TransformStamped()
                tr.header.stamp = ros_stamp(ns)
                tr.header.frame_id = parent
                tr.child_frame_id = child
                tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = xyz
                tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w = q_xyzw
                return tr

            t0 = 1_700_400_000_000_000_000
            writer.write("/tf_static", serialize_message(TFMessage(transforms=[
                make_tf("base_footprint", "base_link", (0.0, 0.0, 0.14), (0.0, 0.0, 0.0, 1.0), t0),
                make_tf("base_link", "imu_link", (0.0, 0.0, 0.10), (0.0, 0.0, 0.0, 1.0), t0),
                make_tf("base_link", "zed_camera_link", (0.18, 0.0, 0.14), (0.0, 0.0, 0.0, 1.0), t0),
                make_tf("zed_camera_link", "zed_left_camera_frame_optical", (0.0, 0.06, 0.015), q_opt, t0),
                make_tf("base_link", "ublox_rtk_link", (0.0, 0.0, 0.25), (0.0, 0.0, 0.0, 1.0), t0),
            ])), t0)

            w, h = 64, 48
            fx = fy = 60.0
            cx, cy = 32.0, 24.0
            ci = CameraInfo()
            ci.header.frame_id = "zed_left_camera_frame_optical"
            ci.width, ci.height = w, h
            ci.distortion_model = "plumb_bob"
            ci.d = [0.0] * 5
            ci.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            ci.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            depth_arr = np.full((h, w), 1.5, dtype=np.float32)
            bgra_arr = np.full((h, w, 4), (20, 120, 230, 255), dtype=np.uint8)

            yaw_fwd = math.atan2(along[1], along[0])
            for idx in range(20):
                ns = t0 + idx * 200_000_000
                xy = (0.3 * idx) * along_np + 0.0 * normal_np
                ex, ey = float(xy[0]), float(xy[1])
                q_z = tuple(float(v) for v in Rotation.from_euler("z", yaw_fwd).as_quat())
                # Last 8 of 20 frames (40% > 20%!) have severe pitch-up tilt in IMU and ZED
                pitch_deg = 58.0 if idx >= 12 else 0.0
                q_imu = tuple(float(v) for v in Rotation.from_euler("y", pitch_deg, degrees=True).as_quat())

                writer.write("/tf", serialize_message(TFMessage(transforms=[
                    make_tf("odom", "base_footprint", (ex, ey, 0.0), q_z, ns),
                ])), ns)
                for topic, cid, ox, qx in (
                    ("/wildboar2/odom", "base_footprint", 0.0, q_z),
                    ("/wildboar2/wheel/odometry", "base_link", 0.0, q_z),
                    ("/wildboar2/zed/odom", "zed_camera_link", 0.18, q_imu if idx >= 12 else q_z),
                ):
                    om = Odometry()
                    om.header.stamp = ros_stamp(ns)
                    om.header.frame_id = "odom"
                    om.child_frame_id = cid
                    om.pose.pose.position.x, om.pose.pose.position.y = ex + ox, ey
                    om.pose.pose.orientation.x, om.pose.pose.orientation.y, om.pose.pose.orientation.z, om.pose.pose.orientation.w = qx
                    writer.write(topic, serialize_message(om), ns)

                imu = Imu()
                imu.header.stamp = ros_stamp(ns)
                imu.header.frame_id = "imu_link"
                imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = q_imu
                writer.write("/wildboar2/imu", serialize_message(imu), ns)

                lat, lon = enu_to_wgs84((ex, ey), origin)
                fix = NavSatFix()
                fix.header.stamp = ros_stamp(ns)
                fix.header.frame_id = "ublox_rtk_link"
                fix.status.status = NavSatStatus.STATUS_GBAS_FIX
                fix.status.service = 1
                fix.latitude, fix.longitude, fix.altitude = lat, lon, 650.0
                fix.position_covariance = [0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0009]
                fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
                writer.write("/wildboar2/fix", serialize_message(fix), ns)

                pvt = NavPVT()
                pvt.i_tow = 10_000 + idx * 200
                pvt.year, pvt.month, pvt.day, pvt.hour, pvt.min, pvt.sec = 2023, 11, 14, 22, 13, 20 + idx // 5
                pvt.nano = ((idx * 2) % 10) * 100_000_000
                pvt.valid = NavPVT.VALID_DATE | NavPVT.VALID_TIME | NavPVT.VALID_FULLY_RESOLVED
                pvt.fix_type = NavPVT.FIX_TYPE_3D
                pvt.flags = NavPVT.FLAGS_GNSS_FIX_OK | NavPVT.FLAGS_DIFF_SOLN | NavPVT.CARRIER_PHASE_FIXED
                pvt.num_sv = 20
                pvt.lat, pvt.lon = int(round(lat * 1e7)), int(round(lon * 1e7))
                pvt.h_acc, pvt.v_acc = 15, 22
                writer.write("/wildboar2/navpvt", serialize_message(pvt), ns)

                nst = NavSTATUS()
                nst.i_tow = pvt.i_tow
                nst.gps_fix = NavSTATUS.GPS_3D_FIX
                nst.flags = NavSTATUS.FLAGS_GPS_FIX_OK | NavSTATUS.FLAGS_DIFF_SOLN
                writer.write("/wildboar2/navstatus", serialize_message(nst), ns)

                ci.header.stamp = ros_stamp(ns)
                writer.write("/wildboar2/zed/rgb/color/rect/camera_info", serialize_message(ci), ns)
                writer.write("/wildboar2/zed/depth/camera_info", serialize_message(ci), ns)

                rgb_msg = Image()
                rgb_msg.header.stamp = ros_stamp(ns)
                rgb_msg.header.frame_id = "zed_left_camera_frame_optical"
                rgb_msg.height, rgb_msg.width, rgb_msg.encoding, rgb_msg.step = h, w, "bgra8", w * 4
                rgb_msg.data = bgra_arr.tobytes()
                writer.write("/wildboar2/zed/rgb/color/rect/image", serialize_message(rgb_msg), ns)

                depth_msg = Image()
                depth_msg.header.stamp = ros_stamp(ns)
                depth_msg.header.frame_id = "zed_left_camera_frame_optical"
                depth_msg.height, depth_msg.width, depth_msg.encoding, depth_msg.step = h, w, "32FC1", w * 4
                depth_msg.data = depth_arr.tobytes()
                writer.write("/wildboar2/zed/depth/depth_registered", serialize_message(depth_msg), ns)
            del writer

            cfg = json.loads((PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
            cfg_p = tmp_path / "cfg.json"
            cfg_p.write_text(json.dumps(cfg), encoding="utf-8")
            out_dir = tmp_path / "run_flipped"
            rc = pipeline_main(["--config", str(cfg_p), "--bag", str(bag_dir), "--out", str(out_dir)])
            self.assertEqual(rc, 0)
            man = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(man["status"], "ABSTAINED_INSUFFICIENT_LOCALIZATION_CONFIDENCE")
            self.assertEqual(man["source_arbitration_status"], "ABSTAINED_NO_CREDIBLE_LOCALIZATION_SOURCE")
            self.assertFalse(man["gnss_used"])
            self.assertIsNone(man["selected_odom_source"])
            gl = json.loads((out_dir / "gnss/gnss_localization.json").read_text(encoding="utf-8"))
            self.assertEqual(gl["source_arbitration"]["credible_sources"], [])
            ps = json.loads((out_dir / "planning/parameter_summary.json").read_text(encoding="utf-8"))
            self.assertEqual(ps["coordinate_frame"], "odom")
            self.assertNotEqual(ps["coordinate_frame"], "local_enu")
            confirm_keys = [c["item"] for c in ps["manual_confirmation_required"]]
            self.assertEqual(len(confirm_keys), len(set(confirm_keys)))


def _synthetic_wall_frame_data(
    wall_specs: list[tuple[float, int, int, list[tuple[float, float]]]],
    *,
    direction_deg: float = 20.0,
    odom_frame: str = "odom",
    endpoint_class: str = "segmentation_boundary",
) -> tuple[dict, list[dict[str, float]]]:
    """Build synthetic observation records with controlled frame counts and longitudinal intervals.

    `wall_specs` entries: `(offset_m, num_unique_frames, obs_per_frame, s_intervals)`
    """
    records = []
    obs_idx = 0
    frame_cursor = 0
    s_all: list[float] = []
    n_all: list[float] = []
    for offset_m, n_frames, obs_per_frame, s_intervals in wall_specs:
        n_all.append(offset_m)
        samples_s: list[float] = []
        for s_lo, s_hi in s_intervals:
            s_all.extend([s_lo, s_hi])
            count_seg = max(2, n_frames // len(s_intervals))
            for k in range(count_seg):
                samples_s.append(s_lo + (s_hi - s_lo) * (k / max(1, count_seg - 1)))
        for s_mid in samples_s[:n_frames]:
            f_idx = frame_cursor
            frame_cursor += 1
            for dup in range(obs_per_frame):
                sa = s_mid - 0.12 + 0.01 * dup
                sb = s_mid + 0.12 + 0.01 * dup
                p0 = list(point_from_row_coordinates(sa, offset_m, direction_deg))
                p1 = list(point_from_row_coordinates(sb, offset_m, direction_deg))
                records.append({
                    "observation_id": f"obs_{obs_idx}",
                    "frame_index": f_idx,
                    "direction_deg_local_odom": direction_deg,
                    "normal_offset_local_odom_m": offset_m,
                    "endpoint_extrema": [
                        {"point_odom_xy": p0},
                        {"point_odom_xy": p1},
                    ],
                    "endpoint_classifications": [
                        {"endpoint_class": endpoint_class},
                        {"endpoint_class": endpoint_class},
                    ],
                })
                obs_idx += 1

    s_min = min(s_all) if s_all else 0.0
    s_max = max(s_all) if s_all else 5.0
    n_mid = 0.5 * (min(n_all) + max(n_all)) if n_all else 0.0
    poses = [
        {"x_m": p[0], "y_m": p[1], "yaw_rad": 0.0, "timestamp_ns": i * 100_000_000}
        for i, p in enumerate(
            point_from_row_coordinates(s_min + (s_max - s_min) * t / 10.0, n_mid, direction_deg)
            for t in range(11)
        )
    ]
    return {
        "odom_frame": odom_frame,
        "observation_records": records,
    }, poses


class DominantPatternAndConfirmationContractTests(unittest.TestCase):
    def _base_config(self) -> dict:
        return json.loads(
            (PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8")
        )

    def test_recovers_dominant_regular_pattern_with_peripheral_outlier_and_georefs_obstacle(self) -> None:
        cfg = self._base_config()
        # Three strong rows at 0.0, 1.2, 2.4 m plus a peripheral outlier structure at -2.1 m.
        fd, poses = _synthetic_wall_frame_data(
            [
                (-2.10, 6, 2, [(0.0, 6.0)]),
                (0.00, 24, 1, [(0.0, 6.0)]),
                (1.20, 24, 1, [(0.0, 6.0)]),
                (2.40, 24, 1, [(0.0, 6.0)]),
            ],
            odom_frame="local_enu",
        )
        geom_res = estimate_field_geometry(fd, config=cfg, odom_poses=poses)
        self.assertEqual(geom_res["status"], "GEOMETRY_READY")
        gm = geom_res["geometry_model"]
        self.assertEqual(gm["wall_count"], 3)
        self.assertEqual(gm["lane_count"], 2)
        self.assertAlmostEqual(gm["row_spacing_m"], 1.20, places=2)
        self.assertEqual(gm["spacing_regularity_status"], "dominant_regular_with_outliers_excluded")
        self.assertTrue(gm["dominant_pattern_extraction"]["extracted"])
        self.assertEqual(len(gm["excluded_obstacle_structures"]), 1)
        self.assertAlmostEqual(gm["excluded_obstacle_structures"][0]["offset_m"], -2.10, places=2)

        geo_ref = {
            "valid": True,
            "origin_wgs84": [42.0, -5.0],
            "localization_strategy": "gnss_rtk_rigid_alignment",
            "selected_odom_source": "zed_odom",
            "yaw_uncertainty_deg": 0.4,
            "translation_uncertainty_m": 0.02,
            "alignment_rmse_m": 0.02,
        }
        gm_geo = georeference_geometry_model(gm, geo_ref)
        self.assertEqual(len(gm_geo["excluded_obstacle_structures_wgs84"]), 1)
        self.assertEqual(len(gm_geo["excluded_obstacle_structures_wgs84"][0]["endpoints_wgs84"]), 2)

        plan_res = plan_mission_from_geometry(gm_geo, config=cfg)
        self.assertEqual(plan_res["status"], "PLANNED")
        self.assertEqual(plan_res["mission_candidate"]["row_count"], 2)
        self.assertEqual(len(plan_res["mission_candidate"]["excluded_obstacle_structures"]), 1)
        self.assertTrue(plan_res["mission_candidate"]["requires_operator_confirmation"])
        confirm_items = {c["item"] for c in plan_res["mission_candidate"]["manual_confirmation_required"]}
        self.assertIn("excluded_obstacle_structures", confirm_items)
        self.assertIn("headland_m", confirm_items)

        geo_plan = plan_geographic_mission_from_geometry(gm_geo, plan_res, geo_ref)
        self.assertEqual(geo_plan["status"], "GEOGRAPHIC_PLANNED")
        self.assertEqual(len(geo_plan["mission_geographic_fields"]["excluded_obstacle_structures_wgs84"]), 1)

    def test_interior_excluded_obstacle_enforces_planner_collision_abstention(self) -> None:
        cfg = self._base_config()
        # Interior structure at +0.60 m sits directly on the centerline of lane 0 ([0.0, 1.2]).
        fd, poses = _synthetic_wall_frame_data([
            (0.00, 24, 1, [(0.0, 6.0)]),
            (0.60, 6, 2, [(1.0, 5.0)]),
            (1.20, 24, 1, [(0.0, 6.0)]),
            (2.40, 24, 1, [(0.0, 6.0)]),
        ])
        geom_res = estimate_field_geometry(fd, config=cfg, odom_poses=poses)
        self.assertEqual(geom_res["status"], "GEOMETRY_READY")
        gm = geom_res["geometry_model"]
        self.assertEqual(gm["wall_count"], 3)
        self.assertEqual(len(gm["excluded_obstacle_structures"]), 1)
        self.assertAlmostEqual(gm["excluded_obstacle_structures"][0]["offset_m"], 0.60, places=2)

        plan_res = plan_mission_from_geometry(gm, config=cfg)
        self.assertEqual(plan_res["status"], "ABSTAINED_PLANNER_INFEASIBLE")

    def test_equal_weight_irregular_multibay_still_abstains_without_pruning(self) -> None:
        cfg = self._base_config()
        # Equal-weight multi-bay irregular spacings [1.0, 1.6, 1.1] must NOT be pruned.
        fd, poses = _synthetic_wall_frame_data([
            (0.0, 20, 1, [(0.0, 6.0)]),
            (1.0, 20, 1, [(0.0, 6.0)]),
            (2.6, 20, 1, [(0.0, 6.0)]),
            (3.7, 20, 1, [(0.0, 6.0)]),
        ])
        geom_res = estimate_field_geometry(fd, config=cfg, odom_poses=poses)
        self.assertEqual(geom_res["status"], "ABSTAINED_SPACING_INCONSISTENT")

    def test_disjoint_short_longitudinal_patches_abstain_common_support(self) -> None:
        cfg = self._base_config()
        # Each patch is only 0.40 m (< 0.8 m min_contiguous), though summed observed span = 0.8 m and bounding span = 10.0 m.
        fd, poses = _synthetic_wall_frame_data([
            (0.0, 16, 1, [(-5.0, -4.6), (4.6, 5.0)]),
            (1.2, 16, 1, [(-5.0, -4.6), (4.6, 5.0)]),
            (2.4, 16, 1, [(-5.0, -4.6), (4.6, 5.0)]),
        ])
        geom_res = estimate_field_geometry(fd, config=cfg, odom_poses=poses)
        self.assertEqual(geom_res["status"], "ABSTAINED_INSUFFICIENT_COMMON_SUPPORT")
        self.assertLess(geom_res["diagnostics"]["longest_contiguous_observed_span_m"], 0.8)

    def test_fragmented_wall_clips_mission_to_longest_contiguous_observed_interval(self) -> None:
        cfg = self._base_config()
        # Short fragment [-8.5, -7.2] + long contiguous fragment [-3.0, +1.5]; missing middle bridge [-7.2, -3.0].
        fd, poses = _synthetic_wall_frame_data(
            [
                (0.0, 24, 1, [(-8.5, -7.2), (-3.0, 1.5)]),
                (1.2, 24, 1, [(-8.5, -7.2), (-3.0, 1.5)]),
                (2.4, 24, 1, [(-8.5, -7.2), (-3.0, 1.5)]),
            ],
            direction_deg=0.0,
        )
        geom_res = estimate_field_geometry(fd, config=cfg, odom_poses=poses)
        self.assertEqual(geom_res["status"], "GEOMETRY_READY")
        gm = geom_res["geometry_model"]
        self.assertTrue(gm["fragmented_longitudinal_coverage"])
        self.assertFalse(gm["endpoints_all_observed"])
        self.assertAlmostEqual(gm["longest_contiguous_observed_span_m"], 4.5, delta=0.3)
        ext = gm["common_longitudinal_extent_m"]
        self.assertGreater(ext[0], -3.5)
        self.assertLessEqual(ext[1], 1.7)

        plan_res = plan_mission_from_geometry(gm, config=cfg)
        self.assertEqual(plan_res["status"], "PLANNED")
        mc = plan_res["mission_candidate"]
        self.assertTrue(mc["fragmented_longitudinal_coverage"])
        # Row passes must remain within the clipped contiguous extent (+-0.4m planner lead-in) rather than spanning [-8.5, +1.5].
        along_ys = [pt[1] for path in mc["row_paths_odom_m"] for pt in path]
        self.assertGreater(min(along_ys), -4.0)
        self.assertLessEqual(max(along_ys), 2.1)

    def test_single_gap_spacing_warning_and_web_api_confirmation_exposure(self) -> None:
        cfg = self._base_config()
        fd, poses = _synthetic_wall_frame_data([
            (0.0, 20, 1, [(0.0, 5.0)]),
            (1.15, 20, 1, [(0.0, 5.0)]),
        ])
        geom_res = estimate_field_geometry(fd, config=cfg, odom_poses=poses)
        self.assertEqual(geom_res["status"], "GEOMETRY_READY")
        gm = geom_res["geometry_model"]
        self.assertEqual(gm["wall_count"], 2)
        self.assertFalse(gm["spacing_corroborated_multi_gap"])
        self.assertEqual(gm["spacing_regularity_status"], "single_gap_uncorroborated")

        summary = build_parameter_summary(geom_res, fd, cfg, odom_poses=poses, complete_missing=False)
        self.assertTrue(summary["requires_operator_confirmation"])
        confirm_items = {item["item"] for item in summary["manual_confirmation_required"]}
        self.assertEqual(confirm_items, {"headland_m", "row_endpoints", "row_spacing_m"})

        with tempfile.TemporaryDirectory() as tmp:
            runs_root = Path(tmp) / "artifacts"
            run_dir = runs_root / "SYNTH-ROBUST-RUN"
            (run_dir / "planning").mkdir(parents=True)
            (run_dir / "reconstruction").mkdir(parents=True)
            (run_dir / "gnss").mkdir(parents=True)
            (run_dir / "odometry").mkdir(parents=True)

            plan_res = plan_mission_from_geometry(gm, config=cfg)
            self.assertEqual(plan_res["status"], "PLANNED")
            (run_dir / "manifest.json").write_text(
                json.dumps({
                    "run_id": "SYNTH-ROBUST-RUN",
                    "task_id": "TEST-TASK",
                    "pipeline_mode": "offline_rosbag_analysis",
                    "status": "PLAN_READY_EXECUTION_DISABLED",
                    "gnss_used": True,
                    "localization_strategy": "gnss_rtk_rigid_alignment",
                    "selected_odom_source": "zed_odom",
                    "source_arbitration_status": "SELECTED_BY_EVIDENCE",
                    "physical_robot_accessed": False,
                    "geographic_reference": {"valid": False, "reason": "synthetic"},
                }),
                encoding="utf-8",
            )
            (run_dir / "configuration.json").write_text(json.dumps(cfg), encoding="utf-8")
            (run_dir / "planning" / "field_geometry.json").write_text(json.dumps(gm), encoding="utf-8")
            (run_dir / "planning" / "mission_candidate.json").write_text(
                json.dumps(plan_res["mission_candidate"]), encoding="utf-8"
            )
            (run_dir / "planning" / "parameter_summary.json").write_text(
                json.dumps(summary), encoding="utf-8"
            )
            (run_dir / "reconstruction" / "frame_processing.json").write_text(
                json.dumps({
                    "odom_frame": "local_enu",
                    "frame_records": [
                        {"transform_translation_odom": [1.0, 2.0], "alignment_valid": True},
                        {"transform_translation_odom": [999.0, 999.0], "alignment_valid": False},
                    ],
                }),
                encoding="utf-8",
            )
            (run_dir / "gnss" / "gnss_localization.json").write_text(
                json.dumps({"source_arbitration": {"status": "SELECTED_BY_EVIDENCE", "selected_source": "zed_odom"}}),
                encoding="utf-8",
            )

            listed = discover_phase2_runs(runs_root)
            self.assertEqual(len(listed), 1)
            self.assertEqual(listed[0]["selected_odom_source"], "zed_odom")
            self.assertEqual(listed[0]["source_arbitration_status"], "SELECTED_BY_EVIDENCE")
            self.assertTrue(listed[0]["requires_operator_confirmation"])

            loaded = load_phase2_run(runs_root, "SYNTH-ROBUST-RUN")
            self.assertEqual(loaded["selected_odom_source"], "zed_odom")
            self.assertEqual(loaded["source_arbitration"]["selected_source"], "zed_odom")
            self.assertTrue(loaded["requires_operator_confirmation"])
            self.assertEqual(loaded["trajectory_xy"], [[1.0, 2.0]])
            self.assertEqual(
                {i["item"] for i in loaded["manual_confirmation_required"]},
                {"headland_m", "row_endpoints", "row_spacing_m"},
            )

            replan = replan_phase2_request(
                {
                    "run_id": "SYNTH-ROBUST-RUN",
                    "overrides": {"headland_m": 0.85},
                },
                runs_root=runs_root,
            )
            self.assertEqual(replan["status"], "PLANNED")
            replan_items = {i["item"] for i in replan["mission_candidate"]["manual_confirmation_required"]}
            self.assertNotIn("headland_m", replan_items)
            self.assertEqual(replan_items, {"row_endpoints", "row_spacing_m"})


if __name__ == "__main__":
    unittest.main()
