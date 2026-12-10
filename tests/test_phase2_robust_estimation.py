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

from geozigzag.phase2_gnss_trajectory import (
    align_odom_stream_to_gnss_enu,
    extract_native_to_observation_se2,
    transform_frame_data_and_observations_to_enu,
)
from geozigzag.phase2_odom_compare import compare_odometry_streams

PROJECT_ROOT = Path(__file__).resolve().parents[1]

try:
    import rosbag2_py
    from builtin_interfaces.msg import Time as RosTime
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, Image, Imu
    from tf2_msgs.msg import TFMessage

    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False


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


if __name__ == "__main__":
    unittest.main()
