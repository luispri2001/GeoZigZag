"""Regression tests for Wildboar 2 real-rosbag support, odom comparison, and field planner."""

from __future__ import annotations

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from geozigzag.phase2_field_planner import estimate_field_and_plan
from geozigzag.phase2_pipeline import main as pipeline_main
from geozigzag.phase2_visualization import render_topdown_reconstruction

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_PHASE2 = PROJECT_ROOT / "scripts" / "phase2"
if str(SCRIPTS_PHASE2) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_PHASE2))

try:
    import rosbag2_py  # noqa: F401
    from builtin_interfaces.msg import Time as RosTime  # noqa: F401
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False


def _make_observation_records(
    *,
    wall_offsets: list[float],
    direction_deg: float,
    s_start: float = 0.0,
    s_end: float = 6.0,
    frames_per_wall: int = 12,
    frame_offset: int = 0,
) -> tuple[list[dict], list[tuple[str, list[list[float]]]]]:
    theta = math.radians(direction_deg)
    along = (math.sin(theta), math.cos(theta))
    normal = (math.cos(theta), -math.sin(theta))
    records = []
    jsonl_entries = []
    idx = 0
    for wall_idx, offset in enumerate(wall_offsets):
        for step in range(frames_per_wall):
            s0 = s_start + (s_end - s_start) * (step / max(frames_per_wall, 1)) * 0.6
            s1 = min(s_end, s0 + (s_end - s_start) * 0.45)
            pts = [
                [
                    (s0 + (s1 - s0) * f) * along[0] + offset * normal[0],
                    (s0 + (s1 - s0) * f) * along[1] + offset * normal[1],
                    0.5,
                ]
                for f in (0.0, 0.25, 0.5, 0.75, 1.0)
            ]
            obs_id = f"rgbd_{frame_offset + idx:04d}_line_{wall_idx:02d}"
            records.append({
                "observation_id": obs_id,
                "frame_index": frame_offset + idx,
                "timestamp_ns": (frame_offset + idx + 1) * 100_000_000,
                "direction_deg_local_odom": direction_deg,
                "normal_offset_local_odom_m": offset,
                "span_m": s1 - s0,
                "rmse_m_preliminary": 0.005,
                "endpoint_extrema": [
                    {"which": "local_start", "point_odom_xy": pts[0][:2]},
                    {"which": "local_end", "point_odom_xy": pts[-1][:2]},
                ],
                "endpoint_classifications": [],
            })
            jsonl_entries.append((obs_id, pts))
            idx += 1
    return records, jsonl_entries


def _write_synthetic_wildboar2_bag(
    bag_dir: Path,
    *,
    wall_direction_deg: float = 35.0,
    wheel_scale: float = 1.0,
    zed_yaw_drift_rad: float = 0.0,
    zed_z_step_m: float = 0.0,
    staggered_ns: int = 0,
    camera_info_hook=None,
) -> None:
    """Create a minimal Wildboar 2 SQLite rosbag with bgra8, 32FC1, 3 odom streams, and 3 walls."""
    import cv2
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_msgs.msg import TFMessage

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topics = [
        ("/tf_static", "tf2_msgs/msg/TFMessage"),
        ("/tf", "tf2_msgs/msg/TFMessage"),
        ("/wildboar2/odom", "nav_msgs/msg/Odometry"),
        ("/wildboar2/wheel/odometry", "nav_msgs/msg/Odometry"),
        ("/wildboar2/zed/odom", "nav_msgs/msg/Odometry"),
        ("/wildboar2/zed/rgb/color/rect/camera_info", "sensor_msgs/msg/CameraInfo"),
        ("/wildboar2/zed/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
        ("/wildboar2/zed/rgb/color/rect/image", "sensor_msgs/msg/Image"),
        ("/wildboar2/zed/depth/depth_registered", "sensor_msgs/msg/Image"),
    ]
    for name, type_name in topics:
        writer.create_topic(
            rosbag2_py.TopicMetadata(name=name, type=type_name, serialization_format="cdr")
        )

    def ros_stamp(ns: int) -> RosTime:
        t = RosTime()
        t.sec = int(ns // 1_000_000_000)
        t.nanosec = int(ns % 1_000_000_000)
        return t

    def make_tf(parent: str, child: str, xyz: tuple[float, float, float], q_xyzw: tuple[float, float, float, float], ns: int) -> TransformStamped:
        tr = TransformStamped()
        tr.header.stamp = ros_stamp(ns)
        tr.header.frame_id = parent
        tr.child_frame_id = child
        tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = xyz
        tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w = q_xyzw
        return tr

    t0 = 1_700_000_000_000_000_000
    # Static extrinsics matching real Wildboar 2 structure:
    # base_footprint -> base_link (dz=0.1413), base_link -> zed_camera_link (dx=0.18, dz=0.143),
    # zed_camera_link -> zed_left_camera_frame_optical (REP-103 optical orientation)
    q_opt = tuple(float(v) for v in Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_quat())
    tf_static = TFMessage()
    tf_static.transforms = [
        make_tf("base_footprint", "base_link", (0.0, 0.0, 0.1413), (0.0, 0.0, 0.0, 1.0), t0),
        make_tf("base_link", "zed_camera_link", (0.18, 0.0, 0.143), (0.0, 0.0, 0.0, 1.0), t0),
        make_tf("zed_camera_link", "zed_left_camera_frame_optical", (0.0, 0.06, 0.015), q_opt, t0),
    ]
    writer.write("/tf_static", serialize_message(tf_static), t0)

    width, height = 160, 120
    fx = fy = 120.0
    cx, cy = 80.0, 60.0

    def make_cam_info(ns: int) -> CameraInfo:
        ci = CameraInfo()
        ci.header.stamp = ros_stamp(ns)
        ci.header.frame_id = "zed_left_camera_frame_optical"
        ci.width = width
        ci.height = height
        ci.distortion_model = "plumb_bob"
        ci.d = [0.0] * 5
        ci.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return ci

    # 3 vertical walls parallel to wall_direction_deg at normal offsets -1.2, 0.0, +1.2 m
    theta = math.radians(wall_direction_deg)
    along = np.array([math.sin(theta), math.cos(theta)], dtype=np.float64)
    normal = np.array([math.cos(theta), -math.sin(theta)], dtype=np.float64)
    wall_offsets = (-1.2, 0.0, 1.2)
    robot_yaw = math.atan2(along[1], along[0])

    # Survey along lane 0 (offset -0.6) and lane 1 (offset +0.6) so all 3 walls are observed
    poses_plan = []
    for lane_offset in (-0.6, 0.6):
        for step in range(12):
            s_pos = -0.5 + 4.5 * (step / 11.0)
            xy = s_pos * along + lane_offset * normal
            poses_plan.append((float(xy[0]), float(xy[1]), robot_yaw))

    # ZED optical extrinsic in base_footprint frame
    t_bf_to_opt = np.eye(4, dtype=np.float64)
    t_bf_to_opt[:3, :3] = Rotation.from_quat(list(q_opt)).as_matrix()
    t_bf_to_opt[:3, 3] = [0.18, 0.06, 0.1413 + 0.143 + 0.015]

    t_bf_to_zed_link = np.eye(4, dtype=np.float64)
    t_bf_to_zed_link[:3, 3] = [0.18, 0.0, 0.1413 + 0.143]

    # Pre-sample 3D wall points along the 3 walls (z in [0.25, 0.90] inside height_band)
    s_grid = np.linspace(0.0, 4.0, 80)
    z_grid = np.linspace(0.25, 0.90, 12)
    wall_points = []
    for off in wall_offsets:
        for s_val in s_grid:
            xy = s_val * along + off * normal
            for z_val in z_grid:
                wall_points.append([xy[0], xy[1], z_val])
    wall_pts_arr = np.array(wall_points, dtype=np.float64)

    for idx, (rx, ry, ryaw) in enumerate(poses_plan):
        ns = t0 + idx * 100_000_000
        q_base = tuple(float(v) for v in Rotation.from_euler("z", ryaw).as_quat())

        # /tf odom -> base_footprint
        tf_dyn = TFMessage()
        tf_dyn.transforms = [make_tf("odom", "base_footprint", (rx, ry, 0.0), q_base, ns)]
        writer.write("/tf", serialize_message(tf_dyn), ns)

        # /wildboar2/odom (base_footprint)
        odom_msg = Odometry()
        odom_msg.header.stamp = ros_stamp(ns)
        odom_msg.header.frame_id = "odom"
        odom_msg.child_frame_id = "base_footprint"
        odom_msg.pose.pose.position.x, odom_msg.pose.pose.position.y = rx, ry
        odom_msg.pose.pose.orientation.x, odom_msg.pose.pose.orientation.y, odom_msg.pose.pose.orientation.z, odom_msg.pose.pose.orientation.w = q_base
        writer.write("/wildboar2/odom", serialize_message(odom_msg), ns)

        # /wildboar2/wheel/odometry (base_link, optional slip scale and timestamp stagger)
        wheel_ns = ns + staggered_ns
        wheel_msg = Odometry()
        wheel_msg.header.stamp = ros_stamp(wheel_ns)
        wheel_msg.header.frame_id = "odom"
        wheel_msg.child_frame_id = "base_link"
        wheel_msg.pose.pose.position.x, wheel_msg.pose.pose.position.y = rx * wheel_scale, ry * wheel_scale
        wheel_msg.pose.pose.orientation.x, wheel_msg.pose.pose.orientation.y, wheel_msg.pose.pose.orientation.z, wheel_msg.pose.pose.orientation.w = q_base
        writer.write("/wildboar2/wheel/odometry", serialize_message(wheel_msg), wheel_ns)

        # /wildboar2/zed/odom (zed_camera_link, shifted origin + optional progressive drift/stagger)
        zed_ns = ns + (staggered_ns * 2)
        frac = idx / max(len(poses_plan) - 1, 1)
        zed_yaw = ryaw + frac * zed_yaw_drift_rad
        q_zed_base = tuple(float(v) for v in Rotation.from_euler("z", zed_yaw).as_quat())
        t_odom_bf = np.eye(4, dtype=np.float64)
        t_odom_bf[:3, :3] = Rotation.from_quat(list(q_base)).as_matrix()
        t_odom_bf[:3, 3] = [rx, ry, 0.0]
        t_zed_odom_bf = np.eye(4, dtype=np.float64)
        t_zed_odom_bf[:3, :3] = Rotation.from_quat(list(q_zed_base)).as_matrix()
        t_zed_odom_bf[:3, 3] = [rx, ry, idx * zed_z_step_m]
        t_zed_pose = t_zed_odom_bf @ t_bf_to_zed_link
        zq = Rotation.from_matrix(t_zed_pose[:3, :3]).as_quat()
        zed_msg = Odometry()
        zed_msg.header.stamp = ros_stamp(zed_ns)
        zed_msg.header.frame_id = "odom"
        zed_msg.child_frame_id = "zed_camera_link"
        zed_msg.pose.pose.position.x = float(t_zed_pose[0, 3]) - 0.14
        zed_msg.pose.pose.position.y = float(t_zed_pose[1, 3]) + 0.19
        zed_msg.pose.pose.position.z = float(t_zed_pose[2, 3]) - 0.03
        zed_msg.pose.pose.orientation.x, zed_msg.pose.pose.orientation.y, zed_msg.pose.pose.orientation.z, zed_msg.pose.pose.orientation.w = [float(v) for v in zq]
        writer.write("/wildboar2/zed/odom", serialize_message(zed_msg), zed_ns)

        # CameraInfo (intentionally publish 1 extra rgb camera_info at end to test mismatch robustness)
        ci = make_cam_info(ns)
        ci_depth = make_cam_info(ns)
        if camera_info_hook is not None:
            camera_info_hook(idx, ci, ci_depth)
        writer.write("/wildboar2/zed/rgb/color/rect/camera_info", serialize_message(ci), ns)
        writer.write("/wildboar2/zed/depth/camera_info", serialize_message(ci_depth), ns)

        # Project synthetic wall points into optical camera frame to generate bgra8 + 32FC1
        t_odom_opt = t_odom_bf @ t_bf_to_opt
        t_opt_odom = np.linalg.inv(t_odom_opt)
        cam_pts = (wall_pts_arr @ t_opt_odom[:3, :3].T) + t_opt_odom[:3, 3]
        in_front = (cam_pts[:, 2] > 0.3) & (cam_pts[:, 2] < 5.5)
        cam_pts = cam_pts[in_front]
        depth_img = np.full((height, width), np.nan, dtype=np.float32)
        bgra_img = np.zeros((height, width, 4), dtype=np.uint8)
        bgra_img[:, :, 3] = 255
        if len(cam_pts) > 0:
            us = np.round(cam_pts[:, 0] * fx / cam_pts[:, 2] + cx).astype(int)
            vs = np.round(cam_pts[:, 1] * fy / cam_pts[:, 2] + cy).astype(int)
            inside = (us >= 0) & (us < width) & (vs >= 0) & (vs < height)
            for u_px, v_px, z_val in zip(us[inside], vs[inside], cam_pts[inside, 2]):
                cur = depth_img[v_px, u_px]
                if not np.isfinite(cur) or z_val < cur:
                    depth_img[v_px, u_px] = np.float32(z_val)
                    # Paint orange-ish BGRA so both hsv and height_band can see it
                    bgra_img[v_px, u_px] = (20, 120, 230, 255)

        rgb_msg = Image()
        rgb_msg.header.stamp = ros_stamp(ns)
        rgb_msg.header.frame_id = "zed_left_camera_frame_optical"
        rgb_msg.height = height
        rgb_msg.width = width
        rgb_msg.encoding = "bgra8"
        rgb_msg.is_bigendian = 0
        rgb_msg.step = width * 4
        rgb_msg.data = bgra_img.tobytes()
        writer.write("/wildboar2/zed/rgb/color/rect/image", serialize_message(rgb_msg), ns)

        depth_msg = Image()
        depth_msg.header.stamp = ros_stamp(ns)
        depth_msg.header.frame_id = "zed_left_camera_frame_optical"
        depth_msg.height = height
        depth_msg.width = width
        depth_msg.encoding = "32FC1"
        depth_msg.is_bigendian = 0
        depth_msg.step = width * 4
        depth_msg.data = depth_img.tobytes()
        writer.write("/wildboar2/zed/depth/depth_registered", serialize_message(depth_msg), ns)

    # Extra trailing rgb/camera_info (matches real Wildboar 2 bag 85 vs 84 count)
    extra_ns = t0 + len(poses_plan) * 100_000_000
    writer.write("/wildboar2/zed/rgb/color/rect/camera_info", serialize_message(make_cam_info(extra_ns)), extra_ns)


class Wildboar2DecoderTests(unittest.TestCase):
    @unittest.skipUnless(HAS_ROS2, "ROS 2 environment required for reconstruct_rgbd_bag import")
    def test_decode_rgb_and_depth_variants(self):
        import cv2
        import reconstruct_rgbd_bag as adapter

        rgb = np.array([[[10, 20, 30], [40, 50, 60]]], dtype=np.uint8)
        bgra = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGRA)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        for enc, arr, step in (
            ("rgb8", rgb, 6),
            ("bgr8", bgr, 6),
            ("bgra8", bgra, 8),
        ):
            msg = SimpleNamespace(encoding=enc, width=2, height=1, step=step, data=arr.tobytes())
            decoded = adapter.decode_rgb(msg)
            np.testing.assert_array_equal(decoded, rgb)

        depth_m = np.array([[1.25, np.nan]], dtype=np.float32)
        msg_f32 = SimpleNamespace(encoding="32FC1", width=2, height=1, step=8, is_bigendian=0, data=depth_m.tobytes())
        out_f32 = adapter.decode_depth(msg_f32)
        self.assertAlmostEqual(float(out_f32[0, 0]), 1.25, places=6)
        self.assertTrue(np.isnan(out_f32[0, 1]))

        depth_mm = np.array([[1250, 0]], dtype=np.uint16)
        msg_u16 = SimpleNamespace(encoding="16UC1", width=2, height=1, step=4, is_bigendian=0, data=depth_mm.tobytes())
        out_u16 = adapter.decode_depth(msg_u16)
        self.assertAlmostEqual(float(out_u16[0, 0]), 1.25, places=6)
        self.assertAlmostEqual(float(out_u16[0, 1]), 0.0, places=6)


class Wildboar2FieldPlannerTests(unittest.TestCase):
    def _config(self) -> dict:
        return json.loads((PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))

    def test_discovers_arbitrary_orientation_and_plans_two_lanes(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp = Path(raw)
            records, jsonl = _make_observation_records(
                wall_offsets=[-1.25, 0.0, 1.25], direction_deg=37.0, frames_per_wall=12
            )
            obs_path = tmp / "observations.jsonl"
            obs_path.write_text(
                "\n".join(json.dumps({"observation_id": oid, "points_odom_xyz_m": pts}) for oid, pts in jsonl) + "\n",
                encoding="utf-8",
            )
            odom_poses = [{"x_m": 0.0, "y_m": 0.0}, {"x_m": 3.0, "y_m": 4.0}]
            result = estimate_field_and_plan(
                {"observation_records": records, "odom_frame": "odom"},
                config=self._config(),
                observations_jsonl=obs_path,
                odom_poses=odom_poses,
            )
            self.assertEqual(result["status"], "PLANNED")
            geom = result["geometry_model"]
            self.assertEqual(geom["wall_count"], 3)
            self.assertEqual(geom["lane_count"], 2)
            self.assertAlmostEqual(geom["row_direction_deg"], 37.0, delta=1.0)
            self.assertAlmostEqual(geom["row_spacing_m"], 1.25, delta=0.02)
            provenance = geom["parameters_by_status"]
            self.assertEqual(provenance["detected"]["row_direction_deg"]["status"], "detected")
            self.assertEqual(provenance["detected"]["row_spacing_m"]["status"], "detected")
            self.assertEqual(provenance["inferred"]["lane_count"]["status"], "inferred")
            self.assertEqual(provenance["configured"]["clearance_m"]["status"], "configured")
            mission = result["mission_candidate"]
            self.assertGreaterEqual(mission["minimum_wall_clearance_m"], 0.30)
            self.assertFalse(mission["physical_robot_accessed"])
            self.assertFalse(mission["execution_authorized"])

            viz = render_topdown_reconstruction(
                out_dir=tmp / "viz",
                frame_processing={"counts": {"paired_frames": 36, "tf_resolved_frames": 36, "observations": 36}, "odom_frame": "odom"},
                field_result=result,
                observations_jsonl=obs_path,
                odom_poses=[{"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0}, {"x_m": 3.0, "y_m": 4.0, "yaw_rad": 0.9}],
            )
            self.assertTrue(Path(viz["topdown_png"]).stat().st_size > 1000)
            self.assertTrue(Path(viz["topdown_svg"]).stat().st_size > 1000)

    def test_supports_four_walls_three_lanes_without_hardcoding(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp = Path(raw)
            records, jsonl = _make_observation_records(
                wall_offsets=[-1.65, -0.55, 0.55, 1.65], direction_deg=112.0, frames_per_wall=12
            )
            obs_path = tmp / "observations.jsonl"
            obs_path.write_text(
                "\n".join(json.dumps({"observation_id": oid, "points_odom_xyz_m": pts}) for oid, pts in jsonl) + "\n",
                encoding="utf-8",
            )
            result = estimate_field_and_plan(
                {"observation_records": records, "odom_frame": "odom"},
                config=self._config(),
                observations_jsonl=obs_path,
                odom_poses=[{"x_m": 0.0, "y_m": 0.0}, {"x_m": 4.0, "y_m": 0.0}],
            )
            self.assertEqual(result["status"], "PLANNED")
            self.assertEqual(result["geometry_model"]["wall_count"], 4)
            self.assertEqual(result["geometry_model"]["lane_count"], 3)
            self.assertEqual(result["mission_candidate"]["row_count"], 3)

    def test_abstains_on_stationary_or_ambiguous_observations(self):
        records, _ = _make_observation_records(wall_offsets=[-1.0, 0.0, 1.0], direction_deg=45.0)
        stationary = estimate_field_and_plan(
            {"observation_records": records},
            config=self._config(),
            odom_poses=[{"x_m": 0.0, "y_m": 0.0}, {"x_m": 0.001, "y_m": 0.0}],
        )
        self.assertEqual(stationary["status"], "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY")

        r1, _ = _make_observation_records(wall_offsets=[-1.0, 0.0, 1.0], direction_deg=20.0, frame_offset=0)
        r2, _ = _make_observation_records(wall_offsets=[-1.0, 0.0, 1.0], direction_deg=110.0, frame_offset=100)
        ambiguous = estimate_field_and_plan(
            {"observation_records": r1 + r2},
            config=self._config(),
            odom_poses=[{"x_m": 0.0, "y_m": 0.0}, {"x_m": 5.0, "y_m": 0.0}],
        )
        self.assertEqual(ambiguous["status"], "ABSTAINED_ORIENTATION_AMBIGUOUS")


class Wildboar2SafetyAndEndToEndTests(unittest.TestCase):
    def test_execute_is_refused_on_real_robot_survey_config(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp = Path(raw)
            cfg_path = PROJECT_ROOT / "configs/phase2_wildboar2_survey.json"
            run_dir = tmp / "run"
            exit_code = pipeline_main([
                "--config", str(cfg_path),
                "--bag", str(tmp / "missing_bag"),
                "--out", str(run_dir),
                "--execute",
            ])
            self.assertEqual(exit_code, 2)
            manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["status"], "FAILED")
            self.assertIn("disabled", manifest["error"]["message"].lower())
            self.assertFalse(manifest["physical_robot_accessed"])
            self.assertFalse(manifest["gnss_used"])

    @unittest.skipUnless(HAS_ROS2, "ROS 2 environment required for end-to-end Wildboar 2 bag replay")
    def test_end_to_end_synthetic_wildboar2_bag_reconstructs_compares_and_plans(self):
        from geozigzag.phase2_odom_compare import compare_odometry_streams

        with tempfile.TemporaryDirectory() as raw:
            tmp = Path(raw)
            bag_dir = tmp / "wb2_synth_bag"
            _write_synthetic_wildboar2_bag(bag_dir, wall_direction_deg=35.0)

            report, _ = compare_odometry_streams(bag_dir)
            self.assertEqual(report["streams"]["primary_odom"]["count"], 24)
            self.assertEqual(report["streams"]["zed_odom"]["count"], 24)
            self.assertLess(report["relative_base_comparisons"]["zed_odom_vs_primary_odom"]["xy_error_m"]["rmse"], 0.01)

            cfg = json.loads((PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
            cfg["reconstruction"]["minimum_observations_per_wall"] = 6
            cfg["reconstruction"]["segmentation"]["max_points_per_frame"] = 0
            cfg_path = tmp / "wb2_cfg.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")

            run_dir = tmp / "run"
            exit_code = pipeline_main(["--config", str(cfg_path), "--bag", str(bag_dir), "--out", str(run_dir)])
            self.assertEqual(exit_code, 0)
            manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["status"], "PLAN_READY_EXECUTION_DISABLED")
            self.assertEqual(manifest["stages"]["reconstruction"]["status"], "PASS")
            self.assertEqual(manifest["stages"]["odometry_comparison"]["status"], "PASS")
            self.assertEqual(manifest["stages"]["planner"]["status"], "PASS")
            self.assertEqual(manifest["stages"]["visualization"]["status"], "PASS")
            self.assertEqual(manifest["stages"]["report"]["status"], "PASS")
            report_md = (run_dir / "FIELD_EVALUATION_REPORT.md").read_text(encoding="utf-8")
            for heading in (
                "Trayectoria de las tres fuentes de odometría",
                "Observaciones RGB-D proyectadas",
                "Reconstrucción cenital del campo",
                "Orientación, separación, número y longitud estimada de las paredes",
                "Incertidumbre y evidencias de los extremos físicos",
                "Parámetros enviados al planner",
                "Visualización de la misión generada",
            ):
                self.assertIn(heading, report_md)
            self.assertTrue((run_dir / "odometry/odometry_comparison.png").is_file())
            self.assertTrue((run_dir / "visualizations/topdown_reconstruction.png").is_file())
            self.assertTrue((run_dir / "visualizations/topdown_reconstruction.svg").is_file())
            self.assertTrue((run_dir / "visualizations/sample_rgbd_panels.png").is_file())
            geom = json.loads((run_dir / "planning/field_geometry.json").read_text(encoding="utf-8"))
            self.assertAlmostEqual(geom["row_direction_deg"], 35.0, delta=3.0)
            self.assertAlmostEqual(geom["row_spacing_m"], 1.20, delta=0.05)
            odom_recon_path = run_dir / "odometry/odom_reconstruction_comparison.json"
            self.assertTrue(odom_recon_path.is_file())
            odom_recon = json.loads(odom_recon_path.read_text(encoding="utf-8"))
            for k in ("primary_odom", "wheel_odom", "zed_odom"):
                self.assertEqual(odom_recon["sources"][k]["wall_count"], 3)
                self.assertAlmostEqual(odom_recon["sources"][k]["row_direction_deg"], 35.0, delta=3.0)

    @unittest.skipUnless(HAS_ROS2, "ROS 2 environment required for 3-odometry slip/drift test")
    def test_three_odometry_slip_and_drift_comparison(self):
        from geozigzag.phase2_odom_compare import compare_odometry_streams

        with tempfile.TemporaryDirectory() as raw:
            tmp = Path(raw)
            bag_dir = tmp / "wb2_slip_bag"
            _write_synthetic_wildboar2_bag(
                bag_dir,
                wall_direction_deg=35.0,
                wheel_scale=0.80,
                zed_yaw_drift_rad=0.22,
                zed_z_step_m=0.015,
                staggered_ns=5_000_000,
            )

            report, _ = compare_odometry_streams(bag_dir)
            self.assertTrue(report["alignment"]["synchronized_common_t0"])
            comps = report["relative_base_comparisons"]
            self.assertIn("wheel_odom_vs_zed_odom", comps)
            self.assertGreater(comps["wheel_odom_vs_zed_odom"]["matched_samples"], 10)
            self.assertGreater(comps["zed_odom_vs_primary_odom"]["z_error_m"]["max"], 0.15)
            self.assertLess(comps["wheel_odom_vs_primary_odom"]["path_length_ratio"], 0.90)

            cfg = json.loads((PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
            cfg["reconstruction"]["minimum_observations_per_wall"] = 6
            cfg["reconstruction"]["segmentation"]["max_points_per_frame"] = 0
            cfg_path = tmp / "wb2_slip_cfg.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")

            run_dir = tmp / "run_slip"
            exit_code = pipeline_main(["--config", str(cfg_path), "--bag", str(bag_dir), "--out", str(run_dir)])
            self.assertEqual(exit_code, 0)
            odom_recon = json.loads((run_dir / "odometry/odom_reconstruction_comparison.json").read_text(encoding="utf-8"))
            sources = odom_recon["sources"]
            self.assertEqual(sources["primary_odom"]["geometry_status"], "GEOMETRY_READY")
            self.assertIn("wheel_odom", sources)
            self.assertIn("zed_odom", sources)
            self.assertGreater(sources["wheel_odom"]["observations"], 0)
            self.assertGreater(sources["zed_odom"]["observations"], 0)
            if "deltas_vs_primary" in sources["zed_odom"]:
                self.assertGreater(sources["zed_odom"]["deltas_vs_primary"]["orientation_delta_deg"], 1.0)
            report_md = (run_dir / "FIELD_EVALUATION_REPORT.md").read_text(encoding="utf-8")
            self.assertIn("Comparación de reconstrucción geométrica por fuente de odometría", report_md)
            self.assertIn("Ruedas vs ZED", report_md)

    @unittest.skipUnless(HAS_ROS2, "ROS 2 environment required for real Wildboar 2 bag replay")
    def test_real_wildboar2_test_bag_abstains_safely_and_generates_visualizations(self):
        bag_dir = Path("/home/robotica/.local/share/geozigzag/phase2/rosbags/wildboar2/geozigzag_survey_20261209_111319")
        if not bag_dir.exists():
            self.skipTest(f"Wildboar 2 test bag unavailable: {bag_dir}")
        with tempfile.TemporaryDirectory() as raw:
            run_dir = Path(raw) / "run"
            exit_code = pipeline_main([
                "--config", str(PROJECT_ROOT / "configs/phase2_wildboar2_survey.json"),
                "--bag", str(bag_dir),
                "--out", str(run_dir),
            ])
            self.assertEqual(exit_code, 0)
            manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["status"], "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY")
            self.assertEqual(manifest["stages"]["reconstruction"]["status"], "PASS")
            self.assertEqual(manifest["stages"]["odometry_comparison"]["status"], "PASS")
            self.assertEqual(manifest["stages"]["visualization"]["status"], "PASS")
            self.assertEqual(manifest["stages"]["report"]["status"], "PASS")
            report_md = (run_dir / "FIELD_EVALUATION_REPORT.md").read_text(encoding="utf-8")
            for heading in (
                "Trayectoria de las tres fuentes de odometría",
                "Observaciones RGB-D proyectadas",
                "Reconstrucción cenital del campo",
                "Orientación, separación, número y longitud estimada de las paredes",
                "Incertidumbre y evidencias de los extremos físicos",
                "Parámetros enviados al planner",
                "Visualización de la misión generada",
            ):
                self.assertIn(heading, report_md)
            self.assertFalse(manifest["physical_robot_accessed"])
            self.assertTrue((run_dir / "visualizations/topdown_reconstruction.png").is_file())
            self.assertTrue((run_dir / "odometry/odometry_comparison.png").is_file())
            self.assertTrue((run_dir / "FIELD_EVALUATION_REPORT.md").is_file())


if __name__ == "__main__":
    unittest.main()
