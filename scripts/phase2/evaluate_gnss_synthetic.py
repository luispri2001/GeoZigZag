#!/usr/bin/env python3
"""Reproducible synthetic 4-way GNSS vs local-odometry verification harness (NOT real field data)."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from geozigzag.field_survey.geography import enu_to_wgs84, row_basis, wgs84_to_enu
from geozigzag.geometry import normalize_angle
from geozigzag.phase2_contracts import write_json_new
from geozigzag.phase2_pipeline import main as pipeline_main


def _build_synthetic_bag(
    bag_dir: Path,
    *,
    origin_wgs84: tuple[float, float],
    true_row_dir_deg: float,
    wall_offsets_m: list[float],
    row_span_m: float,
    odom_to_enu_yaw_deg: float,
    lever_xyz: tuple[float, float, float],
    wheel_yaw_drift_deg: float,
    zed_scale: float,
    ekf_yaw_drift_deg: float,
) -> dict[str, Any]:
    import rosbag2_py
    from builtin_interfaces.msg import Time as RosTime
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, Image, NavSatFix, NavSatStatus
    from tf2_msgs.msg import TFMessage
    from ublox_msgs.msg import MonHW, NavPVT, NavRELPOSNED9, NavSTATUS, RxmRTCM

    along, normal = row_basis(true_row_dir_deg)
    along_np = np.array(along, dtype=np.float64)
    normal_np = np.array(normal, dtype=np.float64)

    lane_offsets = [0.5 * (wall_offsets_m[i] + wall_offsets_m[i + 1]) for i in range(len(wall_offsets_m) - 1)]
    yaw_fwd = math.atan2(along[1], along[0])
    yaw_rev = normalize_angle(yaw_fwd + math.pi)

    # Continuous multi-lane coverage survey in ENU
    poses_enu: list[tuple[float, float, float]] = []
    for l_idx, n_lane in enumerate(lane_offsets):
        fwd = (l_idx % 2 == 0)
        steps = 16
        for k in range(steps):
            frac = k / max(1, steps - 1)
            s_val = (-0.8 + (row_span_m + 1.6) * frac) if fwd else ((row_span_m + 0.8) - (row_span_m + 1.6) * frac)
            xy = s_val * along_np + n_lane * normal_np
            poses_enu.append((float(xy[0]), float(xy[1]), yaw_fwd if fwd else yaw_rev))
        if l_idx + 1 < len(lane_offsets):
            n_next = lane_offsets[l_idx + 1]
            s_edge = (row_span_m + 0.8) if fwd else -0.8
            for k in range(1, 5):
                frac = k / 5.0
                n_cur = n_lane + (n_next - n_lane) * frac
                xy = s_edge * along_np + n_cur * normal_np
                yaw_turn = math.atan2(normal_np[1] * math.copysign(1.0, n_next - n_lane), normal_np[0] * math.copysign(1.0, n_next - n_lane))
                poses_enu.append((float(xy[0]), float(xy[1]), yaw_turn))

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
        ("/wildboar2/zed/rgb/color/rect/camera_info", "sensor_msgs/msg/CameraInfo"),
        ("/wildboar2/zed/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
        ("/wildboar2/zed/rgb/color/rect/image", "sensor_msgs/msg/Image"),
        ("/wildboar2/zed/depth/depth_registered", "sensor_msgs/msg/Image"),
        ("/wildboar2/fix", "sensor_msgs/msg/NavSatFix"),
        ("/wildboar2/navpvt", "ublox_msgs/msg/NavPVT"),
        ("/wildboar2/navrelposned", "ublox_msgs/msg/NavRELPOSNED9"),
        ("/wildboar2/navstatus", "ublox_msgs/msg/NavSTATUS"),
        ("/wildboar2/rxmrtcm", "ublox_msgs/msg/RxmRTCM"),
        ("/wildboar2/monhw", "ublox_msgs/msg/MonHW"),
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

    t0 = 1_700_010_000_000_000_000
    q_opt = tuple(float(v) for v in Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_quat())
    tf_static = TFMessage()
    tf_static.transforms = [
        make_tf("base_footprint", "base_link", (0.0, 0.0, 0.1413), (0.0, 0.0, 0.0, 1.0), t0),
        make_tf("base_link", "top_cover", (0.12, 0.0, 0.19), (0.0, 0.0, 0.0, 1.0), t0),
        make_tf("top_cover", "ublox_rtk_link", (lever_xyz[0] - 0.12, lever_xyz[1], lever_xyz[2] - 0.19), (0.0, 0.0, 0.0, 1.0), t0),
        make_tf("base_link", "zed_camera_link", (0.18, 0.0, 0.143), (0.0, 0.0, 0.0, 1.0), t0),
        make_tf("zed_camera_link", "zed_left_camera_frame_optical", (0.0, 0.06, 0.015), q_opt, t0),
    ]
    writer.write("/tf_static", serialize_message(tf_static), t0)

    width, height = 160, 120
    fx = fy = 120.0
    cx, cy = 80.0, 60.0

    def make_ci(ns: int) -> CameraInfo:
        ci = CameraInfo()
        ci.header.stamp = ros_stamp(ns)
        ci.header.frame_id = "zed_left_camera_frame_optical"
        ci.width, ci.height = width, height
        ci.distortion_model = "plumb_bob"
        ci.d = [0.0] * 5
        ci.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return ci

    s_grid = np.linspace(0.0, row_span_m, int(row_span_m * 14))
    z_grid = np.linspace(0.25, 0.90, 12)
    wall_pts = [[*(s_val * along_np + off * normal_np), z_val] for off in wall_offsets_m for s_val in s_grid for z_val in z_grid]
    wall_arr = np.array(wall_pts, dtype=np.float64)

    t_bf_to_opt = np.eye(4, dtype=np.float64)
    t_bf_to_opt[:3, :3] = Rotation.from_quat(list(q_opt)).as_matrix()
    t_bf_to_opt[:3, 3] = [0.18, 0.06, 0.1413 + 0.143 + 0.015]
    t_bf_to_zed = np.eye(4, dtype=np.float64)
    t_bf_to_zed[:3, 3] = [0.18, 0.0, 0.1413 + 0.143]

    dpsi0 = math.radians(odom_to_enu_yaw_deg)
    tx_e, ty_e = 4.0, -2.5
    rng = np.random.default_rng(20261210)
    prev_enu = None
    prev_ekf = (0.0, 0.0)
    prev_wheel = (0.0, 0.0)
    prev_zed = (0.0, 0.0)
    n_tot = len(poses_enu)

    for idx, (ex, ey, eyaw) in enumerate(poses_enu):
        ns = t0 + idx * 300_000_000
        frac = idx / max(1, n_tot - 1)
        if idx == 0:
            c0, s0 = math.cos(-dpsi0), math.sin(-dpsi0)
            ekf_x = c0 * (ex - tx_e) - s0 * (ey - ty_e)
            ekf_y = s0 * (ex - tx_e) + c0 * (ey - ty_e)
            wheel_x, wheel_y = ekf_x, ekf_y
            zed_x, zed_y = ekf_x, ekf_y
        else:
            dx_e, dy_e = ex - prev_enu[0], ey - prev_enu[1]
            # Integrate each odom with its realistic drift
            rot_ekf = -(dpsi0 + frac * math.radians(ekf_yaw_drift_deg))
            ce, se = math.cos(rot_ekf), math.sin(rot_ekf)
            ekf_x = prev_ekf[0] + ce * dx_e - se * dy_e
            ekf_y = prev_ekf[1] + se * dx_e + ce * dy_e

            rot_w = -(dpsi0 + frac * math.radians(wheel_yaw_drift_deg))
            cw, sw = math.cos(rot_w), math.sin(rot_w)
            wheel_x = prev_wheel[0] + cw * dx_e - sw * dy_e
            wheel_y = prev_wheel[1] + sw * dx_e + cw * dy_e

            cz, sz = math.cos(-dpsi0), math.sin(-dpsi0)
            zed_x = prev_zed[0] + zed_scale * (cz * dx_e - sz * dy_e)
            zed_y = prev_zed[1] + zed_scale * (sz * dx_e + cz * dy_e)

        prev_enu = (ex, ey)
        prev_ekf = (ekf_x, ekf_y)
        prev_wheel = (wheel_x, wheel_y)
        prev_zed = (zed_x, zed_y)

        ekf_yaw = normalize_angle(eyaw - (dpsi0 + frac * math.radians(ekf_yaw_drift_deg)))
        wheel_yaw = normalize_angle(eyaw - (dpsi0 + frac * math.radians(wheel_yaw_drift_deg)))
        zed_yaw = normalize_angle(eyaw - dpsi0)
        q_ekf = tuple(float(v) for v in Rotation.from_euler("z", ekf_yaw).as_quat())
        q_wheel = tuple(float(v) for v in Rotation.from_euler("z", wheel_yaw).as_quat())
        q_zed_b = tuple(float(v) for v in Rotation.from_euler("z", zed_yaw).as_quat())

        tf_dyn = TFMessage()
        tf_dyn.transforms = [make_tf("odom", "base_footprint", (ekf_x, ekf_y, 0.0), q_ekf, ns)]
        writer.write("/tf", serialize_message(tf_dyn), ns)

        for topic_n, cid, x_p, y_p, qp in (
            ("/wildboar2/odom", "base_footprint", ekf_x, ekf_y, q_ekf),
            ("/wildboar2/wheel/odometry", "base_link", wheel_x, wheel_y, q_wheel),
        ):
            od = Odometry()
            od.header.stamp = ros_stamp(ns)
            od.header.frame_id = "odom"
            od.child_frame_id = cid
            od.pose.pose.position.x, od.pose.pose.position.y = x_p, y_p
            od.pose.pose.orientation.x, od.pose.pose.orientation.y, od.pose.pose.orientation.z, od.pose.pose.orientation.w = qp
            writer.write(topic_n, serialize_message(od), ns)

        t_zed_bf = np.eye(4, dtype=np.float64)
        t_zed_bf[:3, :3] = Rotation.from_quat(list(q_zed_b)).as_matrix()
        t_zed_bf[:3, 3] = [zed_x, zed_y, 0.0]
        t_zed_pose = t_zed_bf @ t_bf_to_zed
        zq = Rotation.from_matrix(t_zed_pose[:3, :3]).as_quat()
        zd = Odometry()
        zd.header.stamp = ros_stamp(ns)
        zd.header.frame_id = "odom"
        zd.child_frame_id = "zed_camera_link"
        zd.pose.pose.position.x, zd.pose.pose.position.y, zd.pose.pose.position.z = [float(v) for v in t_zed_pose[:3, 3]]
        zd.pose.pose.orientation.x, zd.pose.pose.orientation.y, zd.pose.pose.orientation.z, zd.pose.pose.orientation.w = [float(v) for v in zq]
        writer.write("/wildboar2/zed/odom", serialize_message(zd), ns)

        # GNSS stream with temporary 3.3s outage in middle and 2 isolated RTK spike outliers
        in_outage = (n_tot // 3 <= idx < n_tot // 3 + 11)
        if not in_outage:
            ant_e = ex + math.cos(eyaw) * lever_xyz[0] - math.sin(eyaw) * lever_xyz[1] + float(rng.normal(0.0, 0.01))
            ant_n = ey + math.sin(eyaw) * lever_xyz[0] + math.cos(eyaw) * lever_xyz[1] + float(rng.normal(0.0, 0.01))
            if idx in (5, n_tot - 4):
                ant_e += 6.0  # isolated outlier spike to test rejection
            lat, lon = enu_to_wgs84((ant_e, ant_n), origin_wgs84)
            is_float = (idx % 12 == 0)
            h_acc_mm = 220 if is_float else 16
            carr = NavPVT.CARRIER_PHASE_FLOAT if is_float else NavPVT.CARRIER_PHASE_FIXED

            fix = NavSatFix()
            fix.header.stamp = ros_stamp(ns)
            fix.header.frame_id = "ublox_rtk_link"
            fix.status.status = NavSatStatus.STATUS_FIX if is_float else NavSatStatus.STATUS_GBAS_FIX
            fix.status.service = 1
            fix.latitude, fix.longitude, fix.altitude = lat, lon, 650.0
            var = (h_acc_mm / 1000.0) ** 2
            fix.position_covariance = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, var * 2.0]
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            writer.write("/wildboar2/fix", serialize_message(fix), ns)

            pvt = NavPVT()
            pvt.i_tow = 20_000 + idx * 300
            pvt.year, pvt.month, pvt.day = 2023, 11, 14
            total_ms = idx * 300
            pvt.hour, pvt.min, pvt.sec = 22, 13 + total_ms // 60_000, (total_ms // 1000) % 60
            pvt.nano = (total_ms % 1000) * 1_000_000
            pvt.valid = NavPVT.VALID_DATE | NavPVT.VALID_TIME | NavPVT.VALID_FULLY_RESOLVED
            pvt.fix_type = NavPVT.FIX_TYPE_3D
            pvt.flags = NavPVT.FLAGS_GNSS_FIX_OK | NavPVT.FLAGS_DIFF_SOLN | carr
            pvt.num_sv = 21
            pvt.lat, pvt.lon = int(round(lat * 1e7)), int(round(lon * 1e7))
            pvt.height, pvt.h_acc, pvt.v_acc = 650_000, h_acc_mm, h_acc_mm * 2
            writer.write("/wildboar2/navpvt", serialize_message(pvt), ns)

            rel = NavRELPOSNED9()
            rel.i_tow = pvt.i_tow
            rel.flags = NavRELPOSNED9.FLAGS_GNSS_FIX_OK | NavRELPOSNED9.FLAGS_REL_POS_VALID | (
                NavRELPOSNED9.FLAGS_CARR_SOLN_FLOAT if is_float else NavRELPOSNED9.FLAGS_CARR_SOLN_FIXED
            )
            writer.write("/wildboar2/navrelposned", serialize_message(rel), ns)

            nst = NavSTATUS()
            nst.i_tow = pvt.i_tow
            nst.gps_fix = NavSTATUS.GPS_3D_FIX
            nst.flags = NavSTATUS.FLAGS_GPS_FIX_OK | NavSTATUS.FLAGS_DIFF_SOLN
            writer.write("/wildboar2/navstatus", serialize_message(nst), ns)

            rtcm = RxmRTCM()
            rtcm.ref_station, rtcm.msg_type = 4, 1077
            writer.write("/wildboar2/rxmrtcm", serialize_message(rtcm), ns)

            hw = MonHW()
            hw.a_status, hw.a_power, hw.flags = MonHW.A_STATUS_OK, MonHW.A_POWER_ON, MonHW.JAMMING_STATE_OK
            writer.write("/wildboar2/monhw", serialize_message(hw), ns)

        writer.write("/wildboar2/zed/rgb/color/rect/camera_info", serialize_message(make_ci(ns)), ns)
        writer.write("/wildboar2/zed/depth/camera_info", serialize_message(make_ci(ns)), ns)

        # Render RGB-D observations from true world robot pose in ENU
        t_enu_bf = np.eye(4, dtype=np.float64)
        t_enu_bf[:3, :3] = Rotation.from_euler("z", eyaw).as_matrix()
        t_enu_bf[:3, 3] = [ex, ey, 0.0]
        t_opt_enu = np.linalg.inv(t_enu_bf @ t_bf_to_opt)
        cam_pts = (wall_arr @ t_opt_enu[:3, :3].T) + t_opt_enu[:3, 3]
        cam_pts = cam_pts[(cam_pts[:, 2] > 0.3) & (cam_pts[:, 2] < 5.5)]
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
                    bgra_img[v_px, u_px] = (20, 120, 230, 255)
        rgb_msg = Image()
        rgb_msg.header.stamp = ros_stamp(ns)
        rgb_msg.header.frame_id = "zed_left_camera_frame_optical"
        rgb_msg.height, rgb_msg.width, rgb_msg.encoding, rgb_msg.step = height, width, "bgra8", width * 4
        rgb_msg.data = bgra_img.tobytes()
        writer.write("/wildboar2/zed/rgb/color/rect/image", serialize_message(rgb_msg), ns)

        depth_msg = Image()
        depth_msg.header.stamp = ros_stamp(ns)
        depth_msg.header.frame_id = "zed_left_camera_frame_optical"
        depth_msg.height, depth_msg.width, depth_msg.encoding, depth_msg.step = height, width, "32FC1", width * 4
        depth_msg.data = depth_img.tobytes()
        writer.write("/wildboar2/zed/depth/depth_registered", serialize_message(depth_msg), ns)

    del writer
    return {
        "origin_wgs84": list(origin_wgs84),
        "true_row_direction_geographic_deg": true_row_dir_deg,
        "true_row_spacing_m": float(np.median(np.diff(wall_offsets_m))),
        "true_wall_count": len(wall_offsets_m),
        "true_lane_count": len(wall_offsets_m) - 1,
        "true_row_length_m": row_span_m,
    }


def evaluate_scenarios(out_root: Path) -> dict[str, Any]:
    out_root = Path(out_root).expanduser().resolve()
    if out_root.exists() and any(out_root.iterdir()):
        raise FileExistsError(f"Refusing to overwrite non-empty output directory: {out_root}")
    out_root.mkdir(parents=True, exist_ok=True)

    base_cfg = json.loads((PROJECT_ROOT / "configs" / "phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
    base_cfg["reconstruction"]["segmentation"] = {
        "mode": "height_band", "height_z_min_m": 0.15, "height_z_max_m": 1.2,
        "depth_min_m": 0.25, "depth_max_m": 6.0, "max_points_per_frame": 2000,
    }
    base_cfg["reconstruction"]["minimum_wall_span_m"] = 2.0
    base_cfg["reconstruction"]["minimum_common_span_m"] = 2.0
    base_cfg["reconstruction"]["minimum_observations_per_wall"] = 5

    scenarios = [
        {
            "name": "synthetic_3walls_33deg_1p45m",
            "origin_wgs84": (40.4280, -3.6910),
            "true_row_dir_deg": 33.0,
            "wall_offsets_m": [-1.45, 0.0, 1.45],
            "row_span_m": 10.0,
            "odom_to_enu_yaw_deg": -52.0,
            "lever_xyz": (0.35, -0.15, 0.25),
            "ekf_yaw_drift_deg": 1.5,
            "wheel_yaw_drift_deg": 11.0,
            "zed_scale": 0.985,
        },
        {
            "name": "synthetic_4walls_112deg_1p90m",
            "origin_wgs84": (41.5820, -4.7140),
            "true_row_dir_deg": 112.0,
            "wall_offsets_m": [-2.85, -0.95, 0.95, 2.85],
            "row_span_m": 11.0,
            "odom_to_enu_yaw_deg": 78.0,
            "lever_xyz": (0.28, 0.18, 0.22),
            "ekf_yaw_drift_deg": 1.2,
            "wheel_yaw_drift_deg": 10.0,
            "zed_scale": 0.990,
        },
    ]

    results: list[dict[str, Any]] = []
    for sc in scenarios:
        sc_dir = out_root / sc["name"]
        sc_dir.mkdir(parents=True, exist_ok=True)
        bag_dir = sc_dir / "synthetic_bag"
        truth = _build_synthetic_bag(
            bag_dir,
            origin_wgs84=sc["origin_wgs84"],
            true_row_dir_deg=sc["true_row_dir_deg"],
            wall_offsets_m=sc["wall_offsets_m"],
            row_span_m=sc["row_span_m"],
            odom_to_enu_yaw_deg=sc["odom_to_enu_yaw_deg"],
            lever_xyz=sc["lever_xyz"],
            wheel_yaw_drift_deg=sc["wheel_yaw_drift_deg"],
            zed_scale=sc["zed_scale"],
            ekf_yaw_drift_deg=sc["ekf_yaw_drift_deg"],
        )
        cfg_path = sc_dir / "config.json"
        cfg_path.write_text(json.dumps(base_cfg, indent=2), encoding="utf-8")
        run_dir = sc_dir / "pipeline_run"
        rc = pipeline_main(["--config", str(cfg_path), "--bag", str(bag_dir), "--out", str(run_dir)])
        manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
        cmp_data = json.loads((run_dir / "odometry" / "odom_reconstruction_comparison.json").read_text(encoding="utf-8"))
        gnss_loc = json.loads((run_dir / "gnss" / "gnss_localization.json").read_text(encoding="utf-8"))
        mission = (
            json.loads((run_dir / "planning" / "mission_candidate.json").read_text(encoding="utf-8"))
            if (run_dir / "planning" / "mission_candidate.json").is_file()
            else None
        )
        results.append({
            "scenario": sc["name"],
            "pipeline_return_code": rc,
            "manifest_status": manifest["status"],
            "gnss_used": manifest["gnss_used"],
            "localization_strategy": manifest["localization_strategy"],
            "truth": truth,
            "gnss_per_source_alignment": gnss_loc["per_source_alignments"],
            "four_way_sources": cmp_data["sources"],
            "gnss_assisted_by_source": cmp_data.get("gnss_assisted_by_source", {}),
            "geographic_mission_waypoints": len(mission.get("waypoints_wgs84", [])) if mission else 0,
            "recovered_geographic_direction_deg": mission.get("row_direction_geographic_deg") if mission else None,
            "run_dir": str(run_dir),
        })

    payload = {
        "classification": "SYNTHETIC_VERIFICATION_NOT_REAL_FIELD_DATA",
        "scenarios": results,
    }
    write_json_new(out_root / "SYNTHETIC_GNSS_EVALUATION.json", payload)

    md_lines = [
        "# GeoZigZag Phase 2 — Synthetic GNSS vs Local Odometry Evaluation",
        "",
        "> **SYNTHETIC VERIFICATION — NOT REAL FIELD DATA.** Real Wildboar 2 GNSS rosbags have not yet been evaluated here.",
        "",
    ]
    for r in results:
        t = r["truth"]
        md_lines.extend([
            f"## {r['scenario']}",
            "",
            f"- **Truth:** bearing=`{t['true_row_direction_geographic_deg']:.1f}°` CW North, spacing=`{t['true_row_spacing_m']:.2f} m`, walls=`{t['true_wall_count']}`, lanes=`{t['true_lane_count']}`, span=`{t['true_row_length_m']:.1f} m`",
            f"- **Pipeline result:** `{r['manifest_status']}`, `gnss_used={r['gnss_used']}`, strategy=`{r['localization_strategy']}`, WGS84 waypoints=`{r['geographic_mission_waypoints']}`, recovered geographic bearing=`{r['recovered_geographic_direction_deg']}`",
            "",
            "| Method | Status | Obs | Walls | Lanes | Row dir (°) | Spacing (m) | Mean RMSE (m) | Common span (m) |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|",
        ])
        for key, label in (
            ("primary_odom", "1. EKF-only (local odom)"),
            ("wheel_odom", "2. Wheel-only (local odom)"),
            ("zed_odom", "3. ZED-only (local odom)"),
            ("gnss_assisted", "4. GNSS-assisted (ENU)"),
        ):
            s = r["four_way_sources"].get(key, {})
            d_txt = f"{s['row_direction_deg']:.2f}" if "row_direction_deg" in s else "-"
            sp_txt = f"{s['row_spacing_m']:.3f}" if "row_spacing_m" in s else "-"
            rm_txt = f"{s['mean_line_rmse_m']:.4f}" if s.get("mean_line_rmse_m") is not None else "-"
            cs_txt = f"{s['common_span_m']:.2f}" if "common_span_m" in s else "-"
            md_lines.append(
                f"| {label} | `{s.get('geometry_status', '-')}` | {s.get('observations', 0)} | "
                f"{s.get('wall_count', '-')} | {s.get('lane_count', '-')} | {d_txt} | {sp_txt} | {rm_txt} | {cs_txt} |"
            )
        md_lines.extend([
            "",
            "| Source + GNSS | Align mode | Rigid RMSE (m) | Final RMSE (m) | Align σ_yaw (°) | ENU Geom | ENU dir (°) | ENU spacing (m) | Mean wall RMSE (m) | Span (m) |",
            "|---|---|---:|---:|---:|---|---:|---:|---:|---:|",
        ])
        for s_key, s_label in (
            ("primary_odom", "EKF + GNSS"),
            ("wheel_odom", "Wheel + GNSS"),
            ("zed_odom", "ZED + GNSS"),
        ):
            al = r["gnss_per_source_alignment"].get(s_key, {})
            eg = r["gnss_assisted_by_source"].get(s_key, {})
            rr_txt = f"{al['rigid_rmse_m']:.4f}" if al.get("rigid_rmse_m") is not None else "-"
            fr_txt = f"{al['final_rmse_m']:.4f}" if al.get("final_rmse_m") is not None else "-"
            yu_txt = f"{al['yaw_uncertainty_deg']:.3f}" if al.get("yaw_uncertainty_deg") is not None else "-"
            ed_txt = f"{eg['row_direction_deg']:.2f}" if "row_direction_deg" in eg else "-"
            esp_txt = f"{eg['row_spacing_m']:.3f}" if "row_spacing_m" in eg else "-"
            erm_txt = f"{eg['mean_line_rmse_m']:.4f}" if eg.get("mean_line_rmse_m") is not None else "-"
            ecs_txt = f"{eg['common_span_m']:.2f}" if "common_span_m" in eg else "-"
            md_lines.append(
                f"| {s_label} | `{al.get('mode', '-')}` | {rr_txt} | {fr_txt} | {yu_txt} | "
                f"`{eg.get('geometry_status', '-')}` | {ed_txt} | {esp_txt} | {erm_txt} | {ecs_txt} |"
            )
        md_lines.append("")

    (out_root / "SYNTHETIC_GNSS_EVALUATION.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    return payload


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out",
        type=Path,
        default=Path.home() / ".local/share/geozigzag/phase2/artifacts/GZP2-P2-GNSS-SYNTHETIC-EVAL/run_001",
    )
    args = parser.parse_args(argv)
    payload = evaluate_scenarios(args.out)
    print(json.dumps({
        "classification": payload["classification"],
        "scenarios": [
            {
                "scenario": s["scenario"],
                "status": s["manifest_status"],
                "gnss_used": s["gnss_used"],
                "strategy": s["localization_strategy"],
                "recovered_geographic_direction_deg": s["recovered_geographic_direction_deg"],
                "geographic_mission_waypoints": s["geographic_mission_waypoints"],
            }
            for s in payload["scenarios"]
        ],
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
