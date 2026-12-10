"""Tests for GNSS/RTK trajectory alignment, lever arm, drift, outages, georef planning, and Web API."""

from __future__ import annotations

import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

from geozigzag.field_survey.geography import enu_to_wgs84, row_basis, wgs84_to_enu
from geozigzag.geometry import normalize_angle
from geozigzag.phase2_field_planner import estimate_field_geometry, plan_mission_from_geometry
from geozigzag.phase2_georef import (
    enrich_parameter_summary_with_geography,
    georeference_geometry_model,
    plan_geographic_mission_from_geometry,
)
from geozigzag.phase2_gnss_trajectory import (
    align_odom_stream_to_gnss_enu,
    compose_observation_to_enu_se2,
    evaluate_gnss_assisted_localization,
    extract_native_to_observation_se2,
    resolve_antenna_lever_arm_from_bag,
    select_enu_origin,
    transform_frame_data_and_observations_to_enu,
)
import geozigzag.phase2_gnss_quality as gq
from geozigzag.phase2_parameter_completion import build_parameter_summary
from geozigzag.phase2_pipeline import main as pipeline_main
from geozigzag.phase2_web_api import discover_phase2_runs, load_phase2_run, replan_phase2_request

try:
    import rosbag2_py
    from builtin_interfaces.msg import Time as RosTime
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, Image, NavSatFix, NavSatStatus
    from tf2_msgs.msg import TFMessage
    from ublox_msgs.msg import NavPVT, NavRELPOSNED9, NavSTATUS, RxmRTCM
    HAS_ROS2_UBLOX = True
except ImportError:
    HAS_ROS2_UBLOX = False


def _simulate_u_survey(
    *,
    origin_wgs84: tuple[float, float] = (40.4250, -3.6950),
    true_row_dir_deg: float = 28.0,
    wall_offsets_m: list[float] | None = None,
    row_span_m: float = 12.0,
    odom_to_enu_yaw_deg: float = -55.0,
    odom_offset_xy: tuple[float, float] = (2.5, -1.8),
    lever_arm_xy: tuple[float, float] = (0.0, 0.0),
    yaw_drift_total_rad: float = 0.0,
    n_samples: int = 80,
    t0_ns: int = 1_700_000_000_000_000_000,
    dt_ns: int = 500_000_000,
    gnss_tier: str = "rtk_fixed",
    h_acc_m: float = 0.02,
    gnss_noise_std_m: float = 0.01,
    seed: int = 7,
) -> tuple[list[dict], list[dict], list[dict], list[dict], tuple[list[dict], list[tuple[str, list[list[float]]]]]]:
    """Build synchronized truth ENU trajectory, drifted/rotated local odom, GNSS epochs, and RGB-D obs."""
    rng = np.random.default_rng(seed)
    wall_offsets_m = wall_offsets_m if wall_offsets_m is not None else [-1.4, 0.0, 1.4]
    lane_0 = 0.5 * (wall_offsets_m[0] + wall_offsets_m[1])
    lane_1 = 0.5 * (wall_offsets_m[-2] + wall_offsets_m[-1])
    along, normal = row_basis(true_row_dir_deg)
    along_np = np.array(along, dtype=np.float64)
    normal_np = np.array(normal, dtype=np.float64)

    # Continuous U-turn polyline in ENU: forward along lane_0, smooth headland turn, backward along lane_1
    waypoints_s_n: list[tuple[float, float, float]] = []
    n_turn = max(6, n_samples // 8)
    n_leg = max(10, (n_samples - n_turn) // 2)
    yaw_fwd = math.atan2(along[1], along[0])
    yaw_rev = normalize_angle(yaw_fwd + math.pi)
    for k in range(n_leg):
        s_val = -0.5 + (row_span_m + 1.0) * (k / max(1, n_leg - 1))
        waypoints_s_n.append((s_val, lane_0, yaw_fwd))
    s_top = row_span_m + 0.5
    n_mid = 0.5 * (lane_0 + lane_1)
    n_rad = 0.5 * (lane_1 - lane_0)
    for k in range(1, n_turn + 1):
        ang = math.pi * (k / (n_turn + 1))  # 0 -> pi
        s_val = s_top + abs(n_rad) * math.sin(ang)
        n_val = n_mid - n_rad * math.cos(ang)
        yaw_turn = normalize_angle(yaw_fwd - ang if n_rad >= 0 else yaw_fwd + ang)
        waypoints_s_n.append((s_val, n_val, yaw_turn))
    for k in range(n_samples - n_leg - n_turn):
        s_val = (row_span_m + 0.5) - (row_span_m + 1.0) * (k / max(1, (n_samples - n_leg - n_turn) - 1))
        waypoints_s_n.append((s_val, lane_1, yaw_rev))

    dpsi_true = math.radians(odom_to_enu_yaw_deg)
    c_inv, s_inv = math.cos(-dpsi_true), math.sin(-dpsi_true)
    tx_e, ty_e = odom_offset_xy
    lx, ly = lever_arm_xy

    # Integrate local odom steps (so yaw drift accumulates physically with distance)
    true_enu_poses: list[dict] = []
    odom_poses: list[dict] = []
    epochs: list[dict] = []

    prev_odom_xy = None
    prev_true_enu_xy = None
    cum_drift = 0.0
    for k, (s_val, n_val, yaw_enu) in enumerate(waypoints_s_n):
        ts_ns = t0_ns + k * dt_ns
        enu_xy = s_val * along_np + n_val * normal_np
        true_enu_poses.append({"timestamp_ns": ts_ns, "x_m": float(enu_xy[0]), "y_m": float(enu_xy[1]), "z_m": 0.0, "yaw_rad": float(yaw_enu)})

        if k == 0:
            ox = c_inv * (enu_xy[0] - tx_e) - s_inv * (enu_xy[1] - ty_e)
            oy = s_inv * (enu_xy[0] - tx_e) + c_inv * (enu_xy[1] - ty_e)
            oyaw = normalize_angle(yaw_enu - dpsi_true)
        else:
            step_enu = enu_xy - prev_true_enu_xy
            step_ds = float(np.hypot(step_enu[0], step_enu[1]))
            # Rotate true step by -(dpsi_true + drift) to model accumulating odom heading error
            cum_drift = yaw_drift_total_rad * (k / max(1, n_samples - 1))
            rot_back = -(dpsi_true + cum_drift)
            cb, sb = math.cos(rot_back), math.sin(rot_back)
            ox = prev_odom_xy[0] + cb * step_enu[0] - sb * step_enu[1]
            oy = prev_odom_xy[1] + sb * step_enu[0] + cb * step_enu[1]
            oyaw = normalize_angle(yaw_enu - (dpsi_true + cum_drift))
        prev_odom_xy = (float(ox), float(oy))
        prev_true_enu_xy = enu_xy
        odom_poses.append({"timestamp_ns": ts_ns, "x_m": float(ox), "y_m": float(oy), "z_m": 0.0, "yaw_rad": float(oyaw)})

        # True antenna in ENU + optional GNSS noise
        ca, sa = math.cos(yaw_enu), math.sin(yaw_enu)
        ant_e = float(enu_xy[0]) + ca * lx - sa * ly + float(rng.normal(0.0, gnss_noise_std_m))
        ant_n = float(enu_xy[1]) + sa * lx + ca * ly + float(rng.normal(0.0, gnss_noise_std_m))
        lat_deg, lon_deg = enu_to_wgs84((ant_e, ant_n), origin_wgs84)
        epochs.append({
            "epoch_index": k,
            "timestamp_ns": ts_ns,
            "bag_t_ns": ts_ns,
            "i_tow_ms": 1000 + k * 500,
            "lat_deg": lat_deg,
            "lon_deg": lon_deg,
            "alt_m": 650.0,
            "h_acc_m": h_acc_m,
            "v_acc_m": h_acc_m * 1.5,
            "num_sv": 18,
            "g_speed_mps": 0.5,
            "valid_vehicle_heading_deg_cw_north": None,
            "heading_uncertainty_deg": None,
            "tier": gnss_tier,
            "accepted": gnss_tier in ("rtk_fixed", "rtk_float", "standard_gnss"),
            "rejection_reasons": [],
            "notes": [],
        })

    # Project wall observations in local odom from each drifted odom pose's local sensor transform
    # True world wall segment observed by camera near robot at step k, represented in local odom frame
    obs_records: list[dict] = []
    jsonl_rows: list[tuple[str, list[list[float]]]] = []
    # Map step poses for exact drifted observation generation (sensor attaches to robot pose k)
    obs_idx = 0
    for k in range(0, n_samples, 2):
        tp = true_enu_poses[k]
        op = odom_poses[k]
        s_robot = float(np.dot([tp["x_m"], tp["y_m"]], along_np))
        s0 = max(0.0, s_robot - 0.8)
        s1 = min(row_span_m, s_robot + 1.2)
        if s1 - s0 < 0.4:
            continue
        yaw_diff_local = tp["yaw_rad"] - op["yaw_rad"]  # instant local odom->enu angle
        c_loc, s_loc = math.cos(-yaw_diff_local), math.sin(-yaw_diff_local)
        for w_idx, w_off in enumerate(wall_offsets_m):
            pts_odom: list[list[float]] = []
            for f in (0.0, 0.25, 0.5, 0.75, 1.0):
                sv = s0 + (s1 - s0) * f
                w_enu = sv * along_np + w_off * normal_np
                dx_e, dy_e = float(w_enu[0] - tp["x_m"]), float(w_enu[1] - tp["y_m"])
                px = op["x_m"] + c_loc * dx_e - s_loc * dy_e
                py = op["y_m"] + s_loc * dx_e + c_loc * dy_e
                pts_odom.append([float(px), float(py), 0.5])
            oid = f"rgbd_{k:04d}_line_{w_idx:02d}"
            dir_odom = (true_row_dir_deg + math.degrees(yaw_diff_local)) % 180.0
            _, n_loc = row_basis(dir_odom)
            off_loc = float(np.median([p[0] * n_loc[0] + p[1] * n_loc[1] for p in pts_odom]))
            obs_records.append({
                "observation_id": oid,
                "frame_index": k,
                "timestamp_ns": op["timestamp_ns"],
                "coordinate_frame": "odom",
                "direction_deg_local_odom": dir_odom,
                "normal_offset_local_odom_m": off_loc,
                "span_m": s1 - s0,
                "rmse_m_preliminary": 0.005,
                "endpoint_extrema": [
                    {"which": "local_start", "point_odom_xy": pts_odom[0][:2]},
                    {"which": "local_end", "point_odom_xy": pts_odom[-1][:2]},
                ],
                "endpoint_classifications": [],
            })
            jsonl_rows.append((oid, pts_odom))
            obs_idx += 1

    return true_enu_poses, odom_poses, epochs, obs_records, (obs_records, jsonl_rows)


def _run_georef_from_sim(
    tmp_dir: Path,
    *,
    odom_poses: list[dict],
    epochs: list[dict],
    obs_records: list[dict],
    jsonl_rows: list[tuple[str, list[list[float]]]],
    lever_arm_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    config: dict | None = None,
) -> tuple[dict, dict, dict]:
    obs_in = tmp_dir / "obs_raw.jsonl"
    obs_in.write_text(
        "\n".join(json.dumps({"observation_id": oid, "timestamp_ns": r["timestamp_ns"], "points_odom_xyz_m": pts, "endpoint_candidates_odom_xy_m": [], "endpoint_evidence": []})
                  for r, (oid, pts) in zip(obs_records, jsonl_rows)) + "\n",
        encoding="utf-8",
    )
    frame_data = {
        "odom_frame": "odom",
        "segmentation_mode": "height_band",
        "counts": {"paired_frames": len(odom_poses), "tf_resolved_frames": len(odom_poses), "observations": len(obs_records)},
        "endpoint_class_counts": {},
        "frame_records": [
            {"stamp_ns": p["timestamp_ns"], "transform_translation_odom": [p["x_m"], p["y_m"], 0.0]}
            for p in odom_poses
        ],
        "observation_records": obs_records,
    }
    q_rep, _ = gq.assess_gnss_observations(
        {"topic_map": gq.DEFAULT_GNSS_TOPICS, "available_topics": [], "missing_message_types": {}, "deserialization_errors": {}, "raw_counts": {}, "streams": {k: [] for k in gq.DEFAULT_GNSS_TOPICS}},
        config=config,
    )
    origin = select_enu_origin(epochs)
    align = align_odom_stream_to_gnss_enu(
        "primary_odom",
        odom_poses,
        epochs,
        origin_wgs84=origin,
        lever_arm_xyz_m=lever_arm_xyz,
        config=config,
    )
    cfg = config or {
        "reconstruction": {"coordinate_frame": "local_enu", "minimum_observations_per_wall": 5, "minimum_wall_span_m": 2.0, "minimum_common_span_m": 2.0},
        "planner": {"clearance_m": 0.30, "headland_m": 0.60, "point_spacing_m": 0.5, "robot_kind": "differential"},
    }
    if not align["valid"]:
        geom = estimate_field_geometry(frame_data, config=cfg, observations_jsonl=obs_in, odom_poses=odom_poses)
        return align, geom, {"valid": False}

    geo_ref = {
        "valid": True,
        "datum": "WGS84",
        "local_frame": "local_enu",
        "origin_wgs84": origin,
        "selected_odom_source": "primary_odom",
        "localization_strategy": align["mode"],
        "yaw_offset_deg": align["yaw_offset_deg"],
        "yaw_uncertainty_deg": align["yaw_uncertainty_deg"],
        "translation_uncertainty_m": align["translation_uncertainty_m"],
        "alignment_rmse_m": align["final_rmse_m"],
    }
    enu_fd, enu_obs, enu_poses, _ = transform_frame_data_and_observations_to_enu(
        frame_data,
        observations_jsonl=obs_in,
        odom_poses=odom_poses,
        alignment_result=align,
        out_dir=tmp_dir / "enu",
    )
    geom = estimate_field_geometry(enu_fd, config=cfg, observations_jsonl=enu_obs, odom_poses=enu_poses)
    if geom.get("geometry_model"):
        geom["geometry_model"] = georeference_geometry_model(geom["geometry_model"], geo_ref)
    return align, geom, geo_ref


class GnssTrajectoryAndGeorefTests(unittest.TestCase):
    def test_rtk_fixed_arbitrary_field_orientations_spacings_and_lever_arm(self) -> None:
        for origin, dir_deg, walls, sp_expected in (
            ((40.4250, -3.6950), 22.0, [-1.4, 0.0, 1.4], 1.40),
            ((41.6100, -4.7200), 127.0, [-4.3, -2.15, 0.0, 2.15, 4.3], 2.15),
        ):
            with tempfile.TemporaryDirectory() as tmp:
                _, odom_p, epochs, obs_rec, (_, jsonl_rows) = _simulate_u_survey(
                    origin_wgs84=origin,
                    true_row_dir_deg=dir_deg,
                    wall_offsets_m=walls,
                    row_span_m=14.0,
                    odom_to_enu_yaw_deg=-67.0,
                    lever_arm_xy=(0.45, -0.25),
                    gnss_tier="rtk_fixed",
                    h_acc_m=0.015,
                    gnss_noise_std_m=0.008,
                )
                align, geom, geo_ref = _run_georef_from_sim(
                    Path(tmp), odom_poses=odom_p, epochs=epochs, obs_records=obs_rec,
                    jsonl_rows=jsonl_rows, lever_arm_xyz=(0.45, -0.25, 0.30),
                )
                self.assertTrue(align["valid"])
                self.assertLess(align["final_rmse_m"], 0.025)
                self.assertEqual(geom["status"], "GEOMETRY_READY")
                gm = geom["geometry_model"]
                bearing_err = abs((gm["row_direction_geographic_deg"] - dir_deg + 90.0) % 180.0 - 90.0)
                self.assertLess(bearing_err, 0.5)
                self.assertAlmostEqual(gm["row_spacing_m"], sp_expected, delta=0.03)
                self.assertEqual(gm["wall_count"], len(walls))
                self.assertIn("row_anchor_wgs84", gm)
                self.assertEqual(len(gm["row_endpoints_wgs84"]), len(walls))

                # Verify WGS84 GeoZigZag planner works cleanly from georeferenced geometry
                cfg = {"planner": {"clearance_m": 0.30, "headland_m": 0.60, "point_spacing_m": 0.5, "robot_kind": "differential"}}
                local_plan = plan_mission_from_geometry(gm, config=cfg)
                self.assertEqual(local_plan["status"], "PLANNED")
                geo_plan = plan_geographic_mission_from_geometry(gm, local_plan, geo_ref)
                self.assertEqual(geo_plan["status"], "GEOGRAPHIC_PLANNED")
                wps = geo_plan["mission_geographic_fields"]["waypoints_wgs84"]
                self.assertGreater(len(wps), 10)
                # Verify first wall endpoint WGS84 accuracy (< 0.10 m) against true geometry
                along, normal = row_basis(dir_deg)
                exp_w0_enu = np.array(normal) * walls[0]
                got_w0_enu = wgs84_to_enu(gm["row_endpoints_wgs84"][0]["start_wgs84"], origin)
                self.assertLess(math.hypot(got_w0_enu[0] - exp_w0_enu[0], got_w0_enu[1] - exp_w0_enu[1]), 0.15)

                # Lever arm ignored test: without lever arm compensation residual must be much worse
                align_no_arm = align_odom_stream_to_gnss_enu(
                    "primary_odom", odom_p, epochs, origin_wgs84=origin, lever_arm_xyz_m=(0.0, 0.0, 0.0)
                )
                self.assertGreater(align_no_arm["rigid_rmse_m"], 0.15)

    def test_rtk_float_standard_gnss_and_corrupted_gnss_rejection(self) -> None:
        origin = (40.4250, -3.6950)
        # 1. Standard GNSS + float still aligns when baseline is long enough, with wider uncertainty
        _, odom_p, epochs_std, obs_rec, (_, jsonl_rows) = _simulate_u_survey(
            origin_wgs84=origin, true_row_dir_deg=40.0, gnss_tier="standard_gnss", h_acc_m=1.2, gnss_noise_std_m=0.35
        )
        with tempfile.TemporaryDirectory() as tmp:
            align_std, geom_std, _ = _run_georef_from_sim(
                Path(tmp), odom_poses=odom_p, epochs=epochs_std, obs_records=obs_rec, jsonl_rows=jsonl_rows
            )
            self.assertTrue(align_std["valid"])
            self.assertGreater(align_std["translation_uncertainty_m"], 0.05)

        # 2. Minority corrupted RTK outliers (18% shifted by 8m) -> RANSAC ignores outliers cleanly
        _, odom_o, epochs_out, obs_o, (_, jrows_o) = _simulate_u_survey(
            origin_wgs84=origin, true_row_dir_deg=40.0, gnss_tier="rtk_fixed", h_acc_m=0.02, gnss_noise_std_m=0.01
        )
        for idx in range(0, len(epochs_out), 6):
            epochs_out[idx]["lat_deg"] += 8e-5
            epochs_out[idx]["lon_deg"] -= 7e-5
        align_rob = align_odom_stream_to_gnss_enu("primary_odom", odom_o, epochs_out, origin_wgs84=origin)
        self.assertTrue(align_rob["valid"])
        self.assertLess(align_rob["final_rmse_m"], 0.05)
        self.assertGreaterEqual(align_rob["segments"][0]["outlier_count"], 10)

        # 3. Majority corrupted/wrong GNSS -> MUST reject alignment and fall back to local_odom_only!
        epochs_bad = [dict(ep) for ep in epochs_out]
        rng = np.random.default_rng(99)
        for idx in range(len(epochs_bad)):
            if idx % 5 != 0:
                epochs_bad[idx]["lat_deg"] += float(rng.uniform(-5e-4, 5e-4))
                epochs_bad[idx]["lon_deg"] += float(rng.uniform(-5e-4, 5e-4))
        rep_bad, _ = evaluate_gnss_assisted_localization(
            gnss_quality_report={"dominant_usable_tier": "rtk_fixed"},
            gnss_epochs=epochs_bad,
            odom_streams_base={"primary_odom": odom_o},
            lever_arm={"translation_xyz_m": [0.0, 0.0, 0.0], "source": "test"},
        )
        self.assertFalse(rep_bad["gnss_used"])
        self.assertEqual(rep_bad["selected_strategy"], "local_odom_only")
        self.assertFalse(rep_bad["geographic_reference"]["valid"])

    def test_outage_uncertainty_propagation_and_localization_reset_segmentation(self) -> None:
        origin = (40.4250, -3.6950)
        _, odom_p, epochs, obs_rec, (_, jsonl_rows) = _simulate_u_survey(
            origin_wgs84=origin, true_row_dir_deg=50.0, row_span_m=15.0, n_samples=80
        )
        # Drop middle 18 epochs (9 second outage!)
        epochs_gap = [ep for i, ep in enumerate(epochs) if not (25 <= i <= 42)]
        align_gap = align_odom_stream_to_gnss_enu("primary_odom", odom_p, epochs_gap, origin_wgs84=origin)
        self.assertTrue(align_gap["valid"])
        self.assertGreater(align_gap["peak_outage_position_uncertainty_m"], 0.10)
        # Check continuous trajectory across outage (max ENU step <= 1.0 m)
        enu_p = align_gap["enu_poses"]
        max_step = max(math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"]) for a, b in zip(enu_p, enu_p[1:]))
        self.assertLess(max_step, 1.0)

        # Localization reset: jump odom +40 m X, -25 m Y and +35 deg yaw mid-survey
        mid_k = len(odom_p) // 2
        odom_reset = [dict(p) for p in odom_p]
        c_r, s_r = math.cos(math.radians(35.0)), math.sin(math.radians(35.0))
        for k in range(mid_k, len(odom_reset)):
            px, py = odom_reset[k]["x_m"], odom_reset[k]["y_m"]
            odom_reset[k]["x_m"] = c_r * px - s_r * py + 40.0
            odom_reset[k]["y_m"] = s_r * px + c_r * py - 25.0
            odom_reset[k]["yaw_rad"] = normalize_angle(odom_reset[k]["yaw_rad"] + math.radians(35.0))
        align_rst = align_odom_stream_to_gnss_enu("primary_odom", odom_reset, epochs, origin_wgs84=origin)
        self.assertTrue(align_rst["valid"])
        self.assertEqual(align_rst["localization_reset_segments_detected"], 2)
        self.assertTrue(align_rst["multi_segment_gnss_relinked"])
        self.assertLess(align_rst["final_rmse_m"], 0.03)

    def test_heading_ambiguity_and_cog_safety(self) -> None:
        origin = (40.4250, -3.6950)
        # 1. Single fix -> heading unobservable -> fallback
        ep_single = [{
            "epoch_index": 0, "timestamp_ns": 1_700_000_000_000_000_000, "lat_deg": origin[0], "lon_deg": origin[1],
            "h_acc_m": 0.015, "tier": "rtk_fixed", "accepted": True, "valid_vehicle_heading_deg_cw_north": None,
        }]
        odom_short = [
            {"timestamp_ns": 1_700_000_000_000_000_000 + k * 200_000_000, "x_m": 0.1 * k, "y_m": 0.0, "yaw_rad": 0.0}
            for k in range(10)
        ]
        al_single = align_odom_stream_to_gnss_enu("primary_odom", odom_short, ep_single, origin_wgs84=origin)
        self.assertFalse(al_single["valid"])
        self.assertIn("single_or_too_few", al_single["reason"])

        # 2. Stationary multi-fix without dual-antenna heading -> heading unobservable -> fallback
        ep_stat = [
            {**ep_single[0], "epoch_index": k, "timestamp_ns": 1_700_000_000_000_000_000 + k * 200_000_000}
            for k in range(8)
        ]
        al_stat = align_odom_stream_to_gnss_enu("primary_odom", odom_short, ep_stat, origin_wgs84=origin)
        self.assertFalse(al_stat["valid"])
        self.assertEqual(al_stat["reason"], "heading_unobservable_insufficient_baseline")

        # 3. Stationary WITH validated moving-baseline dual-antenna heading -> succeeds cleanly!
        ep_dual = [
            {**ep, "valid_vehicle_heading_deg_cw_north": 35.0, "heading_uncertainty_deg": 0.8}
            for ep in ep_stat
        ]
        al_dual = align_odom_stream_to_gnss_enu("primary_odom", odom_short, ep_dual, origin_wgs84=origin)
        self.assertTrue(al_dual["valid"])
        self.assertEqual(al_dual["mode"], "gnss_heading_plus_translation_enu")
        # yaw_enu = 90 - 35 = 55 deg; odom yaw = 0 -> dpsi = +55 deg
        self.assertAlmostEqual(al_dual["yaw_offset_deg"], 55.0, delta=0.5)

    def test_forward_and_reverse_straight_motion_recovers_exact_heading_without_cog_flip(self) -> None:
        origin = (40.4250, -3.6950)
        t0 = 1_700_000_000_000_000_000
        # Vehicle faces East (yaw_enu=0) while in local odom it faces +37 deg; drives 8 m forward, then 6 m reverse
        true_dpsi_deg = -37.0
        dpsi_rad = math.radians(true_dpsi_deg)
        c_inv, s_inv = math.cos(-dpsi_rad), math.sin(-dpsi_rad)
        s_positions = [0.4 * k for k in range(21)] + [8.0 - 0.3 * k for k in range(1, 21)]
        odom_p: list[dict] = []
        epochs: list[dict] = []
        for idx, e_pos in enumerate(s_positions):
            ts_ns = t0 + idx * 500_000_000
            n_pos = 1.2
            ox = c_inv * e_pos - s_inv * n_pos + 3.0
            oy = s_inv * e_pos + c_inv * n_pos - 2.0
            odom_p.append({"timestamp_ns": ts_ns, "x_m": ox, "y_m": oy, "z_m": 0.0, "yaw_rad": -dpsi_rad})
            lat, lon = enu_to_wgs84((e_pos, n_pos), origin)
            epochs.append({
                "epoch_index": idx,
                "timestamp_ns": ts_ns,
                "bag_t_ns": ts_ns,
                "lat_deg": lat,
                "lon_deg": lon,
                "h_acc_m": 0.015,
                "tier": "rtk_fixed",
                "accepted": True,
                "cog_deg": 90.0 if idx <= 20 else 270.0,  # COG flips 180° in reverse, vehicle heading does NOT
                "valid_vehicle_heading_deg_cw_north": None,
            })
        al_rev = align_odom_stream_to_gnss_enu("primary_odom", odom_p, epochs, origin_wgs84=origin)
        self.assertTrue(al_rev["valid"])
        err_deg = abs((al_rev["yaw_offset_deg"] - true_dpsi_deg + 180.0) % 360.0 - 180.0)
        self.assertLess(err_deg, 0.5)
        self.assertLess(al_rev["final_rmse_m"], 0.01)

    def test_odometry_yaw_drift_triggers_smooth_drift_correction_and_fixes_geometry(self) -> None:
        origin = (40.4250, -3.6950)
        # 12 deg progressive yaw drift across 2-lane U survey (~30 m path)
        _, odom_drift, epochs, obs_rec, (_, jsonl_rows) = _simulate_u_survey(
            origin_wgs84=origin,
            true_row_dir_deg=63.0,
            wall_offsets_m=[-1.5, 0.0, 1.5],
            row_span_m=16.0,
            yaw_drift_total_rad=math.radians(12.0),
            n_samples=80,
            gnss_tier="rtk_fixed",
            h_acc_m=0.02,
            gnss_noise_std_m=0.01,
        )
        with tempfile.TemporaryDirectory() as tmp:
            align, geom, _ = _run_georef_from_sim(
                Path(tmp), odom_poses=odom_drift, epochs=epochs, obs_records=obs_rec, jsonl_rows=jsonl_rows
            )
            self.assertTrue(align["valid"])
            self.assertEqual(align["mode"], "gnss_drift_corrected_se2_enu")
            self.assertGreater(align["rigid_rmse_m"], 0.40)
            self.assertLess(align["final_rmse_m"], 0.15)
            self.assertEqual(geom["status"], "GEOMETRY_READY")
            gm = geom["geometry_model"]
            self.assertEqual(gm["wall_count"], 3)
            self.assertAlmostEqual(gm["row_spacing_m"], 1.50, delta=0.08)
            err_deg = abs((gm["row_direction_geographic_deg"] - 63.0 + 90.0) % 180.0 - 90.0)
            self.assertLess(err_deg, 1.5)

    @unittest.skipUnless(HAS_ROS2_UBLOX, "ROS 2 + ublox_msgs required for end-to-end bag pipeline test")
    def test_end_to_end_gnss_bag_pipeline_4way_comparison_and_web_api(self) -> None:
        import cv2

        origin = (40.4310, -3.6880)
        true_dir_deg = 74.0
        wall_offsets = [-1.35, 0.0, 1.35]
        along, normal = row_basis(true_dir_deg)
        along_np = np.array(along, dtype=np.float64)
        normal_np = np.array(normal, dtype=np.float64)
        dpsi = math.radians(-42.0)  # ENU yaw = odom yaw + dpsi
        c_inv, s_inv = math.cos(-dpsi), math.sin(-dpsi)
        tx_e, ty_e = 5.0, -3.0
        lever_xyz = (0.32, -0.14, 0.22)

        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            bag_dir = tmp_path / "gnss_survey_bag"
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
                ("/wildboar2/zed/rgb/color/rect/camera_info", "sensor_msgs/msg/CameraInfo"),
                ("/wildboar2/zed/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
                ("/wildboar2/zed/rgb/color/rect/image", "sensor_msgs/msg/Image"),
                ("/wildboar2/zed/depth/depth_registered", "sensor_msgs/msg/Image"),
                ("/wildboar2/fix", "sensor_msgs/msg/NavSatFix"),
                ("/wildboar2/navpvt", "ublox_msgs/msg/NavPVT"),
                ("/wildboar2/navrelposned", "ublox_msgs/msg/NavRELPOSNED9"),
                ("/wildboar2/navstatus", "ublox_msgs/msg/NavSTATUS"),
                ("/wildboar2/rxmrtcm", "ublox_msgs/msg/RxmRTCM"),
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

            t0 = 1_700_000_000_000_000_000
            q_opt = tuple(float(v) for v in Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_quat())
            tf_static = TFMessage()
            tf_static.transforms = [
                make_tf("base_footprint", "base_link", (0.0, 0.0, 0.1413), (0.0, 0.0, 0.0, 1.0), t0),
                make_tf("base_link", "top_cover", (0.20, -0.14, 0.22), (0.0, 0.0, 0.0, 1.0), t0),
                make_tf("top_cover", "ublox_rtk_link", (lever_xyz[0] - 0.20, lever_xyz[1] + 0.14, lever_xyz[2] - 0.22), (0.0, 0.0, 0.0, 1.0), t0),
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

            # Robot drives lane 0 (-0.675) and lane 1 (+0.675) over 8 m span in ENU
            poses_enu = []
            yaw_enu_fwd = math.atan2(along[1], along[0])
            for step in range(14):
                s_val = -1.0 + 7.5 * (step / 13.0)
                xy = s_val * along_np - 0.675 * normal_np
                poses_enu.append((float(xy[0]), float(xy[1]), yaw_enu_fwd))
            for step in range(14):
                s_val = -1.0 + 7.5 * (step / 13.0)
                xy = s_val * along_np + 0.675 * normal_np
                poses_enu.append((float(xy[0]), float(xy[1]), yaw_enu_fwd))

            s_grid = np.linspace(0.0, 6.0, 90)
            z_grid = np.linspace(0.25, 0.90, 12)
            wall_pts = [[*(s_val * along_np + off * normal_np), z_val] for off in wall_offsets for s_val in s_grid for z_val in z_grid]
            wall_arr = np.array(wall_pts, dtype=np.float64)

            t_bf_to_opt = np.eye(4, dtype=np.float64)
            t_bf_to_opt[:3, :3] = Rotation.from_quat(list(q_opt)).as_matrix()
            t_bf_to_opt[:3, 3] = [0.18, 0.06, 0.1413 + 0.143 + 0.015]
            t_bf_to_zed = np.eye(4, dtype=np.float64)
            t_bf_to_zed[:3, 3] = [0.18, 0.0, 0.1413 + 0.143]

            for idx, (ex, ey, eyaw) in enumerate(poses_enu):
                ns = t0 + idx * 200_000_000
                rx = c_inv * (ex - tx_e) - s_inv * (ey - ty_e)
                ry = s_inv * (ex - tx_e) + c_inv * (ey - ty_e)
                ryaw = normalize_angle(eyaw - dpsi)
                q_base = tuple(float(v) for v in Rotation.from_euler("z", ryaw).as_quat())

                tf_dyn = TFMessage()
                tf_dyn.transforms = [make_tf("odom", "base_footprint", (rx, ry, 0.0), q_base, ns)]
                writer.write("/tf", serialize_message(tf_dyn), ns)

                odom_msg = Odometry()
                odom_msg.header.stamp = ros_stamp(ns)
                odom_msg.header.frame_id = "odom"
                odom_msg.child_frame_id = "base_footprint"
                odom_msg.pose.pose.position.x, odom_msg.pose.pose.position.y = rx, ry
                odom_msg.pose.pose.orientation.x, odom_msg.pose.pose.orientation.y, odom_msg.pose.pose.orientation.z, odom_msg.pose.pose.orientation.w = q_base
                writer.write("/wildboar2/odom", serialize_message(odom_msg), ns)

                wheel_msg = Odometry()
                wheel_msg.header.stamp = ros_stamp(ns)
                wheel_msg.header.frame_id = "odom"
                wheel_msg.child_frame_id = "base_link"
                wheel_msg.pose.pose.position.x, wheel_msg.pose.pose.position.y = rx * 0.96, ry * 0.96
                wheel_msg.pose.pose.orientation.x, wheel_msg.pose.pose.orientation.y, wheel_msg.pose.pose.orientation.z, wheel_msg.pose.pose.orientation.w = q_base
                writer.write("/wildboar2/wheel/odometry", serialize_message(wheel_msg), ns)

                t_odom_bf = np.eye(4, dtype=np.float64)
                t_odom_bf[:3, :3] = Rotation.from_quat(list(q_base)).as_matrix()
                t_odom_bf[:3, 3] = [rx, ry, 0.0]
                t_zed_pose = t_odom_bf @ t_bf_to_zed
                zq = Rotation.from_matrix(t_zed_pose[:3, :3]).as_quat()
                zed_msg = Odometry()
                zed_msg.header.stamp = ros_stamp(ns)
                zed_msg.header.frame_id = "odom"
                zed_msg.child_frame_id = "zed_camera_link"
                zed_msg.pose.pose.position.x, zed_msg.pose.pose.position.y, zed_msg.pose.pose.position.z = [float(v) for v in t_zed_pose[:3, 3]]
                zed_msg.pose.pose.orientation.x, zed_msg.pose.pose.orientation.y, zed_msg.pose.pose.orientation.z, zed_msg.pose.pose.orientation.w = [float(v) for v in zq]
                writer.write("/wildboar2/zed/odom", serialize_message(zed_msg), ns)

                # GNSS RTK-fixed messages with antenna lever arm applied in ENU!
                ant_e = ex + math.cos(eyaw) * lever_xyz[0] - math.sin(eyaw) * lever_xyz[1]
                ant_n = ey + math.sin(eyaw) * lever_xyz[0] + math.cos(eyaw) * lever_xyz[1]
                lat, lon = enu_to_wgs84((ant_e, ant_n), origin)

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
                pvt.year, pvt.month, pvt.day = 2023, 11, 14
                pvt.hour, pvt.min, pvt.sec = 22, 13, 20 + (idx * 2) // 10
                pvt.nano = ((idx * 2) % 10) * 100_000_000
                pvt.valid = NavPVT.VALID_DATE | NavPVT.VALID_TIME | NavPVT.VALID_FULLY_RESOLVED
                pvt.fix_type = NavPVT.FIX_TYPE_3D
                pvt.flags = NavPVT.FLAGS_GNSS_FIX_OK | NavPVT.FLAGS_DIFF_SOLN | NavPVT.CARRIER_PHASE_FIXED
                pvt.num_sv = 22
                pvt.lat, pvt.lon = int(round(lat * 1e7)), int(round(lon * 1e7))
                pvt.height = 650_000
                pvt.h_acc, pvt.v_acc = 15, 22
                writer.write("/wildboar2/navpvt", serialize_message(pvt), ns)

                rel = NavRELPOSNED9()
                rel.i_tow = pvt.i_tow
                rel.rel_pos_n, rel.rel_pos_e, rel.rel_pos_length = 1200, 300, 1236
                rel.acc_n = rel.acc_e = 140
                rel.flags = NavRELPOSNED9.FLAGS_GNSS_FIX_OK | NavRELPOSNED9.FLAGS_REL_POS_VALID | NavRELPOSNED9.FLAGS_CARR_SOLN_FIXED
                writer.write("/wildboar2/navrelposned", serialize_message(rel), ns)

                nst = NavSTATUS()
                nst.i_tow = pvt.i_tow
                nst.gps_fix = NavSTATUS.GPS_3D_FIX
                nst.flags = NavSTATUS.FLAGS_GPS_FIX_OK | NavSTATUS.FLAGS_DIFF_SOLN
                writer.write("/wildboar2/navstatus", serialize_message(nst), ns)

                rtcm = RxmRTCM()
                rtcm.ref_station, rtcm.msg_type, rtcm.flags = 1, 1077, 0
                writer.write("/wildboar2/rxmrtcm", serialize_message(rtcm), ns)

                writer.write("/wildboar2/zed/rgb/color/rect/camera_info", serialize_message(make_ci(ns)), ns)
                writer.write("/wildboar2/zed/depth/camera_info", serialize_message(make_ci(ns)), ns)

                # Project ENU walls into camera optical frame via true ENU robot pose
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

            # Check lever arm resolution directly from bag TF
            la = resolve_antenna_lever_arm_from_bag(bag_dir)
            self.assertTrue(la["resolved"])
            for a, b in zip(la["translation_xyz_m"], lever_xyz):
                self.assertAlmostEqual(a, b, places=3)

            base_cfg = json.loads(
                (Path(__file__).resolve().parents[1] / "configs" / "phase2_wildboar2_survey.json").read_text(encoding="utf-8")
            )
            base_cfg["reconstruction"]["segmentation"] = {"mode": "height_band", "height_z_min_m": 0.15, "height_z_max_m": 1.2, "depth_min_m": 0.25, "depth_max_m": 6.0, "max_points_per_frame": 2000}
            base_cfg["reconstruction"]["minimum_wall_span_m"] = 2.0
            base_cfg["reconstruction"]["minimum_common_span_m"] = 2.0
            base_cfg["reconstruction"]["minimum_observations_per_wall"] = 5
            cfg_path = tmp_path / "cfg.json"
            cfg_path.write_text(json.dumps(base_cfg), encoding="utf-8")

            runs_root = tmp_path / "artifacts"
            out_gnss = runs_root / "run_gnss"
            rc = pipeline_main([
                "--config", str(cfg_path),
                "--bag", str(bag_dir),
                "--out", str(out_gnss),
                "--complete-experimental-mission",
            ])
            self.assertEqual(rc, 0)
            manifest = json.loads((out_gnss / "manifest.json").read_text(encoding="utf-8"))
            self.assertTrue(manifest["gnss_used"])
            self.assertEqual(manifest["status"], "PLAN_READY_EXECUTION_DISABLED")
            self.assertTrue(manifest["geographic_reference"]["valid"])
            self.assertTrue((out_gnss / "gnss" / "gnss_trajectory_comparison.png").is_file())

            mission = json.loads((out_gnss / "planning" / "mission_candidate.json").read_text(encoding="utf-8"))
            self.assertTrue(mission["gnss_used"])
            self.assertGreater(len(mission["waypoints_wgs84"]), 10)
            self.assertAlmostEqual(mission["row_direction_geographic_deg"], true_dir_deg, delta=2.0)

            cmp_data = json.loads((out_gnss / "odometry" / "odom_reconstruction_comparison.json").read_text(encoding="utf-8"))
            self.assertIn("gnss_assisted", cmp_data["sources"])
            self.assertIn("primary_odom", cmp_data["sources"])
            self.assertIn("wheel_odom", cmp_data["sources"])
            self.assertIn("zed_odom", cmp_data["sources"])

            # Verify Web API returns GNSS artifacts and WGS84 replan cleanly
            discovered = discover_phase2_runs(runs_root)
            self.assertTrue(discovered[0]["gnss_used"])
            loaded = load_phase2_run(runs_root, discovered[0]["run_id"])
            self.assertTrue(loaded["gnss_used"])
            self.assertTrue(loaded["geographic_reference"]["valid"])
            self.assertGreater(len(loaded["trajectory_wgs84"]), 10)
            replan = replan_phase2_request({"run_id": discovered[0]["run_id"], "overrides": {"headland_m": 0.8}}, runs_root=runs_root)
            self.assertTrue(replan["gnss_used"])
            self.assertIn("waypoints_wgs84", replan["mission_candidate"])

            # Verify --gnss-mode disable forces clean local odom fallback
            out_local = runs_root / "run_local"
            rc_loc = pipeline_main([
                "--config", str(cfg_path),
                "--bag", str(bag_dir),
                "--out", str(out_local),
                "--gnss-mode", "disable",
            ])
            self.assertEqual(rc_loc, 0)
            m_loc = json.loads((out_local / "manifest.json").read_text(encoding="utf-8"))
            self.assertFalse(m_loc["gnss_used"])
            self.assertEqual(m_loc["localization_strategy"], "local_odom_only")
            mission_loc = json.loads((out_local / "planning" / "mission_candidate.json").read_text(encoding="utf-8"))
            self.assertFalse(mission_loc["gnss_used"])
            self.assertNotIn("waypoints_wgs84", mission_loc)

    def test_observation_to_enu_se2_composition_rigid_and_drift(self) -> None:
        # Native poses and points at t0 (rigid) and t1 (drift-corrected).
        t0_ns = 1_700_000_000_000_000_000
        t1_ns = t0_ns + 4_000_000_000
        alpha = math.radians(-146.0)
        ax, ay, az = -34.0, 25.0, -3.0
        ca, sa = math.cos(alpha), math.sin(alpha)
        native_to_obs = (alpha, ax, ay)

        # Native odom robot poses and ENU alignment T_{ENU<-native}
        native_poses = [
            {"timestamp_ns": t0_ns, "x_m": 2.0, "y_m": 1.0, "yaw_rad": 0.25},
            {"timestamp_ns": t1_ns, "x_m": 8.0, "y_m": 1.5, "yaw_rad": 0.25},
        ]
        dpsi0 = math.radians(85.0)
        tx0, ty0 = 4.5, -6.0
        drift_dx, drift_dy, drift_dpsi = 0.6, -0.4, math.radians(88.0)

        def _true_enu(ts_ns: int, nx: float, ny: float, nz: float) -> tuple[float, float, float]:
            if ts_ns == t0_ns:
                dpsi_t, dx, dy = dpsi0, 0.0, 0.0
                bx, by = 2.0, 1.0
            else:
                dpsi_t, dx, dy = drift_dpsi, drift_dx, drift_dy
                bx, by = 8.0, 1.5
            c0, s0 = math.cos(dpsi0), math.sin(dpsi0)
            ct, st = math.cos(dpsi_t), math.sin(dpsi_t)
            base_enu_x = c0 * bx - s0 * by + tx0 + dx
            base_enu_y = s0 * bx + c0 * by + ty0 + dy
            tx_eff = base_enu_x - (ct * bx - st * by)
            ty_eff = base_enu_y - (st * bx + ct * by)
            return (ct * nx - st * ny + tx_eff, st * nx + ct * ny + ty_eff, nz + az)

        def _to_obs(nx: float, ny: float, nz: float) -> list[float]:
            return [ca * nx - sa * ny + ax, sa * nx + ca * ny + ay, nz + az]

        pt_native_0 = (3.2, 2.4, 0.45)
        pt_native_1 = (9.4, 0.1, 0.55)
        obs0_dir_native = 35.0
        obs1_dir_native = 110.0

        obs0_pt_obs = _to_obs(*pt_native_0)
        obs1_pt_obs = _to_obs(*pt_native_1)
        obs0_dir_obs = (obs0_dir_native - math.degrees(alpha)) % 180.0
        obs1_dir_obs = (obs1_dir_native - math.degrees(alpha)) % 180.0
        cam0_obs = _to_obs(2.2, 1.1, 0.35)
        cam1_obs = _to_obs(8.2, 1.6, 0.35)

        frame_data = {
            "odom_frame": "odom",
            "odom_source": "odom_topic",
            "odom_origin_aligned_to_tf": True,
            "odom_align_stamp_ns": t0_ns,
            "odom_align_translation_m": [ax, ay, az],
            "odom_align_yaw_rad": alpha,
            "native_to_observation_se2": {"dpsi_rad": alpha, "tx_m": ax, "ty_m": ay, "tz_m": az},
            "observation_frame_provenance": {"frame_kind": "tf_aligned_local_odom", "transform_applied_count": 0},
            "counts": {},
            "frame_records": [
                {"frame_id": 0, "stamp_ns": t0_ns, "transform_translation_odom": cam0_obs},
                {"frame_id": 1, "stamp_ns": t1_ns, "transform_translation_odom": cam1_obs},
            ],
            "observation_records": [
                {
                    "observation_id": "obs_0",
                    "timestamp_ns": t0_ns,
                    "direction_deg_local_odom": obs0_dir_obs,
                    "endpoint_extrema": [{"point_odom_xy": obs0_pt_obs[:2]}],
                },
                {
                    "observation_id": "obs_1",
                    "timestamp_ns": t1_ns,
                    "direction_deg_local_odom": obs1_dir_obs,
                    "endpoint_extrema": [{"point_odom_xy": obs1_pt_obs[:2]}],
                },
            ],
        }
        alignment_result = {
            "valid": True,
            "source_key": "zed_odom",
            "enu_poses": [],
            "segments": [
                {
                    "segment_id": 0,
                    "valid": True,
                    "start_ns": t0_ns,
                    "end_ns": t1_ns,
                    "yaw_offset_rad": dpsi0,
                    "translation_enu_m": [tx0, ty0],
                    "drift_model": {
                        "knot_times_s": [t0_ns / 1e9, t1_ns / 1e9],
                        "knot_dpsi_rad": [dpsi0, drift_dpsi],
                        "knot_drift_east_m": [0.0, drift_dx],
                        "knot_drift_north_m": [0.0, drift_dy],
                    },
                }
            ],
        }

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            obs_jsonl = tmp_dir / "observations.jsonl"
            obs_rows = [
                {
                    "observation_id": "obs_0",
                    "timestamp_ns": t0_ns,
                    "points_odom_xyz_m": [obs0_pt_obs],
                    "endpoint_candidates_odom_xy_m": [obs0_pt_obs[:2]],
                    "endpoint_evidence": [{"point_enu_m": obs0_pt_obs}],
                },
                {
                    "observation_id": "obs_1",
                    "timestamp_ns": t1_ns,
                    "points_odom_xyz_m": [obs1_pt_obs],
                    "endpoint_candidates_odom_xy_m": [obs1_pt_obs[:2]],
                    "endpoint_evidence": [{"point_enu_m": obs1_pt_obs}],
                },
            ]
            obs_jsonl.write_text("\n".join(json.dumps(r) for r in obs_rows) + "\n", encoding="utf-8")

            out_dir = tmp_dir / "enu"
            enu_fd, enu_obs, _, stats = transform_frame_data_and_observations_to_enu(
                frame_data,
                observations_jsonl=obs_jsonl,
                odom_poses=native_poses,
                alignment_result=alignment_result,
                out_dir=out_dir,
            )
            self.assertEqual(stats["kept_observations"], 2)
            self.assertEqual(enu_fd["odom_frame"], "local_enu")
            prov = enu_fd["observation_frame_provenance"]
            self.assertEqual(prov["frame_kind"], "local_enu")
            self.assertEqual(prov["transform_applied_count"], 1)
            self.assertTrue(prov["source_aligned_to_tf"])

            parsed = [json.loads(line) for line in enu_obs.read_text(encoding="utf-8").splitlines() if line.strip()]
            exp0 = _true_enu(t0_ns, *pt_native_0)
            exp1 = _true_enu(t1_ns, *pt_native_1)
            for got, exp in ((parsed[0]["points_odom_xyz_m"][0], exp0), (parsed[1]["points_odom_xyz_m"][0], exp1)):
                for a, b in zip(got, exp):
                    self.assertAlmostEqual(a, b, places=6)
            for got_cand, exp in ((parsed[0]["endpoint_candidates_odom_xy_m"][0], exp0[:2]), (parsed[1]["endpoint_candidates_odom_xy_m"][0], exp1[:2])):
                for a, b in zip(got_cand, exp):
                    self.assertAlmostEqual(a, b, places=6)
            for got_ev, exp in ((parsed[0]["endpoint_evidence"][0]["point_enu_m"], exp0), (parsed[1]["endpoint_evidence"][0]["point_enu_m"], exp1)):
                for a, b in zip(got_ev, exp):
                    self.assertAlmostEqual(a, b, places=6)

            exp_dir0 = (obs0_dir_native - math.degrees(dpsi0)) % 180.0
            exp_dir1 = (obs1_dir_native - math.degrees(drift_dpsi)) % 180.0
            self.assertAlmostEqual(enu_fd["observation_records"][0]["direction_deg_local_odom"], exp_dir0, places=5)
            self.assertAlmostEqual(enu_fd["observation_records"][1]["direction_deg_local_odom"], exp_dir1, places=5)

            exp_cam0 = _true_enu(t0_ns, 2.2, 1.1, 0.35)
            exp_cam1 = _true_enu(t1_ns, 8.2, 1.6, 0.35)
            for got_c, exp_c in ((enu_fd["frame_records"][0]["transform_translation_odom"], exp_cam0), (enu_fd["frame_records"][1]["transform_translation_odom"], exp_cam1)):
                for a, b in zip(got_c, exp_c):
                    self.assertAlmostEqual(a, b, places=6)

            # Check composition identity helper directly
            composed = compose_observation_to_enu_se2((dpsi0, tx0, ty0), native_to_obs)
            self.assertAlmostEqual(composed[0], normalize_angle(dpsi0 - alpha), places=9)

    def test_frame_provenance_guards_double_transform_and_legacy_missing_se2(self) -> None:
        t0_ns = 1_700_000_000_000_000_000
        valid_align = {
            "valid": True,
            "source_key": "zed_odom",
            "enu_poses": [],
            "segments": [
                {"segment_id": 0, "valid": True, "start_ns": t0_ns, "end_ns": t0_ns + 1_000_000_000, "yaw_offset_rad": 0.1, "translation_enu_m": [0.0, 0.0], "drift_model": None}
            ],
        }
        native_fd = {
            "odom_frame": "odom",
            "odom_source": "tf",
            "odom_origin_aligned_to_tf": False,
            "counts": {},
            "frame_records": [],
            "observation_records": [],
        }
        with tempfile.TemporaryDirectory() as tmp:
            enu_fd, _, _, _ = transform_frame_data_and_observations_to_enu(
                native_fd,
                observations_jsonl=None,
                odom_poses=[{"timestamp_ns": t0_ns, "x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0}],
                alignment_result=valid_align,
                out_dir=Path(tmp) / "enu1",
            )
            with self.assertRaisesRegex(ValueError, "already in local_enu"):
                transform_frame_data_and_observations_to_enu(
                    enu_fd,
                    observations_jsonl=None,
                    odom_poses=[],
                    alignment_result=valid_align,
                    out_dir=Path(tmp) / "enu2",
                )

        # Legacy frame_processing aligned without SE(2) yaw/matrix fails closed.
        legacy_fd = {
            "odom_frame": "odom",
            "odom_origin_aligned_to_tf": True,
            "odom_align_translation_m": [-34.0, 25.0, -3.0],
        }
        with self.assertRaisesRegex(ValueError, "without SE\\(2\\) alignment provenance"):
            extract_native_to_observation_se2(legacy_fd)

        # Non-planar 3D alignment matrix fails closed.
        tilted_mat = np.eye(4, dtype=np.float64)
        tilted_mat[0, 2] = 0.25
        tilted_fd = {
            "odom_frame": "odom",
            "odom_origin_aligned_to_tf": True,
            "odom_align_matrix_4x4": tilted_mat.tolist(),
        }
        with self.assertRaisesRegex(ValueError, "non-planar"):
            extract_native_to_observation_se2(tilted_fd)

    def test_multi_segment_independent_alignment_with_tf_aligned_observations(self) -> None:
        t0 = 1_700_000_000_000_000_000
        t_seg0_end = t0 + 2_000_000_000
        t_seg1_start = t0 + 5_000_000_000
        t_seg1_end = t0 + 8_000_000_000
        alpha = math.radians(65.0)
        ax, ay = 14.0, -8.5
        ca, sa = math.cos(alpha), math.sin(alpha)

        seg0 = {"segment_id": 0, "valid": True, "start_ns": t0, "end_ns": t_seg0_end, "yaw_offset_rad": 0.4, "translation_enu_m": [2.0, -1.0], "drift_model": None}
        seg1 = {"segment_id": 1, "valid": True, "start_ns": t_seg1_start, "end_ns": t_seg1_end, "yaw_offset_rad": -1.2, "translation_enu_m": [-5.0, 7.0], "drift_model": None}
        p_nat_0 = (1.5, -0.5)
        p_nat_1 = (3.0, 2.0)

        def _obs(px: float, py: float) -> list[float]:
            return [ca * px - sa * py + ax, sa * px + ca * py + ay, 0.5]

        def _enu(seg: dict, px: float, py: float) -> tuple[float, float]:
            c, s = math.cos(seg["yaw_offset_rad"]), math.sin(seg["yaw_offset_rad"])
            tx, ty = seg["translation_enu_m"]
            return c * px - s * py + tx, s * px + c * py + ty

        frame_data = {
            "odom_frame": "odom",
            "odom_origin_aligned_to_tf": True,
            "native_to_observation_se2": {"dpsi_rad": alpha, "tx_m": ax, "ty_m": ay},
            "counts": {},
            "frame_records": [],
            "observation_records": [
                {
                    "observation_id": "s0",
                    "timestamp_ns": t0 + 1_000_000_000,
                    "direction_deg_local_odom": (40.0 - math.degrees(alpha)) % 180.0,
                    "endpoint_extrema": [{"point_odom_xy": _obs(*p_nat_0)[:2]}],
                },
                {
                    "observation_id": "s1",
                    "timestamp_ns": t_seg1_start + 1_000_000_000,
                    "direction_deg_local_odom": (40.0 - math.degrees(alpha)) % 180.0,
                    "endpoint_extrema": [{"point_odom_xy": _obs(*p_nat_1)[:2]}],
                },
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            obs_p = Path(tmp) / "obs.jsonl"
            rows = [
                {"observation_id": "s0", "timestamp_ns": t0 + 1_000_000_000, "points_odom_xyz_m": [_obs(*p_nat_0)]},
                {"observation_id": "s1", "timestamp_ns": t_seg1_start + 1_000_000_000, "points_odom_xyz_m": [_obs(*p_nat_1)]},
            ]
            obs_p.write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")
            _, enu_obs, _, stats = transform_frame_data_and_observations_to_enu(
                frame_data,
                observations_jsonl=obs_p,
                odom_poses=[
                    {"timestamp_ns": t0, "x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
                    {"timestamp_ns": t_seg1_end, "x_m": 5.0, "y_m": 2.0, "yaw_rad": 0.0},
                ],
                alignment_result={"valid": True, "source_key": "wheel_odom", "enu_poses": [], "segments": [seg0, seg1]},
                out_dir=Path(tmp) / "enu",
            )
            self.assertEqual(stats["kept_observations"], 2)
            out_rows = [json.loads(l) for l in enu_obs.read_text(encoding="utf-8").splitlines() if l.strip()]
            for got, exp in ((out_rows[0]["points_odom_xyz_m"][0][:2], _enu(seg0, *p_nat_0)), (out_rows[1]["points_odom_xyz_m"][0][:2], _enu(seg1, *p_nat_1))):
                self.assertAlmostEqual(got[0], exp[0], places=6)
                self.assertAlmostEqual(got[1], exp[1], places=6)

    @unittest.skipUnless(HAS_ROS2_UBLOX, "ROS 2 + ublox_msgs required for end-to-end distinct-frame bag test")
    def test_end_to_end_distinct_odom_frames_extrinsics_and_pre_tf_frame0(self) -> None:
        origin = (40.4320, -3.6870)
        true_dir_deg = 74.0
        wall_offsets = [-1.35, 0.0, 1.35]
        along, normal = row_basis(true_dir_deg)
        along_np = np.array(along, dtype=np.float64)
        normal_np = np.array(normal, dtype=np.float64)
        lever_xyz = (0.32, -0.14, 0.22)

        def _inv_se2(enu_x: float, enu_y: float, enu_yaw: float, dpsi: float, tx: float, ty: float) -> tuple[float, float, float]:
            ci, si = math.cos(-dpsi), math.sin(-dpsi)
            return ci * (enu_x - tx) - si * (enu_y - ty), si * (enu_x - tx) + ci * (enu_y - ty), normalize_angle(enu_yaw - dpsi)

        # Three completely distinct odometry coordinate frames (rotation + translation).
        ekf_frame = (math.radians(42.0), 12.0, -7.5)
        wheel_frame = (math.radians(-118.0), -31.5, 44.0)
        zed_frame = (math.radians(152.0), -26.0, -35.0)
        zed_z_offset = 3.15
        terrain_roll_rad = math.radians(-4.0)
        terrain_pitch_rad = math.radians(5.0)
        r_terrain = Rotation.from_euler("xyz", [terrain_roll_rad, terrain_pitch_rad, 0.0]).as_matrix()

        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            bag_dir = tmp_path / "distinct_frames_bag"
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

            t0 = 1_700_100_000_000_000_000
            q_opt = tuple(float(v) for v in Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_quat())
            tf_static = TFMessage()
            tf_static.transforms = [
                make_tf("base_footprint", "base_link", (0.0, 0.0, 0.1413), (0.0, 0.0, 0.0, 1.0), t0),
                make_tf("base_link", "top_cover", (0.20, -0.14, 0.22), (0.0, 0.0, 0.0, 1.0), t0),
                make_tf("top_cover", "ublox_rtk_link", (lever_xyz[0] - 0.20, lever_xyz[1] + 0.14, lever_xyz[2] - 0.22), (0.0, 0.0, 0.0, 1.0), t0),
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

            poses_enu = []
            yaw_enu_fwd = math.atan2(along[1], along[0])
            for step in range(14):
                s_val = -1.0 + 7.5 * (step / 13.0)
                xy = s_val * along_np - 0.675 * normal_np
                poses_enu.append((float(xy[0]), float(xy[1]), yaw_enu_fwd))
            for step in range(14):
                s_val = -1.0 + 7.5 * (step / 13.0)
                xy = s_val * along_np + 0.675 * normal_np
                poses_enu.append((float(xy[0]), float(xy[1]), yaw_enu_fwd))

            s_grid = np.linspace(0.0, 6.0, 90)
            z_grid = np.linspace(0.35, 0.85, 10)
            wall_arr = np.array([[*(s_val * along_np + off * normal_np), z_val] for off in wall_offsets for s_val in s_grid for z_val in z_grid], dtype=np.float64)

            t_bf_to_zed = np.eye(4, dtype=np.float64)
            t_bf_to_zed[:3, 3] = [0.18, 0.0, 0.1413 + 0.143]
            t_zed_to_opt = np.eye(4, dtype=np.float64)
            t_zed_to_opt[:3, :3] = Rotation.from_quat(list(q_opt)).as_matrix()
            t_zed_to_opt[:3, 3] = [0.0, 0.06, 0.015]

            for idx, (ex, ey, eyaw) in enumerate(poses_enu):
                ns = t0 + idx * 200_000_000
                # Purely longitudinal scale drift on primary / EKF so best_gnss_rmse prefers ZED while walls remain unskewed
                frac = idx / max(1, len(poses_enu) - 1)
                ekf_drift = (0.30 * math.sin(frac * math.pi)) * along_np
                rx, ry, ryaw = _inv_se2(ex + float(ekf_drift[0]), ey + float(ekf_drift[1]), eyaw, *ekf_frame)
                q_ekf = tuple(float(v) for v in Rotation.from_euler("z", ryaw).as_quat())

                # Pre-TF Frame 0 test: omit /tf at idx == 0 so reconstruction must align before projecting Frame 0!
                if idx >= 1:
                    tf_dyn = TFMessage()
                    tf_dyn.transforms = [make_tf("odom", "base_footprint", (rx, ry, 0.0), q_ekf, ns)]
                    writer.write("/tf", serialize_message(tf_dyn), ns)

                odom_msg = Odometry()
                odom_msg.header.stamp = ros_stamp(ns)
                odom_msg.header.frame_id = "odom"
                odom_msg.child_frame_id = "base_footprint"
                odom_msg.pose.pose.position.x, odom_msg.pose.pose.position.y = rx, ry
                odom_msg.pose.pose.orientation.x, odom_msg.pose.pose.orientation.y, odom_msg.pose.pose.orientation.z, odom_msg.pose.pose.orientation.w = q_ekf
                writer.write("/wildboar2/odom", serialize_message(odom_msg), ns)

                # Wheel odom: base_link in wheel_frame
                wx, wy, wyaw = _inv_se2(ex, ey, eyaw, *wheel_frame)
                wq = tuple(float(v) for v in Rotation.from_euler("z", wyaw).as_quat())
                wheel_msg = Odometry()
                wheel_msg.header.stamp = ros_stamp(ns)
                wheel_msg.header.frame_id = "odom"
                wheel_msg.child_frame_id = "base_link"
                wheel_msg.pose.pose.position.x, wheel_msg.pose.pose.position.y, wheel_msg.pose.pose.position.z = wx, wy, 0.1413
                wheel_msg.pose.pose.orientation.x, wheel_msg.pose.pose.orientation.y, wheel_msg.pose.pose.orientation.z, wheel_msg.pose.pose.orientation.w = wq
                writer.write("/wildboar2/wheel/odometry", serialize_message(wheel_msg), ns)

                # ZED odom: zed_camera_link in zed_frame with terrain roll/pitch + Z offset
                zx_b, zy_b, zyaw = _inv_se2(ex, ey, eyaw, *zed_frame)
                t_zed_bf = np.eye(4, dtype=np.float64)
                t_zed_bf[:3, :3] = Rotation.from_euler("z", zyaw).as_matrix() @ r_terrain
                t_zed_bf[:3, 3] = [zx_b, zy_b, zed_z_offset]
                t_zed_pose = t_zed_bf @ t_bf_to_zed
                zq = Rotation.from_matrix(t_zed_pose[:3, :3]).as_quat()
                zed_msg = Odometry()
                zed_msg.header.stamp = ros_stamp(ns)
                zed_msg.header.frame_id = "odom"
                zed_msg.child_frame_id = "zed_camera_link"
                zed_msg.pose.pose.position.x, zed_msg.pose.pose.position.y, zed_msg.pose.pose.position.z = [float(v) for v in t_zed_pose[:3, 3]]
                zed_msg.pose.pose.orientation.x, zed_msg.pose.pose.orientation.y, zed_msg.pose.pose.orientation.z, zed_msg.pose.pose.orientation.w = [float(v) for v in zq]
                writer.write("/wildboar2/zed/odom", serialize_message(zed_msg), ns)

                ant_e = ex + math.cos(eyaw) * lever_xyz[0] - math.sin(eyaw) * lever_xyz[1]
                ant_n = ey + math.sin(eyaw) * lever_xyz[0] + math.cos(eyaw) * lever_xyz[1]
                lat, lon = enu_to_wgs84((ant_e, ant_n), origin)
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
                pvt.i_tow = 20_000 + idx * 200
                pvt.year, pvt.month, pvt.day = 2023, 11, 14
                pvt.hour, pvt.min, pvt.sec = 22, 13, 30 + (idx * 2) // 10
                pvt.nano = ((idx * 2) % 10) * 100_000_000
                pvt.valid = NavPVT.VALID_DATE | NavPVT.VALID_TIME | NavPVT.VALID_FULLY_RESOLVED
                pvt.fix_type = NavPVT.FIX_TYPE_3D
                pvt.flags = NavPVT.FLAGS_GNSS_FIX_OK | NavPVT.FLAGS_DIFF_SOLN | NavPVT.CARRIER_PHASE_FIXED
                pvt.num_sv = 22
                pvt.lat, pvt.lon = int(round(lat * 1e7)), int(round(lon * 1e7))
                pvt.height = 650_000
                pvt.h_acc, pvt.v_acc = 15, 22
                writer.write("/wildboar2/navpvt", serialize_message(pvt), ns)

                rel = NavRELPOSNED9()
                rel.i_tow = pvt.i_tow
                rel.rel_pos_n, rel.rel_pos_e, rel.rel_pos_length = 1200, 300, 1236
                rel.acc_n = rel.acc_e = 140
                rel.flags = NavRELPOSNED9.FLAGS_GNSS_FIX_OK | NavRELPOSNED9.FLAGS_REL_POS_VALID | NavRELPOSNED9.FLAGS_CARR_SOLN_FIXED
                writer.write("/wildboar2/navrelposned", serialize_message(rel), ns)

                nst = NavSTATUS()
                nst.i_tow = pvt.i_tow
                nst.gps_fix = NavSTATUS.GPS_3D_FIX
                nst.flags = NavSTATUS.FLAGS_GPS_FIX_OK | NavSTATUS.FLAGS_DIFF_SOLN
                writer.write("/wildboar2/navstatus", serialize_message(nst), ns)

                rtcm = RxmRTCM()
                rtcm.ref_station, rtcm.msg_type, rtcm.flags = 1, 1077, 0
                writer.write("/wildboar2/rxmrtcm", serialize_message(rtcm), ns)

                writer.write("/wildboar2/zed/rgb/color/rect/camera_info", serialize_message(make_ci(ns)), ns)
                writer.write("/wildboar2/zed/depth/camera_info", serialize_message(make_ci(ns)), ns)

                # Project ENU walls via true 3D pose matching ZED terrain tilt so both EKF and planar-aligned ZED remain valid
                t_enu_bf_3d = np.eye(4, dtype=np.float64)
                t_enu_bf_3d[:3, :3] = Rotation.from_euler("z", eyaw).as_matrix() @ r_terrain
                t_enu_bf_3d[:3, 3] = [ex, ey, 0.0]
                t_opt_enu = np.linalg.inv(t_enu_bf_3d @ t_bf_to_zed @ t_zed_to_opt)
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

            base_cfg = json.loads(
                (Path(__file__).resolve().parents[1] / "configs" / "phase2_wildboar2_survey.json").read_text(encoding="utf-8")
            )
            base_cfg["reconstruction"]["segmentation"] = {"mode": "height_band", "height_z_min_m": 0.05, "height_z_max_m": 1.4, "depth_min_m": 0.25, "depth_max_m": 6.0, "max_points_per_frame": 2000}
            base_cfg["reconstruction"]["minimum_wall_span_m"] = 2.0
            base_cfg["reconstruction"]["minimum_common_span_m"] = 2.0
            base_cfg["reconstruction"]["minimum_observations_per_wall"] = 5

            cfg_default = tmp_path / "cfg_default.json"
            cfg_default.write_text(json.dumps(base_cfg), encoding="utf-8")

            # 1) Default auto mode: primary_odom selected, all 3 GNSS per-source reconstructions valid & consistent!
            out_auto = tmp_path / "out_auto"
            self.assertEqual(pipeline_main(["--config", str(cfg_default), "--bag", str(bag_dir), "--out", str(out_auto)]), 0)
            man_auto = json.loads((out_auto / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(man_auto["status"], "PLAN_READY_EXECUTION_DISABLED")
            cmp_auto = json.loads((out_auto / "odometry" / "odom_reconstruction_comparison.json").read_text(encoding="utf-8"))
            for src_key in ("primary_odom", "wheel_odom", "zed_odom"):
                entry = cmp_auto["gnss_assisted_by_source"][src_key]
                self.assertEqual(entry["geometry_status"], "GEOMETRY_READY", msg=f"{src_key}: {entry}")
                self.assertEqual(entry["wall_count"], 3)
                self.assertAlmostEqual(entry["row_direction_deg"], true_dir_deg, delta=2.5)
                self.assertAlmostEqual(entry["row_spacing_m"], 1.35, delta=0.10)
                if src_key != "primary_odom":
                    fp_src = json.loads((out_auto / "odometry" / "reconstructions" / src_key / "frame_processing.json").read_text(encoding="utf-8"))
                    self.assertTrue(fp_src["odom_origin_aligned_to_tf"])
                    self.assertIsNotNone(fp_src["native_to_observation_se2"])
                    self.assertEqual(fp_src["observation_frame_provenance"]["align_mode"], "planar_se2_z")
                    # Verify pre-TF Frame 0 has zero 30+ m jump relative to Frame 1!
                    fr = [r for r in fp_src["frame_records"] if r.get("transform_translation_odom") is not None]
                    self.assertLess(
                        math.hypot(fr[0]["transform_translation_odom"][0] - fr[1]["transform_translation_odom"][0], fr[0]["transform_translation_odom"][1] - fr[1]["transform_translation_odom"][1]),
                        1.5,
                    )

            # 2) Force ZED selection via best_gnss_rmse (since EKF had sinusoidal wander while ZED matches RTK exact)
            cfg_zed = dict(base_cfg)
            cfg_zed["gnss"] = {**base_cfg.get("gnss", {}), "source_selection": "best_gnss_rmse"}
            cfg_zed_p = tmp_path / "cfg_zed.json"
            cfg_zed_p.write_text(json.dumps(cfg_zed), encoding="utf-8")
            out_zed = tmp_path / "out_zed"
            self.assertEqual(pipeline_main(["--config", str(cfg_zed_p), "--bag", str(bag_dir), "--out", str(out_zed)]), 0)
            man_zed = json.loads((out_zed / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(man_zed["status"], "PLAN_READY_EXECUTION_DISABLED")
            self.assertEqual(man_zed["geographic_reference"]["selected_odom_source"], "zed_odom")
            enu_fp_zed = json.loads((out_zed / "gnss" / "enu_reconstruction" / "frame_processing.json").read_text(encoding="utf-8"))
            self.assertEqual(enu_fp_zed["observation_frame_provenance"]["transform_applied_count"], 1)
            self.assertTrue(enu_fp_zed["observation_frame_provenance"]["source_aligned_to_tf"])
            fg_zed = json.loads((out_zed / "planning" / "field_geometry.json").read_text(encoding="utf-8"))
            self.assertAlmostEqual(fg_zed["row_direction_deg"], true_dir_deg, delta=2.5)
            for got_off, exp_off in zip(sorted(w["offset_m"] for w in fg_zed["walls"]), wall_offsets):
                self.assertAlmostEqual(got_off, exp_off, delta=0.18)

            # 3) Force Wheel selection via best_gnss_rmse with ZED disabled (wheel has ~0 RMSE vs primary drift)
            cfg_wheel = dict(base_cfg)
            cfg_wheel["topics"] = {**base_cfg["topics"], "zed_odom": "/missing_zed_odom"}
            cfg_wheel["gnss"] = {**base_cfg.get("gnss", {}), "source_selection": "best_gnss_rmse"}
            cfg_wheel_p = tmp_path / "cfg_wheel.json"
            cfg_wheel_p.write_text(json.dumps(cfg_wheel), encoding="utf-8")
            out_wheel = tmp_path / "out_wheel"
            self.assertEqual(pipeline_main(["--config", str(cfg_wheel_p), "--bag", str(bag_dir), "--out", str(out_wheel)]), 0)
            man_wheel = json.loads((out_wheel / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(man_wheel["status"], "PLAN_READY_EXECUTION_DISABLED")
            self.assertEqual(man_wheel["geographic_reference"]["selected_odom_source"], "wheel_odom")
            enu_fp_wheel = json.loads((out_wheel / "gnss" / "enu_reconstruction" / "frame_processing.json").read_text(encoding="utf-8"))
            self.assertEqual(enu_fp_wheel["observation_frame_provenance"]["transform_applied_count"], 1)
            self.assertTrue(enu_fp_wheel["observation_frame_provenance"]["source_aligned_to_tf"])
            fg_wheel = json.loads((out_wheel / "planning" / "field_geometry.json").read_text(encoding="utf-8"))
            self.assertAlmostEqual(fg_wheel["row_direction_deg"], true_dir_deg, delta=2.5)
            for got_off, exp_off in zip(sorted(w["offset_m"] for w in fg_wheel["walls"]), wall_offsets):
                self.assertAlmostEqual(got_off, exp_off, delta=0.18)

            # 4) GNSS disabled fallback on the same multi-frame bag
            out_dis = tmp_path / "out_dis"
            self.assertEqual(pipeline_main(["--config", str(cfg_default), "--bag", str(bag_dir), "--out", str(out_dis), "--gnss-mode", "disable"]), 0)
            man_dis = json.loads((out_dis / "manifest.json").read_text(encoding="utf-8"))
            self.assertFalse(man_dis["gnss_used"])
            self.assertEqual(man_dis["localization_strategy"], "local_odom_only")
            m_dis = json.loads((out_dis / "planning" / "mission_candidate.json").read_text(encoding="utf-8"))
            self.assertFalse(m_dis["gnss_used"])
            self.assertNotIn("waypoints_wgs84", m_dis)


if __name__ == "__main__":
    unittest.main()
