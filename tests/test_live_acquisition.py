"""Unit and integration tests for experimental live guided field acquisition."""

from __future__ import annotations

from functools import partial
from http.server import ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
from types import SimpleNamespace
import urllib.error
import urllib.request

import pytest

from geozigzag.live_acquisition import (
    LiveAcquisitionEngine,
    LiveAcquisitionManager,
    _fit_live_enu_alignment,
    _transform_xy_to_wgs84,
    resolve_live_topic_profile,
)
from geozigzag.live_diagnostics import LiveDiagnosticsTracker
from geozigzag.live_guidance import OrientationGuidanceState, evaluate_live_guidance
from geozigzag.live_pose_interface import (
    OdomTopicPoseProvider,
    Phase28WheelImuBridge,
    PlanarPoseStreamProvider,
    StaticExtrinsicCache,
    TfPoseProvider,
)
from geozigzag.phase2_field_planner import estimate_field_geometry
from geozigzag.web_server import SemanticRequestHandler


def _tf_item(parent: str, child: str, sec: int, nsec: int, xyz=(0.0, 0.0, 0.0), yaw: float = 0.0):
    half = yaw / 2.0
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=parent, stamp=SimpleNamespace(sec=sec, nanosec=nsec)),
        child_frame_id=child,
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)),
        ),
    )


def _odom_msg(sec: int, nsec: int, x: float, y: float, yaw: float, vx: float = 0.4, frame_id: str = "odom"):
    import numpy as np

    half = yaw / 2.0
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame_id, stamp=SimpleNamespace(sec=sec, nanosec=nsec)),
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=y, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)),
            ),
            covariance=np.zeros(36, dtype=np.float64),
        ),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=vx, y=0.0, z=0.0))),
    )


def _imu_msg(sec: int, nsec: int, yaw: float, gz: float = 0.0):
    half = yaw / 2.0
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="imu_link", stamp=SimpleNamespace(sec=sec, nanosec=nsec)),
        orientation_covariance=[0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01],
        orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)),
        angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=gz),
    )


def test_static_extrinsic_cache_and_zed_dynamic_policy():
    cache = StaticExtrinsicCache()
    cache.add_tf_message(
        SimpleNamespace(
            transforms=[
                _tf_item("base_link", "zed_camera_center", 10, 0, xyz=(0.2, 0.0, 0.4)),
                # Static ZED offset (-0.005) conflicting with later dynamic offset (-0.010)
                _tf_item("zed_camera_center", "zed_left_camera_frame", 10, 0, xyz=(-0.005, 0.06, 0.0)),
                _tf_item("zed_left_camera_frame", "zed_left_camera_optical_frame", 10, 0, yaw=0.0),
            ]
        ),
        is_static=True,
        receive_ns=10_000_000_000,
    )
    # Dynamic update arrives on ZED left edge
    cache.add_tf_message(
        SimpleNamespace(
            transforms=[_tf_item("zed_camera_center", "zed_left_camera_frame", 11, 0, xyz=(-0.010, 0.06, 0.0))]
        ),
        is_static=False,
        receive_ns=11_000_000_000,
    )
    assert "zed_camera_center->zed_left_camera_frame" in cache.dynamic_conflicts()

    mat_dyn = cache.lookup(
        "base_link",
        "zed_left_camera_optical_frame",
        stamp_ns=11_050_000_000,
        receive_cutoff_ns=11_100_000_000,
    )
    assert mat_dyn is not None
    assert mat_dyn[0, 3] == pytest.approx(0.19, abs=1e-6)
    assert mat_dyn[1, 3] == pytest.approx(0.06, abs=1e-6)


def test_tf_and_odom_pose_providers_causality_and_jumps():
    ext = StaticExtrinsicCache()
    ext.add_tf_message(
        SimpleNamespace(transforms=[_tf_item("base_link", "cam_opt", 0, 0, xyz=(0.1, 0.0, 0.2))]),
        is_static=True,
        receive_ns=0,
    )
    tf_prov = TfPoseProvider(ext, maxlen=5)
    for idx in range(7):
        t_s = 100 + idx
        # Include one deliberate 3.0 m jump on idx == 4
        x_val = 0.2 * idx + (3.0 if idx >= 4 else 0.0)
        tf_prov.push_tf_message(
            SimpleNamespace(transforms=[_tf_item("odom", "base_link", t_s, 0, xyz=(x_val, 0.0, 0.0), yaw=0.1)]),
            receive_ns=t_s * 1_000_000_000 + 10_000_000,
            wall_s=float(t_s),
        )
    # Bounded causal ring evicts older entries beyond maxlen=5, while downsampled trajectory summary retains full travel
    assert len(tf_prov._samples) == 5
    assert len(tf_prov.snapshot_poses()) == 7
    assert tf_prov.recent_jump_count() == 1

    # Causality: refuse a sample received AFTER rx_cutoff_ns
    t_latest_ns = 106_000_000_000
    assert tf_prov.latest_causal(t_latest_ns, receive_cutoff_ns=t_latest_ns) is None
    tf_mat, sample = tf_prov.lookup_optical_transform(
        t_latest_ns + 20_000_000,
        receive_cutoff_ns=t_latest_ns + 50_000_000,
        optical_frame="cam_opt",
    )
    assert tf_mat is not None and sample.stamp_ns == t_latest_ns

    odom_prov = OdomTopicPoseProvider("zed_odom", ext)
    assert odom_prov.push_odometry(_odom_msg(10, 0, 1.0, 2.0, 0.5), receive_ns=10_005_000_000, wall_s=10.0)
    # Non-monotonic stamp rejected
    assert not odom_prov.push_odometry(_odom_msg(10, 0, 1.1, 2.0, 0.5), receive_ns=10_100_000_000, wall_s=10.1)
    tf_res, _ = odom_prov.lookup_optical_transform(10_010_000_000, 10_020_000_000, "cam_opt")
    assert tf_res is not None
    assert tf_res.transform.translation.x == pytest.approx(1.0 + 0.1 * math.cos(0.5), abs=1e-5)


def test_planar_pose_stream_and_phase28_bridge():
    ext = StaticExtrinsicCache()
    ext.add_tf_message(
        SimpleNamespace(transforms=[_tf_item("base_footprint", "base_link", 0, 0, xyz=(0.0, 0.0, 0.15))]),
        is_static=True,
        receive_ns=0,
    )
    planar = PlanarPoseStreamProvider("custom", ext)
    assert planar.push_planar_pose(1_000_000_000, 1_000_000_000, 1.2, -0.5, 0.25)
    assert not planar.push_planar_pose(2_000_000_000, 2_000_000_000, float("nan"), 0.0, 0.0)
    assert planar.snapshot_poses()[-1]["z_m"] == pytest.approx(0.15)

    bridge = Phase28WheelImuBridge(ext, mode="wheel_imu")
    assert bridge.available, bridge.unavailable_reason
    bridge.push_imu(_imu_msg(1, 0, yaw=0.0, gz=0.1), receive_ns=1_000_000_000)
    assert bridge.push_wheel_odom(_odom_msg(1, 10_000_000, 0.0, 0.0, 0.0, vx=0.5), receive_ns=1_020_000_000, wall_s=1.0)
    bridge.push_imu(_imu_msg(1, 45_000_000, yaw=0.1, gz=0.1), receive_ns=1_045_000_000)
    assert bridge.push_wheel_odom(_odom_msg(1, 50_000_000, 0.02, 0.0, 0.01, vx=0.5), receive_ns=1_055_000_000, wall_s=1.05)
    assert len(bridge.provider.snapshot_poses()) == 2

    # Push >700 moving samples + 700 stationary dwell samples -> snapshot_poses() must retain full >= 4 m travel
    long_planar = PlanarPoseStreamProvider("long_test", ext)
    for k in range(720):
        long_planar.push_planar_pose((k + 1) * 25_000_000, (k + 1) * 25_000_000, 0.01 * k, 0.0, 0.0)
    for d in range(700):
        ts = (720 + d + 1) * 25_000_000
        long_planar.push_planar_pose(ts, ts, 7.19, 0.0, 0.0)
    summary = long_planar.snapshot_poses()
    assert len(long_planar._samples) == 600
    assert (summary[-1]["x_m"] - summary[0]["x_m"]) >= 6.5

    # Gap > maximum_update_gap_s (0.10 s) cleanly marks bridge unbridgeable rather than extrapolating
    assert not bridge.push_wheel_odom(_odom_msg(1, 400_000_000, 0.2, 0.0, 0.1, vx=0.5), receive_ns=1_410_000_000, wall_s=1.4)
    assert bridge.unavailable_reason == "phase28_unbridgeable_pose_gap"


def _navpvt_msg(*, fix_type: int = 3, flags: int = 1 | 2 | (2 << 6), h_acc_mm: int = 14):
    return SimpleNamespace(
        i_tow=1000,
        year=2026,
        month=12,
        day=16,
        hour=12,
        min=0,
        sec=0,
        nano=0,
        valid=3,
        t_acc=20,
        fix_type=fix_type,
        flags=flags,
        flags2=0,
        num_sv=18,
        lat=426140000,
        lon=-55630000,
        height=820000,
        h_msl=820000,
        h_acc=h_acc_mm,
        v_acc=22,
        vel_e=0,
        vel_n=0,
        vel_d=0,
        g_speed=0,
        heading=0,
        head_veh=0,
        s_acc=10,
        head_acc=100,
        p_dop=120,
        mag_dec=0,
    )


def test_diagnostics_watchdogs_and_gnss_tiers():
    diag = LiveDiagnosticsTracker(has_gnss=True, has_imu=False)
    for k in ("rgb", "depth", "rgb_info", "depth_info", "pose"):
        diag.note_rx(k, 10_000_000_000, wall_s=10.0)
    diag.note_rx("gnss", 10_000_000_000, wall_s=10.0)

    fix = SimpleNamespace(
        header=SimpleNamespace(frame_id="ublox_rtk_link", stamp=SimpleNamespace(sec=10, nanosec=0)),
        status=SimpleNamespace(status=2, service=1),
        latitude=42.614,
        longitude=-5.563,
        altitude=820.0,
        position_covariance=[0.0002, 0, 0, 0, 0.0002, 0, 0, 0, 0.001],
        position_covariance_type=2,
    )
    diag.note_gnss_msg("fix", fix, 10_000_000_000, wall_s=10.0)
    diag.note_gnss_msg("navpvt", _navpvt_msg(flags=1 | 2 | (2 << 6), h_acc_mm=14), 10_000_000_000, wall_s=10.0)
    snap_ok = diag.snapshot(pose_quality=None, travel_m=1.2, update_interval_s=1.5, now_wall_s=10.4)
    assert snap_ok["localization"]["gnss_tier"] == "rtk_fixed"
    assert snap_ok["health_lights"]["gnss"]["level"] == "ok"

    diag.note_gnss_msg("navpvt", _navpvt_msg(flags=1 | 2 | (1 << 6), h_acc_mm=220), 10_100_000_000, wall_s=10.4)
    assert diag.snapshot(pose_quality=None, travel_m=1.2, update_interval_s=1.5, now_wall_s=10.5)["localization"]["gnss_tier"] == "rtk_float"

    diag.note_gnss_msg("navpvt", _navpvt_msg(flags=1, h_acc_mm=1500), 10_200_000_000, wall_s=10.5)
    assert diag.snapshot(pose_quality=None, travel_m=1.2, update_interval_s=1.5, now_wall_s=10.6)["localization"]["gnss_tier"] == "standard_gnss"

    diag.note_gnss_msg("navpvt", _navpvt_msg(fix_type=0, flags=0, h_acc_mm=9000), 10_300_000_000, wall_s=10.6)
    assert diag.snapshot(pose_quality=None, travel_m=1.2, update_interval_s=1.5, now_wall_s=10.7)["localization"]["gnss_tier"] == "invalid"

    # Simulate stale (>1.5 s) then lost (>4.0 s) on pose/camera + backpressure delay
    diag.note_drop_reason("backpressure")
    diag.note_processed_frame(pair_enqueued_wall_s=10.0, frame_done_wall_s=12.1, frame_proc_s=0.1, pose_age_ms=20.0)
    snap_stale = diag.snapshot(pose_quality=None, travel_m=1.2, update_interval_s=1.5, now_wall_s=12.0)
    codes_stale = {a["code"] for a in snap_stale["alerts"]}
    assert "STALE_DATA" in codes_stale and "PROCESSING_DELAYED" in codes_stale

    snap_lost = diag.snapshot(pose_quality=None, travel_m=1.2, update_interval_s=1.5, now_wall_s=15.0)
    codes_lost = {a["code"] for a in snap_lost["alerts"]}
    assert "CONNECTION_LOST" in codes_lost


def test_guidance_phase29_viewpoint_first_and_recheck():
    ostate = OrientationGuidanceState()
    diag_ok = {"overall": "ok", "alerts": [], "localization": {"travel_m": 1.0}}
    insuff_geom = {
        "status": "ABSTAINED_INSUFFICIENT_COMMON_SUPPORT",
        "reason": "Overlap 0.50 m < 0.80 m",
        "diagnostics": {
            "common_span_m": 0.5,
            "longest_contiguous_observed_span_m": 0.45,
            "min_contiguous_common_span_m": 0.8,
            "walls": [
                {"wall_index": 0, "s_interval_m": [0.0, 1.0], "unique_frame_count": 3},
                {"wall_index": 1, "s_interval_m": [0.5, 2.0], "unique_frame_count": 4},
            ],
        },
        "parameters_by_status": {"detected": {"row_direction_deg": 12.0, "row_spacing_m": 1.6}, "inferred": {}},
        "partial_estimates": {"wall_count": 3},
    }
    ostate.reset_for_deficit(current_yaw_rad=0.0)
    out1 = evaluate_live_guidance(
        geometry_result=insuff_geom,
        valid_pairs=12,
        total_pairs=12,
        last_exposure_ns=12_000_000_000,
        config={"reconstruction": {"minimum_common_span_m": 0.8}},
        diagnostics=diag_ok,
        orientation_state=ostate,
    )
    assert out1["phase29"]["kind"] == "geozigzag.survey_guidance"
    assert out1["phase29"]["schema_version"] == "1.0"
    assert out1["phase29"]["status"] == "MORE_LONGITUDINAL_EVIDENCE"
    assert out1["phase29"]["shadow"] is True and out1["phase29"]["mission_approved"] is False
    assert out1["operator_recommendation"]["priority_step"] == "CHANGE_VIEWPOINT_FIRST"
    assert out1["operator_recommendation"]["viewpoint_first_active"] is True
    assert out1["operator_recommendation"]["auto_stop"] is False
    assert out1["operator_recommendation"]["commands_robot"] is False

    # Turn robot >= 10 deg -> viewpoint change detected & immediate re-check -> EXTEND_ALONG_ROW
    assert ostate.observe_yaw(math.radians(16.0), threshold_deg=10.0, frame_processed=True)
    out2 = evaluate_live_guidance(
        geometry_result=insuff_geom,
        valid_pairs=15,
        total_pairs=15,
        last_exposure_ns=15_000_000_000,
        config={"reconstruction": {"minimum_common_span_m": 0.8}},
        diagnostics=diag_ok,
        orientation_state=ostate,
        recheck_triggered=True,
    )
    assert out2["operator_recommendation"]["recheck_after_orientation_change"] is True
    assert out2["operator_recommendation"]["priority_step"] == "EXTEND_ALONG_ROW"

    # Once geometry becomes ready -> REVIEW_MISSION_CONSTRAINTS & still shadow/unapproved
    ready_geom = {
        "status": "GEOMETRY_READY",
        "geometry_model": {"wall_count": 3, "row_spacing_m": 1.6, "row_direction_deg": 12.0, "endpoints_all_observed": False},
        "parameters_by_status": {"detected": {"row_direction_deg": 12.0, "row_spacing_m": 1.6, "lane_count": 2}, "inferred": {}},
    }
    out3 = evaluate_live_guidance(
        geometry_result=ready_geom,
        valid_pairs=20,
        total_pairs=20,
        last_exposure_ns=20_000_000_000,
        config={"reconstruction": {"minimum_common_span_m": 0.8}},
        diagnostics=diag_ok,
        orientation_state=ostate,
    )
    assert out3["phase29"]["status"] == "REVIEW_MISSION_CONSTRAINTS"
    assert out3["phase29"]["mission_approved"] is False
    assert out3["operator_recommendation"]["priority_step"] == "REVIEW_MISSION_CONSTRAINTS"


def test_engine_bounded_backpressure_and_observations_points_equivalence(tmp_path: Path):
    cfg = json.loads(Path("configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
    prof = resolve_live_topic_profile({"/wildboar2/zed/rgb/color/rect/image": "sensor_msgs/msg/Image"}, cfg)
    eng = LiveAcquisitionEngine(
        session_id="live_000000000000000000000001",
        session_dir=tmp_path / "sess",
        config=cfg,
        topic_profile=prof,
        pose_source="tf",
        update_interval_s=5.0,
    )
    # Enqueue 8 matched pairs before starting consumer -> deque(maxlen=4) drops oldest 4 cleanly
    for idx in range(8):
        hdr = SimpleNamespace(frame_id="cam_opt", stamp=SimpleNamespace(sec=10 + idx, nanosec=0))
        eng.ingest_image("rgb", SimpleNamespace(header=hdr), receive_ns=(10 + idx) * 1_000_000_000, wall_s=10.0 + idx)
        eng.ingest_image("depth", SimpleNamespace(header=hdr), receive_ns=(10 + idx) * 1_000_000_000, wall_s=10.0 + idx)
    snap = eng.get_snapshot()
    assert snap["diagnostics"]["processing"]["dropped_backpressure_pairs"] == 4
    assert snap["diagnostics"]["processing"]["queue_depth"] == 4

    # Verify in-memory observations_points matches JSONL observation loading identically
    pts_map = {}
    recs = []
    for f in range(12):
        s_mid = 0.25 + 4.5 * (f / 11.0)
        for w in range(3):
            oid = f"obs_w{w}_f{f}"
            seg = [(s_mid - 0.15, w * 1.6, 0.5), (s_mid, w * 1.6, 0.5), (s_mid + 0.15, w * 1.6, 0.5)]
            pts_map[oid] = seg
            recs.append({
                "observation_id": oid,
                "frame_index": f + 1,
                "timestamp_ns": (f + 1) * 100_000_000,
                "point_count_full": 50,
                "direction_deg_local_odom": 90.0,
                "normal_offset_local_odom_m": w * 1.6,
                "span_m": 0.30,
                "rmse_m_preliminary": 0.02,
                "endpoint_extrema": [
                    {"point_odom_xy": [seg[0][0], seg[0][1]]},
                    {"point_odom_xy": [seg[-1][0], seg[-1][1]]},
                ],
                "endpoint_classifications": [
                    {"endpoint_class": "observed"},
                    {"endpoint_class": "observed"},
                ],
            })
    jsonl = tmp_path / "obs.jsonl"
    jsonl.write_text(
        "\n".join(json.dumps({"observation_id": oid, "points_odom_m": pts}) for oid, pts in pts_map.items()),
        encoding="utf-8",
    )
    res_disk = estimate_field_geometry(
        {"observation_records": recs},
        config=cfg,
        observations_jsonl=jsonl,
    )
    res_mem = estimate_field_geometry(
        {"observation_records": recs},
        config=cfg,
        observations_points=pts_map,
    )
    assert res_mem["status"] == res_disk["status"] == "GEOMETRY_READY"
    assert res_mem["geometry_model"]["row_spacing_m"] == pytest.approx(
        res_disk["geometry_model"]["row_spacing_m"], abs=1e-6
    )

    # Verify conservative live ENU alignment and simulation GNSS quarantine
    from geozigzag.field_survey.geography import enu_to_wgs84

    origin = (42.614, -5.563)
    gnss_pts = []
    sim_poses = []
    for k in range(8):
        ll = enu_to_wgs84((float(k), 0.2 * k), origin)
        gnss_pts.append((1_000_000_000 * (k + 1), ll[0], ll[1], 820.0))
        sim_poses.append({"timestamp_ns": 1_000_000_000 * (k + 1), "x_m": float(k), "y_m": 0.2 * k, "yaw_rad": 0.2})
    assert not _fit_live_enu_alignment(gnss_pts, sim_poses, is_simulation=True)["valid"]
    align = _fit_live_enu_alignment(gnss_pts, sim_poses, is_simulation=False)
    assert align["valid"] and align["rmse_m"] < 1e-4
    ll_back = _transform_xy_to_wgs84([3.0, 0.6], align)
    assert abs(ll_back[0] - gnss_pts[3][1]) < 1e-5 and abs(ll_back[1] - gnss_pts[3][2]) < 1e-5


def _http_json(url: str, method: str = "GET", payload: dict | None = None):
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    req = urllib.request.Request(
        url,
        data=data,
        method=method,
        headers={"Content-Type": "application/json"} if data is not None else {},
    )
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        return err.code, json.loads(err.read().decode("utf-8"))


def test_web_server_live_endpoints_opt_in_and_disabled(tmp_path: Path):
    prev_mgr = SemanticRequestHandler.live_acquisition_manager
    prev_roots = SemanticRequestHandler.phase2_bag_roots
    handler = partial(SemanticRequestHandler, directory=str(Path.cwd()))
    SemanticRequestHandler.phase2_bag_roots = [tmp_path]
    try:
        # 1. Default disabled mode: capabilities disabled & sessions return HTTP 503
        SemanticRequestHandler.live_acquisition_manager = None
        srv = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        try:
            base = f"http://127.0.0.1:{srv.server_port}"
            st, caps = _http_json(f"{base}/api/phase2/live/capabilities")
            assert st == 200 and caps["enabled"] is False and caps["mission_approved"] is False
            st_s, _ = _http_json(f"{base}/api/phase2/live/sessions")
            assert st_s == 503
            st_p, _ = _http_json(f"{base}/api/phase2/live/sessions", "POST", {"mode": "rosbag_replay"})
            assert st_p == 503
        finally:
            srv.shutdown()
            srv.server_close()

        # 2. Enabled mode with real LiveAcquisitionManager
        mgr = LiveAcquisitionManager(recording_roots=[tmp_path], sessions_root=tmp_path / "live_sessions")
        SemanticRequestHandler.live_acquisition_manager = mgr
        srv2 = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        t2 = threading.Thread(target=srv2.serve_forever, daemon=True)
        t2.start()
        try:
            base = f"http://127.0.0.1:{srv2.server_port}"
            st, caps = _http_json(f"{base}/api/phase2/live/capabilities")
            assert st == 200 and caps["enabled"] is True and caps["shadow"] is True and caps["mission_approved"] is False
            assert len(caps["pose_sources"]) >= 4

            # Bad path traversal / validation errors cleanly mapped to 400 / 404
            st_bad, _ = _http_json(f"{base}/api/phase2/live/sessions/bad..id")
            assert st_bad == 400
            st_miss, _ = _http_json(f"{base}/api/phase2/live/sessions/live_aaaaaaaaaaaaaaaaaaaaaaaa")
            assert st_miss == 404
            st_rec, _ = _http_json(
                f"{base}/api/phase2/live/sessions",
                "POST",
                {"mode": "rosbag_replay", "recording_id": "does_not_exist"},
            )
            assert st_rec in (400, 404)
        finally:
            mgr.shutdown_all()
            srv2.shutdown()
            srv2.server_close()
    finally:
        SemanticRequestHandler.live_acquisition_manager = prev_mgr
        SemanticRequestHandler.phase2_bag_roots = prev_roots
