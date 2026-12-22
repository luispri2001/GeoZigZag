import hashlib
import json
import math
from pathlib import Path
import sys
import types

import pytest
from experiments.phase3a.feedback import (
    causal_median_xy,
    check_isolation,
    measured_xy,
    signed_odom_speed,
)


def _load_controller():
    scripts = str(Path(__file__).resolve().parents[1] / "scripts" / "phase2")
    if scripts not in sys.path:
        sys.path.insert(0, scripts)
    import mission_controller
    return mission_controller


def test_sensor_registration():
    origin = dict(lat_lon=[42.6, -5.57], offset=[0, 1], yaw=math.pi / 2)
    assert measured_xy(origin, 42.6, -5.57) == pytest.approx([-1., 0.], abs=1e-8)


def test_refuse_non_simulation():
    with pytest.raises(RuntimeError):
        check_isolation({"ROS_DOMAIN_ID": "221"})


def test_signed_odom_speed_preserves_reverse_sign_at_arbitrary_heading():
    # First sample or invalid dt -> 0.0
    assert signed_odom_speed(None, (1.0, 2.0, 0.0), 0.01) == 0.0
    assert signed_odom_speed((0.0, 0.0, 0.0), (0.01, 0.0, 0.0), 0.0) == 0.0
    assert signed_odom_speed((0.0, 0.0, 0.0), (0.01, 0.0, 0.0), 0.5) == 0.0
    # Forward motion at yaw=0 -> positive
    assert signed_odom_speed((0.0, 0.0, 0.0), (0.001, 0.0, 0.0), 0.01) == pytest.approx(0.10)
    # Reverse motion at yaw=0 -> negative (unlike libgazebo_ros_diff_drive unsigned twist.linear.x)
    assert signed_odom_speed((0.0, 0.0, 0.0), (-0.0004, 0.0, 0.0), 0.01) == pytest.approx(-0.04)
    # Reverse motion at yaw=pi (moving +X while facing -X) -> negative
    assert signed_odom_speed((-2.85, 0.84, math.pi), (-2.8496, 0.84, math.pi), 0.01) == pytest.approx(-0.04)
    # Reverse motion across the +/-pi wrap boundary
    v_wrap = signed_odom_speed((0.0, 0.0, 3.13), (0.0004, 0.0, -3.13), 0.01)
    assert v_wrap == pytest.approx(-0.04, abs=1e-3)


def test_causal_median_xy_rejects_outlier_without_motion_lag():
    # Constant forward motion at 0.10 m/s along yaw=0 from t=0.0 s to t=0.50 s
    motion = [(i * 10_000_000, 0.10, 0.0) for i in range(51)]
    # Three 5 Hz fixes at 0.05 s, 0.25 s, 0.45 s; the newest fix has a +20 mm X outlier spike
    fixes = [
        (50_000_000, (0.005, 0.0)),
        (250_000_000, (0.025, 0.0)),
        (450_000_000, (0.065, 0.0)),  # true is 0.045 -> +20 mm spike
    ]
    res = causal_median_xy(500_000_000, fixes, motion)
    assert res is not None
    x, y, latest_ts = res
    # True x at t=0.50 s is 0.050 m; 3-fix causal median completely rejects the +20 mm outlier
    assert x == pytest.approx(0.050, abs=1e-6)
    assert y == pytest.approx(0.0, abs=1e-6)
    assert latest_ts == 450_000_000

    # Reverse motion (-0.05 m/s) preserves negative displacement across all 3 fixes
    rev_motion = [(i * 10_000_000, -0.05, 0.0) for i in range(51)]
    rev_fixes = [
        (50_000_000, (-0.0025, 0.0)),
        (250_000_000, (-0.0125, 0.0)),
        (450_000_000, (-0.0225, 0.0)),
    ]
    rev_res = causal_median_xy(500_000_000, rev_fixes, rev_motion)
    assert rev_res is not None
    assert rev_res[0] == pytest.approx(-0.025, abs=1e-6)

    # Freshness gate: latest fix older than 250 ms returns None
    assert causal_median_xy(750_000_000, fixes, motion) is None

    # Future fixes (> t_ns) are ignored strictly causally
    future_fixes = [(450_000_000, (0.045, 0.0)), (550_000_000, (9.99, 9.99))]
    fut_res = causal_median_xy(500_000_000, future_fixes, motion)
    assert fut_res is not None
    assert fut_res[0] == pytest.approx(0.050, abs=1e-6)
    assert fut_res[2] == 450_000_000


def test_rotate_command_coupled_pivot_hold_and_caps():
    mc = _load_controller()
    dummy = types.SimpleNamespace(
        limits=types.SimpleNamespace(
            max_linear_speed_mps=0.10,
            max_angular_speed_rad_s=0.20,
            heading_gain=1.5,
            heading_tolerance_rad=0.03,
            position_tolerance_m=0.02,
        )
    )
    # Forward drift +10 mm along yaw=0 during in-place turn -> negative linear correction
    v, w, rx_f, ry_f, int_x, int_y = mc.MissionController._rotate_command(
        dummy, (0.0, 0.0), (0.010, 0.0), 0.0, -1.5, 0.010, 0.0, 0.0, 0.0, 0.05
    )
    assert v < 0.0
    assert abs(v) <= 0.05
    assert w == pytest.approx(-0.20)
    assert rx_f == pytest.approx(0.010)
    assert ry_f == pytest.approx(0.0)
    assert int_x < 0.0
    assert int_y == pytest.approx(0.0)

    # Same forward creep at yaw=pi -> still negative linear.x (body +X points toward -world X)
    v2, w2, _, _, _, _ = mc.MissionController._rotate_command(
        dummy, (0.0, 0.0), (-0.015, 0.0), math.pi, 1.5, 0.015, 0.0, 0.0, 0.0, 0.05
    )
    assert v2 < 0.0
    assert abs(v2) <= 0.05
    assert w2 == pytest.approx(0.20)

    # CW turn with positive lateral offset ry=+5 mm -> commands negative rx_ref -> negative linear.x
    v_cw, w_cw, _, ry_cw, _, int_y_cw = mc.MissionController._rotate_command(
        dummy, (0.0, 0.0), (0.0, 0.005), 0.0, -1.0, 0.0, 0.005, 0.0, 0.0, 0.05
    )
    assert w_cw < 0.0
    assert ry_cw == pytest.approx(0.005)
    assert int_y_cw > 0.0
    assert v_cw < 0.0

    # CCW turn with positive lateral offset ry=+5 mm -> commands positive rx_ref -> positive linear.x
    v_ccw, w_ccw, _, _, _, _ = mc.MissionController._rotate_command(
        dummy, (0.0, 0.0), (0.0, 0.005), 0.0, +1.0, 0.0, 0.005, 0.0, 0.0, 0.05
    )
    assert w_ccw > 0.0
    assert v_ccw > 0.0

    # Taper approaches 0 near heading_tolerance_rad
    v_taper, _, _, _, _, _ = mc.MissionController._rotate_command(
        dummy, (0.0, 0.0), (0.0, 0.010), 0.0, -0.031, 0.0, 0.010, 0.0, 0.0, 0.05
    )
    assert abs(v_taper) < abs(v_cw) * 0.1

    # recenter_only ignores ry and drives rx -> 0
    v_rec, _, _, _, _, _ = mc.MissionController._rotate_command(
        dummy, (0.0, 0.0), (0.008, 0.010), 0.0, -0.02, 0.008, 0.010, 0.0, 0.0, 0.05,
        recenter_only=True,
    )
    assert v_rec < 0.0

    # Anti-windup and saturation clamps
    v3, _, _, _, int_x3, int_y3 = mc.MissionController._rotate_command(
        dummy, (0.0, 0.0), (1.0, 1.0), 0.0, -0.5, 1.0, 1.0, -0.024, 0.0079, 1.0
    )
    assert int_x3 == pytest.approx(-0.025)
    assert int_y3 == pytest.approx(0.008)
    assert v3 == pytest.approx(-0.05)

    # Zero error -> zero velocity
    v0, w0, rx0, ry0, ix0, iy0 = mc.MissionController._rotate_command(
        dummy, (1.0, 2.0), (1.0, 2.0), 0.7, 0.0, 0.0, 0.0, 0.0, 0.0, 0.05
    )
    assert (v0, w0, rx0, ry0, ix0, iy0) == (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def test_load_route_supports_multi_row_count(tmp_path):
    mc = _load_controller()
    orig_root = mc.ARTIFACT_ROOT
    try:
        mc.ARTIFACT_ROOT = tmp_path.resolve()
        mission = {
            "status": "provisional_simulation_only",
            "frame_id": "odom",
            "units": {"position": "m", "yaw": "rad"},
            "row_count": 3,
            "route_length_m": 2.0,
            "entry_gate": {
                "open_headland_verified": True,
                "position_tolerance_m": 0.03,
                "yaw_tolerance_rad": 0.03,
                "reference_pose_odom": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
            },
            "execution_limits": {"position_tolerance_m": 0.02},
            "waypoints": [
                {"sequence": 0, "x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "action": "rotate", "phase": "row"},
                {"sequence": 1, "x_m": 2.0, "y_m": 0.0, "yaw_rad": 0.0, "action": "drive", "phase": "row"},
            ],
        }
        p = tmp_path / "m.json"
        raw = json.dumps(mission, indent=2).encode("utf-8")
        p.write_bytes(raw)
        sha = hashlib.sha256(raw).hexdigest()
        route, wps, _, _, length = mc.load_route(str(p), sha, 0.03)
        assert route["row_count"] == 3
        assert len(wps) == 2
        assert length == pytest.approx(2.0)

        mission["row_count"] = 0
        raw2 = json.dumps(mission, indent=2).encode("utf-8")
        p.write_bytes(raw2)
        with pytest.raises(mc.ControllerError):
            mc.load_route(str(p), hashlib.sha256(raw2).hexdigest(), 0.03)
    finally:
        mc.ARTIFACT_ROOT = orig_root
