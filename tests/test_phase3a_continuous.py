import math
import pytest
from experiments.phase3a.continuous import (
    build_continuous_route,
    validate_live_snapshot,
    write_continuous_configs,
)
from experiments.phase3a.campaign import ScenarioSpec


def test_build_continuous_route_live_frame_and_approach():
    b_wps = [
        {"x_m": 2.0, "y_m": 1.0, "yaw_rad": 0.0, "action": "rotate", "phase": "row"},
        {"x_m": 3.0, "y_m": 1.0, "yaw_rad": 0.0, "action": "drive", "phase": "row"},
        {"x_m": 3.0, "y_m": 1.0, "yaw_rad": math.pi / 2, "action": "rotate", "phase": "headland"},
    ]
    wps, enu = build_continuous_route(
        b_wps,
        survey_station_enu=(0.0, 0.0),
        survey_station_yaw_rad=0.0,
        live_enu=(0.0, 1.0),
        live_yaw_rad=0.0,
        step_m=0.5,
    )
    assert len(wps) == len(enu)
    assert wps[0]["sequence"] == 0
    assert wps[0]["x_m"] == pytest.approx(0.0)
    assert wps[0]["y_m"] == pytest.approx(0.0)
    assert wps[0]["action"] == "rotate"
    assert wps[0]["phase"] == "approach"
    # Sequences strictly contiguous
    assert [w["sequence"] for w in wps] == list(range(len(wps)))
    # Reaches B[0] at (2, 0, 0) in live frame
    approach_drives = [w for w in wps if w["phase"] == "approach" and w["action"] == "drive"]
    assert len(approach_drives) == 4
    assert approach_drives[-1]["x_m"] == pytest.approx(2.0)
    assert approach_drives[-1]["y_m"] == pytest.approx(0.0)
    # Final row drive lands at (3, 0)
    row_drives = [w for w in wps if w["phase"] == "row" and w["action"] == "drive"]
    assert row_drives[-1]["x_m"] == pytest.approx(3.0)
    assert row_drives[-1]["y_m"] == pytest.approx(0.0)
    assert enu[-1][:2] == pytest.approx([3.0, 1.0])


def test_drive_first_b_waypoint_is_shared_with_field_route():
    b_wps = [
        {"x_m": 2.0, "y_m": 0.0, "yaw_rad": 0.0, "action": "drive", "phase": "row"},
        {"x_m": 3.0, "y_m": 0.0, "yaw_rad": 0.0, "action": "drive", "phase": "row"},
    ]
    wps, _ = build_continuous_route(
        b_wps,
        survey_station_enu=(0.0, 0.0),
        survey_station_yaw_rad=0.0,
        live_enu=(0.0, 0.0),
        live_yaw_rad=0.0,
    )
    assert wps[-2]["action"] == "rotate"
    assert wps[-2]["phase"] == "row"
    assert (wps[-2]["x_m"], wps[-2]["y_m"]) == pytest.approx((2.0, 0.0))
    assert (wps[-1]["x_m"], wps[-1]["y_m"]) == pytest.approx((3.0, 0.0))
    assert not any(
        a["action"] == "drive" and b["action"] == "drive"
        and math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"]) < 1e-6
        for a, b in zip(wps, wps[1:])
    )


def test_write_continuous_configs(tmp_path):
    spec = ScenarioSpec(
        scenario_id="S01", label="nominal", seed=301,
        field_length_m=13.0, field_width_m=6.0, heading_deg=17.0,
        row_count=3, row_length_m=7.0, row_spacing_m=1.05,
    )
    paths = write_continuous_configs(spec, tmp_path)
    assert paths["continuous_corners"].is_file()
    assert paths["cornfield_opts"].is_file()
    text = paths["continuous_corners"].read_text()
    for lbl in ("corner_1", "corner_2", "corner_3", "corner_4"):
        assert lbl in text


def test_live_snapshot_requires_stable_gnss_entry():
    snapshot = {
        "enu_m": [1.0, -0.5], "yaw_rad": 0.1, "max_scatter_m": 0.019,
        "fix_count": 3,
        "encoder_odom": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
    }
    validate_live_snapshot(snapshot)
    snapshot["max_scatter_m"] = 0.0201
    with pytest.raises(ValueError, match="20 mm entry quality gate"):
        validate_live_snapshot(snapshot)


@pytest.mark.parametrize("field,value", [("enu_m", [float("nan"), 0.0]), ("yaw_rad", float("inf"))])
def test_live_snapshot_rejects_nonfinite_pose(field, value):
    snapshot = {
        "enu_m": [1.0, -0.5], "yaw_rad": 0.1, "max_scatter_m": 0.01,
        "fix_count": 3,
        "encoder_odom": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
    }
    snapshot[field] = value
    with pytest.raises(ValueError, match="20 mm entry quality gate"):
        validate_live_snapshot(snapshot)


def test_complementary_looks_return_to_transverse_heading():
    from experiments.phase3a.continuous import complementary_actions
    for heading in (90.,-90.):
        actions = complementary_actions(heading)
        assert not any(a["type"]=="drive_distance" for a in actions)
        assert actions[-1]["yaw_deg"] == heading
        assert sum(a["type"]=="observe" for a in actions) == 2


def test_headland_entry_avoids_single_about_face():
    wps,_ = build_continuous_route(
        [dict(x_m=-1.,y_m=-3.,yaw_rad=math.pi,action="drive",phase="row")],
        survey_station_enu=(0.,0.),survey_station_yaw_rad=0.,
        live_enu=(0.,0.),live_yaw_rad=math.pi/2)
    last = 0.
    for w in wps:
        assert abs(math.remainder(w["yaw_rad"]-last,math.tau)) <= math.pi/2+1e-6
        last = w["yaw_rad"]
    assert (wps[-1]["x_m"],wps[-1]["y_m"]) == pytest.approx((-3.,1.))


def test_write_continuous_configs_supports_southbound_survey(tmp_path):
    import yaml

    spec = ScenarioSpec(
        scenario_id="S04", label="long_tight", seed=404,
        field_length_m=16.0, field_width_m=6.0, heading_deg=35.0,
        row_count=3, row_length_m=10.0, row_spacing_m=0.95,
        survey_y_m=0.5, survey_transverse_m=-1.55,
    )
    paths = write_continuous_configs(spec, tmp_path)
    corners = yaml.safe_load(paths["continuous_corners"].read_text())
    assert corners["initial_pose"]["yaw_deg"] == -90.0
    rot_yaws = [a["yaw_deg"] for a in corners["actions"] if a["type"] == "rotate_to"]
    assert rot_yaws == [180, 90, 0, -90]


def test_headland_rotation_guard_certifies_open_headlands_and_fails_closed_in_tight_rows():
    from experiments.phase3a.headland_guard import certify_headland_rotation_bound

    # Reconstructed 3-row geometry (1.05 m spacing) inside measured 12 x 4.7 m GNSS boundary
    geom = {
        "walls": [
            {"endpoints_xy_odom_m": [[1.0, -1.05], [5.0, -1.05]]},
            {"endpoints_xy_odom_m": [[1.0, 0.0], [5.0, 0.0]]},
            {"endpoints_xy_odom_m": [[1.0, 1.05], [5.0, 1.05]]},
        ]
    }
    work_poly = [[-0.2, -1.55], [9.8, -1.55], [9.8, 1.55], [-0.2, 1.55]]
    bnd_poly = [[-1.0, -2.35], [10.6, -2.35], [10.6, 2.35], [-1.0, 2.35]]

    # Open headland + approach rotates certify cleanly at 60 mm
    wps = [
        {"sequence": 0, "x_m": 10.6, "y_m": 2.35, "yaw_rad": math.pi, "action": "rotate", "phase": "approach"},
        {"sequence": 5, "x_m": 9.8, "y_m": -0.525, "yaw_rad": math.pi, "action": "rotate", "phase": "row"},
        {"sequence": 10, "x_m": 5.0, "y_m": -0.525, "yaw_rad": math.pi, "action": "drive", "phase": "row"},
        {"sequence": 20, "x_m": -0.2, "y_m": -0.525, "yaw_rad": math.pi / 2, "action": "rotate", "phase": "headland"},
    ]
    cert = certify_headland_rotation_bound(
        wps, geometry_model=geom, working_polygon_xy=work_poly, measured_boundary_xy=bnd_poly
    )
    assert cert["certified"] is True
    assert cert["all_rotates_certified"] is True
    assert cert["ground_truth_used"] is False
    assert cert["bound_m"] == pytest.approx(0.060)
    assert cert["certified_rotate_sequences"] == [0, 5, 20]

    # Ultra-narrow 0.80 m spacing (0.40 m half-pitch < 0.443 m required) fails closed on in-lane rotate
    tight_geom = {
        "walls": [
            {"endpoints_xy_odom_m": [[1.0, -0.40], [5.0, -0.40]]},
            {"endpoints_xy_odom_m": [[1.0, 0.40], [5.0, 0.40]]},
        ]
    }
    tight_wps = [
        {"sequence": 0, "x_m": 3.0, "y_m": 0.0, "yaw_rad": math.pi / 2, "action": "rotate", "phase": "headland"},
    ]
    tight_cert = certify_headland_rotation_bound(
        tight_wps, geometry_model=tight_geom, working_polygon_xy=work_poly, measured_boundary_xy=bnd_poly
    )
    assert tight_cert["certified"] is False
    assert tight_cert["bound_m"] == pytest.approx(0.030)
    assert tight_cert["certified_rotate_sequences"] == []


def test_mission_controller_requires_reconstructed_certification_for_headland_bound():
    import sys
    import types
    from pathlib import Path

    scripts = str(Path(__file__).resolve().parents[1] / "scripts" / "phase2")
    if scripts not in sys.path:
        sys.path.insert(0, scripts)
    import mission_controller as mc

    base_args = types.SimpleNamespace(
        hard_cross_track_bound_m=None, position_tolerance_m=None, heading_tolerance_rad=None,
        lookahead_m=None, max_linear_speed_mps=None, max_angular_speed_rad_s=None,
        heading_gain=None, waypoint_sim_timeout_s=None, waypoint_wall_timeout_s=None,
        path_sim_deadline_s=None, path_wall_deadline_s=None, stall_wall_timeout_s=None,
        progress_epsilon_m=None, odom_max_age_s=None, clock_stale_wall_s=None,
        preflight_wall_timeout_s=None, stop_wall_timeout_s=None,
    )
    entry = mc.EntryPose(0.0, 0.0, 0.0, 0.03, 0.03)
    base_limits = {
        "hard_cross_track_bound_m": 0.03,
        "position_tolerance_m": 0.02,
        "heading_tolerance_rad": 0.03,
        "lookahead_m": 0.4,
        "max_linear_speed_mps": 0.1,
        "max_angular_speed_rad_s": 0.2,
        "heading_gain": 1.5,
        "waypoint_sim_timeout_s": 60.0,
        "waypoint_wall_timeout_s": 120.0,
        "path_sim_deadline_s": 600.0,
        "path_wall_deadline_s": 1200.0,
        "stall_wall_timeout_s": 20.0,
        "headland_rotation_drift_bound_m": 0.06,
    }
    # Without certification -> rejected
    with pytest.raises(mc.ControllerError, match="certification"):
        mc.resolve_limits(base_args, {"execution_limits": base_limits}, entry)
    # With ground_truth_used=True -> rejected
    bad_cert = {
        "certified": True, "ground_truth_used": True,
        "source": "reconstructed_walls_and_measured_boundary",
        "certified_rotate_sequences": [0],
    }
    with pytest.raises(mc.ControllerError, match="ground truth"):
        mc.resolve_limits(
            base_args,
            {"execution_limits": base_limits, "headland_rotation_certification": bad_cert},
            entry,
        )
    # Above 0.060 cap -> rejected
    good_cert = {**bad_cert, "ground_truth_used": False}
    with pytest.raises(mc.ControllerError, match="0.060"):
        mc.resolve_limits(
            base_args,
            {
                "execution_limits": {**base_limits, "headland_rotation_drift_bound_m": 0.08},
                "headland_rotation_certification": good_cert,
            },
            entry,
        )
    # Valid sensor-only certification -> accepted, while hard_cross_track_bound_m remains 0.030
    lim = mc.resolve_limits(
        base_args,
        {"execution_limits": base_limits, "headland_rotation_certification": good_cert},
        entry,
    )
    assert lim.hard_cross_track_bound_m == pytest.approx(0.03)
    assert lim.headland_rotation_drift_bound_m == pytest.approx(0.06)


def test_frozen_generalization_matrix_generates_valid_continuous_configs(tmp_path):
    from experiments.phase3a.campaign import generalization_matrix

    specs = generalization_matrix()
    assert [s.scenario_id for s in specs] == ["G01", "G02", "G03", "G04", "G05", "G06", "G07"]
    assert len({s.seed for s in specs}) == 7
    for spec in specs:
        paths = write_continuous_configs(spec, tmp_path / spec.scenario_id)
        assert paths["continuous_corners"].is_file()
        assert paths["survey_profile"].is_file()
        assert paths["cornfield_opts"].is_file()
