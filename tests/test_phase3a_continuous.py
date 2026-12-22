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
