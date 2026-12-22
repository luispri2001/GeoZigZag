import math
import pytest
from experiments.phase3a.continuous import build_continuous_route, write_continuous_configs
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
