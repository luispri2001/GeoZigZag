import json
from pathlib import Path
import pytest
from experiments.phase3a.evaluation.compare import compare_scenario, lateral, transform


def test_independent_sampling_and_uncovered_distance():
    a = [[0,0],[4,0]]
    b = [[1,.2],[2,.2],[3,.2]]
    result = lateral(a,b)
    assert result["rmse_m"] == pytest.approx(.2)
    assert result["overlap_m"] == pytest.approx(2)
    assert transform([[1,0]],(2,1),0).tolist() == [[3,1]]


def test_compare_scenario_emits_geometry_errors_when_b_abstains(tmp_path: Path):
    gt = {
        "origin": {"latitude_deg": 42.6, "longitude_deg": -5.57, "elevation_m": 840.0},
        "field": {
            "heading_deg": 0.0,
            "corners": [
                {"field_m": [-6.5, -3.0, 0.0]},
                {"field_m": [6.5, -3.0, 0.0]},
                {"field_m": [6.5, 3.0, 0.0]},
                {"field_m": [-6.5, 3.0, 0.0]},
            ],
        },
        "lane_count": 2,
        "lanes": [{"row_spacing_m": 1.05}, {"row_spacing_m": 1.45}],
        "rows": [
            {"row_id": 1, "field_offset_m": -1.25, "start": {"field_m": [-3.0, -1.25, 0.0]}, "end": {"field_m": [3.0, -1.25, 0.0]}},
            {"row_id": 2, "field_offset_m": -0.20, "start": {"field_m": [-3.0, -0.20, 0.0]}, "end": {"field_m": [3.0, -0.20, 0.0]}},
            {"row_id": 3, "field_offset_m": 1.25, "start": {"field_m": [-3.0, 1.25, 0.0]}, "end": {"field_m": [3.0, 1.25, 0.0]}},
        ],
        "plants": [
            {"plant_id": "p1", "field_xy_m": [-3.0, -1.25], "canopy_collision": None, "stem_collision": {"radius_m": 0.02}},
            {"plant_id": "p2", "field_xy_m": [3.0, 1.25], "canopy_collision": None, "stem_collision": {"radius_m": 0.02}},
        ],
    }
    survey_dir = tmp_path / "survey/world"
    survey_dir.mkdir(parents=True)
    (survey_dir / "ground_truth.json").write_text(json.dumps(gt))

    a_path = tmp_path / "A.json"
    a_path.write_text(json.dumps({
        "status": "IRREGULAR_UNIFORM_PLANNER_ABSTAINED",
        "evaluation_frame": "field_local",
        "sweep": None,
        "row_count": 3,
        "lane_count": 2,
    }))

    fixes_path = tmp_path / "corner_fixes.json"
    fixes_path.write_text(json.dumps({
        "origin_lat_lon": [42.6, -5.57],
        "initial": {"enu_m": [0.0, 0.0], "yaw_rad": 0.0},
    }))

    cand_path = tmp_path / "candidate_imu.json"
    cand_path.write_text(json.dumps({
        "geometry": {
            "status": "ABSTAINED_SPACING_INCONSISTENT",
            "reason": "irregular wall spacing",
            "partial_estimates": {
                "row_direction": {"value_deg": 89.5},
                "wall_count": 3,
                "lane_count_from_walls": 2,
                "spacing_median_m": 1.25,
                "wall_candidates": [
                    {"endpoints_xy_odom_m": [[-2.5, -1.24], [2.5, -1.24]]},
                    {"endpoints_xy_odom_m": [[-2.5, -0.20], [2.5, -0.20]]},
                    {"endpoints_xy_odom_m": [[-2.5, 1.26], [2.5, 1.26]]},
                ],
            },
        },
        "planner": None,
    }))

    out_dir = tmp_path / "score"
    res = compare_scenario(
        a_path=a_path,
        candidate_path=cand_path,
        fixes_path=fixes_path,
        survey_dir=tmp_path / "survey",
        output_dir=out_dir,
    )
    assert res["scenario_only_pass"] is False
    assert (out_dir / "comparison.json").is_file()
    assert not (out_dir / "stage.yaml").exists()
    assert res["wall_count_error"] == 0
    assert res["lane_count_error"] == 0
    assert res["spacing_error_m"] == pytest.approx(0.0)
    assert res["direction_error_deg"] == pytest.approx(0.5)
    assert len(res["row_errors"]) == 3
    assert res["reasons"]
