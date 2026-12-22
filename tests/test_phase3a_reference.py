import pytest
from experiments.phase3a.evaluation.reference import evaluate, geometry


def test_aisles_not_rows():
    plants = [dict(row_id=y, field_xy_m=[x,y]) for y in (1,2,3) for x in (-2,2)]
    result = geometry(plants)
    assert result["lane_count"] == 2
    assert result["row_anchor_xy_odom_m"] == [0,2.5]
    plants[-1]["field_xy_m"][1] = 4
    with pytest.raises(ValueError):
        geometry(plants)


def test_truth_dict_handles_plant_jitter_and_irregular_spacing():
    truth_jitter = {
        "rows": [
            {"row_id": 1, "field_offset_m": -1.05,
             "start": {"field_m": [-3.39, -1.02, 0.05]}, "end": {"field_m": [3.41, -1.08, 0.05]}},
            {"row_id": 2, "field_offset_m": 0.0,
             "start": {"field_m": [-3.35, 0.03, 0.05]}, "end": {"field_m": [3.36, -0.02, 0.05]}},
            {"row_id": 3, "field_offset_m": 1.05,
             "start": {"field_m": [-3.38, 1.07, 0.05]}, "end": {"field_m": [3.37, 1.03, 0.05]}},
        ],
        "plants": [
            {"plant_id": f"plant_r{rid:03d}_p{i:04d}", "row_id": rid,
             "field_xy_m": [x, off + 0.02], "canopy_collision": None,
             "stem_collision": {"radius_m": 0.02}}
            for rid, off in ((1, -1.05), (2, 0.0), (3, 1.05))
            for i, x in enumerate((-3.35, 0.0, 3.35), 1)
        ],
    }
    geom = geometry(truth_jitter)
    assert geom["lane_count"] == 2
    assert geom["row_spacing_m"] == pytest.approx(1.05)

    truth_irregular = {
        "rows": [
            {"row_id": 1, "field_offset_m": -1.60,
             "start": {"field_m": [-3.3, -1.60, 0.05]}, "end": {"field_m": [3.3, -1.60, 0.05]}},
            {"row_id": 2, "field_offset_m": -0.55,
             "start": {"field_m": [-3.3, -0.55, 0.05]}, "end": {"field_m": [3.3, -0.55, 0.05]}},
            {"row_id": 3, "field_offset_m": 0.90,
             "start": {"field_m": [-3.3, 0.90, 0.05]}, "end": {"field_m": [3.3, 0.90, 0.05]}},
        ],
        "plants": truth_jitter["plants"],
    }
    bounds = [[-6.5, -3.0], [6.5, -3.0], [6.5, 3.0], [-6.5, 3.0]]
    abstained = evaluate(truth_irregular, bounds, {"planner": {"clearance_m": 0.30}})
    assert abstained["status"] == "IRREGULAR_UNIFORM_PLANNER_ABSTAINED"
    assert abstained["evaluation_frame"] == "field_local"
    assert abstained["sweep"] is None
    assert abstained["row_count"] == 3
    assert abstained["lane_count"] == 2
