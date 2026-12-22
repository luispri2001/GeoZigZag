import pytest
from experiments.phase3a.evaluation.reference import geometry


def test_aisles_not_rows():
    plants = [dict(row_id=y, field_xy_m=[x,y]) for y in (1,2,3) for x in (-2,2)]
    result = geometry(plants)
    assert result["lane_count"] == 2
    assert result["row_anchor_xy_odom_m"] == [0,2.5]
    plants[-1]["field_xy_m"][1] = 4
    with pytest.raises(ValueError):
        geometry(plants)
