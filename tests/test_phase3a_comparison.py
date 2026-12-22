import pytest
from experiments.phase3a.evaluation.compare import lateral, transform


def test_independent_sampling_and_uncovered_distance():
    a = [[0,0],[4,0]]
    b = [[1,.2],[2,.2],[3,.2]]
    result = lateral(a,b)
    assert result["rmse_m"] == pytest.approx(.2)
    assert result["overlap_m"] == pytest.approx(2)
    assert transform([[1,0]],(2,1),0).tolist() == [[3,1]]
