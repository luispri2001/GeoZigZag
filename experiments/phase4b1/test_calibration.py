import pytest
from experiments.phase4b1.calibration import DESIGN, stopped_scale


def test_synthetic_stopped_world_integrity():
    ids = set()
    for name in ("development", "calibration", "alarm_stress", "pilot", "confirmation"):
        lo, hi = DESIGN[name]
        block = set(range(lo, hi+1))
        assert not ids.intersection(block)
        ids.update(block)
    data = [dict(seed=41001+i, policy_hash="fixture", terminal=True, complete=True,
                 target=[i+1, 0], mean=[0, 0], sd=[1, 1]) for i in range(30)]
    assert stopped_scale(data, "fixture") == 28
    for invalid in [data[:-1], data+[data[0]], data+[dict(data[0], seed=42001)]]:
        with pytest.raises(ValueError):
            stopped_scale(invalid, "fixture")
    with pytest.raises(ValueError):
        stopped_scale(data, "other")
    for item in data[:3]:
        item["complete"] = False
    assert stopped_scale(data, "fixture") is None
