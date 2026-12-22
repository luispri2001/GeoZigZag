import json
import pytest
from experiments.phase3a.runtime import check_storage, verify_axes, load_cornfield_opts


def test_storage():
    with pytest.raises(RuntimeError):
        check_storage(16 * 1024**3, 60)
    check_storage(24 * 1024**3, 60)


def test_axes():
    assert verify_axes([(42.6, -5.57), (42.6, -5.56998781657069), (42.6000090009319, -5.57)]) < .003
    with pytest.raises(ValueError):
        verify_axes([(42.6, -5.57), (42.6, -5.570012), (42.599991, -5.57)])


def test_load_cornfield_opts(tmp_path):
    assert load_cornfield_opts(None) == {}
    p = tmp_path / "opts.json"
    p.write_text(json.dumps({
        "plant_spacing_m": 0.28,
        "plant_jitter_m": 0.04,
        "scale_range": [0.22, 0.28],
        "canopy_collision_enabled": False,
    }))
    opts = load_cornfield_opts(str(p))
    assert opts["plant_spacing_m"] == 0.28
    assert opts["scale_range"] == (0.22, 0.28)
    p.write_text(json.dumps({"bad_key": 1}))
    with pytest.raises(ValueError):
        load_cornfield_opts(str(p))
