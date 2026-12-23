import numpy as np
import pytest
from geozigzag.longitudinal import assess
from geozigzag.auto_recon import (
    build_geographic_reconstruction,
    plan_gps_mission_from_recon,
)
from tests.test_phase3c_api import _fake_decision


def test_indeterminate_cannot_be_edited_away(tmp_path):
    d = _fake_decision()
    d.pop("longitudinal", None)
    geo = build_geographic_reconstruction(d)
    for edits in [
        None,
        {"row_length_m": 18},
        {"s_end_m": 20},
        {"confirm_length": True},
        {"confirm_length": "true", "row_length_m": 18},
    ]:
        with pytest.raises(ValueError, match="length"):
            plan_gps_mission_from_recon(geo, edits, export_dir=tmp_path)
    assert not list(tmp_path.iterdir())
    m = plan_gps_mission_from_recon(geo, {"confirm_length": True, "row_length_m": 18})
    assert m["geometry"]["longitudinal"]["status"] == "operator_confirmed"
    assert m["geometry"]["longitudinal"]["observed_length_m"] == 7


def test_end_needs_crop_and_positive_beyond_evidence():
    f = dict(
        offsets_m=[-0.5, 0.5], angle_rad=0, spans_m=[[2, 9], [2, 9]], reliable=True
    )
    crop = [[9, y, 0.3] for y in [-0.5, 0.5]]
    ground = [[10, y, 0] for y in [-0.6, -0.4, 0.4, 0.6]]

    def run(points):
        return assess(
            f,
            [
                dict(points=np.array(points), pose=[0, 0, 0]),
                dict(points=np.array(points), pose=[0, 0.6, 0]),
            ],
        )["status"]

    assert run(crop + ground) == "confirmed_observed"
    assert run(crop) == "indeterminate"
    assert run(crop[:1] + ground) == "indeterminate"
    assert run(crop + ground + [[11, 0.5, 0.5]] * 3) == "indeterminate"
