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


def displaced_scene(angle, shift, observer=11.0):
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, -s], [s, c]])
    shift = np.asarray(shift)
    du, dv = rotation.T @ shift
    fit = dict(angle_rad=angle, offsets_m=[dv - .5, dv + .5],
               spans_m=[[du + 2, du + 20]] * 2, reliable=True)
    cloud = np.array([[20, -.5, .3], [20, .5, .3]] +
                     [[21, y, 0] for y in (-.6, -.4, .4, .6)])
    cloud[:, :2] = cloud[:, :2] @ rotation.T + shift
    views = [dict(points=cloud, pose=[*(rotation @ [observer, y] + shift), angle])
             for y in (-.2, .2)]
    return fit, views


@pytest.mark.parametrize("angle,shift", [(0, [0, 0]), (0, [-11, 0]),
                                        (1.37, [7, -13]), (-2.87, [-31, 29])])
def test_long_field_rigid_frame_invariance(angle, shift):
    fit, advanced = displaced_scene(angle, shift)
    _, initial = displaced_scene(angle, shift, 0)
    assert assess(fit, initial)["status"] == "indeterminate"
    result = assess(fit, initial + advanced)
    assert result["status"] == "confirmed_observed"
    assert result["observed_length_m"] == pytest.approx(18)
    assert result["ground_points"] == 8
    assert result["ground_views"] == 2
    assert result["terminal_points"] == [2, 2]


def test_local_fit_and_survey_cloud_agree():
    from experiments.phase3b.active_fit import _validate
    fit, views = displaced_scene(.37, [11, -2])
    for view in views:
        x, y, yaw = view["pose"]
        c, s = np.cos(yaw), np.sin(yaw)
        local = view["points"].copy()
        local[:, :2] = (local[:, :2] - [x, y]) @ np.array([[c, -s], [s, c]])
        xy, _, _, _ = _validate([dict(points=local, pose=view["pose"], stamp_s=1)])[0]
        np.testing.assert_allclose(xy, view["points"][:, :2], atol=1e-10)
    assert assess(fit, views)["status"] == "confirmed_observed"
