"""Mechanism tests written before the alternate estimators."""
from dataclasses import replace
import math
import numpy as np
from geozigzag.recon_prob.longitudinal import RowEvidence, LongitudinalConfig
from geozigzag.recon_prob.observability import compare


def obs(i, end=7., length=2.5, sign=1):
    return RowEvidence(0, i, (2*i, 1., 0.), sign*np.linspace(1., end, 100),
                       sign*np.linspace(end+.3, end+.3+length, 28) if length else (),
                       -15., 15., sign, 0., .01)


def test_open_and_censored_are_distinct():
    for d in (-1, 1):
        a,b = compare([obs(i, sign=d) for i in range(4)])
        assert a.identified and b.identified
        assert abs(b.estimate-d*7) < .5
        a,b = compare([obs(i, length=0., sign=d) for i in range(8)])
        assert a.support == b.support == d*7
        assert a.estimate is b.estimate is None and b.tail > .05
        assert not math.isfinite(a.high if d==1 else a.low)


def test_single_return_is_support_not_confirmation():
    a,b = compare([replace(obs(0), u_crop_pts=[1., 1.1, 1.2, 7.])])
    assert a.support == b.support == 7.
    assert not a.identified and not b.identified


def test_false_strip_requires_independent_recovery():
    first = obs(0, 4.)
    assert all(x.conflict for x in compare([first, obs(1, 12.)]))
    repeated = [replace(obs(i, 12.), pose_xy_yaw=(2., 1., 0.)) for i in range(1, 5)]
    assert all(x.conflict for x in compare([first]+repeated))
    clean = [obs(i, 12.) for i in range(2, 6)]
    assert all(x.recovered and x.identified for x in compare([first]+clean))
    assert all(x.conflict and not x.identified for x in compare([first, obs(1,4.)]+clean))


def test_clipped_gap_and_oblique_floor_do_not_close_interval():
    for series in ([replace(obs(i, length=1.6), u_vis_max=8.95) for i in range(5)],
                   [replace(obs(i), incidence_rad=1.4) for i in range(5)],
                   [replace(obs(i), ground_plane_residual_m=None) for i in range(5)]):
        assert not any(x.identified for x in compare(series))


def test_grid_expansion_and_duplicate_invariance():
    seq = [obs(i) for i in range(3)]
    a,b = compare(seq)
    assert (a,b) == compare(seq+[seq[-1]])
    _, big = compare(seq, LongitudinalConfig(u_min=-100., u_max=100.))
    assert abs(big.estimate-b.estimate) < 1e-8
    for x in compare([replace(obs(i,42.,0.),u_vis_max=43.) for i in range(5)]):
        assert not x.identified and x.estimate is None


def test_unbounded_prior_never_masquerades_as_start():
    a,b = compare([obs(i, sign=-1, length=0.) for i in range(5)])
    assert b.estimate is None and a.support == -7.


def test_sparse_terminal_return_survives_without_becoming_a_strip():
    from geozigzag.recon_prob.observability import extract
    from geozigzag.recon_prob.obs_adapter import PoseEstimate, LOCAL, SURVEY
    points = np.column_stack((np.r_[np.linspace(1., 3., 200), 7.], np.zeros(201), np.full(201,.12)))
    data = extract(dict(view_id=1, pose=PoseEstimate(0.,0.,0.,0.), points=points, local=points,
                        local_frame=LOCAL, points_frame=SURVEY, valid_depth=np.ones(len(points), bool)),
                   dict(offsets_m=[0.,1.], angle_rad=0.))
    assert max(data[0].u_crop_pts) == 7.
    assert not len(data[0].u_ground_pts)


def test_unsupported_far_weed_is_not_an_endpoint_bound():
    weed = replace(obs(0), u_crop_pts=[2.,4.,6.8,10.7,10.8])
    series = [weed]+[obs(i) for i in range(1,5)]
    for x in compare(series):
        assert x.support == 10.8
        assert x.low <= 7. and not x.identified


def test_identical_pose_cannot_close_a_field():
    copies = [replace(obs(0), view_id=i) for i in range(100)]
    assert all(not x.identified and x.terminal == 1 for x in compare(copies))


def test_unequal_endpoints_and_late_continuation():
    short = compare([obs(i) for i in range(4)])
    long = compare([obs(i,12.) for i in range(4)])
    assert all(a.high < b.low for a,b in zip(short,long))
    assert all(x.conflict and not x.identified for x in compare(
        [obs(i) for i in range(4)]+[obs(4,12.)]))
