"""Synthetic transverse-model regression tests."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from geozigzag.recon_prob.transverse import (
    TransverseConfig, update_transverse_belief, group_conformal_scale, world_max_score,
)


def view(i, x, y, sides=(-1, 1), yaw=0.0, cov=None):
    rows = tuple(NS(row_id=k, side=s, median_range_m=5.0,
                    median_u_m=4.0, median_v_m=[0.0, 1.3][k] + s * .020,
                    n_lowband_pts=20) for k, s in enumerate(sides))
    return NS(view_id=i, pose=NS(x_m=x, y_m=y, yaw_rad=yaw, cov_xy_yaw=cov),
              row_summaries=rows)


FIT = dict(angle_rad=0., offsets_m=[0., 1.3], u_ref_m=0.)


def test_joint_covariance_and_irregular_rows():
    b = update_transverse_belief([view(0, 0, 0), view(1, 1, 0, (1, -1))], FIT)
    assert b.cov_theta_y.shape == (3, 3)
    assert np.linalg.eigvalsh(b.cov_theta_y).min() > 0
    assert b.y_hat_m[1] - b.y_hat_m[0] == pytest.approx(1.3, abs=.05)
    assert b.sides_seen_per_row == [(1, 1), (1, 1)]
    assert not b.diagnostics["calibrated"]


def test_repeated_pose_does_not_collapse():
    single = update_transverse_belief([view(0, 0, 0)], FIT)
    repeated = update_transverse_belief([view(i, 0, 0) for i in range(50)], FIT)
    np.testing.assert_allclose(single.cov_theta_y, repeated.cov_theta_y, atol=1e-10)


def test_pose_fallback_and_unilateral_bias():
    unknown = update_transverse_belief([view(0, 0, 0)], FIT)
    known = update_transverse_belief([view(0, 0, 0, cov=np.zeros((3, 3)))], FIT)
    assert np.trace(unknown.cov_theta_y) > np.trace(known.cov_theta_y)
    assert unknown.cov_theta_y[1, 1] > .01**2


def test_group_conformal_requires_independent_worlds():
    assert group_conformal_scale([1.] * 18) is None
    assert group_conformal_scale(list(range(1, 20))) == 19
    assert world_max_score([0, 1], [.2, 1.1], [.1, .2]) == pytest.approx(2)


def test_invalid_observation_rejected():
    with pytest.raises(ValueError):
        update_transverse_belief([], FIT)
    with pytest.raises(ValueError):
        update_transverse_belief([view(0, 0, 0, (0, 1))], FIT)


def test_rotation_invariance():
    original = [view(0, 0, 0), view(1, 1, 0, (1, -1))]
    a = update_transverse_belief(original, FIT)
    angle = .71
    c, s = math.cos(angle), math.sin(angle)
    rotated = []
    for v in original:
        x, y = v.pose.x_m, v.pose.y_m
        rotated.append(NS(view_id=v.view_id,
                          pose=NS(x_m=c*x-s*y, y_m=s*x+c*y,
                                  yaw_rad=angle, cov_xy_yaw=None),
                          row_summaries=v.row_summaries))
    b = update_transverse_belief(rotated, dict(FIT, angle_rad=angle))
    assert b.theta_hat_rad == pytest.approx(a.theta_hat_rad + angle)
    np.testing.assert_allclose(b.y_hat_m, a.y_hat_m, atol=1e-9)
    np.testing.assert_allclose(b.cov_theta_y, a.cov_theta_y, atol=1e-9)


def test_heading_uncertainty_propagates_with_covariance():
    b = update_transverse_belief([view(0, 0, 0)], FIT)
    a = np.array([10., 1., 0.])
    assert a @ b.cov_theta_y @ a > b.cov_theta_y[1, 1]


def test_bilateral_bias_and_contradiction():
    one = update_transverse_belief([view(0, 0, 0, (1, 1))], FIT)
    both = update_transverse_belief([view(0, 0, 0, (1, 1)),
                                     view(1, 2, 0, (-1, -1))], FIT)
    assert both.cov_theta_y[1, 1] < one.cov_theta_y[1, 1]
    bad = view(1, 2, 0)
    bad.row_summaries[0].median_v_m += 2
    b = update_transverse_belief([view(0, 0, 0), bad], FIT)
    assert "UNCALIBRATED_RESIDUAL" in b.diagnostics["flags"]


def test_invalid_covariance_rejected():
    with pytest.raises(ValueError):
        update_transverse_belief([view(0, 0, 0, cov=np.diag([1., -1., 1.]))], FIT)
