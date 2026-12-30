"""Independent synthetic transverse adversarial checks inspired by Neon."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from geozigzag.recon_prob.transverse import (
    conservative_transverse_fallback, update_transverse_belief,
)


def make_views(sides, *, offsets=(0., 1., 2., 3.), slope=.0024, yaw_error=0.):
    result = []
    for i, side in enumerate(sides):
        u = 2.5 + (i % 7) * 1.5
        rows = tuple(NS(row_id=k, side=side, median_range_m=u, median_u_m=u,
                        median_v_m=v + side * (.008 + slope*u) + u*yaw_error,
                        n_lowband_pts=20) for k, v in enumerate(offsets))
        result.append(NS(view_id=i, row_summaries=rows,
                         pose=NS(x_m=i*.9, y_m=-2. if side < 0 else 4.,
                                 yaw_rad=0., cov_xy_yaw=None)))
    return result


FIT = dict(angle_rad=0., offsets_m=[0., 1., 2., 3.])


def test_stationary_stream_not_independent():
    views = make_views([1] * 100)
    for v in views:
        v.pose = views[0].pose
    a = update_transverse_belief(views[:1], FIT)
    b = update_transverse_belief(views, FIT)
    np.testing.assert_allclose(a.cov_theta_y, b.cov_theta_y, atol=1e-12)
    assert b.diagnostics["effective_views"] == pytest.approx(1.)


def test_dense_canopy_unilateral_is_flagged():
    b = update_transverse_belief(make_views([1]*12, slope=.008), FIT)
    assert b.diagnostics["unilateral_rows"] == [0, 1, 2, 3]
    assert "UNILATERAL_ROWS" in b.diagnostics["flags"]
    assert b.cov_theta_y[1, 1] > .01**2
    assert np.isfinite(b.diagnostics["theta_bias_slope_correlation"])


def test_bilateral_evidence_reduces_center_uncertainty():
    a = update_transverse_belief(make_views([1]*12), FIT)
    b = update_transverse_belief(make_views([-1, 1]*6), FIT)
    assert b.cov_theta_y[1, 1] < a.cov_theta_y[1, 1]
    assert not b.diagnostics["unilateral_rows"]


def test_shared_pose_shift_cancels_from_width():
    b = update_transverse_belief(make_views([-1, 1]*4), FIT)
    S = b.cov_theta_y
    width_var = S[1, 1] + S[2, 2] - 2*S[1, 2]
    independent_var = S[1, 1] + S[2, 2]
    assert S[1, 2] > 0
    assert width_var < .85 * independent_var


def test_persistent_heading_floor_and_long_range_propagation():
    b = update_transverse_belief(make_views([-1, 1]*20, yaw_error=math.radians(.6)), FIT)
    assert b.cov_theta_y[0, 0] >= .007**2
    a = np.array([18., 1., 0., 0., 0.])
    assert a @ b.cov_theta_y @ a > b.cov_theta_y[1, 1]


def test_narrow_aisle_not_uniformized():
    fit = dict(angle_rad=0., offsets_m=[0., .68, 1.85, 3.2])
    b = update_transverse_belief(make_views([-1, 1]*4, offsets=fit["offsets_m"]), fit)
    assert b.y_hat_m[1] - b.y_hat_m[0] < .726
    assert b.y_hat_m[2] - b.y_hat_m[1] > 1.


def test_fallback_is_broad_and_explicitly_uncalibrated():
    b = conservative_transverse_fallback(FIT)
    assert b.conformal_scale_kappa is None
    assert not b.diagnostics["calibrated"]
    assert not b.diagnostics["commit_allowed"]
    assert b.cov_theta_y[0, 0] >= math.radians(3)**2
    assert b.cov_theta_y[1, 2] > 0
    assert np.linalg.eigvalsh(b.cov_theta_y).min() > 0


def test_conformal_inflation_reaches_joint_covariance():
    from geozigzag.recon_prob.transverse import TransverseConfig
    views = make_views([-1, 1]*3)
    raw = update_transverse_belief(views, FIT)
    inflated = update_transverse_belief(views, FIT, TransverseConfig(
        conformal_scale_kappa=5., conformal_floor_m=.10))
    expected = raw.cov_theta_y * 25
    expected[1:, 1:] += np.eye(4) * .10**2
    np.testing.assert_allclose(inflated.cov_theta_y, expected)
    assert inflated.diagnostics["calibrated"]


def test_stationary_microjitter_never_increases_effective_views():
    rng = np.random.default_rng(12)
    views = make_views([1]*100)
    for v in views:
        v.pose.x_m = rng.normal(0., .003)
        v.pose.y_m = -1.5 + rng.normal(0., .003)
    b = update_transverse_belief(views, FIT)
    assert b.diagnostics["effective_views"] == pytest.approx(1.)


def test_correlated_gross_residual_cannot_be_diluted():
    rng = np.random.default_rng(77)
    views = make_views([-1]*30)
    for i, v in enumerate(views):
        v.pose.x_m = rng.normal(0., .005)
        v.pose.y_m = -1.5 + rng.normal(0., .005)
        for k, row in enumerate(v.row_summaries):
            row.median_v_m = k + ((.18 if i % 2 == 0 else -.18) if k in (1, 2) else 0.)
    b = update_transverse_belief(views, FIT)
    assert b.diagnostics["effective_views"] == pytest.approx(1.)
    assert "UNCALIBRATED_RESIDUAL" in b.diagnostics["flags"]
    assert b.diagnostics["max_residual_z"] > 4.5


@pytest.mark.parametrize("kwargs", [
    {"conformal_scale_kappa": float("nan")}, {"conformal_scale_kappa": 0.},
    {"conformal_floor_m": -1.}, {"range_sd_per_m": float("nan")},
    {"stationary_xy_m": 0.}, {"b1_mean": float("inf")},
])
def test_bad_configuration_rejected(kwargs):
    from geozigzag.recon_prob.transverse import TransverseConfig
    with pytest.raises(ValueError):
        update_transverse_belief(make_views([-1, 1]), FIT, TransverseConfig(**kwargs))
