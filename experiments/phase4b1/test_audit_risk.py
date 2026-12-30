"""Independent Level-1 checks motivated by the adversarial review.

Only risk-layer invariants are tested here. Observation filtering and motion
budget cases belong to their respective modules.
"""
from dataclasses import replace
from math import exp, lgamma, log

import numpy as np
import pytest

from geozigzag.recon_prob.mission_risk import (
    MissionGeometry, RiskConfig, RiskGeometry, evaluate_mission_risk, _wilson,
)


def field(y, far=7., near=0., tails=None):
    k = len(y)
    return RiskGeometry(
        theta_rad=0., u_ref_m=0., row_y_m=np.array(y),
        cov_theta_y=np.zeros((k+1, k+1)),
        end_grids_m=tuple(np.array([far]) for _ in y),
        end_probs=tuple(np.ones(1) for _ in y),
        end_tail_probs=np.zeros(k) if tails is None else np.array(tails),
        start_grids_m=tuple(np.array([near]) for _ in y),
        start_probs=tuple(np.ones(1) for _ in y),
        start_tail_probs=np.zeros(k),
    )


def one_aisle():
    return MissionGeometry(
        np.array([[-2., .5], [-1., .5], [8., .5], [9., .5]]),
        ("headland_start", "aisle", "headland_end"), (None, 0, None),
        unknown_exposure_prob=0., bounds_uv_m=(-3., 10., -1., 2.),
    )


def test_adv04_outer_row_omission_is_not_ignored():
    b = replace(field([0., 1.]), outer_omission_prob=.25)
    r = evaluate_mission_risk(b, one_aisle(), n_mc=10000)
    assert r.p_fail_analytical_sum >= .25
    assert r.hazard_prob_mc["omission"] == pytest.approx(.25, abs=.02)
    assert r.p_fail_joint_mc == r.hazard_prob_mc["omission"]


def test_adv05_unequal_row_ends_not_averaged():
    b = field([0., 1., 2., 3.])
    b = replace(b, end_grids_m=tuple(np.array([x]) for x in (7., 12., 12., 7.)))
    m = MissionGeometry(
        np.array([[-2., .5], [-1., .5], [8., .5], [8., 1.5],
                  [-1., 1.5], [-1., 2.5], [8., 2.5], [9., 2.5]]),
        ("headland_start", "aisle", "headland_end", "aisle",
         "headland_start", "aisle", "headland_end"),
        (None, 0, None, 1, None, 2, None),
        0., (-3., 10., -1., 4.),
    )
    r = evaluate_mission_risk(b, m)
    assert r.per_row_early_turn_prob == (0., 1., 1., 0.)
    assert r.hazard_prob_mc["early_turn"] == 1.
    assert r.hazard_prob_mc["coverage"] == 1.


def test_adv09_common_shift_cancels_from_width_but_not_center():
    b = field([0., 1.])
    v = np.array([0., .1, .1])
    common = replace(b, cov_theta_y=np.outer(v, v))
    independent = replace(b, cov_theta_y=np.diag(v*v))
    rc = evaluate_mission_risk(common, one_aisle(), n_mc=10000)
    ri = evaluate_mission_risk(independent, one_aisle(), n_mc=10000)
    assert rc.hazard_prob_mc["narrow_aisle"] == 0.
    assert ri.hazard_prob_mc["narrow_aisle"] > .05
    assert rc.hazard_prob_mc["aisle_clearance"] > 0.


def test_adv10_persistent_heading_uncertainty_amplifies_at_distance():
    b = replace(field([0., 1.]), cov_theta_y=np.diag([np.deg2rad(.6)**2, 0., 0.]))
    near = evaluate_mission_risk(b, one_aisle(), n_mc=10000)
    far_b = replace(b, end_grids_m=(np.array([107.]),)*2)
    m = one_aisle()
    far_path = m.path_xy_m.copy()
    far_path[2:, 0] += 100.
    far_m = replace(m, path_xy_m=far_path, bounds_uv_m=(-3., 110., -1., 2.))
    far = evaluate_mission_risk(far_b, far_m, n_mc=10000)
    assert far.hazard_prob_mc["aisle_clearance"] > near.hazard_prob_mc["aisle_clearance"]
    assert far.p_fail_analytical_sum >= far.p_fail_joint_mc - .02


def test_adv12_occluded_interior_row_cannot_hide_open_tail():
    b = field([0., 1., 2.])
    b = replace(b, end_probs=(np.ones(1), np.array([.7]), np.ones(1)),
                end_tail_probs=np.array([0., .3, 0.]))
    r = evaluate_mission_risk(b, one_aisle(), n_mc=10000)
    assert r.per_row_early_turn_prob[1] == pytest.approx(.3)
    assert r.p_fail_analytical_sum == 1.  # second aisle has no planned pass
    assert r.hazard_prob_mc["early_turn"] == pytest.approx(.3, abs=.02)


def test_adv14_narrow_aisle_with_explicit_envelope():
    b = field([0., .68])
    m = one_aisle()
    path = m.path_xy_m.copy()
    path[:, 1] = .34
    c = RiskConfig(body_radius_m=.30, stem_radius_m=.018,
                   tracking_margin_m=.045, clearance_m=0.)
    r = evaluate_mission_risk(b, replace(m, path_xy_m=path), config=c)
    assert r.hazard_prob_mc["narrow_aisle"] == 1.
    assert r.p_fail_analytical_sum == 1.


@pytest.mark.parametrize("p,threshold", [(.06, .05), (.025, .02)])
def test_adv13_wilson_gate_reduces_false_acceptance(p, threshold):
    # Exact binomial probabilities, not an assertion of physical calibration.
    n = 800
    def mass(k):
        return exp(lgamma(n+1)-lgamma(k+1)-lgamma(n-k+1)
                   + k*log(p)+(n-k)*log(1-p))
    naive = sum(mass(k) for k in range(n+1) if k/n <= threshold)
    guarded = sum(mass(k) for k in range(n+1) if _wilson(k, n)[1] <= threshold)
    assert 0 < guarded < naive
    assert _wilson(round(threshold*n), n)[1] > threshold
