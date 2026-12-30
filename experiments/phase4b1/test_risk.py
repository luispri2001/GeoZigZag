"""Synthetic tests and repeatable Monte Carlo precision study."""
from dataclasses import replace
import argparse
import csv
import sys

import numpy as np
import pytest

from geozigzag.recon_prob.mission_risk import (
    RiskGeometry, MissionGeometry, RiskConfig, evaluate_mission_risk,
)


def example():
    grids = (np.array([10.]),) * 2
    probs = (np.array([1.]),) * 2
    b = RiskGeometry(0., 0., np.array([0., 1.]), np.zeros((3, 3)),
                     grids, probs, np.zeros(2),
                     (np.array([0.]),) * 2, probs, np.zeros(2))
    m = MissionGeometry(np.array([[-2., .5], [-1., .5], [11., .5], [12., .5]]),
                        ("headland_start", "aisle", "headland_end"),
                        (None, 0, None), 0., (-3., 13., -1., 2.))
    return b, m


def test_nominal_and_reproducibility():
    b, m = example()
    r = evaluate_mission_risk(b, m, n_mc=800)
    assert r == evaluate_mission_risk(b, m, n_mc=800)
    assert r.p_fail_joint_mc == 0
    assert r.p_fail_analytical_sum == 0
    assert r.mc_interval_95[1] > 0
    assert r.evidence_complete


def test_actual_path_and_orientation_not_just_nominal_centers():
    b, m = example()
    path = m.path_xy_m.copy()
    path[2, 1] = .1
    r = evaluate_mission_risk(b, replace(m, path_xy_m=path))
    assert r.hazard_prob_mc["aisle_clearance"] == 1
    assert r.p_fail_analytical_sum == 1
    path = m.path_xy_m.copy()
    b = replace(b, cov_theta_y=np.diag([np.deg2rad(2.)**2, 0., 0.]))
    r = evaluate_mission_risk(b, m, n_mc=10000)
    assert r.hazard_prob_mc["aisle_clearance"] > .5
    assert r.p_fail_analytical_sum >= r.p_fail_joint_mc - .02


def test_shared_covariance_cross_terms():
    b, m = example()
    # Correlation between heading and row offsets cancels displacement at u=10.
    v = np.array([.01, -.1, -.1])
    correlated = replace(b, cov_theta_y=np.outer(v, v))
    independent = replace(b, cov_theta_y=np.diag(v*v))
    a = evaluate_mission_risk(correlated, m, n_mc=5000)
    d = evaluate_mission_risk(independent, m, n_mc=5000)
    assert a.p_fail_analytical_sum != d.p_fail_analytical_sum


def test_individual_ends_and_open_tail():
    b, m = example()
    b = replace(b, end_grids_m=(np.array([10.]), np.array([12.])))
    r = evaluate_mission_risk(b, m)
    assert r.per_row_early_turn_prob == (0., 1.)
    assert r.hazard_prob_mc["early_turn"] == 1
    b, m = example()
    b = replace(b, end_probs=(np.array([.9]), np.array([1.])),
                end_tail_probs=np.array([.1, 0.]))
    r = evaluate_mission_risk(b, m, n_mc=10000)
    assert r.per_row_early_turn_prob[0] == pytest.approx(.1)
    assert r.hazard_prob_mc["early_turn"] == pytest.approx(.1, abs=.015)
    assert np.isinf(r.cvar95_shortfall_m)
    assert r.p_fail_analytical_sum >= .1 - 1e-10


def test_missing_evidence_and_boundaries_fail_closed():
    b, m = example()
    assert evaluate_mission_risk(b, replace(m, unknown_exposure_prob=None)).p_fail_joint_mc == 1
    assert evaluate_mission_risk(b, replace(m, bounds_uv_m=None)).p_fail_joint_mc == 1
    assert evaluate_mission_risk(replace(b, start_grids_m=None, start_probs=None,
                                       start_tail_probs=None), m).p_fail_joint_mc == 1
    assert not evaluate_mission_risk(b, replace(m, unknown_exposure_prob=None)).evidence_complete
    assert evaluate_mission_risk(b, replace(m, bounds_uv_m=(-1., 13., -1., 2.))).hazard_prob_mc["boundary"] == 1


def test_coverage_narrow_and_invalid_input():
    b, m = example()
    b = replace(b, row_y_m=np.array([0., .7]))
    assert evaluate_mission_risk(b, m).hazard_prob_mc["narrow_aisle"] == 1
    b, m = example()
    path = m.path_xy_m.copy()
    path[1, 0], path[2, 0] = 4., 6.
    r = evaluate_mission_risk(b, replace(m, path_xy_m=path))
    assert r.hazard_prob_mc["coverage"] == 1
    with pytest.raises(ValueError):
        evaluate_mission_risk(replace(b, cov_theta_y=np.diag([-1., 0., 0.])), m)
    with pytest.raises(ValueError):
        evaluate_mission_risk(b, replace(m, aisle_pairs=(None, 8, None)))
    with pytest.raises(ValueError):
        evaluate_mission_risk(replace(b, end_tail_probs=np.array([.2, 0.])), m)


def test_fixed_basis_translation_invariance():
    b, m = example()
    shift = 41.
    b2 = replace(b, u_ref_m=b.u_ref_m+shift,
                 end_grids_m=tuple(g+shift for g in b.end_grids_m),
                 start_grids_m=tuple(g+shift for g in b.start_grids_m))
    m2 = replace(m, path_xy_m=m.path_xy_m+np.array([shift, 0.]),
                 bounds_uv_m=(38., 54., -1., 2.))
    assert evaluate_mission_risk(b, m) == evaluate_mission_risk(b2, m2)


def convergence():
    """Known Bernoulli omission probability isolates MC sampling error."""
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(["true_p", "draws", "replicates", "mean", "rmse",
                     "mean_wilson_width", "wilson_coverage"])
    b, m = example()
    for truth in (.02, .05):
        for n in (200, 800, 3200, 12800):
            reports = [evaluate_mission_risk(replace(b, outer_omission_prob=truth),
                        m, n_mc=n, seed=1000+i) for i in range(24)]
            vals = np.array([r.p_fail_joint_mc for r in reports])
            width = np.mean([r.mc_interval_95[1]-r.mc_interval_95[0] for r in reports])
            cover = np.mean([r.mc_interval_95[0] <= truth <= r.mc_interval_95[1] for r in reports])
            writer.writerow([truth, n, len(vals), f"{vals.mean():.6f}",
                             f"{np.sqrt(np.mean((vals-truth)**2)):.6f}",
                             f"{width:.6f}", f"{cover:.6f}"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--convergence", action="store_true", required=True)
    parser.parse_args()
    convergence()

def test_near_open_tail_and_far_open_tail_are_comonotonic_in_length():
    from geozigzag.recon_prob.mission_risk import _sample_endpoint
    ranks = np.array([.01, .5, .99])
    grid = np.array([0., 1.])
    near = _sample_endpoint((grid, np.array([.4, .4]), .2), 1-ranks, -1)
    far = _sample_endpoint((grid+10, np.array([.4, .4]), .2), ranks, 1)
    assert np.isneginf(near[-1])
    assert np.isposinf(far[-1])
