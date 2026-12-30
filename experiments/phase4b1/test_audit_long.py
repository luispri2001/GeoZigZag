"""Independent synthetic checks inspired by the external adversarial review."""
from dataclasses import replace
import math
import numpy as np
from geozigzag.recon_prob.longitudinal import (
    LongitudinalConfig, RowEvidence, init_belief, update_belief,
)


def ev(i, crop, ground=(), *, pose=None, upper=35., residual=.02, angle=0.):
    return RowEvidence(0, i, pose or (2.*i, 0., 0.), np.asarray(crop),
                       np.asarray(ground), -35., upper, incidence_rad=angle,
                       ground_plane_residual_m=residual)


def run(views, cfg=None):
    b = init_belief(0, cfg)
    for v in views:
        b = update_belief(b, v)
    return b


def test_stationary_stream_does_not_accumulate_support():
    one = ev(0, np.linspace(1, 9.7, 18), np.linspace(10.05, 11.65, 16),
             pose=(0., -1.5, 0.), upper=11.7)
    b = run([replace(one, view_id=i) for i in range(100)])
    assert b.n_eff_ground_views <= 1
    assert b.epistemic_state != "OBSERVED_CONFIRMED"


def test_clipped_internal_gap_does_not_confirm():
    b = run([ev(i, np.linspace(1, 9, 18), np.linspace(9.25, 10.85, 16),
                upper=10.90) for i in range(3)])
    assert b.n_eff_ground_views == 0
    assert b.epistemic_state != "OBSERVED_CONFIRMED"


def test_open_field_and_occluded_row_remain_unresolved():
    b = run([ev(i, np.linspace(i*6, i*6+11.5, 25), upper=i*6+11.7)
             for i in range(6)])
    assert b.epistemic_state != "OBSERVED_CONFIRMED"
    assert not math.isfinite(b.quantile(.975))
    assert b.n_eff_ground_views == 0


def test_reversed_incidence_is_axial_but_perpendicular_is_not():
    crop, ground = np.linspace(1, 7, 20), np.linspace(7.4, 9.5, 20)
    a = run([ev(i, crop, ground) for i in range(3)])
    reverse = run([ev(i, crop, ground, angle=math.pi) for i in range(3)])
    side = run([ev(i, crop, ground, angle=math.pi/2) for i in range(3)])
    assert np.allclose(a.log_post, reverse.log_post)
    assert a.n_eff_ground_views == reverse.n_eff_ground_views
    assert side.n_eff_ground_views == 0


def test_nested_grid_prior_is_consistent():
    # The same survival law, with different numerical truncation points.
    cfg = LongitudinalConfig(u_min=0., u_max=35.)
    big = replace(cfg, u_max=100.)
    a, b = init_belief(0, cfg), init_belief(0, big)
    pa, ta = a.probabilities()
    pb, tb = b.probabilities()
    # Ignore the half-cell boundary convention when comparing common cells.
    assert np.allclose(pa[1:-1], pb[1:len(pa)-1], atol=1e-12)
    assert ta > tb
    ea = ev(0, np.linspace(4, 13.5, 20), np.linspace(13.9, 15.4, 15), upper=15.5)
    ba, bb = update_belief(a, ea), update_belief(b, ea)
    assert abs(ba.early_turn_risk(14.35, .35) -
               bb.early_turn_risk(14.35, .35)) < .01


def test_bad_ground_residual_and_late_continuation_block_confirmation():
    b = run([ev(i, np.linspace(1, 7, 20), np.linspace(7.4, 9.5, 20),
                residual=.085) for i in range(3)])
    assert b.n_eff_ground_views == 0
    assert b.epistemic_state != "OBSERVED_CONFIRMED"
    b = run([ev(i, np.linspace(1, 9.7, 18), np.linspace(10.05, 11.65, 16))
             for i in range(2)])
    b = update_belief(b, ev(2, np.linspace(4.5, 15.1, 28)))
    assert b.epistemic_state == "CONTRADICTORY"
    assert b.early_turn_risk(10.55, .35) > .20


def test_isolated_far_weed_does_not_hide_later_ground():
    views = [ev(0, [2., 4., 6.8, 10.7, 10.8], np.linspace(7.4, 9.8, 18))]
    views += [ev(i, np.linspace(1, 7, 20), np.linspace(7.4, 10.5, 22))
              for i in range(1, 4)]
    b = run(views)
    assert b.n_eff_ground_views >= 1.65
    assert any(v["ground_start"] is not None for v in b.history[1:])


def test_single_false_ground_cannot_authorize_after_crop_continuation():
    views = [ev(0, np.linspace(1, 4, 10), np.linspace(4.4, 6, 12))]
    views += [ev(i, np.linspace(2.5, 12, 25), np.linspace(12.4, 14.5, 18))
              for i in range(1, 4)]
    b = run(views)
    assert b.epistemic_state == "CONTRADICTORY"
    # Explicitly rebuild only from externally verified clean evidence.
    clean = run(views[1:])
    assert clean.epistemic_state == "OBSERVED_CONFIRMED"


def test_symmetric_horizon_expansion_leaves_physical_prior_fixed():
    risks = []
    for horizon in (35., 100.):
        cfg = LongitudinalConfig(u_min=-horizon, u_max=horizon)
        one = ev(0, np.linspace(4, 13.5, 20), np.linspace(13.9, 15.4, 15), upper=15.5)
        risks.append(run([one], cfg).early_turn_risk(14.35, .35))
    assert abs(risks[0]-risks[1]) < 1e-6


def test_continuous_open_headland_to_clip_vs_short_censored_gap():
    clear = run([ev(i, np.linspace(.5, 7., 30), np.linspace(7.35, 14.95, 50),
                    upper=15.) for i in range(4)])
    assert clear.epistemic_state == "OBSERVED_CONFIRMED"
    gap = run([ev(i, np.linspace(1., 9., 18), np.linspace(9.25, 10.85, 16),
                  upper=10.9) for i in range(3)])
    assert gap.early_turn_risk(9.85, .35) > .05
