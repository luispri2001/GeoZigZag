"""Synthetic longitudinal invariants. No simulator or ground-truth inputs."""
import json
import math
from dataclasses import replace
import numpy as np
import pytest
from geozigzag.recon_prob.longitudinal import (
    LongitudinalConfig, RowEvidence, RowLongitudinalBelief, init_belief, update_belief,
)


def evidence(view=0, row=0, direction=1, end=10., pose=None, ground=True):
    d = direction
    crop = d * np.linspace(end - .6, end, 15)
    gnd = d * np.linspace(end + .3, end + 2.3, 21) if ground else np.empty(0)
    return RowEvidence(row, view, pose or (view * 2., 0., 0.), crop, gnd,
                       -35., 35., direction=d, ground_plane_residual_m=.02)


def fold(items, cfg=None, row=0, direction=1):
    b = init_belief(row, cfg, direction)
    for e in items:
        b = update_belief(b, e)
    return b


def test_confirmed_requires_multiple_independent_views():
    b = fold([evidence()])
    assert b.epistemic_state != "OBSERVED_CONFIRMED"
    b = fold([evidence(i) for i in range(3)])
    assert b.epistemic_state == "OBSERVED_CONFIRMED"
    assert abs(b.quantile(.5) - 10) < .3
    assert b.n_eff_ground_views >= 1.65
    assert b.n_eff_terminal_views >= 1.5
    p, tail = b.probabilities()
    assert np.isclose(p.sum() + tail, 1)


def test_open_tail_and_censoring_beyond_sensor_horizon():
    es = [replace(evidence(i, end=17), u_vis_max=17., u_ground_pts=np.empty(0))
          for i in range(3)]
    b = fold(es)
    assert b.probabilities()[1] > .25
    assert math.isinf(b.quantile(.975))
    assert b.epistemic_state != "OBSERVED_CONFIRMED"
    # Missing views do not change relative probabilities or effective evidence.
    missing = replace(evidence(9), u_crop_pts=np.empty(0), u_ground_pts=np.array([80., np.nan]))
    after = update_belief(b, missing)
    assert np.array_equal(after.log_post, b.log_post)
    assert after.log_tail == b.log_tail


def test_ground_beyond_horizon_cannot_resolve_open_bin():
    e = replace(evidence(end=34), u_vis_max=50., u_ground_pts=np.linspace(36, 39, 20))
    b = fold([e])
    assert b.n_eff_ground_views == 0
    assert b.epistemic_state != "OBSERVED_CONFIRMED"


def test_repeated_and_near_identical_views_do_not_confirm():
    b = fold([evidence(i, pose=(.04 * (-1)**i, 0., 0.)) for i in range(20)])
    assert b.n_eff_ground_views < 1.65
    assert b.epistemic_state != "OBSERVED_CONFIRMED"
    again = update_belief(b, evidence(0))
    assert again is b
    identical = fold([evidence(i, pose=(0., 0., 0.)) for i in range(20)])
    assert identical.n_eff_ground_views == 1
    assert identical.n_eff_terminal_views == 1


def test_missing_unverified_and_oblique_ground_is_not_free_space():
    e = evidence()
    for bad in (replace(e, ground_plane_residual_m=None),
                replace(e, ground_plane_residual_m=.1),
                replace(e, incidence_rad=math.pi / 2),
                replace(e, u_ground_pts=np.array([np.nan, np.inf]))):
        b = fold([bad])
        assert b.n_eff_ground_views == 0
        assert b.epistemic_state != "OBSERVED_CONFIRMED"


def test_disconnected_or_short_ground_gap_is_not_headland():
    e = evidence()
    sparse = np.array([10.3, 10.4, 10.5, 11.6, 11.7, 11.8])
    b = fold([replace(e, u_ground_pts=sparse)])
    assert b.n_eff_ground_views == 0


def test_individual_rows_and_opposite_end():
    # Two observed ends and two truncated by range, as a synthetic D06 analogue.
    rows = []
    for row in range(4):
        rows.append(fold([evidence(i, row=row, end=10 if row < 2 else 4,
                                   ground=row < 2) for i in range(3)], row=row))
    assert all(r.epistemic_state == "OBSERVED_CONFIRMED" for r in rows[:2])
    assert all(r.epistemic_state != "OBSERVED_CONFIRMED" for r in rows[2:])
    near = fold([evidence(i, direction=-1) for i in range(3)], direction=-1)
    assert near.epistemic_state == "OBSERVED_CONFIRMED"
    assert abs(near.quantile(.5) + 10) < .3
    assert near.quantile(.025) < near.quantile(.975)
    assert near.early_turn_risk(-9) > .9


def test_contradiction_resets_and_blocks_confirmation():
    b = fold([evidence(i) for i in range(3)])
    old_risk = b.early_turn_risk(12)
    b = update_belief(b, evidence(4, end=15, ground=False))
    assert b.epistemic_state == "CONTRADICTORY"
    assert b.contradiction_events
    assert b.early_turn_risk(12) > old_risk


@pytest.mark.parametrize("direction", [-1, 1])
def test_translation_and_pose_rotation_equivariance(direction):
    # Shift physical u and grid together, keeping the signed coordinate aligned.
    shift = 11.
    cfg = LongitudinalConfig()
    shifted_cfg = replace(cfg, prior_origin_m=cfg.prior_origin_m + direction*shift,
                          u_min=cfg.u_min + direction*shift,
                          u_max=cfg.u_max + direction*shift)
    seq = [evidence(i, direction=direction) for i in range(3)]
    base = fold(seq, cfg, direction=direction)
    transformed = []
    for e in seq:
        x, y, yaw = e.pose_xy_yaw
        # Rotate and translate survey poses; row projections shift by +11 m.
        transformed.append(replace(e, pose_xy_yaw=(-y+shift, x+3, yaw+math.pi/2),
            u_crop_pts=e.u_crop_pts+shift, u_ground_pts=e.u_ground_pts+shift,
            u_vis_min=e.u_vis_min+shift, u_vis_max=e.u_vis_max+shift))
    moved = fold(transformed, shifted_cfg, direction=direction)
    assert np.allclose(base.log_post, moved.log_post, atol=1e-10)
    assert np.isclose(base.log_tail, moved.log_tail)
    assert np.isclose(moved.quantile(.5), base.quantile(.5) + shift)
    assert moved.epistemic_state == base.epistemic_state


def test_long_field_and_incremental_advancement():
    cfg = LongitudinalConfig()
    b = init_belief(0, cfg)
    for i in range(3):
        e = replace(evidence(i, end=18, ground=False), u_vis_max=18.)
        b = update_belief(b, e)
    assert b.epistemic_state != "OBSERVED_CONFIRMED"
    assert math.isinf(b.quantile(.975))
    for i in range(3, 7):
        b = update_belief(b, evidence(i, end=30))
    assert b.epistemic_state == "OBSERVED_CONFIRMED"
    assert abs(b.quantile(.5) - 30) < .3


def test_json_roundtrip_and_input_validation():
    b = fold([evidence(i) for i in range(3)])
    data = json.loads(json.dumps(b.to_dict(), allow_nan=False))
    restored = RowLongitudinalBelief.from_dict(data)
    assert restored.to_dict() == b.to_dict()
    assert update_belief(restored, evidence(4)).to_dict() == update_belief(b, evidence(4)).to_dict()
    with pytest.raises(ValueError):
        update_belief(b, replace(evidence(5), frame_id="local"))
    with pytest.raises(ValueError):
        update_belief(b, replace(evidence(5), row_id=7))
    with pytest.raises(ValueError):
        update_belief(b, replace(evidence(5), u_vis_min=36))


def test_empty_view_does_not_discount_later_valid_evidence():
    empty = replace(evidence(0), u_crop_pts=np.empty(0), u_ground_pts=np.empty(0))
    b = fold([empty, evidence(1, pose=(0., 0., 0.))])
    assert b.n_eff_ground_views == 1
    assert b.n_eff_terminal_views == 1


def test_correlated_contradiction_still_blocks_confirmation():
    b = fold([evidence(i) for i in range(3)])
    b = update_belief(b, evidence(4, end=15, pose=(4., 0., 0.), ground=False))
    assert b.epistemic_state == "CONTRADICTORY"
