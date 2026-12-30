"""Frozen historical diagnostics and cross-checks, never operational inputs."""
from pathlib import Path
import numpy as np
import pandas as pd

HERE = Path(__file__).parent


def test_loss_accounting_and_paired_decisions():
    p = pd.read_csv(HERE.parents[1]/"PHASE4B1B_OFFLINE_RESULTS.csv")
    f = pd.read_csv(HERE/"funnel.csv")
    e = pd.read_csv(HERE/"endpoints.csv")
    r = pd.read_csv(HERE/"rows.csv").query("direction==1")
    assert len(p) == 481 and p["final"].sum() == 24
    assert len(e) == 3582 and e.target.count() == 3046
    assert len(f) == 3672 and len(r) == 87
    assert not p.l1_identified.any() and not p.l2_identified.any()
    keys = ["raw_ground", "range_ground", "plane_ground", "narrow_ground",
            "angular_ground", "unmasked_ground", "axial_ground", "strip_ground"]
    assert np.all(np.diff(f[keys].values,axis=1) <= 0)
    assert r[keys].sum().tolist() == [343,319,316,159,3,3,3,0]
    assert (r.observed_bins+r.unknown_bins == 21).all()
    assert r.best_span.max() < .35
    assert (p.l1_crop_intersections == p.l2_crop_intersections).all()
    assert (p[p.final==1].l1_crop_intersections > 0).sum() == 5


def test_prior_and_deletions():
    a = pd.read_csv(HERE/"prior.csv")
    base = a[a.prior_span==70]
    r = pd.read_csv(HERE/"rows.csv")
    paired = r.merge(base,on=["run","row","direction"],validate="one_to_one")
    assert len(paired) == 174
    np.testing.assert_allclose(paired.old_tail_x,paired.old_tail_y)
    assert np.isfinite(base.query("direction==1").old_median).sum() == 0
    assert np.isfinite(a.query("direction==1 and prior_span==35").old_median).sum() == 86
    o = pd.read_csv(HERE/"omissions.csv")
    assert len(o) == 750
    assert o[(o.run.str.endswith("auto11")) & (o.kind=="single") &
             (o.label==27)].max_support_delta.item() > 1.5
