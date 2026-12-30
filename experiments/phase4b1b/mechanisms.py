"""One-factor prior perturbations, exact pooled L0 evidence and post-hoc scoring."""
import math
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import pandas as pd
from experiments.phase4b1.replay import read, histories, load_views, infer, evaluate, csv_out
from geozigzag.recon_prob.belief import Belief
from geozigzag.recon_prob.obs_adapter import rotate
from geozigzag.longitudinal import assess

HERE = Path(__file__).parent


def run_trial(pair):
    run, path = pair
    dec, views = load_views(path)
    read(path, views, dec)
    outputs, b = infer(run, dec, views)
    fit = dec["history"][-1]["fit"]
    theta = fit["angle_rad"]
    end = np.percentile(np.asarray(fit["spans_m"])[:, 1], 75)
    offsets = np.asarray(fit["offsets_m"])
    counts = np.zeros(len(offsets), int)
    total = 0
    for v in views:
        px, py, yaw = v["pose"]
        forward = px*np.cos(theta)+py*np.sin(theta)
        x, y, z = v["points"].T
        u = x*np.cos(theta)+y*np.sin(theta)
        q = y*np.cos(theta)-x*np.sin(theta)
        ahead = (x-px)*np.cos(yaw)+(y-py)*np.sin(yaw)
        if 0 < end+.85-forward < 15-1e-9 and np.cos(yaw-theta) > 0:
            floor = ((ahead > 0) & (ahead < 15) & (abs(z) < .055) & (u > end+.30)
                     & (u < end+2.35) & (q > offsets.min()-.5) & (q < offsets.max()+.5))
            total += floor.sum()
            for j, off in enumerate(offsets):
                counts[j] += (floor & (abs(q-off)<.25)).sum()
    assert total == assess(fit, views)["ground_points"]
    rows = []
    for span in (35.,70.,140.):
        variant = Belief(b.fit, longitudinal=replace(b.l_config, prior_reference_span_m=span))
        for record in b.records:
            variant.append(record, refresh=False)
        for e in variant.ends:
            rows.append(dict(run=run, row=e.row_id, direction=e.direction, prior_span=span,
                             old_median=e.quantile(.5), old_tail=math.exp(e.log_tail),
                             l0_shared_u=end, l0_pooled=total, l0_in_row=counts[e.row_id]))
    # Only the following evaluation stage has access to target coordinates.
    evaluate(path, dec, outputs)
    for r in rows:
        k = r["row"]+(len(offsets) if r["direction"] < 0 else 0)
        label = outputs[-1][1][k]
        r["error"] = r["old_median"]-label["target"]
    return rows


def summary():
    x = pd.read_csv(HERE/"funnel.csv")
    f = pd.read_csv(HERE/"endpoints.csv").query("final==1")
    rows = []
    for (run,j,d), a in x.groupby(["run","row","direction"]):
        q = f[(f.run==run)&(f.row==j)&(f.direction==d)].iloc[0]
        extreme = "max" if d == 1 else "min"
        r = dict(run=run,row=j,direction=d,target=q.target,l0=q.l0,l0_error=q.l0_error,
                 raw=a.raw_extreme.agg(extreme), adapted=a.adapted_extreme.agg(extreme),
                 old_frontier=a.model_extreme.agg(extreme),old_tail=q.old_tail, new_tail=q["tail"],
                 reason=q.l1_reason,left=(a.side==1).sum(),right=(a.side==-1).sum(),
                 best_span=a.raw_span.max(), best_axial=a.axial_span.max(),
                 ground_reach=a.farthest_soil.agg(extreme),
                 confirmed_views=a.eligible.sum(), raw_terminal=a.terminal_hits.sum(),
                 raw_cross_bins=a.cross_bins_5cm.max(), alignment_max=a.alignment.max())
        cells = sorted({int(i) for v in a.cells.dropna() for i in str(v).split()})
        r.update(observed_bins=len(cells), unknown_bins=21-len(cells),
                 observed=" ".join(map(str,cells)), unknown=" ".join(map(str,sorted(set(range(21))-set(cells)))))
        for key in a.columns:
            if key.endswith("_ground") or key in ("raw_crop","adapted_crop"):
                r[key] = a[key].sum()
        rows.append(r)
    csv_out(HERE/"rows.csv",rows)


if __name__ == "__main__":
    summary()
    with Pool(3) as pool:
        csv_out(HERE/"prior.csv", sum(pool.map(run_trial, histories()), []))
