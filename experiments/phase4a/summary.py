"""Join replay outputs to scoring data by run. Preserve missing fields."""
from pathlib import Path
import hashlib
import json
import numpy as np
import pandas as pd
from .replay import DATA, sessions, csv_out, rotate_xy
from experiments.phase3d.survey_metrics import ll_to_xy, _world_spherical_origin


def first(g, key):
    return g.loc[g[key]==1,'view'].min()


def main():
    prefixes = pd.read_csv(DATA/'prefixes.csv')
    abl = pd.read_csv(DATA/'ablations.csv')
    rr = pd.read_csv(DATA/'rows.csv')
    summaries,ends,propagation = [],[],[]
    for run,p in sessions():
        h = prefixes[prefixes.run==run]
        a = abl[abl.run==run]
        f = h.iloc[-1]
        decision = json.loads(p.read_text())
        fit = decision['final_fit']
        files = [p]+sorted(p.parent.glob('view_*.npz'))
        digest = hashlib.sha256()
        for file in files:
            digest.update(hashlib.sha256(file.read_bytes()).digest())
        g = dict(run=run,source=str(p),input_digest=digest.hexdigest(),seed=f.seed,views=len(h),
                 nominal_m=f.nominal,rows=f.rows,truth_rows=f.true_rows,confirmed=f.confirmed,
                 first_stable=first(h,'stable'),first_ready=first(h,'ready'),first_confirm=first(h,'confirmed'),
                 signed_length_error_m=f.length-f.nominal,observed_m=f.length,ground_views=f.ground_views,
                 ground_points=f.ground,range_proxy_m=h.ground_reach4.max(),
                 rho_proxy=f.nominal/h.ground_reach4.max() if h.ground_reach4.max()>0 else None,
                 rho_nominal=f.nominal/15,angle_deg=f.get('angle_error_deg'),cross_m=f.row_mae,
                 near_mae_m=f.near_mae,far_mae_m=f.far_mae,pitch_m=f.pitch_mae,aisle_m=f.aisle_mae,
                 pose_p95_m=h.pose_m.quantile(.95),yaw_abs_p95_deg=h.yaw_error_deg.abs().quantile(.95),
                 scores=len(a),fit_median_ms=a.fit_ms.median())
        for k in ('single','time3','time5','perspective','thin','range','ground','depth_scale','cross_drift','yaw_drift'):
            sub=a[a.kind==k]
            g[k+'_flips']=int((sub.confirmed!=f.confirmed).sum())
        summaries.append(g)
        if pd.isna(f.row_mae):
            continue
        meta=json.loads((p.parents[3]/'result.json').read_text())
        scene_dir=Path(meta['scene_dir'])
        heading=np.deg2rad(json.loads((scene_dir/'scene.json').read_text())['heading_deg'])
        anchor=decision['geographic_anchor']
        origin=rotate_xy(np.array(ll_to_xy(*anchor['origin_wgs84'],*_world_spherical_origin(scene_dir))),-heading)
        plants=json.loads((Path(meta['scene_dir'])/'ground_truth.json').read_text())['plants']
        for row in rr[rr.run==run].itertuples():
            x=[plant['x_m'] for plant in plants if plant['row']==row.row+1]
            ends.append(dict(run=run,row=row.row,first_stem=min(x),last_stem=max(x),
                             near_vs_stem=row.near_m-f.nominal/2-min(x),
                             far_vs_stem=row.far_m+f.nominal/2-max(x)))
        for trial in a[a.kind.isin(['full','depth_scale','cross_drift','yaw_drift','range'])].itertuples():
            offsets=np.array(json.loads(trial.offsets))
            entry=dict(run=run,kind=trial.kind,label=trial.label,confirmed=trial.confirmed,
                       count_ok=int(len(offsets)==f.true_rows),error_m=trial.length-f.nominal)
            if entry['count_ok']:
                delta=offsets-np.array(fit['offsets_m'])
                phi=anchor['origin_yaw_enu_rad']+np.deg2rad(trial.angle_deg)-heading
                y=origin[1]+(offsets-origin[0]*np.sin(phi))/np.cos(phi)
                truth=np.sort(json.loads((scene_dir/'scene.json').read_text())['offsets_m'])
                entry.update(row_mae_m=np.mean(abs(y-truth)),offset_shift_mae_m=np.mean(abs(delta)),
                             angle_shift_deg=trial.angle_deg-np.degrees(fit['angle_rad']),
                             within_original_heuristic=np.mean(abs((y-truth)*np.cos(phi))
                                                               <=1.96*np.array(fit['uncertainty_m'])))
            propagation.append(entry)
    csv_out(DATA.parents[2]/'PHASE4A_EXPERIMENTAL_RESULTS.csv',summaries)
    csv_out(DATA/'stem_errors.csv',ends)
    csv_out(DATA/'propagation.csv',propagation)


if __name__=='__main__':
    main()
