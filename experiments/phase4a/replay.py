"""Offline survey perturbations. No world data enter the observation or fit functions."""
from pathlib import Path
import argparse
import csv
import json
import math
from multiprocessing import Pool
from time import perf_counter

import numpy as np
from experiments.phase3b.active_fit import fit
from experiments.phase3d.endpoint_support import load_views, crop_indices
from experiments.phase3d.survey_metrics import rotate_xy
from geozigzag.longitudinal import assess

ROOT = Path('/media/robotica/2TB')
DATA = Path(__file__).parent / 'data'


def sessions(root=ROOT):
    for phase, sub in [('3b_runs','e2e'), ('3b_runs','survey02'), ('3c_runs','e2e'),
                       ('3d_runs','e2e'), ('3d_consolidation','survey/e2e')]:
        for p in sorted((root / ('geozigzag_phase'+phase) / sub).rglob('decision.json')):
            name = p.relative_to(root / ('geozigzag_phase'+phase) / sub).parts[0]
            yield phase+'_'+(name if sub != 'survey02' else sub), p


def csv_out(path, rows):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)),
                                lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def codes(f, vs, depth=15):
    e = assess(f, vs, depth)
    return dict(confirmed=int(e['status']=='confirmed_observed'), state=e['endpoint_state'],
                length=e.get('observed_length_m'), rows=len(f.get('offsets_m', [])),
                ground=e.get('ground_points'), ground_views=e.get('ground_views'),
                in_range=e.get('in_range_views'), continuation=e.get('continuation_points'),
                weakest=min(e.get('terminal_points') or [0]))


def refit(vs, selected):
    try:
        return fit([dict(points=v['local'], pose=v['pose'], stamp_s=v['stamp_s'])
                    for i,v in enumerate(vs) if i in selected])
    except ValueError as exc:
        return dict(reliable=False, reason=str(exc))


def camera(q, local):
    valid = q['valid_depth']
    d = q['depth_m'][valid].astype(float)
    if len(d) != len(local):
        raise ValueError('Depth / local correspondence lost')
    y,x = np.nonzero(valid)
    fx,fy,cx,cy = q['depth_intrinsics']
    stride = float(q['stride'])
    rays = np.column_stack(((x*stride-cx)*d/fx, (y*stride-cy)*d/fy, d))
    target = np.asarray(local,dtype=float)
    a,b = rays.mean(axis=0),target.mean(axis=0)
    u,s,vt = np.linalg.svd((rays-a).T @ (target-b))
    rotation = u @ np.diag([1.,1.,np.linalg.det(u @ vt)]) @ vt
    center = b-a @ rotation
    if s[1] < 1e-8 or np.max(abs(rays @ rotation+center-target)) > 1e-4:
        raise ValueError('Optical ray calibration mismatch')
    return d, center, float(valid.mean())


def enrich(path, vs):
    for i, v in enumerate(vs):
        with np.load(path.parent/f'view_{i:02d}.npz') as q:
            v['depth'],v['center'],v['valid'] = camera(q,v['local'])
            v['stride'] = int(q['stride'])


def change(v, kind, value, i, f):
    p = v['pose'].astype(float).copy()
    a = v['local'].astype(float)
    if kind == 'range':
        a = a[v['depth'] < value]
    elif kind == 'depth_scale':
        a = v['center'] + (a-v['center'])*(1+value)
    elif kind == 'yaw_drift':
        p[2] += math.radians(value)
    elif kind == 'cross_drift':
        p[1] += value
    elif kind == 'ground':
        angle = f['angle_rad']
        u = v['points'][:,:2] @ [math.cos(angle),math.sin(angle)]
        end = np.percentile(np.array(f['spans_m'])[:,1],75)
        mask = (u > end+.30) & (u < end+2.35) & (abs(a[:,2]) < .055)
        ids = np.flatnonzero(mask)
        mask[ids[int(len(ids)*value):]] = False
        a = a[~mask]
    else:
        raise ValueError(kind)
    cloud = a.copy()
    cloud[:,:2] = rotate_xy(a[:,:2], p[2])+p[:2]
    return dict(points=cloud, local=a, pose=p, stamp_s=v['stamp_s'])


def groups(vs, f):
    n = len(vs)
    for i in range(n):
        yield 'single',str(i),{i}
    for size in (3, 5):
        for i in range(0,n,size):
            yield 'time'+str(size),str(i),set(range(i,min(i+size,n)))
    c,s = math.cos(f['angle_rad']), math.sin(f['angle_rad'])
    q = np.array([v['pose'][:2] @ [-s,c] for v in vs])
    for label, ix in [('low',q < min(f['offsets_m'])), ('high',q > max(f['offsets_m'])),
                      ('inner',(q >= min(f['offsets_m'])) & (q <= max(f['offsets_m'])))]:
        if ix.any():
            yield 'perspective',label,set(np.flatnonzero(ix))
    for k in (2,3,4):
        yield 'thin',str(k),set(range(n))-set(range(0,n,k))


def replay(item):
    run, path = item
    dec,vs = load_views(path)
    f = dec['final_fit']
    selected = set(crop_indices(vs, dec['history']))
    enrich(path,vs)
    records = []

    def record(kind,label,w,indices,depth=15):
        fixed = codes(f,w,depth)
        t = perf_counter()
        new = refit(w,indices)
        result = codes(new,w,depth)
        ms = 1000*(perf_counter()-t)
        records.append(dict(run=run,kind=kind,label=label,n=len(w),fixed=fixed['confirmed'],
                            fixed_state=fixed['state'],fit_ms=round(ms,3),**result,
                            angle_deg=math.degrees(new['angle_rad']) if 'angle_rad' in new else None,
                            offsets=json.dumps(new.get('offsets_m',[])),reason=new.get('reason')))
    record('full','all',vs,selected)
    for kind,label,drop in groups(vs,f):
        ids = [i for i in range(len(vs)) if i not in drop]
        record(kind,label,[vs[i] for i in ids],{j for j,i in enumerate(ids) if i in selected})
    for kind,values in [('range',[6,9,12,13,14]), ('ground',[.5,.9,1.]),
                        ('depth_scale',[-.02,.02]), ('cross_drift',[-.05,.05]),
                        ('yaw_drift',[-1.,1.])]:
        for val in values:
            w = [change(v,kind,val*i/max(1,len(vs)-1) if kind.endswith('drift') else val,i,f)
                 for i,v in enumerate(vs)]
            record(kind,val,w,selected,val if kind=='range' else 15)
    print(run,len(records),flush=True)
    return records


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--jobs',type=int,default=6)
    args = parser.parse_args()
    with Pool(args.jobs) as pool:
        results = pool.map(replay,list(sessions()),chunksize=1)
    csv_out(DATA/'ablations.csv',[row for rows in results for row in rows])
