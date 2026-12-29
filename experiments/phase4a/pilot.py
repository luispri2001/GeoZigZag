"""Retrospective fixed-pool acquisition diagnostics, no prospective policy."""
from functools import lru_cache
import math
from multiprocessing import Pool
import numpy as np
from .replay import sessions, load_views, DATA, csv_out, codes, refit


def evaluate(item):
    run,p = item
    dec,vs = load_views(p)
    h = dec['history']
    base = next((i+1 for i,a in enumerate(h) if 'exterior_action' in a),None)
    if base is None:
        return []
    last = next(i+1 for i,a in enumerate(h) if a.get('longitudinal',{}).get('status')=='confirmed_observed')
    angle = h[base-1]['fit']['angle_rad']
    initial = list(range(base))
    pool = list(range(base,last))
    poses = np.array([v['pose'][:2] for v in vs])

    @lru_cache(None)
    def score(subset):
        w = [vs[i] for i in subset]
        ix = [i for i,v in enumerate(w) if abs(math.remainder(v['pose'][2]-angle,math.tau))<=.75]
        f = refit(w,set(ix))
        e = codes(f,w)
        if not f.get('spans_m'):
            return dict(**e,cross=math.inf,longitudinal=math.inf,mission=math.inf)
        cross = max(f['uncertainty_m']) + abs(e['length'])*f['diagnostics']['angular_uncertainty_rad']
        spread = np.ptp(np.array(f['spans_m'])[:,1])
        long = spread + 1/(1+e['ground_views']) + 1/(1+e['weakest'])
        mission = 1-e['confirmed'] + cross/.30 + spread/.85 + 1/(1+e['ground_views'])
        return dict(**e,cross=cross,longitudinal=long,mission=mission)

    # Rank each addition against the same observed prefix. Other strategies
    # may use future measurements, never simulator geometry or success labels.
    additions = {i:score(tuple(initial+[i])) for i in pool}
    output = []
    for mode in ('chronological','novelty','cross','longitudinal','mission'):
        ids = initial.copy()
        remaining = pool.copy()
        for k in range(len(pool)+1):
            result = score(tuple(sorted(ids)))
            output.append(dict(run=run,mode=mode,k=k,base=base,added=ids[-1]+1 if k else None,**result))
            if not remaining:
                break
            if mode=='chronological':
                idx = remaining[0]
            elif mode=='novelty':
                idx = max(remaining,key=lambda i:np.linalg.norm(poses[ids]-poses[i],axis=1).min())
            else:
                idx = min(remaining,key=lambda i:additions[i][mode])
            ids.append(idx)
            remaining.remove(idx)
    return output


if __name__ == '__main__':
    with Pool(5) as pool:
        results = pool.map(evaluate,[x for x in sessions() if 'consolidation' in x[0]])
    csv_out(DATA/'pilot.csv',[row for rows in results for row in rows])
