"""Score archived prefix estimates and local measurements after inference."""
import json
import math
import numpy as np
from scipy.spatial.transform import Rotation
from experiments.phase3d.survey_metrics import _world_spherical_origin, ll_to_xy, rotate_xy
from .replay import DATA, Path, sessions, csv_out, codes, load_views, enrich


def geometry(f, origin, delta, scene):
    offsets = np.array(f.get('offsets_m', []))
    truth = np.sort(scene['offsets_m'])
    if not len(offsets) or len(offsets)!=len(truth):
        return [], {}
    length = scene['length_m']
    c,s = math.cos(delta), math.sin(delta)
    mid = origin[1]+(offsets-origin[0]*s)/c
    unilateral = origin[1]+(np.array(f['unilateral_offsets_m'])-origin[0]*s)/c
    spans = np.array(f['spans_m'])*c - offsets[:,None]*s + origin[0]
    errors = mid-truth
    rows = []
    for k,e in enumerate(errors):
        rows.append(dict(row=k, cross_m=e, unbalanced_m=unilateral[k]-truth[k],
                         bilateral=int(f['bilateral'][k]), near_m=spans[k,0]+length/2,
                         far_m=spans[k,1]-length/2, span_m=np.diff(spans[k])[0],
                         pitch_error_m=errors[k+1]-e if k+1<len(mid) else None,
                         aisle_error_m=(errors[k+1]+e)/2 if k+1<len(mid) else None))
    return rows,dict(row_mae=np.mean(abs(errors)),aisle_mae=np.mean(abs(errors[:-1]+errors[1:]))/2,
                     pitch_mae=np.mean(abs(np.diff(errors))),far_mae=np.mean(abs(spans[:,1]-length/2)),
                     near_mae=np.mean(abs(spans[:,0]+length/2)),max_shortfall=length/2-spans[:,1].min())


def reach(v, minimum):
    z = v['local'][:,2]
    ground = abs(z)<.055
    bins = np.histogram(v['depth'][ground], bins=np.arange(0,15.01,.5))[0]
    return float(np.max(np.flatnonzero(bins>=minimum)+1, initial=0)*.5)


def pose_errors(h, truth, world):
    if not h.get('pose_wgs84') or h.get('yaw_enu_rad') is None:
        return {}
    i = abs(truth[:,0]*1e-9-h['stamp_s']).argmin()
    dt = abs(truth[i,0]*1e-9-h['stamp_s'])
    if dt > .010:
        return dict(dt_s=dt)
    error = np.array(ll_to_xy(*h['pose_wgs84'],*world))-truth[i,1:3]
    yaw = Rotation.from_quat(truth[i,3:7]).as_euler('xyz')[2]
    return dict(dt_s=dt,east_m=error[0],north_m=error[1],pose_m=np.linalg.norm(error),
                yaw_error_deg=math.degrees(math.remainder(h['yaw_enu_rad']-yaw,math.tau)))


def score(run,p):
    d,vs = load_views(p)
    enrich(p,vs)
    folder = next((x for x in p.parents if (x/'result.json').is_file()),None)
    scene = None
    if folder:
        meta = json.loads((folder/'result.json').read_text())
        folder_scene = Path(meta['scene_dir'])
        scene = json.loads((folder_scene/'scene.json').read_text())
    anchor = d.get('geographic_anchor')
    if anchor and scene:
        world = _world_spherical_origin(folder_scene)
        heading = math.radians(scene['heading_deg'])
        psi = anchor['origin_yaw_enu_rad']-heading
        origin = rotate_xy(np.array(ll_to_xy(*anchor['origin_wgs84'],*world)), -heading)
        truth = np.genfromtxt(folder/'world/poses.csv',delimiter=',',skip_header=1,
                              usecols=(0,1,2,4,5,6,7),invalid_raise=False)
        truth = truth[np.isfinite(truth).all(axis=1)]
    prefixes,rows, bands = [],[],[]
    for i,(h,v) in enumerate(zip(d['history'],vs)):
        f = h['fit']
        ev = codes(f,vs[:i+1])
        q = dict(run=run,view=i+1,stamp=h['stamp_s'],source=h.get('pose_source'),
                 stable=int(h['coverage'].get('stable',False)),ready=int(h['coverage'].get('ready',False)),
                 reliable=int(f.get('reliable',False)),stride=v['stride'],valid=v['valid'],
                 camera_z=v['center'][2],ground_reach4=reach(v,4),ground_reach12=reach(v,12),
                 depth_p99=np.percentile(v['depth'],99),**ev)
        if scene:
            q.update(seed=scene['seed'], nominal=scene['length_m'],true_rows=scene['rows'])
        if anchor and scene:
            delta = f.get('angle_rad',0)+psi
            rr,m = geometry(f,origin,delta,scene)
            q.update(m,**pose_errors(h,truth,world),angle_error_deg=math.degrees(math.remainder(delta,math.tau)))
            if i==len(vs)-1:
                rows.extend(dict(run=run,**row) for row in rr)
            xy = rotate_xy(v['points'][:,:2],psi)+origin
            cam = rotate_xy(v['pose'][:2],psi)+origin
            half = scene['length_m']/2
            q.update(forward=cam[0],lateral=cam[1],incidence_deg=math.degrees(math.acos(
                np.clip(math.cos(v['pose'][2]+psi),-1,1))),remaining=half-cam[0])
            z = v['local'][:,2]
            mask = (xy[:,0]>half+.30)&(xy[:,0]<half+2.35)&(abs(z)<.055)
            q['true_beyond']=int((mask & (xy[:,1]>min(scene['offsets_m'])-.5) &
                                   (xy[:,1]<max(scene['offsets_m'])+.5)).sum())
            for k,off in enumerate(sorted(scene['offsets_m'])):
                for lo in (0,5,10):
                    valid = ((z>=.05)&(z<=.36)&(abs(xy[:,1]-off)<.18)&(abs(xy[:,0])<=half)
                             &(v['depth']>=lo)&(v['depth']<lo+5))
                    side = np.sign(cam[1]-off)
                    bands.append(dict(run=run,view=i+1,row=k,bin_m=lo,points=int(valid.sum()),
                                      side=side,toward_camera_m=side*np.median(xy[valid,1]-off)
                                      if valid.any() else None))
        prefixes.append(q)
    return prefixes, rows, bands


if __name__ == '__main__':
    data = [score(run,p) for run,p in sessions()]
    for k,name in enumerate(('prefixes','rows','bands')):
        csv_out(DATA/(name+'.csv'), [row for parts in data for row in parts[k]])
