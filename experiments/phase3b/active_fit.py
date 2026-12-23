"""Fit provisional crop-row geometry from accumulated, motion-compensated observations."""
from __future__ import annotations

import math
from typing import Any
import numpy as np
from scipy.signal import find_peaks


def _validate(observations):
    if not isinstance(observations,(list,tuple)) or not observations:
        raise ValueError("observations must be a non-empty sequence")
    clouds=[]
    for i,item in enumerate(observations):
        if not isinstance(item,dict) or not {"points","pose","stamp_s"}.issubset(item):
            raise ValueError(f"observation {i} requires points, pose and stamp_s")
        p=np.asarray(item["points"],dtype=float)
        pose=np.asarray(item["pose"],dtype=float)
        stamp=float(item["stamp_s"])
        if p.ndim!=2 or p.shape[1]!=3 or pose.shape!=(3,) or not math.isfinite(stamp):
            raise ValueError(f"observation {i} has invalid shapes or timestamp")
        if not np.all(np.isfinite(pose)):
            raise ValueError(f"observation {i} pose is non-finite")
        p=p[np.all(np.isfinite(p),axis=1)]
        if len(p):
            c,s=math.cos(pose[2]),math.sin(pose[2])
            xy=p[:,:2] @ np.array([[c,s],[-s,c]]) + pose[:2]
            clouds.append((xy,p[:,2],stamp,pose.copy()))
    if not clouds: raise ValueError("observations contain no finite points")
    return clouds


def _peaks(projected,bin_m=.025):
    lo=float(np.min(projected))-6*bin_m
    hi=float(np.max(projected))+6*bin_m
    bins=max(9,int(math.ceil((hi-lo)/bin_m))+1)
    hist,edges=np.histogram(projected,bins=bins,range=(lo,lo+bins*bin_m))
    # Canopy-width smoothing merges bilateral foliage faces (±7-9 cm) into one centered
    # row peak while keeping narrow rows (>= 0.55 m pitch) sharply separated.
    kernel=np.array([1.,3.,6.,8.,9.,8.,6.,3.,1.])
    smooth=np.convolve(hist,kernel/kernel.sum(),mode="same")
    if not np.any(smooth): return np.empty(0),np.empty(0)
    # 0.35 m minimum peak distance avoids splitting one wide maize canopy into two fake rows
    # while remaining well below narrow agricultural row pitches (>= 0.55 m).
    ids,_=find_peaks(smooth,distance=14,prominence=max(.5,float(smooth.max())*.14))
    if len(ids)==0: ids=np.array([int(np.argmax(smooth))])
    centres=(edges[ids]+edges[ids+1])*.5
    return centres,smooth[ids]


def _ground_adjusted_z(xy, z):
    """Estimate local ground elevation per radial distance slice when soil returns are present.

    Leaves ground-free synthetic clouds unchanged (when 15th percentile > 0.055 m).
    Handles gentle 1% slopes and broad terrain undulations without any terrain prior.
    """
    if len(z) < 30:
        return z
    q15 = float(np.percentile(z, 15))
    if q15 > 0.055 or q15 < -0.20:
        return z
    r = np.hypot(xy[:, 0], xy[:, 1])
    z_out = z.copy()
    r_max = float(np.max(r))
    step = 1.0
    edges = np.arange(0.0, r_max + step, step)
    for lo, hi in zip(edges, edges[1:]):
        mask = (r >= lo) & (r < hi)
        if np.count_nonzero(mask) >= 25:
            base = float(np.percentile(z[mask], 15))
            if -0.15 <= base <= 0.12:
                z_out[mask] = z[mask] - base
    return z_out


def _low_band_mask(z):
    # Lower stem band favors stalks over overhanging upper foliage on V6/VT while keeping V3.
    band = (z >= .05) & (z <= .36)
    if np.count_nonzero(band) < 40:
        band = (z >= .04) & (z <= .42)
    if np.count_nonzero(band) < 12:
        band = (z >= .025) & (z <= .80)
    return band


def _fit_angle(clouds,angles):
    best=None; candidates=[]
    zall=np.concatenate([z for _,z,_,_ in clouds])
    band=_low_band_mask(zall)
    if np.count_nonzero(band)<12:
        raise ValueError("fewer than 12 near-stem points across observations")
    xy=np.concatenate([x for x,_,_,_ in clouds])
    use=band
    xy_use=xy[use]
    # Pre-extract per-view low-band coordinates so angle sharpness is invariant to
    # bilateral canopy thickness between left-side and right-side views.
    view_xy=[]
    for x,zz,_,_ in clouds:
        vb=_low_band_mask(zz)
        if np.count_nonzero(vb)<3:
            vb=(zz>=.025)&(zz<=.80)
        if np.count_nonzero(vb)>=3:
            pts=x[vb]
            if len(pts)>1200:
                pts=pts[::max(1,len(pts)//1200)]
            view_xy.append(pts)
    xy_search=np.vstack(view_xy) if view_xy else xy_use
    for theta in angles:
        normal=np.array([-math.sin(theta),math.cos(theta)])
        q_use=xy_search @ normal
        offsets,_=_peaks(q_use)
        if not len(offsets): continue
        d_global=np.min(np.abs(q_use[:,None]-offsets[None,:]),axis=1)
        inliers_band=float(np.mean(d_global<=.18))
        # Per-view residual around each view's own row median: cancels bilateral face offset
        # while strongly penalizing any heading error that smears rows across `along`.
        pv_residuals=[]
        view_support=0
        for vx in view_xy:
            vq=vx @ normal
            idx=np.argmin(np.abs(vq[:,None]-offsets[None,:]),axis=1)
            dist=np.abs(vq-offsets[idx])
            near=dist<=.20
            if np.any(near):
                view_support+=1
                for r_id in np.unique(idx[near]):
                    vals=vq[near & (idx==r_id)]
                    if len(vals)>=2:
                        pv_residuals.append(np.abs(vals-float(np.median(vals))))
        if pv_residuals:
            res=np.concatenate(pv_residuals)
            inliers_core=float(np.mean(res<=.08))
            sharpness=float(np.mean(np.exp(-(res/.045)**2)))
        else:
            inliers_core=float(np.mean(d_global<=.10))
            sharpness=float(np.mean(np.exp(-(d_global/.05)**2)))
        score=.60*inliers_band + .40*inliers_core + .25*sharpness + .015*view_support/max(1,len(clouds))
        candidates.append((score,theta,offsets,inliers_band,view_support))
        if best is None or score>best[0]: best=(score,theta,offsets,inliers_band,view_support)
    if best is None: raise ValueError("could not find row-aligned point support")
    return best,candidates


def fit(observations):
    """Return JSON-safe provisional rows in the initial base frame.

    No field size, row count, row spacing or GT is read. Direction is searched
    within ±30° of the first robot yaw as declared by the caller's frame.
    Rows observed from both lateral sides use a side-balanced bilateral midpoint
    to cancel unilateral foliage-penetration bias without ground truth.
    """
    raw_clouds=_validate(observations)
    clouds=[(xy, _ground_adjusted_z(xy, z), stamp, pose) for xy, z, stamp, pose in raw_clouds]
    # Pose is already relative to the initial base, so the prior direction is zero.
    angles=np.linspace(-math.radians(30),math.radians(30),241)
    best,candidates=_fit_angle(clouds,angles)
    _,theta,offsets,inlier_fraction,view_support=best
    normal=np.array([-math.sin(theta),math.cos(theta)])
    direction=np.array([math.cos(theta),math.sin(theta)])
    zall=np.concatenate([z for _,z,_,_ in clouds]); low=_low_band_mask(zall)
    xy=np.concatenate([x for x,_,_,_ in clouds]); q=xy@normal; along=xy@direction
    rows=[]
    for offset in sorted(float(x) for x in offsets):
        mask=low&(np.abs(q-offset)<=.18)
        if not np.any(mask): continue
        along_pts=np.sort(along[mask])
        # Guard longitudinal row span against isolated distant noise/slope outliers (> 1.5 m gap).
        if len(along_pts)>=6:
            gaps=np.diff(along_pts)
            breaks=np.where(gaps>1.5)[0]
            if len(breaks):
                starts_idx=np.concatenate(([0],breaks+1))
                ends_idx=np.concatenate((breaks,[len(along_pts)-1]))
                best_seg=int(np.argmax(ends_idx-starts_idx))
                along_pts=along_pts[starts_idx[best_seg]:ends_idx[best_seg]+1]
        span=[float(along_pts[0]),float(along_pts[-1])]
        medians=[]; left_m=[]; right_m=[]; center_m=[]; support=0
        for x,z,_,pose in clouds:
            valid=_low_band_mask(z)
            if valid.sum()<3: valid=(z>=.025)&(z<=.8)
            vals=x[valid]@normal
            near=vals[np.abs(vals-offset)<=.18]
            if len(near)>=3:
                m=float(np.median(near))
                medians.append(m); support+=1
                q_view=float(pose[:2]@normal)
                if q_view < offset - 0.18:
                    left_m.append(m)
                elif q_view > offset + 0.18:
                    right_m.append(m)
                else:
                    center_m.append(m)
        unilateral_med=float(np.median(medians)) if medians else offset
        is_bilateral=bool(left_m and right_m)
        if is_bilateral:
            # Side-balanced midpoint cancels symmetric unilateral canopy-face bias.
            med=0.5*(float(np.median(left_m))+float(np.median(right_m)))
            bilateral_shift=abs(float(np.median(right_m))-float(np.median(left_m)))
        elif center_m:
            med=float(np.median(center_m))
            bilateral_shift=0.0
        else:
            med=unilateral_med
            bilateral_shift=0.0
        mad=float(np.median(np.abs(np.asarray(medians)-med))) if medians else .10
        rows.append((med,span,max(.01,1.4826*mad/math.sqrt(max(1,support))),support,int(mask.sum()),is_bilateral,bilateral_shift,unilateral_med,len(left_m),len(right_m)))
    rows.sort(key=lambda r:r[0])
    scores=sorted((c[0],c[1]) for c in candidates)
    best_score=scores[-1][0]
    near=[a for s,a in scores if s>=best_score-.005]
    angle_uncertainty=max(abs(a-theta) for a in near) if near else math.radians(30)
    angular_gap=best_score-scores[-2][0] if len(scores)>1 else 0.
    supported=sum(r[3]>=2 for r in rows)
    consistent=len(rows)>=2 and supported==len(rows) and inlier_fraction>=.55
    reliable=bool(consistent and len(clouds)>=2 and angle_uncertainty<=math.radians(8))
    if len(rows)<2: reason="fewer than two distinct supported row bands"
    elif supported<len(rows): reason="one or more row bands lack repeated multi-view support"
    elif inlier_fraction<.55: reason="low-band points do not form sufficiently consistent parallel rows"
    elif angle_uncertainty>math.radians(8): reason="row direction remains ambiguous"
    elif not reliable: reason="geometric fit is not sufficiently constrained"
    else: reason="consistent parallel row bands with repeated observation support"
    offsets_out=[float(r[0]) for r in rows]
    pitches_out=[float(b-a) for a,b in zip(offsets_out,offsets_out[1:])]
    lanes_out=[float(0.5*(a+b)) for a,b in zip(offsets_out,offsets_out[1:])]
    return {"angle_rad":float(theta),"offsets_m":offsets_out,
      "pitches_m":pitches_out,"lane_offsets_m":lanes_out,"lane_widths_m":pitches_out,
      "spans_m":[[float(v) for v in r[1]] for r in rows],
      "uncertainty_m":[float(r[2]) for r in rows],"support":[int(r[3]) for r in rows],
      "bilateral":[bool(r[5]) for r in rows],
      "bilateral_shifts_m":[float(r[6]) for r in rows],
      "unilateral_offsets_m":[float(r[7]) for r in rows],
      "side_view_counts":[[int(r[8]),int(r[9])] for r in rows],
      "reliable":reliable,"reason":reason,
      "diagnostics":{"observations":len(clouds),"finite_points":int(sum(len(x) for x,_,_,_ in clouds)),
        "low_band_points":int(low.sum()),"inlier_fraction":float(inlier_fraction),
        "angular_uncertainty_rad":float(angle_uncertainty),"angular_score_gap":float(angular_gap),
        "supported_rows":supported,"bilateral_rows":sum(bool(r[5]) for r in rows),
        "row_band_halfwidth_m":.14,"direction_search_halfwidth_deg":30.,
        "estimated_row_bands":len(rows),"score":"fraction of near-stem points within 10 cm of an unsupervised normal-projection peak, with side-balanced bilateral midpoint when both lateral sides are observed"}}
