"""Evaluation-only attribution of archived pixel loss. Never imported by inference."""
from pathlib import Path
import math
from multiprocessing import Pool
import numpy as np
from experiments.phase4b1.replay import read, infer, load_views, histories, evaluate, csv_out
from geozigzag.recon_prob.obs_adapter import ground, rotate

HERE = Path(__file__).parent


def connected(a):
    if not len(a):
        return 0.
    a = np.sort(a)
    return max(float(np.ptp(x)) for x in np.split(a, np.flatnonzero(np.diff(a) > .35)+1))


def profile(pair):
    run, path = pair
    dec, views = load_views(path)
    read(path, views, dec)
    outputs, b = infer(run, dec, views)
    evaluate(path, dec, outputs)
    final, labels, _ = outputs[-1]
    result = []
    for i, (v, rec) in enumerate(zip(views, b.records)):
        local = np.asarray(v['local'], float)
        u, q = rotate(v['points'][:, :2], -rec.basis_rad).T
        x, y = rotate(v['pose'][:2], -rec.basis_rad)
        z = local[:, 2]
        keep = (np.linalg.norm(local[:, :2], axis=1) < 15) & (local[:, 0] > 0)
        plane = np.zeros(len(u), bool)
        plane[keep] = ground(local[keep])[0]
        for endpoint, label in zip(b.ends, labels):
            j, d = endpoint.row_id, endpoint.direction
            h = endpoint.history[i]
            offset = b.fit['offsets_m'][j]
            r = rec.row_summaries[j]
            target = label['target']
            distal = (d*(u-target) > .30) & (d*(u-target) < 2.35)
            broad = distal & (abs(z) < .055) & (abs(q-offset) < .25)
            valid = broad & keep
            verified = valid & plane
            narrow = verified & (abs(q-offset) < .12)
            angular = narrow & (abs(q-offset)+2*abs(u-x)*math.hypot(.007,.007)<.18)
            soil = np.array(r.u_ground_pts)
            distal_soil = soil[(d*(soil-target) > .30) & (d*(soil-target) < 2.35)]
            accepted = distal_soil if not h["oblique"] else np.array([])
            kept = accepted if h["ground_start"] is not None else np.array([])
            if len(kept):
                kept = kept[(d*kept >= h["ground_start"]) & (d*kept <= h["ground_end"])]
            crop = (z >= .05) & (z <= .36) & (abs(q-offset)<.18) & keep
            raw_end = d*max(d*u[crop]) if crop.any() else None
            support = d*max(d*np.array(r.u_crop_pts)) if r.u_crop_pts else None
            result.append(dict(run=run, row=j, direction=d, view=i+1,
                pixels=v["args"]["valid_depth"].size, valid_xyz=len(u), in_range=int(keep.sum()),
                forward_m=x, lateral_m=y, side=r.side, angle_rad=rec.incidence_yaw_offset_rad,
                height_rms=rec.ground_plane_residual_m, raw_crop=int(crop.sum()),
                adapted_crop=len(r.u_crop_pts), raw_extreme=raw_end, adapted_extreme=support,
                model_extreme=d*h["crop"] if h["crop"] is not None else None,
                local_soil=len(soil), farthest_soil=d*max(d*soil) if len(soil) else None,
                raw_ground=int(broad.sum()), range_ground=int(valid.sum()),
                plane_ground=int(verified.sum()), narrow_ground=int(narrow.sum()),
                angular_ground=int(angular.sum()), unmasked_ground=len(distal_soil),
                axial_ground=len(accepted), strip_ground=len(kept),
                raw_span=connected(u[broad]), axial_span=connected(accepted),
                bins_10cm=len(np.unique(np.floor(u[broad]*10))),
                cross_bins_5cm=len(np.unique(np.floor((q[broad]-offset)*20))),
                cells=' '.join(map(str,np.unique(np.floor((d*(u[broad]-target)-.30)*10).astype(int)))),
                weight=h['weight'], eligible=int(h['ground_confirmable']),
                within_capacity=int(d*(target-x)+.85<15 and d*(target-x)>0),
                occlusion_bins=len(r.possible_occlusion_bins),
                alignment=rec.frame_alignment_residual_m, target=target,
                terminal_hits=int((crop & (abs(u-target)<.25)).sum())))
            assert len(distal_soil) <= angular.sum()
    return result


if __name__ == "__main__":
    with Pool(3) as pool:
        csv_out(HERE/"funnel.csv", sum(pool.map(profile, histories()), []))
