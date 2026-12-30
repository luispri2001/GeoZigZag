"""Historical prefixes. Evaluate labels only after the session is frozen."""
import csv
import json
import math
import resource
from pathlib import Path
from multiprocessing import Pool
from time import perf_counter as clock
import numpy as np

from experiments.phase4a.replay import csv_out, load_views, groups
from experiments.phase4a.mission_sensitivity import score, _world_spherical_origin
from geozigzag.geometry import ll_to_xy
from geozigzag.recon_prob.obs_adapter import PoseEstimate, adapt, alignment, rotate
from geozigzag.recon_prob.belief import Belief
from geozigzag.recon_prob.mission_risk import evaluate_mission_risk
from geozigzag.recon_prob.decision import decide
from .profile_fit import histories
from .bridge import diagnostic_plan, posterior_fit

HERE = Path(__file__).parent


def read(path, views, dec):
    anchor = dec['geographic_anchor']
    for i, (v, h) in enumerate(zip(views, dec['history'])):
        with np.load(path.parent/f"view_{i:02d}.npz", allow_pickle=False) as data:
            pose = PoseEstimate(*map(float, v['pose']), v['stamp_s'], pose_source=h['pose_source'])
            v['args'] = dict(view_id=i+1, pose=pose, local=v['local'], points=v['points'],
                             local_frame=str(data['local_frame']), points_frame=str(data['points_frame']),
                             valid_depth=data['valid_depth'],
                             residual_m=alignment(pose, anchor, h['pose_wgs84'], h['yaw_enu_rad']))


def summary(b):
    return dict(far_confirmed=sum(e.epistemic_state == "OBSERVED_CONFIRMED"
                                  for e in b.ends if e.direction == 1),
                near_confirmed=sum(e.epistemic_state == "OBSERVED_CONFIRMED"
                                   for e in b.ends if e.direction == -1),
                max_tail=max(math.exp(e.log_tail) for e in b.ends),
                max_conflict=max(e.contradiction_score for e in b.ends),
                weakest_ground=min(e.n_eff_ground_views for e in b.ends),
                weakest_terminal=min(e.n_eff_terminal_views for e in b.ends))


def infer(run, dec, views):
    b = None
    outputs = []
    for n, h in enumerate(dec["history"], 1):
        fit, cov = h["fit"], h["coverage"]
        k = len(fit.get("offsets_m", []))
        out = dict(run=run, view=n, rows=k, ready=int(cov.get("ready", False)),
                   baseline=h.get("longitudinal", {}).get("status"), final=int(n == len(views)))
        outputs.append((out, [], None))
        if k < 2:
            out.update(action="ABSTAIN", reason="ABSTAIN_INSUFFICIENT_EVIDENCE")
            continue
        start = clock()
        reset = b is None or k != len(b.ends)//2 or (fit["reliable"] and not anchored)
        if reset:
            b = Belief(fit)
            anchored = fit["reliable"]
        records = [adapt(**v['args'], basis_rad=b.fit['angle_rad'], offsets_m=b.fit['offsets_m'])
                   for v in views[len(b.records):n]]
        t1 = clock()
        for v in records:
            b.append(v, refresh=False)
        t2 = clock()
        tr = b.refresh()
        t3 = clock()
        if tr is None:
            out.update(action="ABSTAIN", reason="ABSTAIN_INSUFFICIENT_EVIDENCE")
            continue
        mission = plan = risk = None
        try:
            mission, plan = diagnostic_plan(dec['geographic_anchor'], posterior_fit(b), b.fit['angle_rad'])
        except ValueError as exc:
            out["planner_error"] = str(exc)
        t4 = clock()
        if mission:
            risk = evaluate_mission_risk(b.geometry(), mission)
            out.update(conditional=risk.conditional_geometry_mc, joint=risk.p_fail_joint_mc, analytical=risk.p_fail_analytical_sum,
                       complete=int(risk.evidence_complete), wilson_upper=risk.mc_interval_95[1],
                       **risk.hazard_prob_mc)
        t5 = clock()
        residual = max(v.frame_alignment_residual_m for v in b.records)
        decision = decide(tr, b.ends, risk, ready=out["ready"] and fit["reliable"],
                          edges_closed=min(cov.get("edge_coverage", [0, 0])) >= 1.,
                          alignment_m=residual, terrain_ok=any(v.ground_plane_residual_m is not None
                          and v.ground_plane_residual_m <= .055 for v in b.records))
        stop = clock()
        out.update(action=decision.action, reason=decision.reason, deficits="|".join(decision.deficits),
                   basis=b.fit["angle_rad"], angle=tr.theta_hat_rad, yaw_sd=math.sqrt(tr.cov_theta_y[0,0]),
                   alignment_m=residual, reset=int(reset), neff=tr.diagnostics["effective_views"],
                   flags="|".join(tr.diagnostics["flags"]), **summary(b),
                   adapt_ms=(t1-start)*1000, longitudinal_ms=(t2-t1)*1000,
                   transverse_ms=(t3-t2)*1000, planner_ms=(t4-t3)*1000,
                   risk_ms=(t5-t4)*1000, decision_ms=(stop-t5)*1000,
                   total_ms=(stop-start)*1000, peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        rows = []
        for e in b.ends:
            j = e.row_id
            lo, mid, hi = [e.quantile(q) for q in (.025, .5, .975)]
            rows.append(dict(run=run, view=n, row=j, direction=e.direction, final=out['final'],
                        q025=lo, median=mid, q975=hi, width=hi-lo if hi > lo else math.inf,
                        tail=math.exp(e.log_tail), state=e.epistemic_state, conflict=e.contradiction_score,
                        ground=e.n_eff_ground_views, terminal=e.n_eff_terminal_views,
                        support_m=e.max_crop_u_seen_m,
                        strips=sum(v["ground_start"] is not None for v in e.history),
                        eligible=sum(v["ground_confirmable"] for v in e.history),
                        soil_returns=sum(len(v.row_summaries[j].u_ground_pts) for v in b.records),
                        intercept=tr.y_hat_m[j], var=tr.cov_theta_y[j+1,j+1], cross=tr.cov_theta_y[0,j+1]))
        outputs[-1] = out, rows, plan
    return outputs, b


def evaluate(path, dec, outputs):
    folder = Path(json.loads((path.parents[3]/"result.json").read_text())["scene_dir"])
    scene, truth = [json.loads((folder/name).read_text()) for name in ("scene.json", "ground_truth.json")]
    anchor = dec["geographic_anchor"]
    world = _world_spherical_origin(folder)
    heading = math.radians(scene["heading_deg"])
    origin = rotate(ll_to_xy(*anchor["origin_wgs84"], *world), -heading)
    psi = anchor["origin_yaw_enu_rad"]-heading
    for (out, rows, plan), h in zip(outputs, dec["history"]):
        try:
            _, original = diagnostic_plan(anchor, h["fit"], h["fit"]["angle_rad"])
            out.update({"det_"+k: v for k, v in score(original, scene, truth, world).items()})
        except (ValueError, KeyError) as exc:
            out["det_planner_error"] = str(exc)
        if plan:
            out.update(score(plan, scene, truth, world))
        out.update(seed=scene['seed'], count_ok=int(out["rows"] == scene["rows"]))
        if not out["count_ok"] or not rows:
            continue
        angle = psi+out["basis"]
        f = h["fit"]
        det = f["angle_rad"]+psi
        for r in rows:
            j = r["row"]
            y = sorted(scene["offsets_m"])[j]
            far = r["direction"] == 1
            x = (max if far else min)(p["x_m"] for p in truth["plants"] if p["row"] == j+1)
            u = rotate([x-origin[0], y-origin[1]], -angle)[0]
            s, q = rotate([-origin[0], y-origin[1]], -angle)
            delta = out["angle"]-out["basis"]
            lever = s/math.cos(delta)**2
            sd = math.sqrt(max(0., r["var"]+lever**2*out["yaw_sd"]**2+2*lever*r["cross"]))
            err = r["intercept"]+s*math.tan(delta)-q
            offset = f["offsets_m"][j]
            d_end = f["spans_m"][j][int(far)]*math.cos(det)-offset*math.sin(det)+origin[0]
            r.update(target=u, error=r["median"]-u if math.isfinite(r["median"]) else None,
                     support_error=r["support_m"]-u if r["support_m"] is not None else None, covered=int(r["q025"] <= u <= r["q975"]),
                     transverse_error=err, transverse_sd=sd, trans_covered=int(abs(err)<=1.96*sd),
                     det_transverse=origin[1]+(offset-origin[0]*math.sin(det))/math.cos(det)-y,
                     det_error=d_end-x)


def replay(pair):
    run, path = pair
    dec, views = load_views(path)
    read(path, views, dec)
    outputs, b = infer(run, dec, views)
    omitted = []
    for kind, label, drop in groups(views, dec["final_fit"]):
        if kind not in ("single", "time3", "time5"):
            continue
        trial = Belief(b.fit)
        for i, v in enumerate(b.records):
            if i not in drop:
                trial.append(v, refresh=False)
        tr = trial.refresh()
        changed = sum(e.epistemic_state != full.epistemic_state
                      for e, full in zip(trial.ends, b.ends))
        lost = sum(full.epistemic_state == "OBSERVED_CONFIRMED" and
                   e.epistemic_state != full.epistemic_state for e, full in zip(trial.ends, b.ends))
        omitted.append(dict(run=run, kind=kind, label=label, n=len(trial.records),
                            changed_ends=changed, lost_confirmations=lost,
                            max_tail_delta=max(abs(math.exp(e.log_tail)-math.exp(full.log_tail))
                                               for e, full in zip(trial.ends, b.ends)),
                            max_shift_m=max(abs(tr.y_hat_m-b.transverse.y_hat_m)) if tr else None,
                            **summary(trial)))
    evaluate(path, dec, outputs)
    return [o for o, _, _ in outputs], sum([r for _, r, _ in outputs], []), omitted


if __name__ == "__main__":
    with Pool(4) as pool:
        results = pool.map(replay, histories())
    with (HERE.parent/"phase4a/data/prefixes.csv").open() as f:
        baseline = {(r["run"], int(r["view"])): r for r in csv.DictReader(f)}
    for prefixes, _, _ in results:
        for record in prefixes:
            row = baseline[record["run"], record["view"]]
            record.update(det_confirmed=row["confirmed"], det_state=row["state"])
    for i, name in enumerate(("../../PHASE4B1_EXPERIMENTAL_RESULTS.csv", "rows.csv", "omissions.csv")):
        csv_out(HERE/name, sum([r[i] for r in results], []))
