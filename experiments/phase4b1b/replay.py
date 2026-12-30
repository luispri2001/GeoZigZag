"""L0 vs L1 vs L2 with common histories and separate, post-inference labels."""
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path
from time import perf_counter as clock
import csv
import json
import math
import numpy as np
from experiments.phase4b1.replay import read, histories, load_views, groups, csv_out
from experiments.phase4b1.bridge import diagnostic_plan
from experiments.phase4a.mission_sensitivity import score, _world_spherical_origin
from geozigzag.longitudinal import assess
from geozigzag.recon_prob.observability import compare, extract
from geozigzag.recon_prob.obs_adapter import rotate
from geozigzag.geometry import ll_to_xy

HERE = Path(__file__).parent


def estimates(cache, k):
    return [compare([replace(v[j], direction=d) for v in cache])
            for d in (1, -1) for j in range(k)]


def probe(anchor, fit, basis, ends):
    """Fixed transverse geometry for all longitudinal alternatives."""
    spans = []
    k = len(ends)//2
    delta = basis["angle_rad"]-fit["angle_rad"]
    for j in range(k):
        limits = []
        for e in (ends[k+j], ends[j]):
            u = e.estimate if e.identified else e.support
            if u is None:
                raise ValueError("missing support")
            limits.append(u*math.cos(delta)-basis["offsets_m"][j]*math.sin(delta))
        if limits[1] <= limits[0]:
            raise ValueError("empty span")
        spans.append(limits)
    return diagnostic_plan(anchor, dict(fit, spans_m=spans), basis["angle_rad"])[1]


def infer(run, dec, views):
    cache, basis, anchored = [], None, False
    prefixes, items, plans = [], [], []
    for n, h in enumerate(dec["history"], 1):
        fit = h["fit"]
        k = len(fit["offsets_m"])
        t = clock()
        l0 = assess(fit, views[:n])
        t0 = clock()
        if not basis or k != len(basis["offsets_m"]) or (fit["reliable"] and not anchored):
            cache, basis, anchored = [], fit, fit["reliable"]
        cache.extend(extract(v["args"], basis) for v in views[len(cache):n])
        t1 = clock()
        simple = [compare([replace(v[j], direction=d) for v in cache], interval_only=True)
                  for d in (1,-1) for j in range(k)]
        t2 = clock()
        results = estimates(cache, k)
        t3 = clock()
        assert simple == [r[0] for r in results]
        out = dict(run=run, view=n, final=int(n==len(views)), rows=k,
                   basis=basis["angle_rad"], l0_shared=int(l0["status"]=="confirmed_observed"),
                   l0_ground=l0.get("ground_points"), l0_views=l0.get("ground_views"),
                   l0_ms=1000*(t0-t), extract_ms=1000*(t1-t0),
                   l1_ms=1000*(t2-t1), l2_ms=1000*(t3-t2))
        prefixes.append(out)
        pair = {}
        for m, label in enumerate(("l1","l2")):
            ends = [r[m] for r in results]
            out[label+"_identified"] = sum(e.identified for e in ends)
            out[label+"_all"] = int(all(e.identified for e in ends))
            try:
                pair[label] = probe(dec["geographic_anchor"], fit, basis, ends)
            except ValueError as exc:
                out[label+"_error"] = str(exc)
        plans.append(pair)
        for i, (a,b) in enumerate(results):
            j, d = i%k, 1 if i<k else -1
            r = dict(run=run, view=n, final=out["final"], row=j, direction=d,
                     support=a.support, l0=fit["spans_m"][j][int(d==1)],
                     l0_offset=fit["offsets_m"][j], l0_angle=fit["angle_rad"],
                     basis=basis["angle_rad"], ground=a.ground, terminal=a.terminal,
                     conflict=int(a.conflict), recovered=int(a.recovered), tail=b.tail)
            for label, e in (("l1",a),("l2",b)):
                r.update({label:e.estimate, label+"_reason":e.reason, label+"_lo":e.low,
                          label+"_hi":e.high, label+"_width":e.high-e.low if e.high>e.low else math.inf})
            items.append(r)
    omissions = []
    for kind, label, drop in groups(views, dec["final_fit"]):
        if kind not in ("single","time3","time5"):
            continue
        trial = estimates([v for i,v in enumerate(cache) if i not in drop], k)
        r = dict(run=run, kind=kind, label=label)
        for m, tag in enumerate(("l1","l2")):
            r[tag+"_changed"] = sum(a[m].reason != b[m].reason for a,b in zip(results,trial))
            r[tag+"_lost"] = sum(a[m].identified and not b[m].identified for a,b in zip(results,trial))
            r[tag+"_identified"] = sum(b[m].identified for b in trial)
        r["max_support_delta"] = max((abs(a[0].support-b[0].support) for a,b in zip(results,trial)
                                     if None not in (a[0].support,b[0].support)), default=None)
        r["max_tail_delta"] = max((abs(a[1].tail-b[1].tail) for a,b in zip(results,trial)
                                  if None not in (a[1].tail,b[1].tail)), default=None)
        omissions.append(r)
    return prefixes, items, plans, omissions


def replay(pair):
    run, path = pair
    dec, views = load_views(path)
    read(path, views, dec)
    prefixes, items, plans, omissions = infer(run, dec, views)
    folder = Path(json.loads((path.parents[3]/"result.json").read_text())["scene_dir"])
    scene, truth = [json.loads((folder/name).read_text()) for name in ("scene.json","ground_truth.json")]
    anchor, world = dec["geographic_anchor"], _world_spherical_origin(folder)
    heading = math.radians(scene["heading_deg"])
    origin = rotate(ll_to_xy(*anchor["origin_wgs84"], *world), -heading)
    psi = anchor["origin_yaw_enu_rad"]-heading
    for p, pair in zip(prefixes, plans):
        for label, plan in pair.items():
            s = score(plan,scene,truth,world)
            for key in ("coverage_fraction","crop_intersections","min_stem_gap_m"):
                p[label+"_"+key] = s[key]
    for r in items:
        if prefixes[r["view"]-1]["rows"] != scene["rows"]:
            continue
        j = r["row"]
        x = (max if r["direction"]==1 else min)(s["x_m"] for s in truth["plants"] if s["row"]==j+1)
        y = sorted(scene["offsets_m"])[j]
        target = rotate([x-origin[0], y-origin[1]], -psi-r["basis"])[0]
        angle = psi+r["l0_angle"]
        r.update(target=target, l0_error=r["l0"]*math.cos(angle)-r["l0_offset"]*math.sin(angle)+origin[0]-x,
                 support_error=r["support"]-target if r["support"] is not None else None)
        for tag in ("l1","l2"):
            r[tag+"_error"] = r[tag]-target if r[tag] is not None else None
            r[tag+"_covered"] = int(r[tag+"_lo"] <= target <= r[tag+"_hi"])
    return prefixes, items, omissions


if __name__ == "__main__":
    with Pool(4) as pool:
        results = pool.map(replay, histories())
    def table(path, keys):
        with path.open() as f:
            return {tuple(r[k] for k in keys):r for r in csv.DictReader(f)}
    original = table(HERE.parents[1]/"PHASE4B1_EXPERIMENTAL_RESULTS.csv", ["run","view"])
    previous = table(HERE.parent/"phase4b1/rows.csv", ["run","view","row","direction"])
    ablations = table(HERE.parent/"phase4a/data/ablations.csv", ["run","kind","label"])
    for prefixes, items, omitted in results:
        for p in prefixes:
            base = original[p["run"],str(p["view"])]
            assert int(base["det_confirmed"]) == p["l0_shared"]
            for key in ("coverage_fraction","crop_intersections","min_stem_gap_m"):
                p["l0_"+key] = base["det_"+key]
                p["old_"+key] = base[key]
        for r in items:
            old = previous[r["run"],str(r["view"]),str(r["row"]),str(r["direction"])]
            for key in ("error","support_error","tail","state","median","eligible","strips"):
                r["old_"+key] = old[key]
        for o in omitted:
            a = ablations[o["run"],o["kind"],o["label"]]
            o.update(l0_fixed=a["fixed"],l0_refit=a["confirmed"])
    for i, name in enumerate(("../../PHASE4B1B_OFFLINE_RESULTS.csv","endpoints.csv","omissions.csv")):
        csv_out(HERE/name, sum([r[i] for r in results], []))
