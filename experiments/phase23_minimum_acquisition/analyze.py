"""Compare causal acquisitions with the matched full-data local reference."""
import argparse
from collections import defaultdict
import csv
import json
from itertools import groupby
import math
from pathlib import Path
import statistics

import matplotlib.pyplot as plt
import numpy as np
from shapely.geometry import LineString

LABELS = {"125000": "Straight", "125159": "Roundtrip 1", "125243": "Roundtrip 2"}


def load(p):
    return json.loads(p.read_text())


def direction_error(a, b):
    return abs(math.remainder(a-b, 180))


def compare(row, ref, mission):
    out = {k: row[k] for k in ("kind","budget","start_percent","n_images","distance_m")}
    if not row["n_images"]:
        return out | {"robust_status":row["status"], "passes_full_reference":False,
                      "sparse_matches_pattern": False}
    geom = row["geometry"].get("geometry_model")
    planned = (row["planner"] or {}).get("mission_candidate")
    diagnostic = row["diagnostic"]
    out.update(
        robust_status=(row["planner"] or row["geometry"])["status"],
        geometry_status=row["geometry"]["status"], sparse_status=diagnostic["status"],
        robust_wall_s=row["estimated_replay_perception_s"]+row["robust_fit_s"],
        diagnostic_wall_s=row["estimated_replay_perception_s"]+row["diagnostic_fit_s"],
        cached_frame_s=row["estimated_replay_perception_s"],
        robust_fit_s=row["robust_fit_s"], sparse_fit_s=row["diagnostic_fit_s"],
        valid_pairs=row["valid_pairs"], observation_count=row["observation_count"],
        duration_s=(row["frames_last_ns"] - row["frames_first_ns"]) / 1e9,
        passes_full_reference=False, sparse_matches_pattern=False,
    )
    if diagnostic["status"] != "NO_VISIBLE_PATTERN":
        out.update(sparse_direction_deg=diagnostic["direction_deg"],
                   sparse_spacing_m=diagnostic["spacing_m"],
                   sparse_angle_delta_deg=direction_error(diagnostic["direction_deg"],ref["row_direction_deg"]),
                   sparse_spacing_delta_m=abs(diagnostic["spacing_m"]-ref["row_spacing_m"]),
                   sparse_walls=diagnostic["wall_count"],
                   sparse_anchor_delta_m=math.dist(diagnostic["anchor_xy_m"],ref["row_anchor_xy_odom_m"]),
                   sparse_orientation_mad_deg=diagnostic["orientation_mad_deg"],
                   sparse_gap_mad_m=diagnostic["gap_mad_m"])
        bearing = math.radians(ref["row_direction_deg"])
        normal = np.array([math.cos(bearing), -math.sin(bearing)])
        out["sparse_anchor_lateral_delta_m"] = abs(float(
            (np.array(diagnostic["anchor_xy_m"])-ref["row_anchor_xy_odom_m"]) @ normal))
        out["sparse_matches_pattern"] = (
            diagnostic["wall_count"] == ref["wall_count"]
            and diagnostic["status"] == "DIAGNOSTIC_MULTI_GAP"
            and out["sparse_angle_delta_deg"] <= 3 and out["sparse_spacing_delta_m"] <= .10)
    if not geom:
        return out
    out.update(
        robust_direction_deg=geom["row_direction_deg"], robust_spacing_m=geom["row_spacing_m"],
        robust_walls=geom["wall_count"], robust_spacing_mad_m=geom.get("spacing_mad_m"),
        robust_direction_uncertainty_deg=geom.get("row_direction_uncertainty_deg"),
        robust_contiguous_m=geom.get("longest_contiguous_observed_span_m"),
        robust_spacing_corroborated=geom.get("spacing_corroborated_multi_gap"),
        robust_angle_delta_deg=direction_error(geom["row_direction_deg"],ref["row_direction_deg"]),
        robust_spacing_delta_m=abs(geom["row_spacing_m"]-ref["row_spacing_m"]),
        robust_anchor_delta_m=math.dist(geom["row_anchor_xy_odom_m"],ref["row_anchor_xy_odom_m"]),
    )
    if planned:
        assert planned["execution_authorized"] is False
        a, b = [LineString([point for point,_ in groupby((w["x_m"],w["y_m"]) for w in m["waypoints"])]) for m in (planned,mission)]
        out.update(route_delta_m=a.hausdorff_distance(b), clearance_m=planned["minimum_wall_clearance_m"],
                   clearance_loss_m=mission["minimum_wall_clearance_m"]-planned["minimum_wall_clearance_m"],
                   waypoints=planned["waypoint_count"])
        out["passes_full_reference"] = (out["robust_angle_delta_deg"]<=3
           and out["robust_spacing_delta_m"]<=.10 and out["robust_anchor_delta_m"]<=.25
           and out["route_delta_m"]<=.50 and out["clearance_loss_m"]<=.05
           and geom["wall_count"]==ref["wall_count"] and geom["lane_count"]==ref["lane_count"]
           and (not ref["spacing_corroborated_multi_gap"] or geom["spacing_corroborated_multi_gap"]))
    return out


def chart(rows, root):
    fig, axs = plt.subplots(2, 3, figsize=(15, 8), layout="constrained")
    for idx,kind in enumerate(("images","distance")):
        selected=[r for r in rows if r["kind"]==kind]
        budgets=sorted({r["budget"] for r in selected})
        for ax, metric, ylabel in zip(axs[idx],
            ("sparse_matches_pattern","route_delta_m","robust_wall_s"),
            ("Sparse pattern matches / attempted starts (%)","Robust route deviation (m)","Estimated replay cost (s)")):
            for name in LABELS.values():
                yy=[]
                for b in budgets:
                    subset=[r for r in selected if r["bag"]==name and r["budget"]==b]
                    if metric=="sparse_matches_pattern":
                        yy.append(100*sum(r[metric] for r in subset)/len(subset))
                    else:
                        samples=[r[metric] for r in subset if r.get(metric) is not None]
                        yy.append(statistics.median(samples) if samples else np.nan)
                        ax.scatter([b]*len(samples),samples,s=9,alpha=.35)
                ax.plot(budgets,yy,marker="o",label=name)
            ax.set(xlabel="Paired images" if kind=="images" else "Target distance (m)",ylabel=ylabel,xscale="log")
            ax.grid(alpha=.25)
    axs[0,0].legend()
    fig.savefig(root/"acquisition_quality.png",dpi=150)
    plt.close(fig)
    fig, axs=plt.subplots(1,3,figsize=(14,4.5),layout="constrained")
    for ax,metric,title in zip(axs,
        ("sparse_angle_delta_deg","sparse_spacing_delta_m","sparse_anchor_lateral_delta_m"),
        ("Orientation deviation (°)","Spacing deviation (m)","Lateral anchor deviation (m)")):
        for name in LABELS.values():
            group=[r for r in rows if r["kind"]=="images" and r["bag"]==name and r.get(metric) is not None]
            ax.scatter([r["budget"] for r in group],[r[metric] for r in group],s=22,alpha=.65,label=name)
        ax.set(xlabel="Paired images",ylabel=title,xscale="log")
        ax.grid(alpha=.25)
    axs[0].legend()
    fig.savefig(root/"sparse_geometry_error.png",dpi=150)
    plt.close(fig)
    fig, axs=plt.subplots(1,2,figsize=(11,4.5),layout="constrained")
    for ax,y,x,label in zip(axs,("route_delta_m","sparse_spacing_delta_m"),
                            ("robust_wall_s","diagnostic_wall_s"),
                            ("Route deviation (m)","Sparse spacing deviation (m)")):
        for name in LABELS.values():
            group=[r for r in rows if r["bag"]==name and r.get(y) is not None]
            ax.scatter([r[x] for r in group],[r[y] for r in group],s=22,alpha=.60,label=name)
        ax.set(xlabel="Estimated replay compute (s)",ylabel=label,xscale="log")
        ax.grid(alpha=.25)
    axs[0].legend()
    fig.savefig(root/"quality_vs_compute.png",dpi=150)
    plt.close(fig)


def analyze(root, reference):
    results = []
    summary = defaultdict(list)
    for folder in sorted(root.glob("geozigzag_*")):
        if not (folder/"windows.json").exists():
            continue
        p = reference/"runs"/folder.name/"no-gnss"/"run"/"planning"
        ref, mission = [load(p/f) for f in ("field_geometry.json","mission_candidate.json")]
        windows = load(folder/"windows.json")
        complete, = [r for r in windows if r["kind"] == "complete"]
        causal_geom = complete["geometry"].get("geometry_model")
        causal_mission = (complete["planner"] or {}).get("mission_candidate")
        for row in windows:
            result = compare(row, ref, mission)
            if causal_geom and causal_mission:
                causal = compare(row, causal_geom, causal_mission)
                result["matches_causal_full_mission"] = causal["passes_full_reference"]
                result["causal_full_route_delta_m"] = causal.get("route_delta_m")
                result["causal_full_angle_delta_deg"] = causal.get("robust_angle_delta_deg")
                result["causal_full_spacing_delta_m"] = causal.get("robust_spacing_delta_m")
                result["causal_full_anchor_delta_m"] = causal.get("robust_anchor_delta_m")
            result["bag"] = LABELS[folder.name[-6:]]
            result["bag_id"] = folder.name
            results.append(result)
            summary[(row["kind"],row["budget"])].append(result)
    (root/"comparisons.json").write_text(json.dumps(results,indent=2,allow_nan=False))
    with (root/"comparisons.csv").open("w") as stream:
        writer=csv.DictWriter(stream,fieldnames=sorted({k for r in results for k in r}))
        writer.writeheader()
        writer.writerows(results)
    by_budget=[]
    for (kind,budget),rows in sorted(summary.items()):
        costs=[r["robust_wall_s"] for r in rows if r.get("robust_wall_s") is not None]
        by_budget.append({"kind":kind,"budget":budget,"requested":len(rows),
                         "available":sum(r["n_images"] is not None for r in rows),
                         "planned":sum(r["robust_status"]=="PLANNED" for r in rows),
                         "matches_full_mission":sum(r["passes_full_reference"] for r in rows),
                         "matches_causal_full_mission":sum(r.get("matches_causal_full_mission",False) for r in rows),
                         "matches_local_pattern":sum(r["sparse_matches_pattern"] for r in rows),
                         "diagnostic_visible_pattern":sum(r.get("sparse_status","").startswith("DIAGNOSTIC") for r in rows),
                         "median_replay_compute_s":statistics.median(costs) if costs else None})
    (root/"by_budget.json").write_text(json.dumps(by_budget,indent=2,allow_nan=False))
    chart(results,root)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("reference",type=Path)
    args=p.parse_args()
    analyze(args.root,args.reference)
