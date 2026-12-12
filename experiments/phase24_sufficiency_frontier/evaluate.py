"""Score representative row estimates and independent synthetic field fixtures."""
import argparse
from collections import defaultdict
import csv
import json
from itertools import groupby, product
import math
from pathlib import Path
import statistics
import time

import matplotlib.pyplot as plt
import numpy as np
import shapely
from shapely.geometry import LineString, MultiLineString, Point, Polygon

from geozigzag.robot_coverage import local_coverage_request

LABELS = {"125000":"Straight","125159":"Roundtrip 1","125243":"Roundtrip 2"}
SIZES = tuple(product((8, 20, 40), (12, 30, 60)))
CLEARANCE = .30
HEADLAND = 2.
CROP_END = 2.8
MODES = ("raw", "jpeg90", "depth")


def load(path):
    return json.loads(path.read_text())


def store(path, payload):
    path.write_text(json.dumps(payload, indent=2, allow_nan=False))


def as_csv(path, rows):
    flat = [{k:v for k,v in row.items() if not isinstance(v,(list,dict))} for row in rows]
    with path.open("w") as stream:
        writer=csv.DictWriter(stream,fieldnames=sorted({k for row in flat for k in row}))
        writer.writeheader()
        writer.writerows(flat)


def choice(window):
    geom = window["geometry"].get("geometry_model")
    if window["geometry"]["status"]=="GEOMETRY_READY" and geom["spacing_corroborated_multi_gap"]:
        return {"source":"robust", "direction":geom["row_direction_deg"],
                "spacing":geom["row_spacing_m"],"anchor":geom["row_anchor_xy_odom_m"],
                "walls":geom["wall_count"],"angle_uncertainty_deg":geom.get("row_direction_uncertainty_deg"),
                "spacing_mad_m":geom.get("spacing_mad_m"),
                "segments":[w["endpoints_xy_odom_m"] for w in geom["walls"]]}
    sparse=window["diagnostic"]
    if sparse["status"]=="DIAGNOSTIC_MULTI_GAP" and min(sparse["wall_unique_frames"])>=2:
        return {"source":"sparse diagnostic","direction":sparse["direction_deg"],
                "spacing":sparse["spacing_m"],"anchor":sparse["anchor_xy_m"],
                "walls":sparse["wall_count"],"angle_uncertainty_deg":sparse["orientation_mad_deg"],
                "spacing_mad_m":sparse["gap_mad_m"],"segments":[]}
    return None


def residual(candidate, ref):
    ref_a=math.radians(ref["row_direction_deg"])
    along=np.array([math.sin(ref_a),math.cos(ref_a)])
    normal=np.array([math.cos(ref_a),-math.sin(ref_a)])
    error=math.remainder(candidate["direction"]-ref["row_direction_deg"],180)
    delta=np.array(candidate["anchor"])-ref["row_anchor_xy_odom_m"]
    # Intersection of the candidate anchor line with the reference
    # cross-section, without relabelling lanes or wrapping phase.
    anchor=float(delta@normal)-float(delta@along)*math.tan(math.radians(error))
    spacing=candidate["spacing"]-ref["row_spacing_m"]
    return error,spacing,anchor


def parameters(root, reference):
    results=[]
    for bagdir in sorted((root/"runs").iterdir()):
        ref=load(reference/"runs"/bagdir.name/"no-gnss"/"run/planning/field_geometry.json")
        for mode in MODES:
            folder=bagdir/mode
            for window in load(folder/"selected.json"):
                values={"bag":LABELS[bagdir.name[-6:]],"bag_id":bagdir.name,"mode":mode,
                        **{k:window[k] for k in ("kind","budget","start_percent","n_images","distance_m")}}
                values["cell"]=f"{values['bag']}-{mode}-{values['kind']}-{values['budget']}-{values['start_percent']}"
                values["pattern_matches_reference"]=False
                if window["n_images"] is None:
                    results.append(values|{"status":"UNAVAILABLE_SUFFIX"})
                    continue
                candidate=choice(window)
                values.update(status="PATTERN_ESTIMATE" if candidate else "INSUFFICIENT_PATTERN_EVIDENCE",
                              valid_pairs=window["valid_pairs"],observations=window["observation_count"],
                              geometry_status=window["geometry"]["status"],
                              diagnostic_status=window["diagnostic"]["status"],
                              perception_compute_s=window["estimated_replay_perception_s"],
                              robust_fit_s=window["robust_fit_s"], sparse_fit_s=window["diagnostic_fit_s"])
                if candidate:
                    yaw, spacing, anchor=residual(candidate,ref)
                    values.update(candidate=candidate,angle_error_deg=yaw,spacing_error_m=spacing,
                                  anchor_error_m=anchor,walls=candidate["walls"],
                                  pattern_matches_reference=(candidate["walls"]==ref["wall_count"] and
                                  abs(yaw)<=3 and abs(spacing)<=.10 and abs(anchor)<=.20))
                results.append(values)
    return results


def truth(width,length):
    x=width/2
    y=length/2
    boundary=[[-x,-y],[x,-y],[x,y],[-x,y]]
    max_id=math.floor(x-HEADLAND-CLEARANCE)
    ids=np.arange(-max_id,max_id+1)
    wall_extent=y-CROP_END
    walls=[[[j+.5,-wall_extent],[j+.5,wall_extent]] for j in range(-max_id-1,max_id+1)]
    samples=shapely.points([(j,y1) for j in ids for y1 in np.linspace(-wall_extent,wall_extent,101)])
    return boundary,ids,walls,samples


def trial(width,length,angle,spacing_error,anchor):
    boundary,ids,walls,samples=truth(width,length)
    angle_rad=math.radians(angle)
    x_error=ids[:,None]*((1+spacing_error)/math.cos(angle_rad)-1)+anchor
    y_delta=np.array([-1,1])*(length/2-CROP_END)*math.tan(angle_rad)
    out={"width_m":width,"length_m":length,"angle_error_deg":angle,
         "spacing_error_m":spacing_error,"anchor_error_m":anchor,
         "max_corresponding_lattice_error_m":float(np.max(abs(x_error+y_delta))),
         "nominal_rows":len(ids),"passes_independent_fixture_checks":False}
    if 1+spacing_error<=0:
        return out | {"status":"INVALID_SPACING"}
    start=time.perf_counter()
    try:
        # Only the independently supplied boundary/headland and the estimated
        # row geometry are exposed to the planner. Truth crop walls are held out.
        plan=local_coverage_request({"vertices_xy":boundary,"row_direction_deg":angle,
            "row_spacing_m":1+spacing_error,"row_anchor_xy":[anchor,0],"start_corner":"se",
            "point_spacing_m":.5,"frame_id":"synthetic_local","robot":{
                "kind":"differential","headland_m":HEADLAND,"clearance_m":CLEARANCE}})
    except ValueError as exc:
        return out|{"status":"PLANNER_ABSTAINED","reason":str(exc)}
    out["planner_compute_s"]=time.perf_counter()-start
    route_xy=[pt for pt,_ in groupby((w["x_m"],w["y_m"]) for w in plan["waypoints"])]
    route=LineString(route_xy) if len(route_xy)>1 else Point(route_xy[0])
    rows=MultiLineString(plan["row_paths_xy"])
    clearance=float(MultiLineString(walls).distance(route))
    individual=(shapely.distance(samples,rows)<=.20+1e-8).reshape(len(ids),101).mean(axis=1)
    within=bool(Polygon(boundary).buffer(-CLEARANCE+1e-6).covers(route))
    passes=bool(min(individual)>=.95 and clearance>=CLEARANCE-1e-8 and within)
    return out|{"status":"COVERAGE_GENERATED","passes_independent_fixture_checks":passes,
                "worst_corridor_sample_fraction":float(min(individual)),
                "total_corridor_sample_fraction":float(individual.mean()),"truth_wall_clearance_m":clearance,
                "route_in_clearance_inset":within,"generated_rows":plan["rows"],
                "waypoints":len(plan["waypoints"]),"route_length_m":plan["distance_m"],
                "route":route_xy,"row_paths":plan["row_paths_xy"]}


def grid():
    singular=[(k,v) for k,vv in {
        "angle":(.25,.5,1,2),"spacing":(.01,.025,.05,.10),"anchor":(.025,.05,.10,.20)
    }.items() for v in vv]
    for width,length in SIZES:
        yield trial(width,length,0,0,0)|{"perturbation":"nominal","budget":0}
        for kind,budget in singular:
            angle,spacing,anchor=[budget if kind==k else 0 for k in ("angle","spacing","anchor")]
            yield trial(width,length,angle,spacing,anchor)|{"perturbation":kind,"budget":budget}


def marks(row):
    return ("Full" if row["kind"]=="complete" else
            f"{row['budget']:g} pairs" if row["kind"]=="images" else f"{row['budget']:g} m")


def render(root,rows,sweep,projected,reference):
    labels=("5 pairs","0.5 m","3 m","100 pairs","Full")
    fig,ax=plt.subplots(figsize=(11,4),layout="constrained")
    m=np.zeros((len(MODES),len(labels)))
    for i,mode in enumerate(MODES):
        for j,label in enumerate(labels):
            subset=[r for r in rows if r["mode"]==mode and marks(r)==label]
            n=sum(r["pattern_matches_reference"] for r in subset)
            m[i,j]=n/len(subset)
            ax.text(j,i,f"{n}/{len(subset)}",ha="center",va="center",color="white" if m[i,j]<.45 else "black")
    ax.imshow(m,cmap="viridis",vmin=0,vmax=1,aspect="auto")
    ax.set_xticks(range(len(labels)),labels)
    ax.set_yticks(range(len(MODES)),MODES)
    ax.set_title("Comparative pattern matches across recordings and starts")
    fig.savefig(root/"sensor_budget_frontier.png",dpi=150)
    plt.close(fig)
    fig,axs=plt.subplots(1,3,figsize=(14,4.5),layout="constrained")
    for ax,k in zip(axs,("angle","spacing","anchor")):
        for w,l in SIZES:
            g=[r for r in sweep if r["perturbation"]==k and r["width_m"]==w and r["length_m"]==l]
            ax.plot([r["budget"] for r in g],[r["max_corresponding_lattice_error_m"] for r in g],
                    alpha=.55,label=f"{w} × {l} m")
            rejected=[r for r in g if not r["passes_independent_fixture_checks"]]
            ax.scatter([r["budget"] for r in rejected],[r["max_corresponding_lattice_error_m"] for r in rejected],
                       marker="x",c="black",s=20)
        ax.axhline(.2,c="#888888",linestyle="--")
        ax.set(xlabel={"angle":"Orientation error (°)","spacing":"Spacing error (m)","anchor":"Anchor error (m)"}[k],
               ylabel="Worst corresponding lane error (m)")
    axs[0].legend(fontsize=7,ncol=2)
    fig.savefig(root/"error_propagation.png",dpi=150)
    plt.close(fig)
    fig,axs=plt.subplots(2,3,figsize=(14,10),layout="constrained")
    for ax,bag in zip(axs[0],LABELS.values()):
        subset=[r for r in rows if r["bag"]==bag and r["mode"]=="jpeg90"]
        refrow=subset[0]
        ref=load(reference/"runs"/refrow["bag_id"]/"no-gnss/run/planning/field_geometry.json")
        for i,wall in enumerate(ref["walls"]):
            ax.plot(*np.array(wall["endpoints_xy_odom_m"]).T,c="#40596c",label="Full local reference" if i==0 else None)
        for k,r in enumerate(r for r in subset if r["kind"]=="complete" or
                             (r.get("candidate") and r["kind"]=="images" and r["budget"]==100)):
            for i,seg in enumerate((r.get("candidate") or {}).get("segments",[])):
                ax.plot(*np.array(seg).T,linestyle="--",alpha=.7,color=f"C{k}",
                        label=f"{marks(r)} at {r['start_percent']}%" if i==0 else None)
        ax.set(title=bag+" · recorded local walls",xlabel="Local x (m)",ylabel="Local y (m)",aspect="equal")
        ax.legend(fontsize=7)
    for ax,w,l in zip(axs[1],(8,20,40),(12,30,60)):
        nominal=next(r for r in sweep if r["width_m"]==w and r["length_m"]==l and r["perturbation"]=="nominal")
        candidate=next(r for r in projected if r["width_m"]==w and r["length_m"]==l
                       and r["cell"]=="Straight-jpeg90-images-5-0")
        boundary,_,walls,_=truth(w,l)
        ax.plot(*np.array(boundary+[boundary[0]]).T,c="black")
        for wall in walls:
            ax.plot(*np.array(wall).T,c="#999999",alpha=.45)
        for r,label,color in ((nominal,"Nominal","#248a71"),(candidate,"5-pair residuals","#d25f43")):
            if "route" in r:
                ax.plot(*np.array(r["route"]).T,color=color,label=label,alpha=.75)
        outcome = ("checks pass" if candidate["passes_independent_fixture_checks"] else
                   "fails checks" if candidate["status"]=="COVERAGE_GENERATED" else "abstained")
        ax.set(title=f"Synthetic {w} × {l} m · {outcome}",xlabel="Across rows (m)",ylabel="Along rows (m)",aspect="equal")
        ax.legend(fontsize=8)
    fig.savefig(root/"geometry_and_mission_overlays.png",dpi=150)
    plt.close(fig)


def run(root,reference):
    rows=parameters(root,reference)
    sweep=list(grid())
    projected=[]
    for row in rows:
        if "candidate" not in row:
            continue
        for width,length in SIZES:
            result=trial(width,length,row["angle_error_deg"],row["spacing_error_m"],row["anchor_error_m"])
            projected.append(result|{"cell":row["cell"],"mode":row["mode"],"budget_label":marks(row),
                                     "pattern_matches_reference":row["pattern_matches_reference"]})
    for name,payload in (("comparisons",rows),("perturbation_sweep",sweep),("projected_missions",projected)):
        store(root/(name+".json"),payload)
        as_csv(root/(name+".csv"),payload)
    summaries=[]
    buckets=defaultdict(list)
    for row in rows:
        buckets[row["mode"],marks(row)].append(row)
    for (mode,budget),bucket in buckets.items():
        ids={r["cell"] for r in bucket if r["pattern_matches_reference"]}
        missions=[p for p in projected if p["cell"] in ids]
        summaries.append({"mode":mode,"budget":budget,"attempts":len(bucket),
            "estimates":sum("candidate" in r for r in bucket),"pattern_matches":len(ids),
            "median_compute_s":statistics.median(r["perception_compute_s"]+r["robust_fit_s"]+r["sparse_fit_s"]
                                                  for r in bucket if "perception_compute_s" in r),
            "projected_checked_size_trials":sum(p["passes_independent_fixture_checks"] for p in missions),
            "projected_size_trials_from_matching_patterns":len(missions)})
    store(root/"frontier.json",summaries)
    as_csv(root/"frontier.csv",summaries)
    render(root,rows,sweep,projected,reference)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("reference",type=Path)
    args=p.parse_args()
    run(args.root,args.reference)
