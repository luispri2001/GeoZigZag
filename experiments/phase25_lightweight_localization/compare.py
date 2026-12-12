"""Report lightweight localization differences and independent pose diagnostics."""
import argparse
import csv
import json
import math
from pathlib import Path
import re
import sys

import matplotlib.pyplot as plt
import numpy as np
from shapely.geometry import LineString

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"phase21_sensor_acquisition"))
from analyze import extract, read

BAGS=("geozigzag_straight_20261210_125000","geozigzag_roundtrip_20261210_125159",
      "geozigzag_roundtrip_20261210_125243")
VARIANTS=("original","no-wheel","tf-stock","tf-bridge","zed-ground","rtk-imu")


def gather(root,base,sensor):
    rows=[]
    for bag in BAGS:
        original=extract(base/"runs"/bag/"original")
        for variant in VARIANTS:
            root_for=(base if variant=="original" else sensor if variant=="no-wheel" else root)
            path=root_for/"runs"/bag/variant
            row=extract(path)
            row["bag_id"]=bag
            g=read(path/"run/planning/field_geometry.json")
            m=read(path/"run/manifest.json")
            metrics=read(path/"input_metrics.json")
            pose=read(path/"pose_diagnostics.json")
            outcome=read(path/"outcome.json")
            row["status"]=outcome.get("status",row["status"])
            row["reason"]=outcome.get("reason",read(path/"run/planning/abstention_report.json").get("reason"))
            row["alignment_rmse_m"]=(g.get("geographic_reference") or {}).get("alignment_rmse_m")
            row["geographic_alignment"]=(g.get("geographic_reference") or {})
            row["localization_strategy"]=m.get("localization_strategy")
            row["pose_preparation_s"]=metrics.get("pose_preparation_s",outcome.get("pose_s"))
            row["physical_pose_source"]=(
                "grounded ZED topic" if variant=="zed-ground" else
                "recorded pose TF" if variant=="tf-bridge" and row["source"]=="primary_odom" else row["source"])
            row["generated_pose_samples"]=metrics.get("generated_pose_samples",0)
            row["db_bytes"]=metrics.get("derived_final_db_bytes",row.get("db_bytes"))
            if variant=="rtk-imu":
                row["heading_fit"]=pose.get("inertial_heading_fit")
                timing=(path.parent/"rtk-imu-time.txt").read_text()
                elapsed=re.search(r"Elapsed .*?: ([0-9:.]+)",timing)
                if elapsed:
                    row["diagnostic_outer_wall_s"]=sum(float(x)*60**i for i,x in
                                                      enumerate(reversed(elapsed[1].split(":"))))

                for key,label in (("diagnostic_user_s","User time (seconds)"),
                                  ("diagnostic_system_s","System time (seconds)"),
                                  ("diagnostic_peak_rss_kib","Maximum resident set size (kbytes)")):
                    v=re.search(re.escape(label)+r": (\d+(?:\.\d+)?)",timing)
                    row[key]=float(v[1]) if v else None
            if (row["origin"] is not None and row["origin"]==original["origin"]
                    and row["coordinate_frame"]==original["coordinate_frame"] and row["row_direction_deg"] is not None):
                row.update(
                    orientation_delta_deg=abs(math.remainder(row["row_direction_deg"]-original["row_direction_deg"],180)),
                    spacing_delta_m=abs(row["row_spacing_m"]-original["row_spacing_m"]),
                    anchor_delta_m=math.dist(row["row_anchor_xy_odom_m"],original["row_anchor_xy_odom_m"]),
                )
                if row["route"] and original["route"]:
                    row["route_hausdorff_m"]=LineString(row["route"]).hausdorff_distance(LineString(original["route"]))
            rows.append(row)
    return rows


def figures(root,rows):
    fig,axes=plt.subplots(1,3,figsize=(14,5),layout="constrained")
    for ax,bag in zip(axes,BAGS):
        for row in rows:
            if row["bag_id"]!=bag or row["variant"] not in {"original","tf-bridge","zed-ground"}:
                continue
            if row["origin"] is None:
                continue
            color={"original":"#296d99","tf-bridge":"#2d9664","zed-ground":"#d06a35"}[row["variant"]]
            for i,wall in enumerate(row["walls"]):
                ax.plot(*np.array(wall).T,c=color,linestyle="--",alpha=.7,
                        label=row["variant"] if i==0 else None)
            if row["route"]:
                ax.plot(*np.array(row["route"]).T,c=color,linestyle=":" if row["variant"]=="tf-bridge" else "-")
        ax.set(title=next(r["bag"] for r in rows if r["bag_id"]==bag),
               xlabel="East (m)",ylabel="North (m)",aspect="equal")
        ax.legend()
    fig.savefig(root/"wall_and_mission_overlays.png",dpi=150)
    plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout="constrained")
    for ax,bag in zip(axes,BAGS):
        d=read(root/"runs"/bag/"rtk-imu/pose_diagnostics.json")
        xyz=np.array([(p["east_m"],p["north_m"]) for p in d["position_only_fixed_track"]])
        ax.scatter(*xyz.T,c=np.arange(len(xyz)),cmap="viridis",s=13)
        title=next(r["bag"] for r in rows if r["bag_id"]==bag)
        ax.set(title=title+" · antenna positions only",xlabel="East (m)",ylabel="North (m)",aspect="equal")
    fig.savefig(root/"rtk_position_only.png",dpi=150)
    plt.close(fig)


def run(root,base,sensor):
    rows=gather(root,base,sensor)
    (root/"comparisons.json").write_text(json.dumps(rows,indent=2,allow_nan=False))
    flat=[{k:v for k,v in r.items() if not isinstance(v,(list,dict))} for r in rows]
    with (root/"comparisons.csv").open("w") as stream:
        writer=csv.DictWriter(stream,fieldnames=sorted({k for r in flat for k in r}))
        writer.writeheader()
        writer.writerows(flat)
    figures(root,rows)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("full",type=Path)
    p.add_argument("sensor",type=Path)
    args=p.parse_args()
    run(args.root,args.full,args.sensor)
