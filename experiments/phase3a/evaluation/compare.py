"""Private scoring for the regular nominal experiment. No route modification."""
import json
import math
from pathlib import Path
import sys
import numpy as np
from pyproj import Geod
from shapely.geometry import LineString
import yaml
from .swept import validate


def transform(points, origin, yaw):
    c,s = math.cos(yaw),math.sin(yaw)
    return np.asarray(points) @ np.array([[c,s],[-s,c]]) + origin


def lateral(a,b):
    # Interpolate lines by common longitudinal station, independent of waypoint density.
    a,b = map(np.asarray,(a,b))
    u = a[-1]-a[0]
    length = np.linalg.norm(u)
    u = u/length
    v = np.array([-u[1],u[0]])
    t = (b-a[0])@u
    if np.any(np.diff(t)<=0):
        raise ValueError("Nonmonotone or reversed aisle")
    lo,hi = max(0,t[0]),min(length,t[-1])
    if hi <= lo:
        raise ValueError("No matching longitudinal support")
    e = np.interp(np.linspace(lo,hi,1+math.ceil((hi-lo)/.02)),t,(b-a[0])@v)
    return dict(overlap_m=float(hi-lo),rmse_m=float(np.sqrt(np.mean(e**2))),
                mean_abs_m=float(np.mean(abs(e))),max_abs_m=float(max(abs(e))),
                p95_m=float(np.percentile(abs(e),95)),bias_m=float(np.mean(e)),
                entry_error_m=math.dist(a[0],b[0]),exit_error_m=math.dist(a[-1],b[-1]),
                angle_error_deg=math.degrees(math.atan2((b[-1]-b[0])@v,t[-1]-t[0])))


def compare(root, replay, fixes, survey, output):
    def read(path):
        return json.loads(path.read_text())
    a = read(root/"A01.json")
    b = read(replay/"candidate_imu.json")["planner"]
    gt = read(survey/"world/ground_truth.json")
    data = read(fixes/"corner_fixes.json")
    angle = math.radians(gt["field"]["heading_deg"])
    origin = gt["origin"]
    az,_,d = Geod(ellps="WGS84").inv(origin["longitude_deg"],origin["latitude_deg"],*data["origin_lat_lon"][::-1])
    enu = np.array([d*math.sin(math.radians(az)),d*math.cos(math.radians(az))])+data["initial"]["enu_m"]
    station = transform([enu],(0,0),-angle)[0]
    yaw = data["initial"]["yaw_rad"]-angle
    def field(points):
        return transform(points,station,yaw)
    if a["planner_request"]["robot"] != b["planner_request"]["robot"]:
        raise ValueError("Different robot profiles")
    ma,mb = a["mission_candidate"],b["mission_candidate"]
    rows = [field(r) for r in mb["row_paths_odom_m"]]
    if len(rows) != len(ma["row_paths_odom_m"]):
        raise ValueError("Unmatched lanes")
    errors = [lateral(r,s) for r,s in zip(ma["row_paths_odom_m"],rows)]
    path = mb["waypoints"]
    xy = field([[w["x_m"],w["y_m"]] for w in path])
    poses = [[float(x),float(y),float(w["yaw_rad"]+yaw)] for (x,y),w in zip(xy,path)]
    bounds = a["planner_request"]["vertices_xy"]
    plants = [(p["plant_id"],*p["field_xy_m"],p["stem_collision"]["radius_m"]) for p in gt["plants"]]
    if any(p["canopy_collision"] for p in gt["plants"]):
        raise ValueError("Physical mesh evaluation unsupported")
    # Retain the planner radius, add tracking, staging and geodesy reserves.
    hull = [(.30*math.cos(t)/math.cos(math.pi/32),.30*math.sin(t)/math.cos(math.pi/32))
            for t in np.arange(32)*math.tau/32]
    sweep = validate(poses,hull,bounds,plants,.03+.03+.003)
    walls = sorted([field(w["endpoints_xy_odom_m"]) for w in b["geometry_model"]["walls"]],key=lambda r:r[0,1])
    truth = sorted([np.array([w["start"]["field_m"][:2],w["end"]["field_m"][:2]]) for w in gt["rows"]],key=lambda r:r[0,1])
    coverage = len(walls)==len(truth) and all(min(row[:,0])<=min(w[:,0]) and max(row[:,0])>=max(w[:,0])
                    and error["max_abs_m"]<.20 for row,w,error in zip(rows,truth,errors))
    kinematic = all((math.dist(p[:2],q[:2]) < 1e-7 if w["action"]=="rotate" else
        abs(math.remainder(math.atan2(q[1]-p[1],q[0]-p[0])-q[2],math.tau)) < 1e-5 and
        abs(math.remainder(q[2]-p[2],math.tau)) < 1e-5)
        for p,q,w in zip(poses,poses[1:],path[1:]))
    left = [[w["x_m"],w["y_m"]] for w in ma["waypoints"] if w["phase"]=="headland"]
    right = [p[:2] for p,w in zip(poses,path) if w["phase"]=="headland"]
    result = dict(frame="field_local",station=station.tolist(),yaw=yaw,poses=poses,
                  lanes=errors,sweep=sweep,full_crop_span=coverage,kinematic=kinematic,
                  headland_hausdorff_m=LineString(left).hausdorff_distance(LineString(right)),
                  length_delta_m=mb["route_length_m"]-ma["route_length_m"],
                  walls=[r.tolist() for r in walls],row_errors=[lateral(t,r) for t,r in zip(truth,walls)],
                  scenario_only_pass=bool(coverage and kinematic and sweep["accepted"] and a["sweep"]["accepted"]),
                  physical_approval=False,entry="separately staged at first B pose, no approach scored")
    output.mkdir()
    (output/"comparison.json").write_text(json.dumps(result,indent=2,allow_nan=False))
    print({k:v for k,v in result.items() if k not in ("poses","walls","row_errors")})
    if result["scenario_only_pass"]:
        # Staging is part of scenario construction. No world coordinates in controller inputs.
        cfg = yaml.safe_load(Path("experiments/phase3a/nominal.yaml").read_text())
        x,y,h = poses[0]
        cfg["robot_pose"] = dict(x_m=x,y_m=y,yaw_deg=math.degrees(math.remainder(h,math.tau)))
        (output/"stage.yaml").write_text(yaml.safe_dump(cfg))


if __name__ == "__main__":
    compare(*map(Path,sys.argv[1:]))
